"""MavlinkRobot against a fake UDP peer that runs the real firmware command logic (native_mavlink_cmd.c)."""
import ctypes
import socket
import threading
import time

import pytest
from pymavlink.dialects.v20 import common as mav2

from openmbot import mavlink_robot, robot_factory
from openmbot.mavlink_robot import MavlinkRobot, derive_signing_key
from test_mavlink_m3 import KEY, PSK, lib  # noqa: F401  (the compiled firmware logic)

DEVICE_OFFSET_US = 5_000_000_000  # robot clock is far from the host clock: TIMESYNC must bridge it


class FakeRobot:
    """UDP peer on localhost: firmware logic from the C library plus synthetic telemetry."""

    def __init__(self, lib, psk=PSK, clock=None):
        self.lib = lib
        self.clock = clock  # None: the real monotonic clock; a ManualClock makes the device time test-controlled
        self.lock = threading.Lock()
        lib.t_init(psk)
        lib.t_lease(1)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.005)
        self.port = self.sock.getsockname()[1]
        self.peer = None
        self.stop = threading.Event()
        self.parser = mav2.MAVLink(None, 1, 1)
        self.encoder = mav2.MAVLink(None, 1, 1)
        self.wheel_angle = 0.0
        self.heartbeat_period = 0.1
        self.sleeping = False
        self.checkin_text = None
        self.sonar_cm = 80
        self.streaming = True        # False: only the heartbeat, like a robot whose peer was taken by someone else
        self.setpoint_times = []     # host receipt times of SET_POSITION_TARGET_LOCAL_NED
        self.heartbeat_rx = 0        # heartbeats from the host
        self.stay_awake_commands = []  # (hold seconds, signed) received from the browser's session
        self.answer_timesync = True  # False: a lost TIMESYNC reply (Wi-Fi), which used to stall the control loop
        self.audio_commands = []     # (params) of MAV_CMD_USER_4 received
        self.audio_result = mav2.MAV_RESULT_ACCEPTED
        self.audio_reason = 0
        self.audio_pin = -1          # om_spkpin the fake reports
        self.audio_error = 0         # om_spkerr the fake reports once a test finished
        self.audio_reporting = False  # the 1 Hz named values start after the first test (here 10 Hz)
        self.signer = mav2.MAVLink(None, 1, 1)
        self.signer.signing.secret_key = KEY
        self.signer.signing.sign_outgoing = True
        self.signer.signing.link_id = 0
        self.signer.signing.timestamp = int((time.time() - 1420070400) * 1e5)
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def device_us(self):
        return int((self.clock or time.monotonic)() * 1e6) + DEVICE_OFFSET_US

    def motion(self):
        values = (ctypes.c_int32 * 10)()
        with self.lock:
            self.lib.t_motion_get(values)
        keys = ["owner", "driving", "linear", "angular", "lifetime", "arms", "drives", "disarms", "stop", "restarts"]
        return dict(zip(keys, values))

    def set(self, **kwargs):
        with self.lock:
            values = dict(armable=1, drive_ok=1, maintenance=0, owner=-1)
            values.update(kwargs)
            self.lib.t_set(values["armable"], values["drive_ok"], values["maintenance"], values["owner"])

    def drain(self):
        buffer = ctypes.create_string_buffer(300)
        count = self.lib.t_reply_count()
        for i in range(count):
            length = self.lib.t_reply(i, buffer)
            self.sock.sendto(buffer.raw[:length], self.peer)
        self.lib.t_clear_replies()

    def run(self):
        next_heartbeat = next_stream = 0.0
        while not self.stop.is_set():
            try:
                data, address = self.sock.recvfrom(2048)
            except socket.timeout:
                data = None
            if self.sleeping:
                continue
            now = (self.clock or time.monotonic)()  # heartbeat and stream cadence follow the (manual) test clock
            with self.lock:
                if data is not None:
                    self.peer = address
                    messages = self.parser.parse_buffer(data) or []
                    audio = [m for m in messages if m.get_type() == "COMMAND_LONG" and m.command == 31013]
                    if audio:
                        self.answer_audio(audio[0])  # MAV_CMD_USER_4 is hw_command.c: not in the M3 logic library
                    else:
                        self.lib.t_feed(data, len(data), self.device_us())
                    for message in messages:
                        if message.get_type() == "SET_POSITION_TARGET_LOCAL_NED":
                            self.setpoint_times.append((self.clock or time.monotonic)())
                        elif message.get_type() == "HEARTBEAT":
                            self.heartbeat_rx += 1
                        elif message.get_type() == "COMMAND_LONG" and message.command == 31010:
                            self.stay_awake_commands.append(
                                (message.param1, bool(message.get_msgbuf()[2] & 1)))  # MAVLink 2 signed incompat flag
                        if message.get_type() == "TIMESYNC" and message.tc1 == 0 and self.answer_timesync:
                            reply = self.encoder.timesync_encode(self.device_us() * 1000, message.ts1)
                            self.sock.sendto(reply.pack(self.encoder), self.peer)
                self.lib.t_poll(self.device_us())
                if self.peer is not None:
                    self.drain()
                    if self.checkin_text is not None:
                        self.send(self.encoder.statustext_encode(mav2.MAV_SEVERITY_INFO, self.checkin_text))
                        self.checkin_text = None
                    if now >= next_heartbeat:
                        next_heartbeat = now + self.heartbeat_period
                        values = (ctypes.c_int32 * 10)()
                        self.lib.t_motion_get(values)
                        armed = values[0] != 0
                        base = mav2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mav2.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
                        self.send(self.encoder.heartbeat_encode(mav2.MAV_TYPE_GROUND_ROVER, mav2.MAV_AUTOPILOT_GENERIC,
                                                                base, values[0], 4 if armed else 3))
                    if now >= next_stream and self.streaming:
                        next_stream = now + 0.05
                        if self.audio_reporting and int(now * 20) % 2 == 0:
                            self.send(self.encoder.named_value_int_encode(1, b"om_spkpin", self.audio_pin))
                            self.send(self.encoder.named_value_int_encode(1, b"om_spkerr", self.audio_error))
                        stamp = self.device_us() - 1000
                        distance = [self.wheel_angle * 0.0325, -self.wheel_angle * 0.0325] + [0.0] * 14
                        self.send(self.encoder.wheel_distance_encode(stamp, 2, distance))
                        self.send(self.encoder.distance_sensor_encode(stamp // 1000 % (1 << 32), 3, 300, self.sonar_cm,
                                  mav2.MAV_DISTANCE_SENSOR_ULTRASOUND, 0, mav2.MAV_SENSOR_ROTATION_NONE, 0))

    def answer_audio(self, command):
        self.audio_commands.append((command.param1, command.param2, command.param3, command.param4, command.param5))
        ack = self.signer.command_ack_encode(31013, self.audio_result, 0, self.audio_reason, 255, 190)
        self.sock.sendto(ack.pack(self.signer), self.peer)
        if self.audio_result == mav2.MAV_RESULT_ACCEPTED:
            if command.param5 == 1.0:
                self.audio_pin = int(command.param1)
            self.audio_reporting = True

    def send(self, message):
        self.sock.sendto(message.pack(self.encoder), self.peer)

    def close(self):
        self.stop.set()
        self.thread.join(1.0)
        self.sock.close()


class ManualClock:
    """Logical time that only moves when the test advances it, shared by the client and the firmware peer."""

    def __init__(self, start=1000.0, real_limit_s=60.0):
        self.now = start
        self._real_start = time.monotonic()
        self._real_limit_s = real_limit_s

    def __call__(self):
        if time.monotonic() - self._real_start > self._real_limit_s:
            raise TimeoutError("test did not finish in real time: a frozen clock would otherwise wait forever")
        return self.now

    def advance(self, seconds):
        self.now += seconds


@pytest.fixture
def peer(lib):
    fake = FakeRobot(lib)
    yield fake
    fake.close()


@pytest.fixture
def robot(peer):
    with MavlinkRobot.connect("127.0.0.1", key=PSK, port=peer.port, timeout_s=2.0) as client:
        yield client


def wait_for(condition, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.01)
    return False


def test_signing_key_matches_the_firmware_derivation(lib):
    out = ctypes.create_string_buffer(32)
    lib.t_derive(PSK, out)
    assert derive_signing_key(PSK) == out.raw == KEY


def test_connect_arm_and_status(peer, robot):
    assert robot.status_flags()["armed"] is False
    robot.arm()
    assert peer.motion()["owner"] == 5
    assert wait_for(lambda: robot.status_flags()["armed"])
    assert robot.status_flags()["owner"] == "mavlink"


def test_velocity_streams_until_the_duration_ends_then_stops(peer, robot):
    robot.arm()
    robot.command_velocity(0.2, 0.5, 0.4)
    assert wait_for(lambda: peer.motion()["drives"] >= 4)
    motion = peer.motion()
    assert (motion["linear"], motion["angular"], motion["lifetime"]) == (200, 500, 300)
    assert motion["driving"]
    assert wait_for(lambda: peer.motion()["owner"] == 0, 1.5)  # zero setpoint at the end of the duration
    assert wait_for(lambda: robot.status_flags()["armed"] is False)
    with pytest.raises(RuntimeError, match="not armed"):
        robot.command_velocity(0.1, 0.0, 0.2)


def test_renewed_commands_keep_the_robot_driving(peer, robot):
    robot.arm()
    for _ in range(10):
        robot.command_velocity(0.15, 0.0, 0.2)
        time.sleep(0.08)
    assert peer.motion()["owner"] == 5 and peer.motion()["driving"]
    assert peer.motion()["linear"] == 150


def test_overlapping_commands_never_leave_a_disarm_gap(lib):
    """0.3 s commands renewed every 0.1 s of logical time (the hardware pattern): no end-of-duration stop may
    slip between them. Deterministic: the client and the firmware peer share a manual clock that the test
    advances only after the peer processed every setpoint sent so far, so no scheduler delay can open a gap."""
    clock = ManualClock()
    fake = FakeRobot(lib, clock=clock)
    sent = []
    try:
        with MavlinkRobot.connect("127.0.0.1", key=PSK, port=fake.port, timeout_s=2.0, clock=clock) as robot:
            robot.debug = lambda kind, **fields: sent.append(1) if kind == "tx_setpoint" else None
            robot.arm()
            for _ in range(15):
                robot.command_velocity(0.12, 0.0, 0.3)
                assert wait_for(lambda: fake.motion()["drives"] >= len(sent), 5.0)  # every sent setpoint was processed
                clock.advance(0.1)
                assert fake.motion()["owner"] == 5
            motion = fake.motion()
            assert motion["disarms"] == 0 and motion["driving"] and motion["arms"] == 1
            # The peer's next heartbeat (real-time cadence, stamped with the logical time) carries the armed state.
            assert wait_for(lambda: robot.status_flags()["armed"] is True, 5.0)
            # Control: without a renewal the 0.3 s duration does end and the robot disarms (the check can fail).
            clock.advance(0.35)
            assert wait_for(lambda: fake.motion()["owner"] == 0, 5.0)
    finally:
        fake.close()


def test_connecting_a_second_client_does_not_disarm_the_owner(peer, robot):
    robot.arm()
    robot.command_velocity(0.12, 0.0, 0.5)
    other = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        mav = mav2.MAVLink(None, 255, 191)
        other.sendto(mav.heartbeat_encode(mav2.MAV_TYPE_GCS, mav2.MAV_AUTOPILOT_INVALID, 0, 0, 0).pack(mav),
                     ("127.0.0.1", peer.port))
        time.sleep(0.3)
    finally:
        other.close()
    assert peer.motion()["disarms"] == 0 and peer.motion()["owner"] == 5


def test_status_flags_are_fresh_between_slow_heartbeats(peer, robot):
    peer.heartbeat_period = 30.0  # the next robot heartbeat is far away
    time.sleep(0.3)
    robot.arm()
    flags = robot.status_flags()
    assert flags["armed"] is True and flags["owner"] == "mavlink"
    assert flags["state_source"] == "command" and flags["state_age_s"] < 0.5
    robot.command_velocity(0.12, 0.0, 0.5)
    assert robot.status_flags()["driving"] is True
    robot.stop()
    flags = robot.status_flags()
    assert flags["armed"] is False and flags["owner"] == "none" and flags["state_age_s"] < 0.5


def test_a_heartbeat_newer_than_our_belief_wins(peer, robot):
    robot.arm()
    peer.set(owner=-1)
    peer.lib.t_motion_end(1)  # robot lost the arm (e.g. stalled); the next heartbeat says so
    assert wait_for(lambda: robot.status_flags()["armed"] is False)
    assert robot.status_flags()["state_age_s"] < 1.0


def test_stop_disarms_and_is_acknowledged(peer, robot):
    robot.arm()
    robot.command_velocity(0.2, 0.0, 0.5)
    assert wait_for(lambda: peer.motion()["drives"] >= 1)
    robot.stop()
    assert peer.motion()["owner"] == 0
    time.sleep(0.2)
    assert peer.motion()["owner"] == 0 and not peer.motion()["driving"]


def test_arm_refusals_carry_the_reason(peer, robot):
    peer.set(owner=3)  # Link TCP holds motion
    with pytest.raises(RuntimeError, match="busy"):
        robot.arm()
    peer.set(owner=0, armable=0)
    peer.lib.t_motion_end(0)
    with pytest.raises(RuntimeError, match="not ready"):
        robot.arm()


def test_setpoint_refusal_is_raised_by_the_next_call(peer, robot):
    robot.arm()
    peer.set(drive_ok=0, owner=5)
    robot.command_velocity(0.2, 0.0, 0.2)  # accepted by the client, refused by the robot
    assert wait_for(lambda: robot._refusals > 0)
    with pytest.raises(RuntimeError, match="motion refused"):
        robot.command_velocity(0.2, 0.0, 0.2)


def test_lease_expires_when_the_sender_stops(peer, robot):
    robot.arm()
    robot.command_velocity(0.2, 0.0, 0.5)
    assert wait_for(lambda: peer.motion()["driving"])
    robot._send = lambda message: None  # the host goes silent (crash, cable, Wi-Fi)
    assert wait_for(lambda: peer.motion()["owner"] == 0, 1.0)  # silence watchdog 250 ms, lease 300 ms
    assert peer.motion()["stop"] == 9  # link lost
    assert wait_for(lambda: robot.status_flags()["stop_reason"] == "link lost")


def test_wrong_key_cannot_arm_but_can_stop(peer):
    with MavlinkRobot.connect("127.0.0.1", key=b"\x07" * 32, port=peer.port) as stranger:
        with pytest.raises(RuntimeError, match="unsigned"):
            stranger.arm()
        peer.set(owner=3)
        peer.lib.t_set(1, 1, 0, 3)
        stranger.stop()  # stopping is always safe
        assert peer.motion()["owner"] == 0


def test_robot_without_a_key_refuses_to_arm(lib):
    fake = FakeRobot(lib, psk=None)
    try:
        with MavlinkRobot.connect("127.0.0.1", key=PSK, port=fake.port) as client:
            with pytest.raises(RuntimeError, match="no signing key"):
                client.arm()
    finally:
        fake.close()


def test_cached_sensor_read_does_not_wait_for_clock_sync(peer, robot, monkeypatch):
    from openmbot.clock_sync import ClockSync

    robot.clock_sync = ClockSync()

    def unexpected_sync(*args):
        pytest.fail("cached read tried to synchronize the clock")

    monkeypatch.setattr(robot, "sync_clock", unexpected_sync)
    sample = robot.read_cached_sensors()
    assert sample.clock_domain == "host_receipt"


def test_read_sensors_are_device_synced(peer, robot):
    peer.wheel_angle = 1.25
    assert wait_for(lambda: robot._wheels is not None and abs(robot._wheels[2] - 1.25) < 1e-3)
    sample = robot.read_sensors()
    assert sample.clock_domain == "device_synced"
    assert sample.left_encoder_rad == pytest.approx(1.25, abs=1e-3)
    assert sample.right_encoder_rad == pytest.approx(-1.25, abs=1e-3)
    assert sample.range_m == pytest.approx(0.8)
    assert abs(sample.timestamp_s - time.monotonic()) < 0.1
    assert sample.device_time_us > DEVICE_OFFSET_US


def test_velocity_bounds_and_zero(peer, robot):
    for args in ((1.0, 0, 0.1), (0, 5.0, 0.1), (0.1, 0, 0.6), (0.1, 0, 0), (float("nan"), 0, 0.1)):
        with pytest.raises(ValueError):
            robot.command_velocity(*args)
    robot.arm()
    robot.command_velocity(0.0, 0.0, 0.1)  # zero is a stop
    assert peer.motion()["owner"] == 0


def test_reboot_needs_a_disarmed_robot(peer, robot):
    robot.arm()
    with pytest.raises(RuntimeError, match="armed"):
        robot.reboot()
    robot.stop()
    robot.reboot()
    assert peer.motion()["restarts"] == 1
    with pytest.raises(ConnectionError):
        robot.status_flags()


def test_audio_test_sends_the_signed_command_and_reports_the_outcome(peer, robot):
    assert robot.audio_test(27, 800, 100, keep=True) == {"pin": 27, "error": 0}
    assert peer.audio_commands == [(27.0, 800.0, 100.0, 0.0, 1.0)]
    assert robot.audio_test(5, 1000, 100) == {"pin": 27, "error": 0}      # not kept: the active pin is unchanged
    assert peer.audio_commands[-1] == (5.0, 1000.0, 100.0, 0.0, 0.0)


def test_audio_test_26_sends_the_lcd_override_and_save_only_has_no_tone(peer, robot):
    robot.audio_test(26, 1000, 100)
    assert peer.audio_commands[-1] == (26.0, 1000.0, 100.0, 1.0, 0.0)
    robot.audio_test(25, 1000, 0, keep=True)
    assert peer.audio_commands[-1] == (25.0, 0.0, 0.0, 0.0, 1.0)


def test_audio_test_refusal_is_raised_with_the_reason(peer, robot):
    peer.audio_result = mav2.MAV_RESULT_TEMPORARILY_REJECTED
    peer.audio_reason = 13
    with pytest.raises(RuntimeError, match="armed"):
        robot.audio_test(5, 1000, 100)


def test_audio_test_ignores_an_unsigned_acceptance(peer, robot):
    peer.signer.signing.sign_outgoing = False
    with pytest.raises(TimeoutError):
        robot.audio_test(5, 1000, 100)


def test_connect_times_out_without_a_robot():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    started = time.monotonic()
    with pytest.raises(TimeoutError):
        MavlinkRobot.connect("127.0.0.1", key=PSK, port=sock.getsockname()[1], timeout_s=0.5)
    sock.close()
    assert time.monotonic() - started < 2.0


def test_silent_robot_is_reported_as_lost(peer, robot):
    robot.LIVENESS_S = 0.3
    peer.stop.set()
    time.sleep(0.5)
    with pytest.raises(ConnectionError):
        robot.status_flags()


def test_close_sends_a_courtesy_disarm(peer):
    client = MavlinkRobot.connect("127.0.0.1", key=PSK, port=peer.port)
    client.arm()
    client.close()
    assert wait_for(lambda: peer.motion()["owner"] == 0)


def test_key_file_and_validation(tmp_path):
    path = tmp_path / "link.key"
    path.write_bytes(PSK)
    assert mavlink_robot.load_link_key(str(path)) == PSK
    path.write_bytes(b"short")
    with pytest.raises(ValueError):
        mavlink_robot.load_link_key(str(path))
    with pytest.raises(ValueError):
        MavlinkRobot.connect("", key=PSK)


def test_factory_defaults_to_mavlink_and_switches_with_one_argument(peer, monkeypatch):
    with robot_factory.connect_robot("127.0.0.1", key=PSK, port=peer.port) as client:
        assert isinstance(client, MavlinkRobot)
    seen = {}

    class Link:
        @staticmethod
        def connect_tcp(host, port, key=None, **kwargs):
            seen.update(host=host, port=port, key=key, **kwargs)
            return "link-robot"

    monkeypatch.setattr("openmbot.native_robot.NativeRobot", Link)
    assert robot_factory.connect_robot("10.0.0.2", protocol="link", key=PSK) == "link-robot"
    assert seen["port"] == 7447 and seen["allow_motion"] is True
    with pytest.raises(ValueError):
        robot_factory.connect_robot("10.0.0.2", protocol="serial")
