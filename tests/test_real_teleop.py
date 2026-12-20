"""Real-robot teleop fixes: pose selection and fallback, IMU yaw wrapping, stand detection, continuous
joystick control over MAVLink, peer re-assertion, robust clock sync and the debug log."""
import json
import math
import random
import sys
import threading
import time
import urllib.request
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT)]
pytest.importorskip("pymavlink")
import teleop  # noqa: E402
import teleop_web  # noqa: E402
from openmbot import mavlink_telemetry as mt  # noqa: E402
from openmbot import telemetry as T  # noqa: E402
from openmbot.debug_log import DebugLog  # noqa: E402
from openmbot.sensors import SensorSample  # noqa: E402
from openmbot.mavlink_robot import MavlinkRobot  # noqa: E402
from test_mavlink_robot import PSK, FakeRobot, ManualClock, peer, wait_for, lib  # noqa: F401,E402

R, TRACK = 0.0325, 0.1


# ---- pose selection ------------------------------------------------------------------------------
def _drive(selector, steps, device):
    """Wheels drive 0.1 m per step along x at 20 Hz; device(i) gives the device pose or None."""
    odom = T.WheelOdometry(R, TRACK)
    out = None
    for i in range(steps):
        wheel = odom.update(i * 0.1 / R, i * 0.1 / R, i * 0.05)
        out = selector.update(i * 0.05, device(i), wheel, wheel)
    return out


def test_selector_uses_the_device_estimate_when_it_follows_the_wheels():
    pose, source, quality = _drive(T.PoseSelector(), 40, lambda i: (i * 0.1, 0.0, 0.0))
    assert source == "device-estimate" and quality == "ok" and pose[0] == pytest.approx(3.9)


def test_selector_falls_back_when_the_device_estimate_is_stuck_at_zero():
    pose, source, quality = _drive(T.PoseSelector(), 60, lambda i: (0.0, 0.0, 0.0))
    assert (source, quality) == ("host-odometry+imu", "device-stuck")
    assert pose[0] == pytest.approx(5.9, abs=0.3)                # the robot visibly moves (a few samples late)


def test_selector_falls_back_when_the_device_estimate_is_missing_and_never_jumps():
    selector, odom, xs = T.PoseSelector(), T.WheelOdometry(R, TRACK), []
    for i in range(80):
        wheel = odom.update(i * 0.1 / R, i * 0.1 / R, i * 0.05)
        device = (i * 0.1, 0.0, 0.0) if i < 40 else None
        pose, source, quality = selector.update(i * 0.05, device, wheel, None)
        xs.append(pose[0])
    assert (source, quality) == ("wheel-odometry", "device-missing")
    steps = [b - a for a, b in zip(xs, xs[1:])]
    assert max(steps) < 0.11 and min(steps) >= 0.0 and xs[-1] > 7.0      # no jump at the switch, keeps moving


def test_selector_hold_freezes_the_pose_and_realigns_afterwards():
    selector, odom = T.PoseSelector(), T.WheelOdometry(R, TRACK)
    out = []
    for i in range(60):
        wheel = odom.update(i * 0.1 / R, i * 0.1 / R, i * 0.05)
        out.append(selector.update(i * 0.05, (i * 0.1, 0.0, 0.0), wheel, wheel, hold=20 <= i < 40)[0][0])
    assert out[20:40] == [out[19]] * 20
    assert out[40] == pytest.approx(out[19]) and out[41] - out[40] == pytest.approx(0.1, abs=1e-6)


def test_selector_rejects_jumps_between_device_odometry_frames():
    selector = T.PoseSelector()
    poses, sources = [], []
    for i, offset in enumerate((0, 0, 2, 0, 0, 0)):
        wheel = (0.02 * i, 0.0, 0.0)
        device = (wheel[0] + offset, 0.0, 0.0)
        pose, source, quality = selector.update(0.05 * i, device, wheel, device_stamp_us=50_000 * i)
        if 2 <= i <= 3:
            assert quality == "device-jump"
        poses.append(pose[0])
        sources.append(source)
    assert sources == ["device-estimate"] * 2 + ["wheel-odometry"] * 4
    assert all(0 <= b - a <= 0.021 for a, b in zip(poses, poses[1:]))


def test_selector_resumes_device_pose_after_reboot_without_jumping():
    selector = T.PoseSelector()
    before, _, _ = selector.update(4.0, (0.5, 0.1, 0.2), (0.5, 0.1, 0.2), device_stamp_us=4_000_000)
    after, source, quality = selector.update(0.1, (0, 0, 0), (0, 0, 0), device_stamp_us=100_000)
    assert after == pytest.approx(before) and source == "device-estimate" and quality == "ok"
    moved, source, _ = selector.update(0.2, (0.01, 0, 0), (0.01, 0, 0), device_stamp_us=200_000)
    assert moved[0] > after[0] and source == "device-estimate"


def test_imu_yaw_unwraps_and_wheel_odometry_follows_the_gyro():
    unwrap, wrapped = T.YawUnwrapper(), None
    for k in range(0, 400, 10):                       # firmware yaw grows without bound
        value = unwrap.update(math.radians(k * 2))
    assert math.degrees(value) == pytest.approx(780, abs=1e-6)
    assert math.degrees(T.wrap_pi(value)) == pytest.approx(60, abs=1e-6)
    odom = T.WheelOdometry(R, TRACK)                  # wheels say straight, gyro says turning 0.5 rad/s
    for i in range(41):
        odom.update(i * 0.01, i * 0.01, i * 0.05, imu_yaw=0.5 * i * 0.05)
    assert odom.yaw == pytest.approx(1.0, abs=0.02)


def test_fusion_uses_body_yaw_under_partial_slip_without_freezing_the_pose():
    odom = T.WheelOdometry(R, TRACK, gyro_weight=0.7)
    detector = T.LiftDetector()
    for i in range(41):
        t = i * 0.05
        # Wheel speed corresponds to 0.52 m/s and 2.6 rad/s; the body only turns at 1 rad/s.
        pose = odom.update(12 * t, 20 * t, t, imu_yaw=t)
        lifted = detector.update(t, 12, 20, 1, 0, R, TRACK)
        assert not lifted
    assert pose[2] == pytest.approx(2)
    assert math.hypot(*pose[:2]) == pytest.approx(2 * 0.52 * math.sin(1), abs=0.002)


def test_odometry_calibration_and_timestamp_rejection():
    odom = T.WheelOdometry(R, TRACK, left_scale=1.1, right_scale=1.1, gyro_bias_rps=0.2)
    odom.update(0, 0, 1.0, imu_yaw=0)
    pose = odom.update(5, 5, 1.25, imu_yaw=0.05)
    assert pose == pytest.approx((5 * R * 1.1, 0.0, 0.0))
    assert odom.update(99, 99, 1.24, imu_yaw=2) == pose
    assert odom.update(99, 99, 1.25, imu_yaw=2) == pose
    assert odom.update(0, 0, 0.0, imu_yaw=0) == pose
    assert odom.update(1, 1, 0.1, imu_yaw=0.02)[0] > pose[0]


# ---- stand detection -----------------------------------------------------------------------------
def test_lift_evidence_rules():
    assert T.lift_evidence(2.0, 0.0) is True            # wheels differ, body does not rotate
    assert T.lift_evidence(2.0, 1.9) is False           # consistent turn on the ground
    assert T.lift_evidence(0.1, 0.0) is None            # no rotation to compare
    assert T.lift_evidence(0.0, 0.0, wheel_a=1.0, accel_x=0.05) is True    # wheels accelerate, body does not
    assert T.lift_evidence(0.0, 0.0, wheel_a=1.0, accel_x=0.9) is False
    assert T.lift_evidence(2.0, None) is None           # no gyro: unknown, never "lifted"


def test_lift_detector_debounces_and_clears_when_driving_on_the_floor():
    d = T.LiftDetector()
    states = []
    for i in range(40):                                  # 20 Hz, wheels spin in opposite directions, gyro quiet
        states.append(d.update(i * 0.05, -4.0, 4.0, 0.0, 0.0, R, TRACK))
    assert not states[5] and states[-1]
    for i in range(40, 80):                              # robot on the floor, gyro agrees with wheels
        w = 2 * 4.0 * R / TRACK
        d.update(i * 0.05, -4.0, 4.0, w, 0.0, R, TRACK)
    assert d.lifted is False


# ---- hub: stuck device pose, on stand, wrapped IMU yaw ---------------------------------------------
class _Real:
    """Real-backend stub: device pose frozen at the origin while the wheels turn."""

    def __init__(self, tel):
        self.tel, self.i = tel, 0

    def arm(self): pass
    def stop(self): pass
    def command_velocity(self, *a): pass
    def close(self): pass
    def telemetry(self): return dict(self.tel)

    def read_sensors(self):
        self.i += 1
        a = self.i * 0.1 / R
        return SensorSample(a, a, 0.5, 100.0 + self.i * 0.05, "device_synced",
                            device_time_us=5_000_000 + self.i * 50_000, range_device_time_us=5_000_000 + self.i * 50_000)


def _hub(tel):
    sim = teleop_web.SimBackend()
    mode = teleop_web.ModeRobot(sim, _Real(tel), "real")
    diag = teleop_web.ModeDiagnostics(mode, teleop_web.SimDiagnostics(sim), teleop_web.LinkDiagnostics(None))
    tp = teleop_web.AnalogTeleop(mode, diag)
    return mode, tp, teleop_web.TelemetryHub(tp)


def _run(hub, tp, mode, steps):
    out = []
    for _ in range(steps):
        tp.sample = mode.read_sensors()
        hub.step()
        out.append(json.loads(hub.payload))
    return out


def test_hub_falls_back_to_host_odometry_with_imu_when_the_device_pose_is_stuck():
    tel = {"pose": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "pose_source": "device-estimate", "pose_t_us": 1,
           "imu_yaw": 0.0, "yaw_gyro": 0.0, "tilt": (0.0, 0.0)}
    mode, tp, hub = _hub(tel)
    payloads = _run(hub, tp, mode, 60)
    last = payloads[-1]
    assert last["pose_source"] == "host-odometry+imu" and last["pose_quality"] == "device-stuck"
    assert last["pose"]["x"] > 4.0 and last["on_stand"] is False


def test_hub_wraps_the_displayed_imu_yaw_and_keeps_it_continuous_internally():
    tel = {"pose": None, "imu_yaw": 0.0, "yaw_gyro": 0.0, "tilt": (0.0, 0.0)}
    mode, tp, hub = _hub(tel)
    seen = []
    for k in range(30):
        mode.real.tel["imu_yaw"] = -k * 0.4                  # unwrapped, growing past +-pi like the firmware
        seen.append(_run(hub, tp, mode, 1)[0]["yaw_imu"])
    assert all(-math.pi <= v <= math.pi for v in seen)
    assert hub.imu_yaw.value == pytest.approx(-29 * 0.4, abs=1e-6)


def test_hub_reports_raw_floor_codes_and_limits_estimated_rgb_to_a_calibrated_palette():
    mode, tp, hub = _hub({"colors": [(9, 9, 9)] * 4, "colors_raw": [9] * 4})
    raw = _run(hub, tp, mode, 1)[0]
    assert raw["color_source"] == "codes" and raw["colors_raw"] == [9] * 4 and raw["colors"] is None
    hub.quad_palette = {9: [120, 45, 28]}
    calibrated = _run(hub, tp, mode, 1)[0]
    assert calibrated["color_source"] == "calibrated"
    assert calibrated["colors"][0] == {"r": 120, "g": 45, "b": 28, "grey": 65}


def test_hub_flags_on_stand_freezes_pose_and_pauses_the_map():
    tel = {"pose": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "pose_source": "device-estimate", "pose_t_us": 1,
           "imu_yaw": 0.0, "yaw_gyro": 0.0, "gyro_z": 0.0, "accel_x_g": 0.0, "tilt": (0.0, 0.0)}

    class Spin(_Real):                                      # wheels spin in opposite directions
        def read_sensors(self):
            self.i += 1
            a = self.i * 0.2
            return SensorSample(-a, a, 0.5, 100.0 + self.i * 0.05, "device_synced", device_time_us=5_000_000 + self.i * 50_000)

    sim = teleop_web.SimBackend()
    mode = teleop_web.ModeRobot(sim, Spin(tel), "real")
    tp = teleop_web.AnalogTeleop(mode, teleop_web.ModeDiagnostics(mode, teleop_web.SimDiagnostics(sim), teleop_web.LinkDiagnostics(None)))
    hub = teleop_web.TelemetryHub(tp)
    payloads = _run(hub, tp, mode, 50)
    stand = [p for p in payloads if p["on_stand"]]
    assert stand, "never flagged"
    frozen = [p["pose"] for p in stand]
    assert all(f == frozen[0] for f in frozen)
    blocks = hub.map.stats()["cells"]
    _run(hub, tp, mode, 20)
    assert hub.map.stats()["cells"] == blocks, "map integrated while on the stand"


def test_hub_rejects_straight_stand_spin_and_realigns_when_range_confirms_motion():
    tel = {"pose": None, "pose_source": "device-estimate", "imu_yaw": 0.0, "yaw_gyro": None,
           "accel_x_g": -0.063, "tilt": (0.0, 0.064)}
    mode, tp, hub = _hub(tel)
    pose_x = 0.0
    r = teleop_web._CAL.wheel_radius_m

    def drive(start, end, range_at):
        nonlocal pose_x
        out = []
        for i in range(start, end):
            stamp = 5_000_000 + i * 50_000
            pose_x += 0.0215
            mode.real.tel["pose"] = {"x": pose_x, "y": 0.0, "yaw": 0.0}
            mode.real.tel["pose_t_us"] = stamp
            tp.sample = SensorSample(pose_x / r, pose_x / r, range_at(i), 100.0 + i * 0.05, "device_synced",
                                     device_time_us=stamp, range_device_time_us=stamp)
            hub.step()
            out.append(json.loads(hub.payload))
        return out

    # Both the device estimate and fallback believe the encoders. The body IMU and near echo stay still.
    held = drive(0, 50, lambda _: 0.10)
    assert held[12]["on_stand"] and held[12]["pose"]["x"] < 0.25
    assert all(p["pose"] == held[20]["pose"] and p["pose_quality"] == "wheel-slip" for p in held[20:])
    assert held[-1]["wheel"]["left_rad_s"] == pytest.approx(0.43 / r)
    map_rev = hub.map.rev
    drive(50, 60, lambda _: 0.10)
    assert hub.map.rev == map_rev
    floor = drive(60, 100, lambda i: 1.0 - (i - 60) * 0.0215)
    resumed = next(i for i, p in enumerate(floor) if not p["on_stand"])
    assert resumed > 0 and floor[resumed]["pose"] == pytest.approx(held[-1]["pose"])
    assert not any(p["on_stand"] for p in floor[resumed:])
    assert floor[-1]["pose"]["x"] - floor[resumed]["pose"]["x"] == pytest.approx((39 - resumed) * 0.0215)


def test_stand_detector_does_not_infer_straight_slip_from_no_echo_or_one_repeated_echo():
    for echo in (None, (0.0, 0.10, 0.0)):
        detector = T.LiftDetector()
        for i in range(60):
            assert not detector.update(i * 0.05, 8, 8, 0.0, 0.0, R, TRACK, pitch=0.0, near_echo=echo)


# ---- continuous joystick over MAVLink ---------------------------------------------------------------
def _post(base, f, t=0.0):
    body = json.dumps({"forward": f, "turn": t, "speed": 0.2, "turnrate": 0.5}).encode()
    return json.loads(urllib.request.urlopen(urllib.request.Request(base + "/cmd", body)).read())


def _stack(peer):
    real = teleop_web.make_real_robot("127.0.0.1", "mavlink", key=PSK, port=peer.port)
    sim = teleop_web.SimBackend()
    robot = teleop_web.ModeRobot(sim, real, "real")
    diag = teleop_web.ModeDiagnostics(robot, teleop_web.SimDiagnostics(sim), teleop_web.LinkDiagnostics(real, host="127.0.0.1"))
    tp, worker, server = teleop_web.serve(robot, "127.0.0.1:0", diagnostics=diag)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return robot, (tp, worker, server), f"http://127.0.0.1:{server.server_address[1]}"


def test_jittered_joystick_gives_continuous_setpoints_without_refusals(lib):
    """10 Hz stick posts with +-35 ms jitter against the 20 Hz control loop, in logical time. Deterministic: the
    client, the firmware peer and the loop share a manual clock that advances one TICK_S per step, after the peer
    processed every setpoint sent so far, so a busy machine cannot open a gap or expire a lease."""
    clock = ManualClock()
    fake = FakeRobot(lib, clock=clock)
    sent, cleared = [], [0]

    def connect(host, protocol, key=None, timeout_s=3.0, port=None):
        robot = MavlinkRobot.connect(host, key=key, port=port, timeout_s=timeout_s, clock=clock)
        robot.debug = lambda kind, **fields: sent.append(1) if kind == "tx_setpoint" else None
        return robot

    real = teleop_web.make_real_robot("127.0.0.1", "mavlink", key=PSK, port=fake.port, connect=connect)
    sim = teleop_web.SimBackend()
    robot = teleop_web.ModeRobot(sim, real, "real")
    diag = teleop_web.ModeDiagnostics(robot, teleop_web.SimDiagnostics(sim),
                                      teleop_web.LinkDiagnostics(real, host="127.0.0.1"))
    tp = teleop_web.AnalogTeleop(robot, diag)
    rng = random.Random(7)

    def post(forward, turn):                                   # what the /cmd handler stores
        deadline = clock() + teleop_web.DEADMAN_S
        with tp.lock:
            tp.speed, tp.turn = 0.2, 0.5
            tp.analog = (forward, turn, deadline)
            tp.held = {(0, 0): math.inf}
            if forward:
                tp.held[(forward, 0)] = deadline
            if turn:
                tp.held[(0, turn)] = deadline

    def tick():
        tp.step(clock())
        assert wait_for(lambda: len(fake.setpoint_times) + cleared[0] >= len(sent), 5.0)  # the peer saw every setpoint
        clock.advance(teleop.TICK_S)

    try:
        for _ in range(30):
            post(1.0, 0.0)
            tick()
            if fake.motion()["driving"]:
                break
        assert fake.motion()["driving"]
        fake.answer_timesync = False                          # lost TIMESYNC replies must not stall the loop
        cleared[0] += len(fake.setpoint_times)
        fake.setpoint_times.clear()
        end = clock() + 6.5
        next_post = clock()
        while clock() < end:                                   # a periodic resync used to block at ~5 s
            if clock() >= next_post:
                post(0.8, 0.2)
                next_post += 0.1 + rng.uniform(-0.035, 0.035)
            tick()
        times = list(fake.setpoint_times)
        gaps = [b - a for a, b in zip(times, times[1:])]
        assert tp.refusals == 0 and tp.status == "DRIVING", (tp.refusals, tp.status)
        assert max(gaps) < 0.1, f"gap {max(gaps) * 1000:.0f} ms"
        assert len(times) > 6.0 * 15
    finally:
        robot.close()
        fake.close()


def test_a_gap_in_the_browser_stream_resumes_at_once_without_a_refusal(peer):
    robot, parts, base = _stack(peer)
    tp = parts[0]
    try:
        end = time.monotonic() + 1.5
        while time.monotonic() < end and not peer.motion()["driving"]:
            _post(base, 1.0)
            time.sleep(0.05)
        assert peer.motion()["driving"]
        time.sleep(0.8)                                       # tab throttled: deadman stops, robot disarmed
        assert wait_for(lambda: not peer.motion()["driving"], 1.0)
        peer.setpoint_times.clear()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.0 and not peer.setpoint_times:
            _post(base, 1.0)
            time.sleep(0.05)
        assert peer.setpoint_times and peer.setpoint_times[0] - t0 < 0.35
        assert wait_for(lambda: peer.motion()["driving"], 1.0) and tp.refusals == 0
    finally:
        teleop_web.shutdown(robot, *parts)
        robot.close()


class _LeaseLoss:
    """Robot that reports 'not armed' once, as after a lease expiry in a loop stall."""

    def __init__(self):
        self.calls, self.fail = [], True

    def arm(self): self.calls.append("arm")
    def stop(self): self.calls.append("stop")
    def read_sensors(self): return None

    def command_velocity(self, v, w, d):
        self.calls.append("cmd")
        if self.fail:
            self.fail = False
            raise RuntimeError("robot is not armed (expired)")


def test_not_armed_rearms_in_the_same_tick_without_a_refusal_or_pause():
    robot = _LeaseLoss()
    tp = teleop.Teleop(robot, teleop_web.LinkDiagnostics(None))
    tp.key((1, 0), True)
    tp.armed = True
    t0 = time.monotonic()
    tp.running = True
    thread = threading.Thread(target=tp.loop, daemon=True)
    thread.start()
    assert wait_for(lambda: robot.calls.count("cmd") >= 2, 1.0)
    tp.running = False
    thread.join(1.0)
    assert robot.calls[:3] == ["cmd", "arm", "cmd"] and tp.refusals == 0 and tp.rearms == 1
    assert time.monotonic() - t0 < 0.5


@pytest.mark.parametrize("rearming", [False, True])
def test_releasing_input_during_an_arm_ack_never_sends_the_stale_command(rearming):
    robot = _LeaseLoss()
    tp = teleop.Teleop(robot)
    tp.held = {(1, 0): math.inf}
    tp.armed = rearming

    def delayed_arm():
        robot.calls.append("arm")
        tp.halt()  # released while the transport was waiting for acknowledgement

    robot.arm = delayed_arm
    tp.step(time.monotonic())
    assert robot.calls == (["cmd"] if rearming else []) + ["arm", "stop"]
    assert tp.status == "STOPPED" and not tp.armed


# ---- peer re-assertion, clock sync, debug log -----------------------------------------------------------
def test_stream_going_quiet_makes_the_host_reassert_itself(peer):
    from openmbot.mavlink_robot import MavlinkRobot
    with MavlinkRobot.connect("127.0.0.1", key=PSK, port=peer.port, timeout_s=2.0) as robot:
        assert wait_for(lambda: robot.source_info()["stream_age_s"] is not None)
        before = peer.heartbeat_rx
        peer.streaming = False                                # someone else took the stream
        assert wait_for(lambda: robot.source_info()["reasserts"] >= 2, 3.0)
        assert wait_for(lambda: peer.heartbeat_rx - before >= 3)
        peer.streaming = True
        assert wait_for(lambda: robot.source_info()["stream_age_s"] < 0.3, 2.0)


def test_timesync_offset_is_a_slew_limited_median(monkeypatch):
    rx = mt.MavlinkTelemetry("127.0.0.1")
    now_ns = 10_000_000_000

    def reply(rtt_ms, offset_ms):
        class M:
            tc1 = now_ns + int(offset_ms * 1e6) - int(rtt_ms * 5e5)
            ts1 = now_ns - int(rtt_ms * 1e6)
        monkeypatch.setattr(mt.time, "time_ns", lambda: now_ns)
        return M

    t = 0.0
    for rtt, off in [(4, 100.0), (4, 100.2), (30, 160.0), (4, 99.8), (5, 100.1), (6, 99.9)]:
        t += 1.0
        rx._timesync(reply(rtt, off), t)
    assert rx.clock_offset_ns / 1e6 == pytest.approx(100.0, abs=0.5)      # the 160 ms outlier did not move it
    base = rx.clock_offset_ns
    rx._timesync(reply(4, 400.0), t + 1.0)                                 # a step: followed at 2 ms per second only
    assert 0 < rx.clock_offset_ns - base <= 2_100_000


def test_pose_age_relearns_clock_after_device_reboot(monkeypatch):
    from types import SimpleNamespace

    clock = [100.0]
    rx = mt.MavlinkTelemetry("127.0.0.1", clock=lambda: clock[0])
    monkeypatch.setattr(mt.time, "time_ns", lambda: int(clock[0] * 1e9))
    for delay in range(3):
        clock[0] = 100.0 + delay
        rx._timesync(SimpleNamespace(ts1=mt.time.time_ns() - 4_000_000,
                                    tc1=30_000_000_000 + delay * 1_000_000_000), clock[0])
    assert rx._pose_age_ms(31_980_000) == pytest.approx(22, abs=0.1)
    for delay in range(3):
        clock[0] = 103.0 + delay
        rx._timesync(SimpleNamespace(ts1=mt.time.time_ns() - 4_000_000,
                                    tc1=1_000_000_000 + delay * 1_000_000_000), clock[0])
        if delay < 2:
            assert rx._pose_age_ms(1_000_000 + delay * 1_000_000) is None
    assert rx._pose_age_ms(2_980_000) == pytest.approx(22, abs=0.1)


def test_debug_log_writes_messages_commands_and_never_blocks(tmp_path, peer):
    from openmbot.mavlink_robot import MavlinkRobot
    path = tmp_path / "dbg.jsonl"
    log = DebugLog(str(path))
    rx = mt.MavlinkTelemetry("127.0.0.1")
    rx.debug = log.log
    with MavlinkRobot.connect("127.0.0.1", key=PSK, port=peer.port, timeout_s=2.0) as robot:
        robot.debug, robot.on_datagram = log.log, rx.feed
        robot.arm()
        robot.command_velocity(0.1, 0.0, 0.3)
        assert wait_for(lambda: rx.counts.get("DISTANCE_SENSOR", 0) > 0 and rx.counts.get("HEARTBEAT", 0) > 0)
        robot.stop()
    t0 = time.monotonic()
    for _ in range(50000):                                    # a flood must drop, not block
        log.log("flood", n=1)
    assert time.monotonic() - t0 < 2.0
    log.close()
    lines = [json.loads(line) for line in path.read_text().splitlines()]
    kinds = {line["kind"] for line in lines}
    assert {"tx_arm", "tx_setpoint", "tx_stop", "ack", "rx"} <= kinds
    rx_types = {line["msg"] for line in lines if line["kind"] == "rx"}
    assert {"WHEEL_DISTANCE", "DISTANCE_SENSOR", "HEARTBEAT"} <= rx_types
    assert next(line for line in lines if line["kind"] == "rx" and line["msg"] == "DISTANCE_SENSOR")["time_boot_ms"] >= 0
    assert all("t" in line and "wall" in line for line in lines)


def test_vertical_lift_preview_integrates_short_rest_to_rest_motion():
    from openmbot.telemetry import HandlingPreview

    lift = HandlingPreview()
    stamp = 0

    def feed(count, vertical, *, gyro=0.0, quiet=True, tilt=False):
        nonlocal stamp
        q = (math.sqrt(0.5), 0, math.sqrt(0.5), 0) if tilt else (1, 0, 0, 0)
        acceleration = (-vertical, 0, 0) if tilt else (0, 0, vertical)
        for _ in range(count):
            stamp += 20_000
            value = lift.update(stamp, acceleration, q, gyro, wheels_quiet=quiet)
        return value[2]

    assert feed(30, 1.01, tilt=True) == 0
    assert feed(12, 1.17, tilt=True) > 0.035
    feed(12, 0.85, tilt=True)
    lifted = feed(16, 1.01, tilt=True)
    assert lifted == pytest.approx(0.09, abs=0.015)
    assert feed(70, 1.01, tilt=True) == lifted  # held at rest, no drift
    feed(12, 0.85, tilt=True)
    feed(12, 1.17, tilt=True)
    assert feed(16, 1.01, tilt=True) == 0
    feed(12, 1.17)
    assert feed(3, 1.0, quiet=False) == 0


def test_handling_preview_tracks_lateral_travel_while_airborne():
    from openmbot.telemetry import HandlingPreview

    preview = HandlingPreview()
    stamp = 0

    def feed(n, ax, az):
        nonlocal stamp
        for _ in range(n):
            stamp += 20_000
            value = preview.update(stamp, (ax, 0.0, az), (1, 0, 0, 0), 0.0, wheels_quiet=True)
        return value

    assert feed(30, 0, 1) == (0, 0, 0)
    assert feed(12, 0.12, 1) == (0, 0, 0)  # lateral motion alone cannot start pickup
    feed(20, 0, 1)
    feed(12, 0.12, 1.16)
    feed(12, -0.12, 0.84)
    x, y, z = feed(16, 0, 1)
    assert x == pytest.approx(0.068, abs=0.012)
    assert y == pytest.approx(0)
    assert z == pytest.approx(0.09, abs=0.015)
    assert feed(50, 0, 1) == (x, y, z)
