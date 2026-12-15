"""MAVLink stage M3 firmware logic: native_mavlink_cmd.c compiled on the host against a fake motion
authority, driven with pymavlink-signed packets (docs/MAVLINK.md)."""
import ctypes
import hashlib
import pathlib
import re
import shutil
import subprocess
import time

import pytest
from pymavlink.dialects.v20 import common as mav2

ROOT = pathlib.Path(__file__).resolve().parents[1]
PSK = bytes(range(32))
KEY = hashlib.sha256(b"openmbot-mavlink-sign" + PSK).digest()
EPOCH_2015 = 1420070400
MOTION_MAVLINK, MOTION_LINK_TCP = 5, 3
(OK, UNSIGNED, BAD_PARAMS, BUSY, MAINT, NOT_READY, NOT_ARMED, BAD_FRAME, BAD_MASK, OUT_OF_RANGE, NOT_OWNER,
 NO_KEY, MOTION_REFUSED, ARMED, UNSUPPORTED, CHASSIS_OFF, BATTERY_CRITICAL) = range(17)
STOP_REQUESTED, STOP_EXPIRED, STOP_LINK_LOST = 1, 2, 9
MASK = 0x5F7  # vx and yaw_rate only
FRD = mav2.MAV_FRAME_BODY_FRD


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        pytest.skip("no host C compiler")
    out = tmp_path_factory.mktemp("m3") / "m3.so"
    subprocess.run([cc, "-O2", "-std=gnu11", "-Wall", "-Wextra", "-Wno-address-of-packed-member", "-shared",
                    "-fPIC", "-DOPENMBOT_HOST_TEST", "-I", str(ROOT / "firmware/core"), "-o", str(out),
                    str(ROOT / "tests/mavlink_cmd_host.c"), str(ROOT / "firmware/core/native_mavlink_cmd.c"),
                    str(ROOT / "firmware/core/control_params.c"), str(ROOT / "firmware/core/control_logic.c"),
                    str(ROOT / "firmware/core/motion_profile.c"), "-lm"],
                   check=True)
    dll = ctypes.CDLL(str(out))
    dll.t_init.argtypes = [ctypes.c_char_p]
    dll.t_feed.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int64]
    dll.t_poll.argtypes = [ctypes.c_int64]
    dll.t_telemetry.argtypes = [ctypes.c_int64]
    dll.t_reply.argtypes = [ctypes.c_uint, ctypes.c_char_p]
    dll.t_set.argtypes = [ctypes.c_int] * 4
    dll.t_motion_end.argtypes = [ctypes.c_int]
    dll.t_set_block.argtypes = [ctypes.c_int]
    dll.t_lease.argtypes = [ctypes.c_int]
    dll.t_stay_awake_calls.restype = dll.t_stay_awake_seconds.restype = ctypes.c_uint32
    dll.t_derive.argtypes = [ctypes.c_char_p, ctypes.c_char_p]
    return dll


class Sender:
    """A pymavlink MAVLink 2 sender (system 255, component 190), optionally signing."""

    def __init__(self, key=KEY, sysid=255, compid=190, link_id=0, start=None):
        self.mav = mav2.MAVLink(None, sysid, compid)
        self.mav.robust_parsing = True
        if key is not None:
            self.mav.signing.secret_key = key
            self.mav.signing.sign_outgoing = True
            self.mav.signing.link_id = link_id
            self.mav.signing.timestamp = start if start is not None else int((time.time() - EPOCH_2015) * 1e5)

    def pack(self, message):
        return message.pack(self.mav)

    def arm(self, value=1.0, param2=0.0, target=(1, 1)):
        return self.pack(self.mav.command_long_encode(target[0], target[1], mav2.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                                      value, param2, 0, 0, 0, 0, 0))

    def command(self, command, p1=0.0, p2=0.0, p3=0.0):
        return self.pack(self.mav.command_long_encode(1, 1, command, 0, p1, p2, p3, 0, 0, 0, 0))

    def setpoint(self, vx=0.0, yaw_rate=0.0, mask=MASK, frame=FRD, target=(1, 1)):
        return self.pack(self.mav.set_position_target_local_ned_encode(
            0, target[0], target[1], frame, mask, 0, 0, 0, vx, 0, 0, 0, 0, 0, 0, yaw_rate))

    def manual(self, x=0, y=0, z=0, r=0, buttons=0):
        return self.pack(self.mav.manual_control_encode(1, x, y, z, r, buttons))

    def heartbeat(self):
        return self.pack(self.mav.heartbeat_encode(mav2.MAV_TYPE_GCS, mav2.MAV_AUTOPILOT_INVALID, 0, 0, 0))


class Robot:
    def __init__(self, lib, psk=PSK):
        self.lib = lib
        self.now = 1_000_000
        lib.t_init(psk)

    def feed(self, data, dt_us=0):
        self.now += dt_us
        return self.lib.t_feed(data, len(data), self.now)

    def poll(self, dt_us=0):
        self.now += dt_us
        self.lib.t_poll(self.now)

    def replies(self):
        parser = mav2.MAVLink(None)
        parser.signing.secret_key = KEY
        parser.signing.sign_outgoing = False
        parser.signing.allow_unsigned_callback = lambda mav, msgid: True
        parser.robust_parsing = True
        out = []
        buffer = ctypes.create_string_buffer(300)
        for i in range(self.lib.t_reply_count()):
            length = self.lib.t_reply(i, buffer)
            for message in parser.parse_buffer(buffer.raw[:length]) or []:
                out.append(message)
        self.lib.t_clear_replies()
        return out

    def ack(self):
        acks = [m for m in self.replies() if m.get_type() == "COMMAND_ACK"]
        assert len(acks) == 1
        return acks[0]

    def motion(self):
        values = (ctypes.c_int32 * 10)()
        self.lib.t_motion_get(values)
        keys = ["owner", "driving", "linear", "angular", "lifetime", "arms", "drives", "disarms", "stop", "restarts"]
        return dict(zip(keys, values))

    def health(self):
        values = (ctypes.c_uint32 * 6)()
        self.lib.t_health(values)
        return dict(zip(["refused", "accepted", "bad_signature", "silence_stops", "last_reason", "signing"], values))

    def set(self, armable=1, drive_ok=1, maintenance=0, owner=-1):
        self.lib.t_set(armable, drive_ok, maintenance, owner)


@pytest.fixture
def robot(lib):
    return Robot(lib)


def armed(robot, sender=None):
    sender = sender or Sender()
    robot.feed(sender.arm())
    assert robot.ack().result == mav2.MAV_RESULT_ACCEPTED
    return sender


def test_signing_key_derivation_matches_sha256(lib):
    out = ctypes.create_string_buffer(32)
    lib.t_derive(PSK, out)
    assert out.raw == KEY


def test_signed_arm_is_acked_and_takes_the_mavlink_owner(robot):
    sender = Sender()
    robot.feed(sender.arm())
    ack = robot.ack()
    assert (ack.command, ack.result, ack.result_param2) == (400, mav2.MAV_RESULT_ACCEPTED, OK)
    assert ack._signed  # acknowledgements of authenticated requests are signed
    assert robot.motion()["owner"] == MOTION_MAVLINK


def test_unsigned_arm_and_wrong_key_are_denied(robot):
    robot.feed(Sender(key=None).arm())
    ack = robot.ack()
    assert (ack.result, ack.result_param2) == (mav2.MAV_RESULT_DENIED, UNSIGNED)
    assert not ack._signed
    robot.feed(Sender(key=b"\x01" * 32).arm())
    ack = robot.ack()
    assert (ack.result, ack.result_param2) == (mav2.MAV_RESULT_DENIED, UNSIGNED)
    assert robot.motion()["owner"] == 0 and robot.motion()["arms"] == 0
    assert robot.health()["bad_signature"] == 1


def test_replayed_signed_arm_is_rejected(robot):
    sender = Sender()
    packet = sender.arm()
    robot.feed(packet)
    assert robot.ack().result == mav2.MAV_RESULT_ACCEPTED
    robot.feed(sender.arm(0.0))
    robot.ack()
    assert robot.motion()["owner"] == 0
    robot.feed(packet)  # captured and replayed after the stop
    ack = robot.ack()
    assert (ack.result, ack.result_param2) == (mav2.MAV_RESULT_DENIED, UNSIGNED)
    assert robot.motion()["owner"] == 0


def test_old_timestamp_from_a_new_stream_is_rejected(robot):
    stale = Sender(start=int((time.time() - EPOCH_2015 - 600) * 1e5))
    robot.feed(Sender().heartbeat())  # a current stream moves the robot's signing clock forward
    robot.feed(stale.arm())
    assert robot.ack().result_param2 == UNSIGNED


def test_arm_refusals_name_the_reason(robot):
    sender = Sender()
    robot.set(owner=MOTION_LINK_TCP)
    robot.feed(sender.arm())
    ack = robot.ack()
    assert (ack.result, ack.result_param2) == (mav2.MAV_RESULT_TEMPORARILY_REJECTED, BUSY)
    robot.set(owner=0, maintenance=1)
    robot.lib.t_motion_end(0)
    robot.feed(sender.arm())
    assert robot.ack().result_param2 == MAINT
    robot.set(maintenance=0, armable=0)
    robot.feed(sender.arm())
    assert robot.ack().result_param2 == NOT_READY
    robot.set(armable=1)
    robot.feed(sender.arm(1.0, param2=21196.0))  # no force-arm
    ack = robot.ack()
    assert (ack.result, ack.result_param2) == (mav2.MAV_RESULT_DENIED, BAD_PARAMS)
    assert robot.motion()["arms"] == 0
    assert robot.health()["refused"] == 4 and robot.health()["last_reason"] == BAD_PARAMS


def test_arm_is_idempotent_for_the_source_that_holds_it(robot):
    sender = armed(robot)
    robot.feed(sender.arm())
    assert robot.ack().result == mav2.MAV_RESULT_ACCEPTED
    assert robot.motion()["arms"] == 1
    robot.feed(Sender(sysid=200).arm())  # a second controller is refused while the first holds motion
    assert robot.ack().result_param2 == BUSY


def test_setpoint_maps_frd_to_the_motion_authority_with_a_300_ms_lease(robot):
    sender = armed(robot)
    robot.feed(sender.setpoint(vx=0.3, yaw_rate=0.5), 20_000)
    motion = robot.motion()
    assert (motion["linear"], motion["angular"], motion["lifetime"]) == (300, -500, 300)  # FRD yaw is clockwise
    robot.feed(sender.setpoint(vx=-0.2, yaw_rate=-1.0, frame=mav2.MAV_FRAME_BODY_OFFSET_NED, mask=MASK | 0x200), 20_000)
    assert (robot.motion()["linear"], robot.motion()["angular"]) == (-200, 1000)
    assert robot.motion()["drives"] == 2 and robot.health()["refused"] == 0


@pytest.mark.parametrize("kwargs, reason", [
    (dict(frame=mav2.MAV_FRAME_LOCAL_NED), BAD_FRAME),
    (dict(frame=mav2.MAV_FRAME_BODY_NED), BAD_FRAME),
    (dict(mask=0), BAD_MASK),
    (dict(mask=MASK & ~0x1), BAD_MASK),     # x position not ignored
    (dict(mask=MASK | 0x8), BAD_MASK),      # vx ignored
    (dict(mask=MASK & ~0x10), BAD_MASK),    # vy used
    (dict(mask=MASK & ~0x400), BAD_MASK),   # yaw used
    (dict(mask=MASK | 0x800), BAD_MASK),    # yaw_rate ignored
    (dict(vx=0.9), OUT_OF_RANGE),
    (dict(yaw_rate=4.5), OUT_OF_RANGE),
    (dict(vx=float("nan"), yaw_rate=0.1), OUT_OF_RANGE),
    (dict(vx=float("inf")), OUT_OF_RANGE),
])
def test_setpoint_validation_refuses_before_motion(robot, kwargs, reason):
    sender = armed(robot)
    args = dict(vx=0.2, yaw_rate=0.0)
    args.update(kwargs)
    robot.feed(sender.setpoint(**args))
    assert robot.motion()["drives"] == 0
    assert robot.health()["refused"] == 1 and robot.health()["last_reason"] == reason
    texts = [m.text for m in robot.replies() if m.get_type() == "STATUSTEXT"]
    assert len(texts) == 1 and texts[0].startswith("M3 refuse")


def test_setpoint_needs_signature_arm_and_the_arming_source(robot):
    sender = Sender()
    robot.feed(sender.setpoint(vx=0.2))
    assert robot.health()["last_reason"] == NOT_ARMED
    robot.feed(Sender(key=None).setpoint(vx=0.2), 600_000)
    assert robot.health()["last_reason"] == UNSIGNED
    armed(robot, sender)
    robot.feed(Sender(key=None).setpoint(vx=0.2), 600_000)
    assert robot.health()["last_reason"] == UNSIGNED
    robot.feed(Sender(sysid=77).setpoint(vx=0.2), 600_000)
    assert robot.health()["last_reason"] == NOT_OWNER
    assert robot.motion()["drives"] == 0
    robot.set(drive_ok=0)
    robot.feed(sender.setpoint(vx=0.2), 600_000)
    assert robot.health()["last_reason"] == MOTION_REFUSED


def test_setpoint_for_another_system_is_ignored(robot):
    sender = armed(robot)
    robot.feed(sender.setpoint(vx=0.2, target=(2, 1)))
    assert robot.motion()["drives"] == 0 and robot.health()["refused"] == 0


def test_stop_paths_are_accepted_unsigned(robot):
    sender = armed(robot)
    robot.feed(Sender(key=None).arm(0.0))
    ack = robot.ack()
    assert (ack.result, ack.result_param2) == (mav2.MAV_RESULT_ACCEPTED, OK)
    assert robot.motion()["owner"] == 0 and robot.motion()["stop"] == STOP_REQUESTED
    for packet in (Sender(key=None).setpoint(0.0, 0.0), Sender(key=None).manual(), sender.setpoint(0.0, 0.0)):
        robot.lib.t_set(1, 1, 0, MOTION_MAVLINK)
        robot.feed(packet)
        assert robot.motion()["owner"] == 0
    robot.lib.t_set(1, 1, 0, MOTION_MAVLINK)
    robot.feed(Sender(key=None).manual(x=300))  # a non-zero manual control is not a command
    assert robot.motion()["owner"] == MOTION_MAVLINK
    robot.lib.t_set(1, 1, 0, MOTION_LINK_TCP)
    robot.feed(Sender(key=None).manual())  # stop disarms whoever holds motion, as Link STOP does
    assert robot.motion()["owner"] == 0


def test_silence_watchdog_disarms_the_owner(robot):
    sender = armed(robot)
    robot.feed(sender.setpoint(vx=0.2), 50_000)
    robot.poll(200_000)
    assert robot.motion()["owner"] == MOTION_MAVLINK
    robot.poll(60_000)  # 260 ms since the last authenticated message
    assert robot.motion()["owner"] == 0 and robot.motion()["stop"] == STOP_LINK_LOST
    assert robot.health()["silence_stops"] == 1
    texts = [m.text for m in robot.replies() if m.get_type() == "STATUSTEXT"]
    assert texts == ["M3 stop: link lost"]


def test_only_authenticated_owner_messages_count_as_activity(robot):
    sender = armed(robot)
    for _ in range(4):  # signed heartbeats alone keep the silence watchdog quiet
        robot.feed(sender.heartbeat(), 100_000)
        robot.poll()
    assert robot.motion()["owner"] == MOTION_MAVLINK
    for _ in range(3):  # unsigned and other-source traffic does not
        robot.feed(Sender(key=None).heartbeat(), 100_000)
        robot.feed(Sender(sysid=9).heartbeat(), 0)
        robot.poll()
    assert robot.motion()["owner"] == 0


def test_motion_side_expiry_is_reported_once(robot):
    armed(robot)
    robot.lib.t_motion_end(STOP_EXPIRED)
    robot.poll(10_000)
    robot.poll(10_000)
    replies = robot.replies()
    assert [m.text for m in replies if m.get_type() == "STATUSTEXT"] == ["M3 stop: expired"]
    assert [(m.name, m.value) for m in replies if m.get_type() == "NAMED_VALUE_INT"] == [("om_stop", STOP_EXPIRED)]


def test_reboot_needs_signature_and_a_disarmed_robot(robot):
    sender = Sender()
    reboot = lambda s, p1=1.0: s.command(mav2.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, p1)
    robot.feed(reboot(Sender(key=None)))
    assert robot.ack().result_param2 == UNSIGNED
    robot.feed(reboot(sender, 2.0))
    assert robot.ack().result_param2 == BAD_PARAMS
    armed(robot, sender)
    robot.feed(reboot(sender))
    ack = robot.ack()
    assert (ack.result, ack.result_param2) == (mav2.MAV_RESULT_TEMPORARILY_REJECTED, ARMED)
    robot.feed(sender.arm(0.0))
    robot.ack()
    robot.feed(reboot(sender))
    assert robot.ack().result == mav2.MAV_RESULT_ACCEPTED
    assert robot.motion()["restarts"] == 1


def test_unknown_commands_are_unsupported_not_executed(robot):
    robot.feed(Sender(key=None).command(mav2.MAV_CMD_DO_SET_MODE, 1))
    ack = robot.ack()
    assert (ack.command, ack.result) == (mav2.MAV_CMD_DO_SET_MODE, mav2.MAV_RESULT_UNSUPPORTED)
    robot.feed(Sender(key=None).arm(target=(9, 1)))  # not for us: no answer
    assert robot.replies() == []


def test_without_a_key_only_stop_works(lib):
    robot = Robot(lib, psk=None)
    robot.feed(Sender().arm())
    assert robot.ack().result_param2 == NO_KEY
    robot.feed(Sender().setpoint(vx=0.2))
    assert robot.health()["last_reason"] == NO_KEY and robot.health()["signing"] == 0
    robot.lib.t_set(1, 1, 0, MOTION_LINK_TCP)
    robot.feed(Sender(key=None).arm(0.0))
    assert robot.ack().result == mav2.MAV_RESULT_ACCEPTED and robot.motion()["owner"] == 0


def test_telemetry_counters(robot):
    armed(robot)
    robot.feed(Sender(key=None).setpoint(vx=0.2), 600_000)
    robot.replies()
    robot.lib.t_telemetry(robot.now)
    values = {m.name: m.value for m in robot.replies() if m.get_type() == "NAMED_VALUE_INT"}
    assert values == {"om_refused": 1, "om_lastref": UNSIGNED, "om_stop": 0, "om_badsig": 0, "om_owner": MOTION_MAVLINK}


def test_handler_cost_is_pinned(robot):
    """Perf pass: parse + signature check + validation + motion call for a signed setpoint, host time."""
    sender = armed(robot)
    packets = [sender.setpoint(vx=0.2, yaw_rate=0.1) for _ in range(2000)]
    blob = b"".join(packets)
    robot.now += 1000
    start = time.perf_counter()
    handled = robot.lib.t_feed(blob, len(blob), robot.now)
    per_message_us = (time.perf_counter() - start) / handled * 1e6
    assert handled == 2000 and robot.motion()["drives"] == 2000
    print(f"M3 signed setpoint: {per_message_us:.1f} us/message on the host")
    assert per_message_us < 150  # the ESP32-S3 core is roughly 20x slower; budget stays below 3 ms of a 10 ms tick


def test_static_guard_on_the_command_path():
    text = (ROOT / "firmware/core/native_mavlink_cmd.c").read_text()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    assert not re.search(r"\b(malloc|calloc|realloc|free|printf|snprintf|sprintf|ESP_LOG\w|mp_printf|m_new\w*|"
                         r"vTaskDelay|usleep|sleep|select|recv|recvfrom|send|sendto|xQueue\w*|xSemaphore\w*)\s*\(", text)
    # Only the fixed 8-word digest copy, the bounded 50-char text copy and nothing data-dependent loops.
    loops = re.findall(r"\b(?:for|while)\s*\(", text)
    assert len(loops) <= 4  # + the bounded PARAM_REQUEST_LIST walk (control_params.h, <= 35 parameters)
    for call in ("openmbot_motion_arm(MOTION_MAVLINK)", "openmbot_motion_drive(MOTION_MAVLINK",
                 "openmbot_motion_disarm(MOTION_REQUESTED_STOP)", "openmbot_motion_disarm_owner(MOTION_MAVLINK"):
        assert call in text
    assert "MAVLINK_SIGNING_STATUS_OK" in text and "accept_unsigned" in text
    assert "esp_random" not in text and "MAVCMD_LEASE_MS" in text


def test_hooks_are_minimal_and_wired():
    core = (ROOT / "firmware/core/native_mavlink.c").read_text()
    for needle in ("openmbot_mavlink_cmd_handle(", "openmbot_mavlink_cmd_poll(", "openmbot_mavlink_cmd_init(",
                   "openmbot_mavlink_cmd_attach(mavlink_get_channel_status("):
        assert needle in core
    assert "native_mavlink_cmd.c" in (ROOT / "firmware/core/micropython.cmake").read_text()
    assert "mavlink_start(14550, key)" in (ROOT / "firmware/core/main_wifi.py").read_text()
    motion = (ROOT / "firmware/core/motion.h").read_text()
    assert "MOTION_MAVLINK" in motion


def test_stay_awake_is_accepted_unsigned_without_a_second_ack(robot):
    robot.feed(Sender(key=None).command(31010, 120))  # MAV_CMD_USER_1, unsigned, no key needed
    acks = [m for m in robot.replies() if m.get_type() == "COMMAND_ACK"]
    assert len(acks) == 1
    assert (acks[0].command, acks[0].result, acks[0].result_param2) == (31010, mav2.MAV_RESULT_ACCEPTED, 120)
    assert (robot.lib.t_stay_awake_calls(), robot.lib.t_stay_awake_seconds()) == (1, 120)
    robot.feed(Sender(key=None).command(31010, 0))  # 0 -> default 600 s
    assert robot.ack().result_param2 == 600
    assert robot.lib.t_stay_awake_seconds() == 600
    robot.feed(Sender(key=None).arm(target=(9, 1)))
    assert robot.replies() == []  # other systems' commands stay ignored
    assert robot.motion()["owner"] == 0


def test_mavlink_owner_counts_as_armed_for_the_power_manager():
    power = (ROOT / "firmware/core/power.c").read_text()
    assert "inputs->armed = motion.owner != 0;" in power  # any owner, including MOTION_MAVLINK (5)
    assert "inputs->driving = motion.driving;" in power


def test_arm_refused_while_the_chassis_is_off_or_the_battery_critical(robot):
    sender = Sender()
    for block, reason in ((10, CHASSIS_OFF), (11, BATTERY_CRITICAL)):
        robot.lib.t_set_block(block)
        robot.feed(sender.arm())
        ack = robot.ack()
        assert (ack.result, ack.result_param2) == (mav2.MAV_RESULT_TEMPORARILY_REJECTED, reason)
        texts = [m.text for m in robot.replies() if m.get_type() == "STATUSTEXT"]
        assert robot.health()["last_reason"] == reason and robot.motion()["arms"] == 0
        robot.poll(1_000_000)
    robot.lib.t_set_block(0)
    robot.feed(sender.arm())
    assert robot.ack().result == mav2.MAV_RESULT_ACCEPTED
