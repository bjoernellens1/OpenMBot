"""Real-robot MAVLink telemetry: private dialect against the firmware headers, parse fixtures for every
message used, the real-backend fill through a fake UDP peer, old-firmware robustness and static guards
for the send path (firmware/core/native_mavlink.c, docs/MAVLINK.md)."""
import atexit
import json
import math
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT)]
pytest.importorskip("pymavlink")
from pymavlink.dialects.v20 import common as mav  # noqa: E402

import teleop_web  # noqa: E402
from openmbot import mavlink_telemetry as mt  # noqa: E402
from openmbot.mavlink_mirror import MavlinkMirror  # noqa: E402
from openmbot import telemetry  # noqa: E402

SOURCE = (ROOT / "firmware/core/native_mavlink.c").read_text()
_encoder = mav.MAVLink(None, srcSystem=1, srcComponent=1)
_TMP = tempfile.mkdtemp(prefix="openmbot-mav-")
atexit.register(shutil.rmtree, _TMP, True)
EXE = Path(_TMP) / "host"


def pack(message):
    return message.pack(_encoder)


def stream(yaw_fused=0.3, include=("ATTITUDE", "ODOMETRY", "BATTERY_STATUS", "DISTANCE_SENSOR")):
    """Datagrams as the firmware sends them (FRD: yaw clockwise positive, y right)."""
    q = (math.cos(-0.5 * 0.8), 0.0, 0.0, math.sin(-0.5 * 0.8))  # estimator yaw +0.8 rad CCW
    nan21 = [float("nan")] + [0.0] * 20
    out = {
        "ATTITUDE": _encoder.attitude_encode(5000, 0.1, -0.2, yaw_fused, 0, 0, 0),
        "ODOMETRY": _encoder.odometry_encode(6000000, mav.MAV_FRAME_LOCAL_FRD, mav.MAV_FRAME_BODY_FRD,
                                             1.5, -0.25, 0.0, q, 0.2, 0, 0, 0, 0, 0, nan21, nan21, 0,
                                             mav.MAV_ESTIMATOR_TYPE_NAIVE, 0),
        "BATTERY_STATUS": _encoder.battery_status_encode(0, 0, 0, 32767, [3900] + [65535] * 9, -1, -1, -1, 70, 0, 0),
        "DISTANCE_SENSOR": _encoder.distance_sensor_encode(5100, 3, 300, 45, 0, 0, 0, 0, 0, 0, [1, 0, 0, 0], 0),
        "TIMESYNC": _encoder.timesync_encode(1, 2),
    }
    return [pack(out[name]) for name in include]


def private_packets():
    exe = EXE
    cc = shutil.which("cc") or shutil.which("gcc")
    if not cc:
        pytest.skip("no C compiler")
    subprocess.run([cc, "-O2", "-Wall", "-Wno-address-of-packed-member", "-o", str(exe),
                    str(ROOT / "tests/mavlink_openmbot_host.c")], check=True, timeout=60)
    lines = subprocess.run([str(exe)], check=True, capture_output=True, text=True, timeout=10).stdout.split("\n")
    return {n: bytes.fromhex(h) for n, h in (line.split() for line in lines if line)}


def test_firmware_packed_private_messages_decode_on_the_host():
    packets = private_packets()
    rx = mt.MavlinkTelemetry("127.0.0.1")
    for data in packets.values():
        rx.feed(data, now=1.0)
    tel = rx.snapshot(now=1.1)
    assert tel["colors_raw"] == [10, 20, 30, 40] and tel["colors"][1] == (20, 20, 20)
    assert tel["color_report_ms"] == 123456 and tel["color_light"] == 4
    assert tel["stop_reason"] == "encoder_stale" and tel["yaw_gyro"] == pytest.approx(0.5)
    assert tel["screen_counter"] == 42 and tel["eyes"] == [0, 5, 10, 15, 20, 25, 30, 35]
    assert tel["sound"] == {"counter": 7, "kind": 1, "hz": 880, "ms": 120}
    assert tel["led"] == [round(i * 10 * 0.5) for i in range(15)]   # brightness 50 %


def test_standard_messages_fill_telemetry():
    rx = mt.MavlinkTelemetry("127.0.0.1")
    for data in stream():
        rx.feed(data, now=1.0)
    tel = rx.snapshot(now=1.2)
    assert tel["tilt"] == pytest.approx((0.1, -0.2), abs=1e-6)
    assert tel["imu_yaw"] == pytest.approx(-0.3, abs=1e-6)               # FRD clockwise -> CCW
    assert tel["pose"] == {"x": 1.5, "y": 0.25, "yaw": 0.8} and tel["pose_source"] == "device-estimate"
    assert tel["battery_v"] == pytest.approx(3.9) and tel["range_m"] == pytest.approx(0.45)
    assert tel["battery_percent"] == 70
    assert tel["range_device_ms"] == 5100


def test_full_odometry_uses_one_frd_pose_and_converts_it_to_flu():
    rx = mt.MavlinkTelemetry("127.0.0.1")
    roll, pitch, yaw = 0.3, 0.2, -0.7
    c, s = math.cos, math.sin
    cr, sr, cp, sp, cy, sy = c(roll/2), s(roll/2), c(pitch/2), s(pitch/2), c(yaw/2), s(yaw/2)
    q = (cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy)
    covariance = [math.nan] * 21
    for i in (0, 6, 11, 15, 18, 20):
        covariance[i] = 0.01
    for packet in stream(include=("ATTITUDE",)):
        rx.feed(packet, now=1.0)
    msg = _encoder.odometry_encode(6_000_000, mav.MAV_FRAME_LOCAL_FRD, mav.MAV_FRAME_BODY_FRD,
                                   1.2, -0.5, -0.09, q, 0, 0, 0, 0, 0, 0, covariance, covariance, 0, 0, 0)
    rx.feed(pack(msg), now=1.1)
    out = rx.snapshot(now=1.2)
    assert out["pose_t_us"] == 6_000_000
    assert out["pose"].pop("q") == pytest.approx((q[0], q[1], -q[2], -q[3]), abs=1e-6)
    assert out["pose"] == pytest.approx({"x": 1.2, "y": 0.5, "z": 0.09, "roll": roll,
                                        "pitch": -pitch, "yaw": -yaw}, abs=1e-6)


def test_battery_reports_tolerate_missed_updates_and_expire():
    rx = mt.MavlinkTelemetry("127.0.0.1")
    status = _encoder.sys_status_encode(0, 0, 0, 0, 4072, -1, 85, 0, 0, 0, 0, 0, 0)
    rx.feed(pack(status), now=1.0)
    assert rx.battery_snapshot(now=4.0) == {"battery_v": 4.072, "battery_percent": 85}
    assert rx.battery_snapshot(now=6.1) == {"battery_v": None, "battery_percent": None}


def test_batched_common_and_private_telemetry_and_pose_notification():
    rx = mt.MavlinkTelemetry("127.0.0.1")
    batched = b"".join([*stream(), *private_packets().values()])
    rx.feed(batched, now=1.0)
    tel = rx.snapshot(now=1.1)
    assert rx.pose_ready.is_set() and tel["pose_t_us"] == 6_000_000
    assert tel["battery_percent"] == 70 and tel["colors_raw"] == [10, 20, 30, 40]


def test_stale_messages_become_null():
    rx = mt.MavlinkTelemetry("127.0.0.1")
    for data in stream():
        rx.feed(data, now=1.0)
    tel = rx.snapshot(now=1.0 + mt.STALE_S + 0.1)
    assert tel["tilt"] is None and tel["pose"] is None
    assert tel["battery_v"] == pytest.approx(3.9)
    assert rx.snapshot(now=1.0 + mt.BATTERY_STALE_S + 0.1)["battery_v"] is None


def test_old_firmware_and_garbage_never_crash():
    rx = mt.MavlinkTelemetry("127.0.0.1")
    rx.feed(pack(_encoder.heartbeat_encode(mav.MAV_TYPE_GROUND_ROVER, 0, 0, 0, 3)), now=1.0)  # no streams at all
    rx.feed(b"\xfd\x05garbage", now=1.0)
    rx.feed(b"", now=1.0)
    rx.feed(b"\xfd" + bytes(range(60)), now=1.0)
    tel = rx.snapshot(now=1.1)
    assert tel["tilt"] is None and tel["pose"] is None and tel["led"] is None and tel["stop_reason"] is None
    # Only the private messages missing (firmware without the dialect): standard fields still fill.
    for data in stream():
        rx.feed(data, now=1.0)
    tel = rx.snapshot(now=1.1)
    assert tel["pose"] is not None and tel["colors"] is None and tel["sound"] is None


def test_fake_robot_peer_over_udp_streams_to_the_sender_only():
    robot = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    robot.bind(("127.0.0.1", 0))
    robot.settimeout(3.0)
    rx = mt.MavlinkTelemetry("127.0.0.1", robot.getsockname()[1]).start()
    try:
        data, sender = robot.recvfrom(512)            # our heartbeat teaches the robot where to stream
        assert data[0] == 0xFD
        for packet in stream() + list(private_packets().values()):
            robot.sendto(packet, sender)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and rx.counts.get("OPENMBOT_PRESENTATION", 0) == 0:
            time.sleep(0.02)
        tel = rx.snapshot()
        assert tel["pose_source"] == "device-estimate" and tel["screen_counter"] == 42
    finally:
        rx.stop()
        robot.close()


class _RealStub:
    def __init__(self, rx): self.rx = rx
    def arm(self): pass
    def stop(self): pass
    def command_velocity(self, *a): pass
    def close(self): pass
    def telemetry(self): return self.rx.snapshot()

    def read_sensors(self):
        from openmbot.sensors import SensorSample
        return SensorSample(1.0, 1.0, None, 12.0, "host_receipt", device_time_us=5_000_000,
                            range_device_time_us=None)


def _payload(real):
    sim = teleop_web.SimBackend()
    robot = teleop_web.ModeRobot(sim, real, "real")
    diag = teleop_web.ModeDiagnostics(robot, teleop_web.SimDiagnostics(sim), teleop_web.LinkDiagnostics(None))
    teleop = teleop_web.AnalogTeleop(robot, diag)
    hub = teleop_web.TelemetryHub(teleop)
    teleop.sample = robot.read_sensors()
    assert hub.step()
    return json.loads(hub.payload)


def test_real_backend_fill_has_sim_key_parity_and_device_values():
    rx = mt.MavlinkTelemetry("127.0.0.1")
    for data in stream() + list(private_packets().values()):
        rx.feed(data)
    real = _payload(_RealStub(rx))
    sim_robot = teleop_web.SimBackend()
    mode = teleop_web.ModeRobot(sim_robot, _RealStub(mt.MavlinkTelemetry("127.0.0.1")), "sim")
    diag = teleop_web.ModeDiagnostics(mode, teleop_web.SimDiagnostics(sim_robot), teleop_web.LinkDiagnostics(None))
    teleop = teleop_web.AnalogTeleop(mode, diag)
    hub = teleop_web.TelemetryHub(teleop)
    teleop.sample = mode.read_sensors()
    hub.step()
    sim = json.loads(hub.payload)
    assert set(real) == set(sim) >= set(telemetry.TELEMETRY_KEYS) - {"map"}
    assert real["pose_source"] == "device-estimate" and real["pose"]["x"] == 1.5
    assert real["roll"] is not None and real["yaw_imu"] == pytest.approx(-0.3, abs=1e-3)
    assert real["battery_v"] == pytest.approx(3.9) and real["stop_reason"] == "encoder_stale"
    assert real["colors"] is None and real["colors_raw"] == [10, 20, 30, 40]
    assert real["color_source"] == "codes" and real["sound"]["counter"] == 7
    assert real["led"] == [round(i * 5) for i in range(15)]      # the robot's frame, not the host mirror
    assert real["eyes"][1] == 5 and real["range_m"] == pytest.approx(0.45)



def test_dashboard_delivers_full_pose_with_imu_sample():
    rx = mt.MavlinkTelemetry("127.0.0.1")
    cov = [0.01] * 21
    q = (math.sqrt(0.5), 0.0, -math.sqrt(0.5), 0.0)
    msg = _encoder.odometry_encode(5_000_000, mav.MAV_FRAME_LOCAL_FRD, mav.MAV_FRAME_BODY_FRD,
                                   1.2, -0.5, -0.09, q, 0, 0, 0, 0, 0, 0, cov, cov, 0, 0, 0)
    for packet in stream():
        rx.feed(packet)
    rx.feed(pack(msg))
    rx.feed(pack(_encoder.scaled_imu_encode(5000, -1000, 0, 0, 0, 0, 0, 0, 0, 0)))
    pose = _payload(_RealStub(rx))["pose"]
    assert pose["q"] == pytest.approx((q[0], q[1], -q[2], q[3]), abs=1e-6)
    assert pose["z"] == pytest.approx(0.09)
    assert (pose["lift_x"], pose["lift_y"], pose["lift_m"]) == (0, 0, 0)


def test_real_backend_without_mavlink_stays_null():
    payload = _payload(_RealStub(mt.MavlinkTelemetry("127.0.0.1")))
    assert payload["roll"] is None and payload["battery_v"] is None and payload["colors"] is None
    assert payload["pose_source"] == "wheel-odometry"            # host odometry fallback


def test_screen_rerenders_only_when_the_device_counter_changes():
    from openmbot.robot_mirror import Mirror
    mirror = Mirror()
    st = {"tcp_open": True}
    _, v1 = mirror.step(st, 10.0, {"screen_counter": 1})
    _, v2 = mirror.step({"tcp_open": True, "battery": 50}, 11.0, {"screen_counter": 1})
    assert v2 == v1                                              # state changed, device did not redraw
    mirror.step({"tcp_open": True, "battery": 50}, 12.0, {"screen_counter": 2})
    assert mirror._counter == 2


# ---- firmware send path guards (performance pass) ---------------------------------------------
def _function(name):
    match = re.search(rf"static void {name}\(.*?\n}}\n", SOURCE, re.S)
    assert match, name
    return match.group(0)


def test_change_messages_copy_snapshots_only():
    for name in ("send_state", "send_presentation"):
        body = _function(name)
        assert not re.search(r"\b(malloc|calloc|free|printf|vTaskDelay|xSemaphore\w+|i2c_\w+|uart_\w+|"
                             r"board_io_leds|mbuild_\w+|openmbot_imu_read|esp_i2c\w*)\s*\(", body), name
        assert "CHANGE_MIN_US" in body and "KEEPALIVE_US" in body      # rate limit + keep-alive
        assert "sendto" not in body and "batch_message()" in body     # queued for this tick's non-blocking send
    assert "openmbot_presentation_read()" in SOURCE and "quad_color_read(" in SOURCE
    assert not re.search(r"portENTER_CRITICAL|xSemaphoreTake", SOURCE)  # no lock held in the task itself


def test_private_streams_are_unicast_only():
    # The change messages sit after the `!have_peer` early-continue: nothing but the heartbeat is broadcast.
    loop = SOURCE[SOURCE.index("static void serve("):]
    assert loop.index("if (!have_peer)") < loop.index("send_state(now_us")
    assert loop.index("if (!have_peer)") < loop.index("send_presentation(now_us")


def test_dialect_ids_match_xml_and_headers():
    xml = (ROOT / "firmware/core/mavlink/openmbot.xml").read_text()
    for name, number in (("OPENMBOT_STATE", 42000), ("OPENMBOT_PRESENTATION", 42001)):
        assert f'id="{number}" name="{name}"' in xml
        header = (ROOT / f"firmware/core/mavlink/mavlink_msg_{name.lower()}.h").read_text()
        assert f"#define MAVLINK_MSG_ID_{name} {number}" in header


def test_added_bandwidth_is_bounded():
    packets = private_packets()
    sizes = {name: len(data) for name, data in packets.items()}
    worst = sum(sizes.values()) * 10          # both messages every 100 ms
    idle = sum(sizes.values()) * 1            # keep-alive only
    assert worst <= 1200 and idle <= 120, (sizes, worst, idle)


def test_pack_cost_micro_benchmark():
    private_packets()
    cc_out = subprocess.run([str(EXE), "20000"], check=True, capture_output=True,
                            text=True, timeout=30).stdout
    assert float(cc_out) < 20000.0, cc_out    # ns per state+presentation pack pair on a desktop CPU
def test_same_datagram_reaches_dashboard_and_two_passive_mirror_ports():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
        receiver.bind(("127.0.0.1", 0))
        receiver.settimeout(1.0)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as port_probe:
            port_probe.bind(("127.0.0.1", 0))
            second = port_probe.getsockname()[1]
        passive = mt.MavlinkTelemetry.listen_local(second)
        mirror = MavlinkMirror((receiver.getsockname()[1], second))
        try:
            live = mt.MavlinkTelemetry("192.0.2.1", mirror=mirror)
            encoder = mav.MAVLink(None, srcSystem=1, srcComponent=1)
            packet = encoder.wheel_distance_encode(1000, 2, [0.0325, 0.065] + [0.0] * 14).pack(encoder)
            live.feed(packet)
            assert receiver.recv(2048) == packet
            deadline = time.monotonic() + 1
            while passive.sensor_sample().left_encoder_rad is None and time.monotonic() < deadline:
                time.sleep(0.005)
            assert passive.sensor_sample().right_encoder_rad == pytest.approx(2)
            assert passive.sensor_sample().device_time_us == 1000
            assert passive.sensor_sample(time.monotonic() + 2).left_encoder_rad is None
            assert live.sensor_sample().left_encoder_rad == pytest.approx(1)
            mirror._sock.settimeout(0.25)
            with pytest.raises(socket.timeout):
                mirror._sock.recv(2048)
        finally:
            passive.stop()
            mirror.close()
