"""Host apps default to MAVLink and keep the Link as an explicit fallback (docs/MAVLINK.md, Clients)."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT)]
import dashboard  # noqa: E402
import teleop  # noqa: E402


def test_teleop_defaults_to_mavlink_and_link_is_explicit(monkeypatch):
    calls = []
    monkeypatch.setattr(teleop, "connect_robot", lambda host, protocol, **kw: calls.append((host, protocol, kw)) or "robot")
    robot, title = teleop.open_robot(teleop.parse_args(["--host", "10.0.0.2"]))
    assert robot == "robot" and calls[-1][:2] == ("10.0.0.2", "mavlink") and "mavlink" in title
    assert calls[-1][2]["port"] is None and calls[-1][2]["allow_motion"] is True
    teleop.open_robot(teleop.parse_args(["--host", "10.0.0.2", "--protocol", "link", "--port", "7448"]))
    assert calls[-1][:2] == ("10.0.0.2", "link") and calls[-1][2]["port"] == 7448
    with pytest.raises(SystemExit):
        teleop.parse_args(["--protocol", "serial"])


def test_teleop_usb_stays_on_the_link(monkeypatch):
    seen = {}
    monkeypatch.setattr(teleop.NativeRobot, "connect_usb", lambda port, **kw: seen.update(port=port) or "usb-robot")
    monkeypatch.setattr(teleop, "connect_robot", lambda *a, **k: pytest.fail("USB must not use connect_robot"))
    robot, title = teleop.open_robot(teleop.parse_args(["--usb", "/dev/ttyUSB0"]))
    assert robot == "usb-robot" and seen["port"] == "/dev/ttyUSB0" and title.startswith("USB")


def test_dashboard_source_follows_protocol(monkeypatch):
    made = []
    monkeypatch.setattr(dashboard, "MavlinkSource", lambda *a: made.append(("mavlink", a)) or "m")
    monkeypatch.setattr(dashboard, "LinkSource", lambda *a: made.append(("link", a)) or "l")
    assert dashboard.open_source("mavlink", "h", "k") == "m"
    assert dashboard.open_source("link", "h", "k") == "l"
    with pytest.raises(ValueError):
        dashboard.open_source("serial", "h", "k")
    assert dashboard.build_parser().parse_args(["--host", "h"]).protocol == "mavlink"
    assert dashboard.build_parser().parse_args(["--host", "h", "--protocol", "link"]).protocol == "link"


class _Sink:
    def __init__(self):
        self.json = {}

    def publish(self, topic, spec):
        pass

    def publish_json(self, topic, payload):
        self.json.setdefault(topic, []).append(payload)
        return True


def _mavlink_source(frames, private=()):
    pytest.importorskip("pymavlink")
    from openmbot import mavlink_telemetry as mt
    from openmbot.sensors import SensorSample
    from test_mavlink_openmbot import stream

    class Robot:
        closed = False

        def read_sensors(self):
            return SensorSample(0.5, 0.5, 0.8, time_now(), "host_receipt")

        def status_flags(self):
            return {"armed": False, "owner": "none"}

        def close(self):
            self.closed = True

    class Telemetry(mt.MavlinkTelemetry):
        def start(self):
            return self

        def stop(self):
            pass

    telemetry = Telemetry("127.0.0.1")
    for data in list(stream()) + list(private):
        telemetry.feed(data)
    return dashboard.MavlinkSource("127.0.0.1", "unused", robot=Robot(), telemetry=telemetry)


def time_now():
    import time
    return time.monotonic()


def test_mavlink_dashboard_publishes_imu_estimate_and_status():
    source = _mavlink_source(None)
    sink = _Sink()
    dashboard.run_dashboard(source, [sink], rate_hz=50.0, duration_s=0.2)
    imu = sink.json["/imu/attitude"][-1]
    assert imu["roll_deg"] == pytest.approx(5.73, abs=0.01) and imu["yaw_deg"] == pytest.approx(-17.19, abs=0.01)
    est = sink.json["/estimate"][-1]
    assert est["x_m"] == pytest.approx(1.5) and est["y_m"] == pytest.approx(0.25) and est["source"] == "device-estimate"
    status = sink.json["/status"][-1]
    assert status["battery_v"] == pytest.approx(3.9) and status["armed"] is False
    assert status["stop_reason"] is None  # no OPENMBOT_STATE yet
    assert {"/wheels", "/range", "/diagnostics"} <= set(sink.json)
    source.close()
    assert source._robot.closed


def test_mavlink_dashboard_reports_stop_reason_and_colour():
    from test_mavlink_openmbot import private_packets
    source = _mavlink_source(None, private=[private_packets()["STATE"]])
    sink = _Sink()
    dashboard.run_dashboard(source, [sink], rate_hz=50.0, duration_s=0.1)
    status = sink.json["/status"][-1]
    assert status["stop_reason"] == "encoder_stale" and status["colors_raw"] == [10, 20, 30, 40]


def test_payloads_are_none_without_streams():
    empty = {"tilt": None, "pose": None, "battery_v": None}
    assert dashboard.imu_attitude_payload(empty) is None and dashboard.estimate_payload(empty) is None
    assert dashboard.status_payload(empty, {})["stop_reason"] is None


def test_package_exports_the_factory_and_mavlink_robot():
    pytest.importorskip("pymavlink")
    import openmbot
    from openmbot.mavlink_robot import MavlinkRobot
    from openmbot.robot_factory import connect_robot
    assert openmbot.connect_robot is connect_robot and openmbot.MavlinkRobot is MavlinkRobot
    assert {"connect_robot", "MavlinkRobot"} <= set(openmbot.__all__)
