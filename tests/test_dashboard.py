"""Tests for scripts/dashboard.py: pure helpers plus a bounded --sim recording run.

The pure-helper tests need no hardware and no foxglove. The end-to-end --sim run
records a real MCAP file, so it is skipped when the optional foxglove-sdk is not
installed; it only ever touches 127.0.0.1.
"""
import math
import signal
import socket
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import pytest

from openmbot.model import mbot2_spec

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import dashboard  # noqa: E402


# --------------------------------------------------------------------------
# Pure helpers
# --------------------------------------------------------------------------

def test_yaw_to_quaternion():
    assert dashboard.yaw_quaternion(0.0) == pytest.approx((0.0, 0.0, 0.0, 1.0))
    x, y, z, w = dashboard.yaw_quaternion(math.pi / 2)
    assert (x, y, z, w) == pytest.approx((0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)))
    assert x * x + y * y + z * z + w * w == pytest.approx(1.0)


def test_build_tf_tree_shape_and_values():
    transforms = dashboard.build_tf(1.0, 2.0, math.pi / 2, 0.5, -0.25, 123)
    pairs = {(t["parent_frame_id"], t["child_frame_id"]) for t in transforms}
    assert ("odom", "base_footprint") in pairs
    assert ("base_footprint", "base_link") in pairs
    assert ("base_link", "left_wheel") in pairs
    assert ("base_link", "right_wheel") in pairs
    assert ("base_link", "sonar_link") in pairs

    by_child = {t["child_frame_id"]: t for t in transforms}
    odom_tf = by_child["base_footprint"]
    assert (odom_tf["translation"]["x"], odom_tf["translation"]["y"]) == (1.0, 2.0)
    assert odom_tf["timestamp"] == 123
    # base_footprint sits on the ground; base_link is one wheel radius above it.
    assert by_child["base_link"]["translation"]["z"] == pytest.approx(
        dashboard.WHEEL_RADIUS_M)
    # Wheels rotate about +Y with the encoder angle.
    for wheel, angle in (("left_wheel", 0.5), ("right_wheel", -0.25)):
        rotation = by_child[wheel]["rotation"]
        expected = dashboard.y_axis_quaternion(angle)
        assert (rotation["x"], rotation["y"], rotation["z"], rotation["w"]) \
            == pytest.approx(expected)


def test_build_tf_without_encoders_omits_wheels():
    transforms = dashboard.build_tf(0.0, 0.0, 0.0, None, None, 1)
    children = {t["child_frame_id"] for t in transforms}
    assert "left_wheel" not in children and "right_wheel" not in children
    assert {"base_footprint", "base_link", "sonar_link"} <= children
    assert {t["parent_frame_id"] for t in transforms} >= {"odom", "base_link", "base_footprint"}


def test_wheel_rpm():
    # One full revolution per second is 60 RPM; a half turn in 0.5 s likewise.
    assert dashboard.wheel_rpm(2 * math.pi, 1.0) == pytest.approx(60.0)
    assert dashboard.wheel_rpm(math.pi, 0.5) == pytest.approx(60.0)
    assert dashboard.wheel_rpm(-math.pi, 1.0) == pytest.approx(-30.0)
    # Missing samples or a stalled clock degrade to 0, never crash.
    assert dashboard.wheel_rpm(None, 1.0) == 0.0
    assert dashboard.wheel_rpm(1.0, 0.0) == 0.0
    assert dashboard.wheel_rpm(1.0, -1.0) == 0.0


def test_path_ring_buffer_keeps_last_n():
    ring = dashboard.PathRing(capacity=3)
    assert len(ring) == 0 and ring.poses() == []
    for i in range(5):
        ring.append({"i": i})
    assert len(ring) == 3
    assert [p["i"] for p in ring.poses()] == [2, 3, 4]
    with pytest.raises(ValueError):
        dashboard.PathRing(capacity=0)


def test_xacro_expansion_is_plain_urdf():
    text = dashboard.load_robot_description()
    assert isinstance(text, str) and text
    assert "left_wheel_joint" in text and "right_wheel_joint" in text
    assert "${" not in text and "<xacro" not in text
    root = ET.fromstring(text)
    for name in ("base_link", "caster_link"):
        frame = mbot2_spec.FRAME[name]
        joint = root.find(f"joint[@name='{frame.joint_name}']")
        assert tuple(map(float, joint.find("origin").get("xyz").split())) == pytest.approx(frame.xyz)
    assert root.find("joint[@name='left_wheel_joint']").get("type") == "continuous"


def test_expand_xacro_unknown_macro_raises():
    with pytest.raises(ValueError, match="Unknown xacro macro"):
        dashboard.expand_xacro('<xacro:nope x="1"/>')


def test_sonar_scene_points_forward_in_sonar_frame():
    scene = dashboard.sonar_scene(1.25, 7)
    marker = scene["entities"][0]["lines"][0]
    assert scene["entities"][0]["frame_id"] == "sonar_link"
    assert marker["points"][1]["x"] == pytest.approx(1.25)


# --------------------------------------------------------------------------
# Dashboard loop with the simulator (still no foxglove, no network)
# --------------------------------------------------------------------------

class _RecordingSink:
    """Collects published topics like a foxglove sink would."""

    def __init__(self):
        self.topics = set()
        self.wheels = []
        self.ranges = []
        self.diagnostics = []
        self.logs = []

    def publish(self, topic, spec):
        self.topics.add(topic)
        if topic == "/log":
            self.logs.append(spec)

    def publish_json(self, topic, payload):
        self.topics.add(topic)
        if topic == "/wheels":
            self.wheels.append(payload)
        elif topic == "/range":
            self.ranges.append(payload)
        elif topic == "/diagnostics":
            self.diagnostics.append(payload)
        elif topic == "/log":
            self.logs.append(payload)

    def close(self):
        pass


def test_diagnostics_summary_shape():
    snap = {"state": "connected", "rtt_ms": 12.3, "sample_age_ms": 45.0,
            "battery_percent": 87, "uptime_s": 61.0, "reconnects": 1,
            "last_error": "", "host": "h", "gc_free_bytes": 1}
    summary = dashboard.diagnostics_summary(snap)
    assert set(summary) == {"state", "rtt_ms", "sample_age_ms", "battery_percent",
                            "uptime_s", "reconnects", "last_error"}


def test_dashboard_logs_connection_transitions():
    sink = _RecordingSink()

    class FlappingSource:
        def __init__(self):
            self.diagnostics = dashboard.LinkDiagnostics(None)
            self._sim = dashboard.SimSource()
            self.states = ["connected", "reconnecting", "connected"]
            self.index = 0

        def sample(self, dt_s):
            return self._sim.sample(dt_s)

    source = FlappingSource()
    real_snapshot = source.diagnostics.snapshot

    def scripted():
        snap = real_snapshot()
        snap["state"] = source.states[min(source.index, len(source.states) - 1)]
        source.index += 1
        return snap

    source.diagnostics.snapshot = scripted
    dashboard.run_dashboard(source, [sink], rate_hz=50.0, duration_s=0.3)
    assert sink.logs, sink.logs
    messages = [entry["message"] for entry in sink.logs]
    assert any("connected -> reconnecting" in m for m in messages)
    assert any("reconnecting -> connected" in m for m in messages)


def test_run_dashboard_publishes_all_topics_and_advances(monkeypatch):
    now = 0.0

    def advance(delay):
        nonlocal now
        now += delay

    monkeypatch.setattr(dashboard, "time", SimpleNamespace(
        monotonic=lambda: now, sleep=advance, time_ns=time.time_ns))
    sink = _RecordingSink()
    source = dashboard.SimSource()
    dashboard.run_dashboard(source, [sink], rate_hz=50.0, duration_s=0.3)
    assert {"/tf", "/odom", "/path", "/wheels", "/range",
            "/robot_description", "/scene", "/diagnostics"} <= sink.topics
    assert len(sink.wheels) >= 5
    # /diagnostics is published at least once (immediately) with the summary keys.
    assert sink.diagnostics, sink.diagnostics
    assert {"state", "rtt_ms", "sample_age_ms", "battery_percent",
            "uptime_s", "reconnects", "last_error"} <= set(sink.diagnostics[0])
    assert sink.diagnostics[0]["state"] == "sim"
    assert all(d["state"] == "sim" for d in sink.diagnostics)
    # The sim robot drives a circle: wheels turn, the sonar sees a wall.
    later = sink.wheels[-1]
    assert later["left_rad"] != 0.0 and later["left_rpm"] != 0.0
    assert any(r["range_m"] is not None for r in sink.ranges)


# --------------------------------------------------------------------------
# Bounded --sim end-to-end run: live server + MCAP recording on 127.0.0.1
# --------------------------------------------------------------------------

def _free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def test_sim_run_records_nonempty_mcap(tmp_path):
    foxglove = pytest.importorskip(
        "foxglove", reason="foxglove-sdk is optional and not installed here")
    del foxglove  # presence is all the skip guard needs
    record = tmp_path / "out.mcap"
    command = [
        sys.executable, str(ROOT / "scripts" / "dashboard.py"),
        "--sim", "--port", str(_free_port()), "--record", str(record),
        "--rate", "10", "--duration", "2", "--model-port", "0",
    ]
    process = subprocess.Popen(command, cwd=ROOT, stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True)
    try:
        stdout, _ = process.communicate(timeout=30)
    except subprocess.TimeoutExpired:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=10)
        pytest.fail(f"dashboard did not stop after --duration 2:\n{stdout}")
    assert process.returncode == 0, stdout
    assert "dashboard stopped" in stdout
    assert record.exists() and record.stat().st_size > 0