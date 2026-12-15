#!/usr/bin/env python3
"""Standalone browser dashboard adapter for the OpenMBot mBot2 (no ROS required).

    python scripts/dashboard.py --sim                     # simulated robot, drives a slow circle
    python scripts/dashboard.py --host 10.42.0.230        # real robot, read-only
        [--key ~/.config/openmbot/link.key] [--port 8765] [--record out.mcap] [--rate 20]

Starts a Foxglove WebSocket server (foxglove.start_server) and publishes standard
Foxglove schemas so Lichtblick (web/desktop) or Foxglove can connect to
ws://localhost:<port>. With --record the same stream is also written to an MCAP
file via foxglove.open_mcap. The real-robot session always uses allow_motion=False:
this adapter only reads sensors and never arms or drives the robot.

Requires the pip package foxglove-sdk (imports foxglove and foxglove.messages,
not the deprecated foxglove.schemas). See docs/DASHBOARD.md for the topic list.
"""
from __future__ import annotations

import argparse
import math
import os
import re
import sys
import threading
import time
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "ros" / "openmbot_ros")]

from openmbot_ros.twin_core import (  # noqa: E402
    HALF_TRACK_M, WHEEL_RADIUS_M, DiffDriveOdometry,
)

from openmbot.diagnostics import LinkDiagnostics  # noqa: E402
from openmbot.model import mbot2_spec  # noqa: E402

URDF_PATH = ROOT / "ros" / "openmbot_ros" / "urdf" / "mbot2.urdf.xacro"
SIMPLE_URDF_PATH = ROOT / "ros" / "openmbot_ros" / "urdf" / "mbot2_simple.urdf"
FRAMES_PATH = ROOT / "ros" / "openmbot_ros" / "frames.json"
MESH_DIR = ROOT / "ros" / "openmbot_ros" / "meshes"
MESH_TYPES = {".glb": "model/gltf-binary", ".dae": "model/vnd.collada+xml"}
PATH_CAPACITY = 500
DEFAULT_PORT = 8765
DEFAULT_RATE_HZ = 20.0

# Slow circle for --sim: radius = linear / angular ~ 0.17 m, comfortably inside
# the simulated room (openmbot.sim.Room spans several metres around the origin).
SIM_LINEAR_MPS = 0.10
SIM_ANGULAR_RPS = 0.60
SIM_LEASE_S = 0.25
SIM_BATTERY_START_PCT = 90.0
SIM_BATTERY_DRAIN_PCT_S = 0.0625  # 75 % over 20 minutes


# --------------------------------------------------------------------------
# Pure helpers (no foxglove, no robot: unit-tested without hardware/network)
# --------------------------------------------------------------------------

def _fmt(value):
    """Format a number for URDF text without float noise (0.01-0.0325 -> -0.0225)."""
    if isinstance(value, float):
        return f"{value:.10g}"
    return str(value)


_PROPERTY_RE = re.compile(r'<xacro:property\s+name="(\w+)"\s+value="([^"]*)"\s*/>')
_MACRO_RE = re.compile(
    r'<xacro:macro\s+name="(\w+)"\s+params="([^"]*)"\s*>(.*?)</xacro:macro>', re.S)
_CALL_RE = re.compile(r'<xacro:(\w+)\s+((?:\w+="[^"]*"\s*)+)/>')
_EXPR_RE = re.compile(r"\$\{([^}]*)\}")
_SAFE_ENV = {"pi": math.pi, "sin": math.sin, "cos": math.cos, "tan": math.tan,
             "radians": math.radians, "sqrt": math.sqrt}


def expand_xacro(text: str) -> str:
    """Expand a simple xacro document without the xacro tool.

    Supports exactly the constructs used by mbot2.urdf.xacro: <xacro:property>
    definitions (which may reference earlier properties), <xacro:macro> bodies,
    <xacro:macro .../> calls whose ${param} placeholders are substituted
    textually, and ${expression} arithmetic evaluated in a restricted namespace
    containing the properties plus a few math functions. Returns plain URDF text.
    """
    env = dict(_SAFE_ENV)
    for match in _PROPERTY_RE.finditer(text):
        env[match.group(1)] = eval(  # noqa: S307 - restricted namespace, repo file only
            match.group(2), {"__builtins__": {}}, env)
    text = _PROPERTY_RE.sub("", text)

    macros = {m.group(1): (m.group(2).split(), m.group(3)) for m in _MACRO_RE.finditer(text)}
    text = _MACRO_RE.sub("", text)

    def expand_call(match):
        name = match.group(1)
        if name not in macros:
            raise ValueError(f"Unknown xacro macro: {name}")
        params, body = macros[name]
        args = dict(re.findall(r'(\w+)="([^"]*)"', match.group(2)))
        for param in params:
            body = body.replace("${%s}" % param, args.get(param, ""))
        local = dict(env)
        for param, value in args.items():
            try:
                local[param] = float(value)
            except ValueError:
                local[param] = value
        return _EXPR_RE.sub(
            lambda e: _fmt(eval(e.group(1), {"__builtins__": {}}, local)), body)

    text = _CALL_RE.sub(expand_call, text)
    return _EXPR_RE.sub(
        lambda e: _fmt(eval(e.group(1), {"__builtins__": {}}, env)), text)


def load_robot_description(path=URDF_PATH) -> str:
    """Return the mBot2 URDF as expanded plain text (see docs/DASHBOARD.md)."""
    return expand_xacro(Path(path).read_text(encoding="utf-8"))


def yaw_quaternion(yaw_rad: float) -> tuple:
    """Rotation about +Z as (x, y, z, w)."""
    return (0.0, 0.0, math.sin(yaw_rad / 2), math.cos(yaw_rad / 2))


def y_axis_quaternion(angle_rad: float) -> tuple:
    """Rotation about +Y (the URDF wheel joint axis) as (x, y, z, w)."""
    return (0.0, math.sin(angle_rad / 2), 0.0, math.cos(angle_rad / 2))


def tf_entry(parent: str, child: str, timestamp_ns: int,
             x=0.0, y=0.0, z=0.0, rotation=(0.0, 0.0, 0.0, 1.0)) -> dict:
    """One transform as a plain dict mirroring the Foxglove FrameTransform schema."""
    rx, ry, rz, rw = rotation
    return {
        "_type": "FrameTransform",
        "parent_frame_id": parent,
        "child_frame_id": child,
        "timestamp": timestamp_ns,
        "translation": {"_type": "Vector3", "x": float(x), "y": float(y), "z": float(z)},
        "rotation": {"_type": "Quaternion", "x": rx, "y": ry, "z": rz, "w": rw},
    }


def build_tf(x: float, y: float, yaw: float, left_rad, right_rad,
             timestamp_ns: int) -> list:
    """TF tree for one sample: odom -> base_footprint -> base_link -> wheels/sonar.

    Wheel frames rotate about +Y with the (forward-positive) encoder angles and
    are present only when that encoder reported; sonar_link, caster_link and
    imu_link are fixed to base_link.
    """
    transforms = [
        tf_entry("odom", "base_footprint", timestamp_ns, x, y, 0.0, yaw_quaternion(yaw)),
        tf_entry("base_footprint", "base_link", timestamp_ns, 0.0, 0.0, WHEEL_RADIUS_M),
    ]
    if left_rad is not None:
        transforms.append(tf_entry(
            "base_link", "left_wheel", timestamp_ns,
            0.0, HALF_TRACK_M, 0.0, y_axis_quaternion(left_rad)))
    if right_rad is not None:
        transforms.append(tf_entry(
            "base_link", "right_wheel", timestamp_ns,
            0.0, -HALF_TRACK_M, 0.0, y_axis_quaternion(right_rad)))
    transforms += [
        tf_entry("base_link", "sonar_link", timestamp_ns, *mbot2_spec.FRAME["sonar_link"].xyz),
        tf_entry("base_link", "caster_link", timestamp_ns, -0.065, 0.0, 0.01 - WHEEL_RADIUS_M),
        tf_entry("base_link", "imu_link", timestamp_ns, 0.0, 0.0, 0.02),
    ]
    return transforms


def wheel_rpm(delta_rad, dt_s: float) -> float:
    """Wheel speed in RPM from an encoder angle delta over dt seconds."""
    if delta_rad is None or not dt_s or dt_s <= 0:
        return 0.0
    return delta_rad / dt_s / (2.0 * math.pi) * 60.0


class PathRing:
    """Fixed-capacity ring buffer of recent poses for the /path topic."""

    def __init__(self, capacity: int = PATH_CAPACITY):
        if capacity <= 0:
            raise ValueError("Path capacity must be positive")
        self._poses = deque(maxlen=capacity)

    def append(self, pose: dict):
        self._poses.append(pose)

    def poses(self) -> list:
        return list(self._poses)

    def __len__(self):
        return len(self._poses)


def pose_dict(x: float, y: float, yaw: float) -> dict:
    """One pose (Foxglove Pose shape) as a plain dict."""
    rx, ry, rz, rw = yaw_quaternion(yaw)
    return {
        "_type": "Pose",
        "position": {"x": float(x), "y": float(y), "z": 0.0},
        "orientation": {"x": rx, "y": ry, "z": rz, "w": rw},
    }


def odom_message(x: float, y: float, yaw: float, timestamp_ns: int) -> dict:
    """foxglove/PoseInFrame in the odom frame as a plain dict."""
    return {
        "_type": "PoseInFrame",
        "timestamp": timestamp_ns,
        "frame_id": "odom",
        "pose": pose_dict(x, y, yaw),
    }


# sonar_link is the midpoint between the two transducers, so the beam starts at its origin.
SONAR_BEAM_Z_M = 0.0


def sonar_scene(range_m: float, timestamp_ns: int) -> dict:
    """foxglove/SceneUpdate: a beam line and a small cone marker in sonar_link."""
    return {
        "_type": "SceneUpdate",
        "frame_locked": False,
        "entities": [{
            "_type": "SceneEntity",
            "frame_id": "sonar_link",
            "id": "sonar_beam",
            "frame_locked": True,
            "lifetime": {"_type": "Duration", "sec": 0, "nsec": 500_000_000},
            "lines": [{
                "_type": "LinePrimitive",
                "pose": {"position": {"x": 0.0, "y": 0.0, "z": SONAR_BEAM_Z_M}},
                "thickness": 0.003,
                "scale_invariant": False,
                "points": [
                    {"_type": "Point3", "x": 0.0, "y": 0.0, "z": 0.0},
                    {"_type": "Point3", "x": float(range_m), "y": 0.0, "z": 0.0},
                ],
                "color": {"r": 0.9, "g": 0.6, "b": 0.1, "a": 0.9},
            }],
            "cylinders": [{
                "_type": "CylinderPrimitive",
                "pose": {
                    "position": {"x": 0.015, "y": 0.0, "z": SONAR_BEAM_Z_M},
                    "orientation": {"x": 0.0, "y": 0.70710678, "z": 0.0, "w": 0.70710678},
                },
                "size": {"x": 0.024, "y": 0.024, "z": 0.10},
                "bottom_scale": 0.2,
                "top_scale": 1.0,
                "color": {"r": 0.9, "g": 0.6, "b": 0.1, "a": 0.35},
            }],
        }],
    }


_MODEL_PARTS = (  # (entity id, frame, GLB file)
    ("robot_body", "base_link", "mbot2_body.glb"),
    ("robot_wheel_left", "left_wheel", "mbot2_wheel.glb"),
    ("robot_wheel_right", "right_wheel", "mbot2_wheel.glb"),
)
_model_cache: dict = {}
# Set when a viewer subscribes to /robot_model: the ~750 KB model is sent on demand, not periodically.
_MODEL_WANTED = threading.Event()
_MODEL_WANTED.set()
MODEL_REFRESH_S = 60.0


def _model_listener():
    from foxglove.websocket import ServerListener

    class _Listener(ServerListener):
        def on_subscribe(self, client, channel):
            if getattr(channel, "topic", "") == "/robot_model":
                _MODEL_WANTED.set()
    return _Listener()


def robot_model_scene(timestamp_ns: int, mesh_dir=MESH_DIR) -> dict:
    """foxglove/SceneUpdate with the GLB robot model (embedded, original colours) attached to the
    base_link / wheel frames, so it follows /tf including wheel rotation. The 3D panel's URDF layer
    ignores GLB colours, hence the model is shipped as ModelPrimitive data instead."""
    entities = []
    for entity_id, frame, name in _MODEL_PARTS:
        key = (str(mesh_dir), name)
        if key not in _model_cache:
            _model_cache[key] = (Path(mesh_dir) / name).read_bytes()
        entities.append({
            "_type": "SceneEntity", "frame_id": frame, "id": entity_id, "frame_locked": True,
            "models": [{
                "_type": "ModelPrimitive",
                "pose": {"position": {"x": 0.0, "y": 0.0, "z": 0.0},
                         "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
                "scale": {"x": 1.0, "y": 1.0, "z": 1.0},
                "color": {"r": 1.0, "g": 1.0, "b": 1.0, "a": 1.0},
                "override_color": False,
                "url": "",
                "media_type": "model/gltf-binary",
                "data": _model_cache[key],
            }],
        })
    return {"_type": "SceneUpdate", "entities": entities}


# --------------------------------------------------------------------------
# Robot sources
# --------------------------------------------------------------------------

class SimSource:
    """openmbot.sim.Robot advanced in real time along a slow circle."""

    def __init__(self, robot=None):
        if robot is None:
            from openmbot import sim
            robot = sim.Robot()
        self._robot = robot
        self.diagnostics = LinkDiagnostics(None)  # no Link session: state "sim"
        self._elapsed_s = 0.0

    def sample(self, dt_s: float):
        # Plausible slow drain (about 4.1 V -> 3.7 V is roughly 90 % -> 15 %), published on
        # /diagnostics.battery_percent exactly where the real robot reports it.
        self._elapsed_s += dt_s
        self.diagnostics.note_battery(max(5.0, SIM_BATTERY_START_PCT - SIM_BATTERY_DRAIN_PCT_S * self._elapsed_s))
        self._robot.command_velocity(SIM_LINEAR_MPS, SIM_ANGULAR_RPS, SIM_LEASE_S)
        self._robot.advance(dt_s)
        return self._robot.read_sensors()

    def close(self):
        try:
            self._robot.stop()
        except Exception:
            pass


class LinkSource:
    """Read-only NativeRobot over Link TCP; never arms or drives the robot."""

    def __init__(self, host: str, key_path: str, timeout_s: float = 3.0):
        from openmbot.native_robot import NativeRobot
        self._robot = NativeRobot.connect_tcp(
            host, key=os.path.expanduser(key_path), timeout_s=timeout_s, allow_motion=False)
        self.diagnostics = LinkDiagnostics(self._robot, host=host)
        self.diagnostics.note_connected()

    def sample(self, dt_s: float):
        started = time.monotonic()
        sample = self._robot.read_sensors()
        self.diagnostics.note_request(started, time.monotonic(), sample)
        return sample

    def close(self):
        try:
            self._robot.close()
        except Exception:
            pass


class MavlinkSource:
    """Read-only MavlinkRobot (wheels, range) plus a MavlinkTelemetry receiver for the richer streams.

    Never arms or drives the robot. `extras()` returns the JSON payloads of /imu/attitude, /estimate and
    /status from the newest ATTITUDE / ODOMETRY / BATTERY_STATUS / OPENMBOT_STATE; a payload is None while
    its stream is not received (stale after 1.5 s).
    """

    def __init__(self, host: str, key_path: str, timeout_s: float = 3.0, *, robot=None, telemetry=None):
        if robot is None:
            from openmbot.robot_factory import connect_robot
            robot = connect_robot(host, "mavlink", key=os.path.expanduser(key_path), timeout_s=timeout_s,
                                  allow_motion=False)
        if telemetry is None:
            from openmbot.mavlink_telemetry import MavlinkTelemetry
            telemetry = MavlinkTelemetry(host)
        self._robot = robot
        self._telemetry = telemetry
        self._telemetry.start()
        self.diagnostics = LinkDiagnostics(self._robot, host=host)
        self.diagnostics.note_connected()

    def sample(self, dt_s: float):
        started = time.monotonic()
        sample = self._robot.read_sensors()
        self.diagnostics.note_request(started, time.monotonic(), sample)
        return sample

    def extras(self) -> dict:
        tel = self._telemetry.snapshot()
        try:
            flags = self._robot.status_flags()
        except Exception:
            flags = {}
        return {"/imu/attitude": imu_attitude_payload(tel), "/estimate": estimate_payload(tel),
                "/status": status_payload(tel, flags)}

    def close(self):
        for closer in (self._telemetry.stop, self._robot.close):
            try:
                closer()
            except Exception:
                pass


def open_source(protocol: str, host: str, key_path: str):
    """The real-robot source for --protocol: MAVLink (default, with the extra topics) or the Link fallback."""
    if protocol == "mavlink":
        return MavlinkSource(host, key_path)
    if protocol == "link":
        return LinkSource(host, key_path)
    raise ValueError(f"unknown protocol {protocol!r}")


# --------------------------------------------------------------------------
# Foxglove sinks (all foxglove imports live here; helpers above stay testable)
# --------------------------------------------------------------------------

class _Sink:
    """Publishes dict-shaped messages to one foxglove handle (server or MCAP).

    Message classes are resolved from foxglove.messages by the "_type" hints in
    the dict specs. Field names and the advertise/publish call shapes follow the
    installed foxglove-sdk; small fallbacks cover SDK versions that name the
    entry points or timestamp types differently.
    """

    def __init__(self, handle, messages_module):
        self._handle = handle
        self._messages = messages_module
        self._channels = {}
        self._json_channels = {}

    def _lookup(self, name: str):
        candidates = [name]
        if name in ("Vector3", "Point", "Quaternion"):
            geometry = getattr(self._messages, "geometry", None)
            if geometry is not None:
                candidates.append(getattr(geometry, name, None))
        for candidate in candidates:
            if isinstance(candidate, str):
                candidate = getattr(self._messages, candidate, None)
            if candidate is not None:
                return candidate
        raise AttributeError(f"foxglove.messages lacks message type {name!r}")

    def _stamp(self, timestamp_ns: int):
        """Timestamp values as accepted by the installed SDK (Time or int ns)."""
        time_cls = getattr(self._messages, "Timestamp", None) or getattr(self._messages, "Time", None)
        if time_cls is None or not isinstance(timestamp_ns, int):
            return timestamp_ns
        try:
            return time_cls(timestamp_ns // 1_000_000_000, timestamp_ns % 1_000_000_000)
        except TypeError:
            return timestamp_ns

    _FIELD_TYPES = {"translation": "Vector3", "position": "Vector3", "orientation": "Quaternion",
                    "rotation": "Quaternion", "pose": "Pose", "size": "Vector3", "scale": "Vector3",
                    "color": "Color"}

    def _typed(self, key, value):
        if isinstance(value, dict) and "_type" not in value and key in self._FIELD_TYPES:
            return dict(value, _type=self._FIELD_TYPES[key])
        return value

    def _resolve(self, spec):
        """Recursively build a foxglove message from a dict spec."""
        if isinstance(spec, list):
            return [self._resolve(item) for item in spec]
        if not isinstance(spec, dict):
            return spec
        if "_type" not in spec:
            return {k: self._resolve(self._typed(k, v)) for k, v in spec.items()}
        cls = self._lookup(spec["_type"])
        kwargs = {}
        for key, value in spec.items():
            if key == "_type":
                continue
            kwargs[key] = self._stamp(value) if key == "timestamp" else self._resolve(self._typed(key, value))
        try:
            return cls(**kwargs)
        except TypeError:
            # Older SDKs may type fields differently; drop optional stamps once.
            optional = {k: v for k, v in kwargs.items()
                        if k in ("timestamp", "lifetime", "frame_locked")}
            if not optional:
                raise
            return cls(**{k: v for k, v in kwargs.items() if k not in optional})

    def _channel(self, topic: str, message):
        channel = self._channels.get(topic)
        if channel is None:
            advertise = getattr(self._handle, "advertise_topic", None) \
                or getattr(self._handle, "advertise_channel")
            try:
                channel = advertise(topic, type(message))
            except TypeError:
                channel = advertise(topic, f"foxglove/{type(message).__name__}", type(message))
            self._channels[topic] = channel
        return channel

    def _publish_message(self, topic: str, message):
        # foxglove.log routes to every active sink (WebSocket server and MCAP writer).
        import foxglove
        foxglove.log(topic, message)

    def publish(self, topic: str, spec: dict):
        self._publish_message(topic, self._resolve(spec))

    def publish_json(self, topic: str, payload) -> bool:
        """Publish a dict; the SDK sends it as a JSON channel."""
        import foxglove
        channel = self._json_channels.get(topic)
        if channel is None:
            # A named schema makes the topic selectable in Raw Messages panels (schema-less
            # JSON channels get a generated name that those panels ignore).
            try:
                schema = foxglove.Schema(name="openmbot" + topic.replace("/", "."), encoding="jsonschema",
                                         data=b'{"type":"object"}')
                channel = foxglove.Channel(topic, message_encoding="json", schema=schema)
            except Exception:
                channel = False
            self._json_channels[topic] = channel
        if channel:
            channel.log(payload)
        else:
            foxglove.log(topic, payload)
        return True

    def close(self):
        close = getattr(self._handle, "close", None)
        if close is not None:
            close()


def open_sinks(port: int | None = None, record: str | None = None) -> list:
    """Start the live Foxglove WebSocket server and optionally an MCAP recorder."""
    try:
        import foxglove
        import foxglove.messages as messages
    except ImportError as exc:  # pragma: no cover - environment guard
        raise SystemExit(
            "foxglove-sdk is required for the dashboard: python3 -m pip install foxglove-sdk"
        ) from exc
    sinks = []
    if record:
        sinks.append(_Sink(foxglove.open_mcap(record), messages))
    if port is not None:
        sinks.append(_Sink(foxglove.start_server(port=port, server_listener=_model_listener()), messages))
    if not sinks:
        raise SystemExit("Nothing to publish to: pass --port and/or --record")
    return sinks


# --------------------------------------------------------------------------
# Connection diagnostics topics
# --------------------------------------------------------------------------

def diagnostics_summary(snap: dict) -> dict:
    """The plain-JSON /diagnostics payload (once per second, no robot traffic)."""
    return {
        "state": snap.get("state"),
        "rtt_ms": snap.get("rtt_ms"),
        "sample_age_ms": snap.get("sample_age_ms"),
        "battery_percent": snap.get("battery_percent"),
        "uptime_s": snap.get("uptime_s"),
        "reconnects": snap.get("reconnects"),
        "last_error": snap.get("last_error"),
    }


def imu_attitude_payload(tel: dict):
    """/imu/attitude: MAVLink ATTITUDE in the pose's counter-clockwise convention (yaw is IMU yaw)."""
    if tel.get("tilt") is None:
        return None
    roll, pitch = tel["tilt"]
    yaw = tel.get("imu_yaw")
    return {"roll_rad": roll, "pitch_rad": pitch, "yaw_rad": yaw,
            "roll_deg": math.degrees(roll), "pitch_deg": math.degrees(pitch),
            "yaw_deg": None if yaw is None else math.degrees(yaw),
            "yaw_gyro_rad": tel.get("yaw_gyro")}


def estimate_payload(tel: dict):
    """/estimate: the robot's own fused pose estimate (MAVLink ODOMETRY), x/y in m, yaw counter-clockwise."""
    pose = tel.get("pose")
    if pose is None:
        return None
    return {"x_m": pose["x"], "y_m": pose["y"], "yaw_rad": pose["yaw"], "yaw_deg": math.degrees(pose["yaw"]),
            "source": tel.get("pose_source")}


def status_payload(tel: dict, flags: dict):
    """/status: battery voltage, motion stop reason, quad colour raw bytes and the session flags."""
    return {"battery_v": tel.get("battery_v"), "stop_reason": tel.get("stop_reason"),
            "stop_code": tel.get("stop_code"), "colors_raw": tel.get("colors_raw"),
            "armed": flags.get("armed"), "owner": flags.get("owner")}


def publish_log(sinks, message: str, timestamp_ns: int):
    """One /log line about a connection transition: a foxglove Log message when the
    installed SDK supports it, plain JSON otherwise (foxglove-sdk may be absent)."""
    spec = {"_type": "Log", "level": 2, "message": message,
            "name": "openmbot.diagnostics", "timestamp": timestamp_ns}
    for sink in sinks:
        try:
            sink.publish("/log", spec)
        except Exception:
            sink.publish_json("/log", {k: v for k, v in spec.items() if k != "_type"})


# --------------------------------------------------------------------------
# Dashboard loop
# --------------------------------------------------------------------------

def run_dashboard(source, sinks, rate_hz: float, duration_s: float | None = None):
    """Sample the robot at rate_hz and publish every topic until stopped."""
    if rate_hz <= 0:
        raise ValueError("Rate must be positive")
    period_s = 1.0 / rate_hz
    odom = DiffDriveOdometry()
    path = PathRing(PATH_CAPACITY)
    description = None
    previous = None  # (t_monotonic, left_rad, right_rad)
    scene_ok = True
    model_ok = True
    stop_at = None if duration_s is None else time.monotonic() + duration_s
    tick_count = 0
    diag = getattr(source, "diagnostics", None)
    prev_diag_state = None
    last_diag_publish = None
    while True:
        tick_started = time.monotonic()
        sample = source.sample(period_s)
        timestamp_ns = time.time_ns()
        if getattr(sample, "clock_domain", None) == "device_synced":
            # Device acquisition time (docs/TIMING.md): age of the sample on the host monotonic clock.
            age_s = time.monotonic() - sample.timestamp_s
            if 0.0 <= age_s < 1.0:
                timestamp_ns -= int(age_s * 1e9)
        left, right = sample.left_encoder_rad, sample.right_encoder_rad
        if left is not None and right is not None:
            x, y, yaw = odom.update(left, right, tick_started)
        else:
            x, y, yaw = odom.x, odom.y, odom.yaw

        left_rpm = right_rpm = 0.0
        if previous is not None:
            dt = tick_started - previous[0]
            if left is not None and previous[1] is not None:
                left_rpm = wheel_rpm(left - previous[1], dt)
            if right is not None and previous[2] is not None:
                right_rpm = wheel_rpm(right - previous[2], dt)
        previous = (tick_started, left, right)

        path.append(pose_dict(x, y, yaw))
        wheels_json = {"left_rad": left, "right_rad": right,
                       "left_rpm": left_rpm, "right_rpm": right_rpm}
        range_json = {"range_m": sample.range_m}

        send_model = _MODEL_WANTED.is_set() or tick_count % max(1, int(MODEL_REFRESH_S / period_s)) == 0
        _MODEL_WANTED.clear()
        for sink in sinks:
            sink.publish("/tf", {"_type": "FrameTransforms", "transforms": build_tf(
                x, y, yaw, left, right, timestamp_ns)})
            sink.publish("/odom", odom_message(x, y, yaw, timestamp_ns))
            sink.publish("/path", {"_type": "PosesInFrame", "timestamp": timestamp_ns,
                                   "frame_id": "odom", "poses": path.poses()})
            if not sink.publish_json("/wheels", wheels_json):
                print("warning: no JSON channel support for /wheels", flush=True)
            if not sink.publish_json("/range", range_json):
                print("warning: no JSON channel support for /range", flush=True)
            if scene_ok and sample.range_m is not None:
                try:
                    sink.publish("/scene", sonar_scene(sample.range_m, timestamp_ns))
                except Exception as exc:
                    scene_ok = False
                    print(f"warning: sonar scene unavailable ({exc})", flush=True)
            # Re-sent every ~2 s so viewers that connect later still load the robot model.
            # {"data": ...} matches std_msgs/String, which the Lichtblick/Foxglove URDF layer reads.
            if description is None or tick_count % max(1, int(2.0 / period_s)) == 0:
                # Primitive URDF: package:// mesh URIs would not resolve in a viewer.
                description = description or load_robot_description(SIMPLE_URDF_PATH)
                sink.publish_json("/robot_description", {"data": description})
            if model_ok and send_model:
                try:
                    sink.publish("/robot_model", robot_model_scene(timestamp_ns))
                except Exception as exc:
                    model_ok = False
                    print(f"warning: robot model scene unavailable ({exc})", flush=True)
            sink.publish_json("/speed", {"linear_mps": odom.linear, "angular_rps": odom.angular,
                                         "linear_kmh": odom.linear * 3.6,
                                         "yaw_deg": math.degrees(yaw), "x_m": x, "y_m": y})

        extras = getattr(source, "extras", None)
        if extras is not None:
            for topic, payload in extras().items():
                if payload is None:
                    continue
                for sink in sinks:
                    sink.publish_json(topic, payload)

        if diag is not None:
            snap = diag.snapshot()
            if prev_diag_state is not None and snap["state"] != prev_diag_state:
                publish_log(sinks, f"link {prev_diag_state} -> {snap['state']}"
                           + (f": {snap['last_error']}" if snap.get("last_error") else ""),
                           timestamp_ns)
            prev_diag_state = snap["state"]
            now = time.monotonic()
            if last_diag_publish is None or now - last_diag_publish >= 1.0:
                for sink in sinks:
                    sink.publish_json("/diagnostics", diagnostics_summary(snap))
                last_diag_publish = now

        tick_count += 1
        remaining = period_s - (time.monotonic() - tick_started)
        if remaining > 0:
            time.sleep(remaining)
        if stop_at is not None and time.monotonic() >= stop_at:
            break


def serve_robot_model(port: int):
    """Serve the URDF (/mbot2.urdf), meshes (/meshes/*.glb|dae) and /frames.json with CORS.

    The URDF's package://openmbot_ros/meshes/ URIs are rewritten to this server's mesh URL so
    URDF layers that cannot resolve ROS packages (Lichtblick) can fetch them.
    """
    import http.server
    import threading

    urdf = load_robot_description()
    holder = {}

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, ctype=None, body=b""):
            self.send_response(code)
            if ctype:
                self.send_header("Content-Type", ctype)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_OPTIONS(self):
            self._send(204)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in ("/mbot2.urdf", "/robot_description"):
                base = f"http://127.0.0.1:{holder['server'].server_address[1]}/meshes/"
                text = urdf.replace("package://openmbot_ros/meshes/", base)
                self._send(200, "application/xml", text.encode())
            elif path == "/frames.json":
                self._send(200, "application/json", FRAMES_PATH.read_bytes())
            elif path.startswith("/meshes/") and path.count("/") == 2 \
                    and path.rsplit(".", 1)[-1] in ("glb", "dae"):
                mesh = MESH_DIR / path.rsplit("/", 1)[1]
                if mesh.is_file():
                    self._send(200, MESH_TYPES[mesh.suffix], mesh.read_bytes())
                else:
                    self._send(404)
            else:
                self._send(404)

    server = http.server.ThreadingHTTPServer(("127.0.0.1", port), Handler)
    holder["server"] = server
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--sim", action="store_true",
                      help="use the simulated robot (drives a slow circle)")
    mode.add_argument("--host", help="real robot host, read-only")
    parser.add_argument("--protocol", choices=("mavlink", "link"), default="mavlink",
                        help="robot protocol for --host: MAVLink 2 (default, adds /imu/attitude, /estimate, "
                             "/status) or the Link TCP fallback")
    parser.add_argument("--key", default="~/.config/openmbot/link.key",
                        help="32-byte Link key file for --host (MAVLink signing key is derived from it)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT,
                        help=f"Foxglove WebSocket port (default {DEFAULT_PORT})")
    parser.add_argument("--record", metavar="OUT.MCAP",
                        help="also record the stream to an MCAP file")
    parser.add_argument("--model-port", type=int, default=8766,
                        help="HTTP port serving the robot URDF for the 3D panel (0 = off)")
    parser.add_argument("--rate", type=float, default=DEFAULT_RATE_HZ,
                        help=f"sample/publish rate in Hz (default {DEFAULT_RATE_HZ:g})")
    parser.add_argument("--duration", type=float, default=None,
                        help=argparse.SUPPRESS)  # bounded run, used by tests
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)

    if args.sim:
        source = SimSource()
    else:
        source = open_source(args.protocol, args.host, args.key)

    sinks = open_sinks(port=args.port, record=args.record)
    model_server = serve_robot_model(args.model_port) if args.model_port else None
    if model_server:
        print(f"robot model: http://localhost:{args.model_port}/mbot2.urdf", flush=True)
    print(f"OpenMBot dashboard (read-only): open ws://localhost:{args.port} "
          "in Lichtblick or Foxglove; Ctrl-C to stop", flush=True)
    try:
        run_dashboard(source, sinks, args.rate, duration_s=args.duration)
    except KeyboardInterrupt:
        pass
    finally:
        for sink in sinks:
            sink.close()
        if model_server:
            model_server.shutdown()
        source.close()
    print("dashboard stopped", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())