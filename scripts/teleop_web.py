#!/usr/bin/env python3
"""Browser teleop for a native OpenMBot robot over Wi-Fi.

    python scripts/teleop_web.py            # then open http://127.0.0.1:8080
    python scripts/teleop_web.py --fake     # UI only, no robot
    python scripts/teleop_web.py --listen 0.0.0.0:8080   # phones on the same Wi-Fi

Hold arrow keys / WASD or the on-screen pad (mouse or touch) to drive; release to stop. A browser
gamepad (left stick drive, right stick turn, RT full speed, B stop) and a touch joystick on narrow
screens work too. Commands are analog floats in [-1, 1]; the browser resends them every 50 ms, and
if it stops (tab hidden, page closed, network gap) the robot stops within 0.3 s. The robot's own
300 ms lease stops it if this server dies. Listening outside loopback requires an access token
(`?token=...` in the page URL, X-Teleop-Token header or token field on /cmd).
"""
import argparse
import hashlib
import ipaddress
import collections
import json
import math
import os
import re
import secrets
import socket
import ssl
import string
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT)]
import teleop as T  # noqa: E402
from openmbot.diagnostics import LinkDiagnostics  # noqa: E402
from openmbot.floor_patterns import FloorPatterns  # noqa: E402
from openmbot.mapping import Calibration  # noqa: E402
from openmbot.sensors import SensorSample  # noqa: E402
from openmbot.sim_arena import TRACK, ArenaRobot  # noqa: E402

_CAL = Calibration(gyro_weight=0.95)
from openmbot.model import mbot2_spec  # noqa: E402
SONAR_LINK_XY = tuple(mbot2_spec.FRAME["sonar_link"].xyz[:2])   # base_link -> sonar_link, single source
SONAR_LINK_Z = mbot2_spec.FRAME["sonar_link"].xyz[2]

DEADMAN_S = 0.3
CONTROLLER_TIMEOUT_S = 0.75
MODE_HOLD_S = 0.6  # a held joystick must not drive the new backend right after a switch
TOKEN_CHARS = string.ascii_letters + string.digits
LOOPBACK = ("127.0.0.1", "localhost", "::1")

STATIC = ROOT / "scripts" / "web_static"
MESHES = ROOT / "ros" / "openmbot_ros" / "meshes"
PAGE = (STATIC / "index.html").read_text(encoding="utf-8")


def _power_view(power):
    """The few power-state fields the web pill needs (docs/POWER.md "Power state"); None without the model."""
    if not power:
        return None
    keys = ("operating_state", "supply", "chassis", "usb", "battery_level", "battery_v", "battery_percent",
            "charging", "chassis_off", "chassis_conflict", "motion_block", "confidence", "conflicts", "usb_link_age_s")
    return {k: power.get(k) for k in keys}


class AnalogTeleop(T.Teleop):
    """Teleop with an analog override from the browser: analog = (forward, turn, deadline).

    target() returns the proportionally scaled analog values while now < deadline, otherwise the
    held-key logic of Teleop (so keyboard behaviour and the 300 ms deadman are unchanged).
    """

    def __init__(self, robot, diagnostics=None):
        super().__init__(robot)
        self.diagnostics = diagnostics if diagnostics is not None else LinkDiagnostics(
            None if isinstance(robot, FakeRobot) else robot)
        self.analog = None  # (forward, turn, deadline) with forward/turn in [-1, 1]
        self.hold_until = 0.0  # commands are ignored briefly after a mode switch
        self.trace = None      # optional callable(kind, **fields): DebugLog.log
        self._control_lock = threading.Lock()
        self._require_neutral = False
        self.controller = None
        self.controller_until = 0.0

    def step(self, start):
        # A control tick must finish on the same connection it used when selecting the command.
        with self._control_lock:
            super().step(start)

    def target(self, now):
        with self.lock:
            analog = self.analog
            if analog is not None and analog[2] > now:
                forward, turn, _ = analog
                return forward * self.speed, turn * self.turn
        return super().target(now)

    def halt(self):
        with self.lock:
            self.analog = None
        super().halt()

    def switch_mode(self, mode):
        """Stop, drop the lease/deadman state, then route commands to the other backend."""
        with self._control_lock:
            self.halt()
            self.robot.set_mode(mode)
            self._reset_controls()

    def connect_address(self, address):
        with self._control_lock:
            self.halt()
            self.robot.connect_address(address)
            self._reset_controls(require_neutral=True)

    def _reset_controls(self, require_neutral=False):
        self.halt()
        with self.lock:
            self.armed = False
            self.refusals = 0
            self.sample = None
            self.error = ""
            self.status = "STOPPED"
            self.hold_until = time.monotonic() + MODE_HOLD_S
            self._require_neutral |= require_neutral


class FakeRobot:
    def arm(self): pass
    def stop(self): pass
    def command_velocity(self, linear, angular, duration): pass
    def read_sensors(self): return None
    def close(self): pass


class SimBackend:
    """The simulator as a teleop robot: openmbot.sim_arena.ArenaRobot stepped with wall time."""

    def __init__(self, arena=None):
        self.arena = arena if arena is not None else ArenaRobot()
        self._lock = threading.RLock()
        self.events = collections.deque(maxlen=8192)   # per-sensor samples, each with its own device time

    def _pump(self):
        """Advance the sim to wall time, queueing the sensor samples that fell due on the way."""
        self.events.extend(self.arena.sync_events())

    def drain_events(self):
        """All sensor samples since the last call (not just the latest), in device-time order."""
        with self._lock:
            self._pump()
            out = list(self.events)
            self.events.clear()
            return out

    def arm(self): pass

    def stop(self):
        with self._lock:
            self._pump()
            self.arena.stop()

    def command_velocity(self, linear, angular, duration):
        with self._lock:
            self._pump()
            self.arena.command_velocity(linear, angular, duration)

    def read_sensors(self):
        with self._lock:
            self._pump()
            s = self.arena.read_sensors()
        stamp = int(s.timestamp_s * 1e6)
        return SensorSample(s.left_encoder_rad, s.right_encoder_rad, s.range_m, time.monotonic(),
                            "host_receipt", device_time_us=stamp, range_device_time_us=stamp)

    def reset_sim(self):
        self.reset()

    def reset(self):
        with self._lock:
            self.arena.reset()

    def close(self): pass

    def telemetry(self):
        with self._lock:
            a = self.arena
            x, y, yaw = a.pose
            room = a._room
            return {
                "colors": a.colors(), "imu_yaw": round(a.imu_yaw, 4), "tilt": a.tilt(),
                "pose": {"x": round(x, 4), "y": round(y, 4), "yaw": round(yaw, 4)}, "pose_t_us": int(round(a._time * 1e6)),
                "arena": {"room": [room.min_x_m, room.max_x_m, room.min_y_m, room.max_y_m],
                          "boxes": [[b.x_m, b.y_m, b.half_x_m, b.half_y_m] for b in a.boxes],
                          "track": list(TRACK)},
            }


class SimDiagnostics(LinkDiagnostics):
    """State "sim" with the simulated battery."""

    def __init__(self, backend):
        super().__init__(None)
        self._backend = backend

    def snapshot(self):
        d = super().snapshot()
        d["battery_percent"] = round(self._backend.arena.battery_percent)
        d["host"] = "simulator"
        return d


class ModeRobot:
    """Both backends in one process; commands go only to the active one.

    set_mode() stops the old backend first. Real is connected lazily on its first call and a failed
    connect stays a link error: there is never a silent fallback to the simulator.
    """

    MODES = ("sim", "real")

    def __init__(self, sim, real, mode="sim", real_factory=None):
        if mode not in self.MODES:
            raise ValueError(f"unknown mode {mode!r}")
        self.sim, self.real, self.mode = sim, real, mode
        self._real_factory = real_factory
        self.generation = 0
        self._lock = threading.RLock()

    @property
    def robot_address(self):
        return getattr(self.real, "address", None) if self._real_factory is not None else None

    def _active(self):
        return self.sim if self.mode == "sim" else self.real

    def arm(self):
        with self._lock:
            return self._active().arm()

    def stop(self):
        with self._lock:
            return self._active().stop()

    def command_velocity(self, *args):
        with self._lock:
            return self._active().command_velocity(*args)

    def read_sensors(self):
        with self._lock:
            return self._active().read_sensors()

    def drain_events(self):
        """Sim: every sensor sample since the last call; real: none (its samples arrive via read_sensors)."""
        return self.sim.drain_events() if self.mode == "sim" else []

    def set_mode(self, mode):
        if mode not in self.MODES:
            raise ValueError(f"unknown mode {mode!r}")
        with self._lock:
            if mode == self.mode:
                return
            old = self._active()
            try:
                getattr(old, "stop_if_connected", old.stop)()
            except Exception:
                pass
            if self.mode == "real":
                old.close()  # free the single Link client slot
                cancel_wake = getattr(old, "cancel_wake", None)
                if cancel_wake is not None:
                    cancel_wake()
            self.mode = mode

    def telemetry(self):
        # Both backends take their own snapshot lock. Never hold up the viewer for a radio ACK.
        return self._active().telemetry()

    def connect_address(self, address):
        """Stop the previous session and give the new host a clean connection and telemetry reader."""
        with self._lock:
            replacement = self._real_factory(address)
            if self.mode == "real":
                self.set_mode("sim")
            else:
                self.real.close()
            self.real = replacement
            self.generation += 1
            self.set_mode("real")

    def note_browser_activity(self):
        if self.mode == "real":
            note = getattr(self.real, "note_browser_activity", None)
            if note is not None:
                note()

    def request_wake(self):
        return self.mode == "real" and getattr(self.real, "request_wake", lambda: False)()

    def wake_status(self):
        return getattr(self.real, "wake_status", lambda: None)() if self.mode == "real" else None

    def power_notice(self):
        return getattr(self.real, "power_notice", lambda: None)() if self.mode == "real" else None

    def set_park_sound(self, enabled):
        return self.mode == "real" and self.real.set_park_sound(enabled)

    def slam_peer(self):
        return getattr(self.real, "slam_peer", lambda: None)() if self.mode == "real" else None

    def reset_sim(self):
        with self._lock:
            self.sim.reset()

    def close(self):
        for backend in (self.sim, self.real):
            try:
                backend.close()
            except Exception:
                pass


class ModeDiagnostics:
    """Diagnostics of the active backend (sim and real keep separate link state)."""

    def __init__(self, mode_robot, sim_diag, real_diag):
        self._robot, self._diag = mode_robot, {"sim": sim_diag, "real": real_diag}

    def __getattr__(self, name):
        mode = self._robot.mode
        diag = getattr(self._robot.real, "diagnostics", None) if mode == "real" else None
        return getattr(diag or self._diag[mode], name)


class ReconnectingRobot:
    """Reconnects after the robot drops the session (another client took over, reboot, Wi-Fi gap).

    A reconnect never re-arms by itself: Teleop re-arms only while a key is held.
    """

    WAKE_WAIT_S = 90.0

    def __init__(self, connect, diagnostics=None, mavlink=None):
        self._connect = connect
        self.mavlink = mavlink  # optional openmbot.mavlink_telemetry.MavlinkTelemetry (started on connect)
        self._robot = None
        self._retry_at = 0.0
        self.diagnostics = diagnostics  # optional LinkDiagnostics; may be set after construction
        self.debug = None               # optional callable(kind, **fields): DebugLog.log, handed to each new session
        self._wake_requested = None
        self._wake_confirmed = None
        self._wake_sent = None
        self._last_power_notice = None

    def _get(self):
        if self._robot is None:
            if time.monotonic() < self._retry_at:
                raise ConnectionError("reconnecting to robot")
            self._retry_at = time.monotonic() + 1.0
            self._robot = self._connect()
            self._last_power_notice = None
            if self.debug is not None:
                if hasattr(self._robot, "debug"):
                    self._robot.debug = self.debug
                if self.mavlink is not None:
                    self.mavlink.debug = self.debug
                info = self.source_info()
                if info and info.get("checkin"):
                    self.debug("robot_checkin", text=info["checkin"])
            if self.mavlink is not None:
                if hasattr(self._robot, "on_datagram"):   # MavlinkRobot: one UDP endpoint, telemetry rides on its receiver
                    self._robot.on_datagram = self.mavlink.feed
                else:
                    self.mavlink.start()
            if self.diagnostics is not None:
                self.diagnostics.note_connected()
        return self._robot

    def _call(self, name, *args):
        try:
            robot = self._get()
            if name == "read_sensors":
                self._service_wake(robot)
                if hasattr(robot, "read_cached_sensors"):
                    return robot.read_cached_sensors()
            return getattr(robot, name)(*args)
        except (ConnectionError, OSError, TimeoutError) as error:
            if self.diagnostics is not None:
                self.diagnostics.note_error(f"{type(error).__name__}: {error}")
            self.close()
            raise

    def arm(self): return self._call("arm")
    def stop(self): return self._call("stop")
    def command_velocity(self, *args): return self._call("command_velocity", *args)

    def stop_if_connected(self):
        if self._robot is not None:
            self.stop()

    def read_sensors(self):
        start = time.monotonic()
        sample = self._call("read_sensors")
        if self.diagnostics is not None:
            self.diagnostics.note_request(start, time.monotonic(), sample)
        return sample

    # Link status for diagnostics: delegate to the session's LinkClient when up.
    def status(self):
        client = getattr(self._robot, "_client", None) if self._robot is not None else None
        return client.status() if client is not None else None

    def source_info(self):
        info = getattr(self._robot, "source_info", None) if self._robot is not None else None
        return info() if info is not None else None

    def battery_state(self):
        client = getattr(self._robot, "_client", None) if self._robot is not None else None
        if client is not None:
            return client.battery_state()
        return self.mavlink.battery_snapshot() if self.mavlink is not None else None

    def telemetry(self):
        """MAVLink-sourced fields of the real robot; {} until streams arrive or without pymavlink."""
        return self.mavlink.snapshot() if self.mavlink is not None else {}

    def note_browser_activity(self):
        # Snapshot the open session. Browser presence does not start a connection or wait for an ACK.
        note = getattr(self._robot, "note_browser_activity", None)
        if note is not None:
            note()

    def request_wake(self):
        if getattr(self, "protocol", None) != "mavlink":
            return False
        self._wake_requested = time.monotonic()
        return True

    def cancel_wake(self):
        self._wake_requested = self._wake_sent = None

    def wake_status(self):
        requested = self._wake_requested
        if requested is None:
            return None
        if self._wake_confirmed == requested:
            return "awake"
        return "waiting" if time.monotonic() - requested < self.WAKE_WAIT_S else "timeout"

    def power_notice(self):
        info = self.source_info()
        return info.get("power_notice") if info is not None else self._last_power_notice

    def _service_wake(self, robot):
        requested = self._wake_requested
        if requested is None or requested == self._wake_confirmed or time.monotonic() - requested >= self.WAKE_WAIT_S:
            return
        if robot.wake_acknowledged_since(requested):
            self._wake_confirmed = requested
            return
        sent = (requested, robot)
        robot.note_browser_activity(wake_now=self._wake_sent != sent)
        self._wake_sent = sent

    def slam_peer(self):
        peer = self._robot
        return peer if hasattr(peer, "slam_snapshot") else None

    def set_park_sound(self, enabled):
        # This runs on the separate audio HTTP request. Reuse the current radio session.
        set_sound = getattr(self._robot, "set_park_sound", None)
        return set_sound is not None and set_sound(enabled)

    def close(self):
        self._last_power_notice = self.power_notice()
        if self.mavlink is not None:
            self.mavlink.stop()          # no-op when it never opened its own socket
        robot, self._robot = self._robot, None
        if robot is not None:
            try:
                robot.close()
            except Exception:
                pass


def make_real_robot(host, protocol="mavlink", key=None, port=None, connect=None, *, mirror=None):
    """Real backend: commands, deadman and telemetry over one protocol. With MAVLink the telemetry reader
    is fed from the robot's own receiver (one UDP endpoint per process); with the Link it opens its own."""
    from openmbot.mavlink_telemetry import MavlinkTelemetry
    from openmbot.robot_factory import connect_robot
    connect = connect or connect_robot
    telemetry = MavlinkTelemetry(host, port, mirror=mirror) if protocol == "mavlink" and port else MavlinkTelemetry(host, mirror=mirror)
    robot = ReconnectingRobot(lambda: connect(host, protocol, key=key, timeout_s=3.0, port=port), mavlink=telemetry)
    robot.protocol = protocol
    robot.address = host
    return robot


def clamp_axis(value):
    """Command axis to a finite float in [-1, 1]; anything unusable becomes 0."""
    try:
        value = float(value)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(value):
        return 0.0
    return max(-1.0, min(1.0, value))


MIME = {".js": "text/javascript; charset=utf-8", ".mjs": "text/javascript; charset=utf-8",
        ".wasm": "application/wasm", ".gif": "image/gif", ".cur": "image/x-icon", ".json": "application/json", ".png": "image/png", ".glb": "model/gltf-binary",
        ".svg": "image/svg+xml", ".webmanifest": "application/manifest+json", ".html": "text/html; charset=utf-8",
        "": "text/plain; charset=utf-8"}
SAFE_PATH = re.compile(r"^[A-Za-z0-9_][A-Za-z0-9_.\-]*(/[A-Za-z0-9_][A-Za-z0-9_.\-]*)*$")
API_PATHS = ("/cmd", "/state", "/telemetry", "/mode", "/map", "/sim")  # live data: never cached


def static_file(root, rel):
    """Resolve rel below root; None unless it is a plain existing file (no traversal)."""
    if not SAFE_PATH.match(rel):
        return None
    path = (root / rel).resolve()
    if root.resolve() not in path.parents or not path.is_file():
        return None
    return path


def assets_version():
    """Hash of the shipped static files: the service worker cache name changes with them."""
    digest = hashlib.sha256()
    for path in sorted(STATIC.rglob("*")):
        if path.is_file():
            digest.update(path.relative_to(STATIC).as_posix().encode())
            digest.update(path.read_bytes())
    digest.update(PAGE.encode())
    return digest.hexdigest()[:12]


def manifest(start_url="/"):
    icon = lambda name, size, purpose="any": {"src": f"/static/icons/{name}", "sizes": f"{size}x{size}",
                                               "type": "image/png", "purpose": purpose}
    return {
        "name": "OpenMBot Drive", "short_name": "OpenMBot", "start_url": start_url, "scope": "/",
        "display": "standalone", "orientation": "any", "background_color": "#0b0f14",
        "theme_color": "#0b0f14", "description": "Drive an OpenMBot robot or its simulator.",
        "icons": [icon("icon-192.png", 192), icon("icon-512.png", 512),
                  icon("icon-maskable-512.png", 512, "maskable")],
    }


def robot_frames():
    """Frame tree (joint origins, kinds, metadata) from the one robot spec."""
    from openmbot.frames import frames_from_spec
    return frames_from_spec()


class TelemetryHub:
    """Builds the telemetry payload (same keys for sim and real) at the sample rate of the teleop loop.

    One loop owns the robot connection (Teleop); the hub only reads teleop.sample, so no second
    Link client and no extra robot traffic. Fields the backend does not provide are None.
    """

    MAP_PERIOD_S = 0.10

    def __init__(self, teleop, sonar_offset=None, rate_hz=60.0, calibration=None, quad_palette=None,
                 slam_preview=False, debug=None):
        from openmbot.slam_view import SlamView
        from openmbot.sparse_map import PoseTrack, SparseMap
        from openmbot.telemetry import HandlingPreview, LiftDetector, PoseSelector, TiltFilter, WheelOdometry, YawUnwrapper
        self.teleop, self.rate_s = teleop, 1.0 / rate_hz
        self.calibration = calibration or _CAL
        self.quad_palette = quad_palette or {}
        cal = self.calibration
        self.sonar_offset = SONAR_LINK_XY if sonar_offset is None else sonar_offset   # base_link -> sonar_link
        self.track = PoseTrack()
        wheel_scales = {"left_scale": cal.left_encoder_scale, "right_scale": cal.right_encoder_scale}
        self.odom = WheelOdometry(cal.wheel_radius_m, cal.wheel_track_m, **wheel_scales)
        self.fused = WheelOdometry(cal.wheel_radius_m, cal.wheel_track_m, **wheel_scales,
                                   gyro_weight=cal.gyro_weight, gyro_scale=cal.gyro_scale, gyro_bias_rps=cal.gyro_bias_rps)
        self.selector, self.lift, self.imu_yaw = PoseSelector(), LiftDetector(), YawUnwrapper()
        self.tilt = TiltFilter()
        self.handling_preview = HandlingPreview()
        self.map = SparseMap()
        self.floor = FloorPatterns()
        self._floor_lock = threading.Lock()
        self._floor_signature = self._floor_pending = None
        self.debug = debug         # optional DebugLog: telemetry snapshots at 5 Hz
        self.slam = None
        self.device_slam = SlamView()
        self._slam_peer = None
        self._slam_overlay = None
        self._slam_event = None
        if slam_preview:
            from openmbot.slam_live import LiveSlam, real_filter
            self.slam = LiveSlam(lambda: real_filter(cal, self.sonar_offset), debug)
        self._debug_t = 0.0
        self._track_t = None
        self._echo_t = None
        self._imu_alignment = None
        self._orientation_offset = 0.0
        self.mirror = None
        self._sim_stream, self._decay_t = False, 0.0
        try:
            from openmbot.robot_mirror import Mirror
            self.mirror = Mirror()
        except Exception:  # the robot display code needs the repo's scripts; telemetry works without it
            pass
        self.cv = threading.Condition()
        self.seq, self.payload, self.mode, self.generation = 0, b"", None, 0
        self._last_sample, self._map_t, self._rates, self._screen_sent = None, 0.0, [], 0
        self._floor_sent = None
        self._last_pose_us = None
        self._map_stats = self.map.stats()
        self.running = True

    def reset(self):
        self.odom.reset()
        self.fused.reset()
        self.selector.reset()
        self.lift.reset()
        self.imu_yaw = type(self.imu_yaw)()
        self._track_t = None
        self._echo_t = None
        self._imu_alignment = None
        self._orientation_offset = 0.0
        self.clear_map()
        self.track = type(self.track)()
        self.tilt = type(self.tilt)()
        self.handling_preview.reset()
        self._last_sample = None
        self._last_pose_us = None
        self._slam_peer = None
        self.device_slam = type(self.device_slam)()

    def clear_map(self):
        self.map.clear()
        self._map_stats = self.map.stats()
        self._clear_floor()
        if self.slam is not None:
            self.slam.reset()

    def _clear_floor(self):
        with self._floor_lock:
            self.floor.clear()
            self._floor_signature = self._floor_pending = None

    def step(self):
        from openmbot.telemetry import range_to_m
        robot = self.teleop.robot
        mode = getattr(robot, "mode", "sim")
        generation = getattr(robot, "generation", 0)
        changed_target = generation != self.generation
        if mode != self.mode or changed_target:
            self.mode, self.generation = mode, generation
            self.reset()
            map_cal = self.calibration if mode == "real" else _CAL
            self.map.beam_half = map_cal.sonar_beam_width_rad / 2
            self.map.carve_max = map_cal.sonar_max_range_m
        led, screen = None, 0
        tel = robot.telemetry() if hasattr(robot, "telemetry") else {}
        if mode != getattr(robot, "mode", "sim") or generation != getattr(robot, "generation", 0):
            return False
        if self.mirror is not None:
            from openmbot.robot_mirror import state_from
            led, screen = self.mirror.step(
                state_from(self.teleop, self.teleop.diagnostics.snapshot(), tel), time.monotonic(), tel)
        self._map_events(robot)
        s = self.teleop.sample
        pose_us = tel.get("pose_t_us") if mode == "real" else None
        new_device_pose = pose_us is not None and pose_us != self._last_pose_us
        if not new_device_pose and (s is None or s is self._last_sample):
            floor_rev = self.floor.revision
            if changed_target:
                self._publish({"mode": mode, "robot_generation": generation, "floor_rev": floor_rev})
                return True
            if led is None and screen == self._screen_sent and floor_rev == self._floor_sent:
                return False
            self._screen_sent = screen
            self._publish({"led": led, "screen": screen, "floor_rev": floor_rev})
            return True
        self._last_sample = s
        self._last_pose_us = pose_us
        self._screen_sent = screen
        if s is None:
            s = SensorSample(None, None, None, time.monotonic(), "host_receipt")
        cal = self.calibration
        wheel_us = s.device_time_us if s.device_time_us is not None else pose_us
        t_s = wheel_us / 1e6 if wheel_us is not None else s.timestamp_s
        raw_range = s.range_m if s.range_m is not None else tel.get("range_m")
        rng = range_to_m(raw_range)
        if rng is not None and mode == "real":
            rng = rng * cal.sonar_range_scale + cal.sonar_range_bias_m
            if not 0 < rng <= cal.sonar_max_range_m:
                rng = None
        t_echo = s.range_device_time_us if s.range_device_time_us is not None else s.device_time_us
        have_wheels = s.left_encoder_rad is not None and s.right_encoder_rad is not None
        imu = tel.get("imu_yaw")
        imu_ok = imu is not None and tel.get("yaw_gyro") is not None   # a gyro flagged invalid publishes yaw 0
        imu_cont = self.imu_yaw.update(imu) if imu_ok else None
        ox, oy, oyaw = self.odom.update(s.left_encoder_rad, s.right_encoder_rad, t_s)
        fx, fy, fyaw = self.fused.update(s.left_encoder_rad, s.right_encoder_rad, t_s, imu_cont)
        left_rps, right_rps = self.odom.left_rad_s, self.odom.right_rad_s
        if mode == "real" and left_rps is not None and right_rps is not None:
            left_rps *= cal.left_encoder_scale
            right_rps *= cal.right_encoder_scale
        pose = tel.get("pose")
        spatial = (pose["z"], pose["roll"], pose["pitch"]) if pose and "pitch" in pose else ()
        orientation = pose.get("q") if pose else None
        # The projection of the nose is unreliable near vertical. This is a planar
        # sonar map, so keep handling echoes out of it and do not reject the pose for its yaw.
        tipped = orientation is not None and 1 - 2 * (orientation[1] ** 2 + orientation[2] ** 2) < 0.7
        quality, lifted = "ok", False
        pose_t_us = s.device_time_us or 0
        if pose and tel.get("pose_source", "simulator") != "device-estimate":
            x, y, yaw, source = pose["x"], pose["y"], pose["yaw"], tel.get("pose_source", "simulator")
        elif pose or have_wheels:
            # Device pose and host odometry both use the wheels for translation. Hold either source on slip.
            lifted = self.lift.lifted
            if have_wheels:
                tilt = (spatial[1], -spatial[2]) if spatial else tel.get("tilt")
                echo = None
                if (rng is not None and s.range_device_time_us is not None and s.device_time_us is not None
                        and abs(s.device_time_us - t_echo) <= 250_000 and imu is not None):
                    echo = (t_echo / 1e6, rng, imu)
                rate = tel.get("gyro_z")
                if rate is not None:
                    rate = (rate - cal.gyro_bias_rps) * cal.gyro_scale
                lifted = self.lift.update(t_s, left_rps, right_rps, rate, tel.get("accel_x_g"),
                                          cal.wheel_radius_m, cal.wheel_track_m,
                                          pitch=tilt[1] if tilt is not None else None, near_echo=echo)
            dev = (pose["x"], pose["y"], pose["yaw"]) if pose else None
            out, source, quality = self.selector.update(
                t_s, dev, (ox, oy, oyaw) if have_wheels else None,
                (fx, fy, fyaw) if have_wheels and self.imu_yaw.value is not None else None,
                hold=lifted, device_stamp_us=tel.get("pose_t_us"), prefer_host=cal != _CAL and not spatial,
                check_yaw=not tipped)
            x, y, yaw = out if out is not None else (None, None, None)
            if source == "device-estimate" and tel.get("pose_t_us") is not None:
                pose_t_us = tel["pose_t_us"]
        else:
            x = y = yaw = None
            source = None
        spatial = spatial if source == "device-estimate" else ()
        roll = pitch = None
        if spatial:
            roll, pitch = spatial[1], -spatial[2]  # HUD has always used nose-up positive
        elif tel.get("tilt"):
            roll, pitch = self.tilt.update(*tel["tilt"])
        if self._imu_alignment is None and yaw is not None and imu is not None:
            self._imu_alignment = _wrap(yaw - imu)
        lift_x = lift_y = lift_m = 0.0
        imu_sample = tel.get("imu_sample")
        if mode == "real" and orientation is not None and imu_sample and pose_us is not None:
            imu_us, acceleration, gyro_rate = imu_sample
            if abs(imu_us - pose_us) <= 60_000:
                wheels_quiet = (abs(self.teleop.linear) + abs(self.teleop.angular) < 0.02
                                and max(abs(left_rps or 0), abs(right_rps or 0)) < 0.4)
                lift_x, lift_y, lift_m = self.handling_preview.update(
                    imu_us, acceleration, orientation, gyro_rate, wheels_quiet=wheels_quiet and not lifted)
        if x is not None and not self._sim_stream:
            # real link: pose and sample both carry device time; map at the pose interpolated to the echo's stamp
            t_pose = (tel["pose_t_us"] if tel.get("pose_t_us") is not None and source == "device-estimate" else pose_t_us) / 1e6
            if self._track_t is not None and t_pose < self._track_t - 1.0:   # device clock restarted (reboot)
                self.track = type(self.track)()
                self._echo_t = None
                self._clear_floor()
                if self.slam is not None:
                    self.slam.reset()
            self._track_t = t_pose
            self.track.add(t_pose, x, y, yaw, *spatial)
            # Metered samples can repeat the last sonar packet. Feed the median and map only distinct echoes.
            if mode == "real" and not (lifted or tipped or lift_m > 0.025):
                self._real_echo(t_echo, raw_range, rng, source if s.range_device_time_us is not None else None)
            elif (mode != "real" and not lifted and raw_range is not None and t_echo is not None
                    and (self._echo_t is None or t_echo > self._echo_t) and t_echo <= pose_t_us + 50_000):
                self._echo_t = t_echo
                px, py, pyaw = self.track.at(t_echo / 1e6)
                self._map_sample(t_echo / 1e6, px, py, pyaw, rng)
        now = time.monotonic()
        peer = getattr(robot, "slam_peer", lambda: None)() if mode == "real" else None
        if peer is not self._slam_peer:
            self._slam_peer = peer
            self.device_slam = type(self.device_slam)()
        slam_state = None
        if peer is not None:
            if source == "device-estimate" and x is not None:
                self.device_slam.add_pose(pose_t_us, x, y, yaw)
            slam_state = self.device_slam.update(*peer.slam_snapshot(), now)
        diff = None
        if self.map.dirty and now - self._map_t >= self.MAP_PERIOD_S:
            self._map_t = now
            diff = {"epoch": self.map.epoch, "rev": self.map.rev, "blocks": self.map.take_diff()}
            self._map_stats = self.map.stats()
        d = self.teleop.diagnostics.snapshot()
        self._rates = [t for t in self._rates if now - t < 2.0] + [now]
        colors = tel.get("colors")
        codes = tel.get("colors_raw")
        if codes is not None:
            colors = [self.quad_palette.get(code) for code in codes]
            if any(color is None for color in colors):
                colors = None
        if mode == "real":
            grounded = x is not None and not (lifted or tipped or lift_m > 0.025)
            self._real_floor(tel.get("color_report_ms"), tel.get("color_light"), codes if grounded else None, colors)
        display_pose = None if x is None else {"x": x, "y": y, "yaw": yaw}
        if display_pose is not None and spatial:
            display_pose.update(z=spatial[0], roll=spatial[1], pitch=spatial[2])
        if display_pose is not None and orientation is not None:
            # Apply the same world-frame rotation as the 2D device pose. A wheel hold
            # freezes translation but leaves the IMU orientation live.
            w, qx, qy, qz = orientation
            if source == "device-estimate":
                self._orientation_offset = self.selector.heading_offset
            elif not tipped and not lifted:
                self._orientation_offset = _wrap(yaw - pose["yaw"])
            half_offset = 0.5 * self._orientation_offset
            cosine, sine = math.cos(half_offset), math.sin(half_offset)
            display_pose["q"] = (cosine * w - sine * qz, cosine * qx - sine * qy,
                                 cosine * qy + sine * qx, cosine * qz + sine * w)
            c_offset, s_offset = math.cos(self._orientation_offset), math.sin(self._orientation_offset)
            display_pose["lift_m"] = lift_m
            display_pose["lift_x"] = c_offset * lift_x - s_offset * lift_y
            display_pose["lift_y"] = s_offset * lift_x + c_offset * lift_y
        payload = {
            "t_dev_us": s.device_time_us, "pose_t_us": (pose_t_us or None) if x is not None else None,
            "t_host_us": int(s.timestamp_s * 1e6),
            "pose": display_pose, "pose_source": source,
            "roll": roll, "pitch": pitch, "yaw_imu": None if imu is None else _wrap(imu),
            "yaw_imu_odom": None if imu is None or self._imu_alignment is None else _wrap(imu + self._imu_alignment),
            "yaw_odom": yaw if x is not None else None, "pose_quality": quality, "on_stand": lifted,
            "stream": self._stream_info(robot, tel),
            "wheel": {"left_rad_s": self.odom.left_rad_s, "right_rad_s": self.odom.right_rad_s,
                      "left_rad": s.left_encoder_rad, "right_rad": s.right_encoder_rad},
            "range_m": rng, "range_t_us": s.range_device_time_us,
            "colors": None if colors is None else [
                {"r": c[0], "g": c[1], "b": c[2], "grey": round(0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2])}
                for c in colors],
            "colors_raw": codes,
            "floor_rev": self.floor.revision,
            "color_source": ("calibrated" if codes is not None else "rgb") if colors is not None
                            else ("codes" if codes is not None else None),
            "yaw_gyro": tel.get("yaw_gyro"), "stop_reason": tel.get("stop_reason"),
            "sound": tel.get("sound"), "battery_v": tel.get("battery_v"),
            "battery_percent": d.get("battery_percent") if mode == "sim" else tel.get("battery_percent", d.get("battery_percent")),
            "power": _power_view(tel.get("power")), "rtt_ms": d.get("rtt_ms"),
            "arena": tel.get("arena"), "mode": mode, "link": d.get("state"), "robot_generation": generation,
            "slam": self.slam.snapshot((x, y, yaw) if x is not None else None, pose_t_us)
            if mode == "real" and self.slam is not None else None,
            "device_slam": slam_state,
            "led": list(self.mirror.led) if self.mirror is not None else None, "eyes": tel.get("eyes"), "screen": screen,
            "map": diff, "map_stats": {**self._map_stats, "hz": round(len(self._rates) / 2.0, 1)},
        }
        self._publish(payload)
        if self.debug is not None and now - self._debug_t >= 0.2:
            self._debug_t = now
            self.debug("telemetry", **{k: v for k, v in payload.items() if k not in ("map", "arena")})
        return True

    @staticmethod
    def _stream_info(robot, tel):
        info = dict(tel.get("stream") or {})
        real = getattr(robot, "real", None)
        if getattr(robot, "mode", None) == "real" and hasattr(real, "source_info"):
            info.update(real.source_info() or {})
        return info or None

    def _map_sample(self, t, x, y, yaw, rng, sonar_offset=None):
        """One echo at its own device time from the (interpolated) body pose x, y, yaw."""
        forward, left = self.sonar_offset if sonar_offset is None else sonar_offset
        sx = x + forward * math.cos(yaw) - left * math.sin(yaw)
        sy = y + forward * math.sin(yaw) + left * math.cos(yaw)
        self.map.add_sample(t, sx, sy, yaw, rng, pivot=(x, y))

    def _real_echo(self, stamp_us, raw_range, rng, source):
        from openmbot.sparse_map import project_sonar

        if stamp_us is None or (self._echo_t is not None and stamp_us <= self._echo_t):
            return
        # A miss is ambiguous, including the firmware's saturated 3 m values.
        if raw_range is None or raw_range >= 3.0 or rng is None or rng < 0.03:
            return
        timestamp = stamp_us / 1e6
        pose = self.track.bracketed_at(timestamp)
        if pose is None:
            return
        self._echo_t = stamp_us
        planar, spatial = pose[:3], pose[3:]
        offset = None
        if spatial:
            projection = project_sonar(rng, (*self.sonar_offset, SONAR_LINK_Z),
                                       self.calibration.wheel_radius_m, *spatial)
            if projection is None:
                return
            offset, rng = projection
            self._map_sample(timestamp, *planar, rng, offset)
        else:
            self._map_sample(timestamp, *planar, rng)
        if self.slam is not None and source in ("device-estimate", "host-odometry+imu"):
            if offset is None:
                self.slam.submit(stamp_us, planar, rng)
            else:
                self.slam.submit(stamp_us, planar, rng, offset)

    def _real_floor(self, report_ms, light, codes, rgb):
        with self._floor_lock:
            if codes is None or report_ms is None:
                self._floor_signature = self._floor_pending = None
                return
            signature = (light, *codes)
            if signature != self._floor_signature:
                previous = self._floor_signature
                if previous is None and (not self.track.h or report_ms / 1000 < self.track.h[0][0]):
                    return  # Wait for a report that can be located in the pose history.
                self._floor_signature = signature
                # The first valid report marks the observed floor. Reissued values must not paint
                # the same reading along the path, and illumination changes are not floor edges.
                self._floor_pending = (report_ms * 1000, tuple(codes), rgb) if previous is None or previous[0] == light else None
            if self._floor_pending is None:
                return
            stamp, codes, rgb = self._floor_pending
            pose = self.track.bracketed_at(stamp / 1e6, max_delta_s=0.15)
            if pose is None:
                return
            self._floor_pending = None
            if len(pose) == 3 or max(abs(pose[4]), abs(pose[5])) <= math.radians(12):
                self.floor.add(stamp, pose, rgb, codes, light)

    def _map_events(self, robot):
        """Integrate simulator sonar and floor samples at their acquisition poses."""
        from openmbot.telemetry import range_to_m
        events = robot.drain_events() if hasattr(robot, "drain_events") else []
        self._sim_stream = bool(events) or (getattr(robot, "mode", "sim") == "sim" and hasattr(robot, "drain_events"))
        for ev in events:
            if ev["kind"] == "sonar":
                x, y, yaw = ev["pose"]
                self._map_sample(ev["t_us"] / 1e6, x, y, yaw, range_to_m(ev["range_m"]))
            elif ev["kind"] == "color":
                self.floor.add(ev["t_us"], ev["pose"], ev["colors"])
        now = time.monotonic()
        if now - self._decay_t >= 1.0:
            self.map.decay(now - self._decay_t if self._decay_t else 0.0)
            self._decay_t = now

    def _publish(self, payload):
        self._floor_sent = payload.get("floor_rev", self._floor_sent)
        data = json.dumps(payload, separators=(",", ":")).encode()
        with self.cv:
            overlay = self.device_slam.overlay
            if overlay is not self._slam_overlay:
                self._slam_overlay = overlay
                self._slam_event = b"event: slam-walls\ndata: " + json.dumps(overlay, separators=(",", ":")).encode() + b"\n\n"
            self.seq += 1
            self.payload = data
            self.cv.notify_all()

    def run(self):
        deadline = time.monotonic()
        while self.running and self.teleop.running:
            try:
                self.step()
            except Exception as error:  # telemetry must never take the control loop down
                self.last_error = f"{type(error).__name__}: {error}"
            now = time.monotonic()
            if deadline <= now:
                deadline += self.rate_s
                if deadline <= now:
                    deadline = now + self.rate_s
            radio = getattr(getattr(self.teleop.robot, "real", None), "mavlink", None)
            pose_ready = getattr(radio, "pose_ready", None)
            if pose_ready is not None and getattr(self.teleop.robot, "mode", None) == "real":
                pose_ready.wait(deadline - now)
                pose_ready.clear()
            else:
                time.sleep(deadline - now)

    def wait(self, seq, timeout):
        with self.cv:
            if self.seq == seq:
                self.cv.wait(timeout)
            return self.seq, self.payload, self._slam_event


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def state_of(teleop):
    s = teleop.sample
    ok = s is not None and s.left_encoder_rad is not None and s.right_encoder_rad is not None
    return {
        "status": teleop.status, "linear": teleop.linear, "angular": teleop.angular,
        "speed": teleop.speed, "turn": teleop.turn, "refusals": teleop.refusals,
        "rearms": getattr(teleop, "rearms", 0),
        "error": teleop.error, "mode": getattr(teleop.robot, "mode", "sim"),
        "studio_sim": isinstance(teleop.robot, SimBackend),
        "max_speed": T.MAX_SPEED, "max_turn": T.MAX_TURN,
        "robot_address": getattr(teleop.robot, "robot_address", None),
        "robot_generation": getattr(teleop.robot, "generation", 0),
        "robot_wake": getattr(teleop.robot, "wake_status", lambda: None)(),
        "power_notice": getattr(teleop.robot, "power_notice", lambda: None)(),
        "left_deg": math.degrees(s.left_encoder_rad) if ok else None,
        "right_deg": math.degrees(s.right_encoder_rad) if ok else None,
        "diagnostics": teleop.diagnostics.snapshot(),
    }


def make_handler(teleop, token=None, hub=None, frames=None):
    slam_request = threading.Lock()
    page = (PAGE.replace("MAXS", str(T.MAX_SPEED)).replace("MAXT", str(T.MAX_TURN))
            .replace("WHEELR", str(_CAL.wheel_radius_m)).replace("WHEELT", str(_CAL.wheel_track_m)).encode())
    viewer = page.replace(b'<script type="module" src="/static/ui.js"></script>', b'').replace(
        b'</head>', b'<style>body>:not(#scene):not(#hud3d):not(#wm):not(script){display:none!important}'
        b'#hud3d{top:8px}</style></head>')
    version = assets_version()
    mesh_files = sorted(MESHES.glob("*.glb"))
    mesh_version = hashlib.sha256()
    for path in mesh_files:
        mesh_version.update(path.read_bytes())
    mesh_index = json.dumps({"files": [p.name for p in mesh_files], "version": mesh_version.hexdigest()[:12]}).encode()
    frames_json = json.dumps(frames if frames is not None else {"root": None, "links": [], "joints": []}).encode()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _auth(self, candidate):
            return token is None or bool(candidate) and secrets.compare_digest(str(candidate), token)

        def _query_auth(self, url):
            return self._auth((parse_qs(url.query).get("token") or [None])[0] or self.headers.get("X-Teleop-Token"))

        def reply(self, code, body, kind, cache="no-store", extra=()):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", cache)
            for key, value in extra:
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(body)

        def _file(self, root, rel, cache):
            path = static_file(root, rel)
            if path is None:
                return self.reply(404, b"not found", "text/plain")
            self.reply(200, path.read_bytes(), MIME.get(path.suffix.lower(), "application/octet-stream"), cache)

        def _telemetry(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Accel-Buffering", "no")
            self.send_header("Connection", "close")
            self.end_headers()
            seq, sent_walls = 0, None
            try:
                while teleop.running:
                    new, payload, walls = hub.wait(seq, 1.0)
                    if new == seq:
                        self.wfile.write(b": ka\n\n")
                    else:
                        seq = new
                        self.wfile.write(b"data: " + payload + b"\n\n")
                        if walls is not sent_walls:
                            self.wfile.write(walls)
                            sent_walls = walls
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionError, OSError):
                pass
            self.close_connection = True

        def do_GET(self):
            url = urlparse(self.path)
            path = url.path
            if path in ("/", "/viewer"):
                if not self._query_auth(url):
                    return self.reply(403, b"forbidden", "text/plain")
                self.reply(200, viewer if path == "/viewer" else page, "text/html; charset=utf-8")
            elif path.startswith("/static/"):
                rel = path[len("/static/"):]
                cache = "public, max-age=3600" if rel.startswith(("three/", "icons/")) else "no-cache"
                self._file(STATIC, rel, cache)
            elif path == "/sw.js":
                body = (STATIC / "sw.js").read_text().replace("__VERSION__", version).encode()
                self.reply(200, body, "text/javascript; charset=utf-8", "no-cache", (("Service-Worker-Allowed", "/"),))
            elif path == "/manifest.webmanifest":
                start = "/"
                if token and self._query_auth(url):
                    start = f"/?token={token}"
                self.reply(200, json.dumps(manifest(start)).encode(), "application/manifest+json", "no-cache")
            elif path == "/screen.png":
                png = hub.mirror.png if hub is not None and hub.mirror is not None else b""
                if not png:
                    return self.reply(404, b"no screen", "text/plain")
                self.reply(200, png, "image/png", "no-store")
            elif path == "/frames.json":
                self.reply(200, frames_json, "application/json", "no-cache")
            elif path == "/meshes/index.json":
                self.reply(200, mesh_index, "application/json")
            elif path.startswith("/meshes/"):
                self._file(MESHES, path[len("/meshes/"):], "public, max-age=3600")
            elif path in ("/state", "/telemetry", "/map", "/map/floor"):
                if not self._query_auth(url):
                    return self.reply(403, b"forbidden", "text/plain")
                if path == "/state":
                    self.reply(200, json.dumps(state_of(teleop)).encode(), "application/json")
                elif hub is None:
                    self.reply(404, b"not found", "text/plain")
                elif path == "/map":
                    self.reply(200, json.dumps(hub.map.snapshot()).encode(), "application/json")
                elif path == "/map/floor":
                    query = parse_qs(url.query)
                    after = query.get("after", ["0"])[0]
                    if re.fullmatch(r"[0-9]{1,16}", after) is None:
                        return self.reply(400, b"invalid floor cursor", "text/plain")
                    floor = hub.floor.snapshot(int(after), query.get("epoch", [None])[0])
                    self.reply(200, json.dumps(floor, separators=(",", ":")).encode(), "application/json")
                else:
                    self._telemetry()
            else:
                self.reply(404, b"not found", "text/plain")

        def do_POST(self):
            path = urlparse(self.path).path
            if path not in ("/cmd", "/stop", "/mode", "/sim/reset", "/map/clear", "/park", "/robot/address", "/robot/wake", "/api/slam"):
                return self.reply(404, b"not found", "text/plain")
            try:
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
                if not isinstance(body, dict):
                    return self.reply(400, b"bad request", "text/plain")
                candidate = self.headers.get("X-Teleop-Token") or body.get("token")
                if not self._auth(candidate):
                    return self.reply(403, b"forbidden", "text/plain")
                if body.get("studio_sim") is True and not isinstance(teleop.robot, SimBackend):
                    return self.reply(409, b'{"error":"Studio motion requires --sim-only"}', "application/json")
                client = body.get("client_id")
                if client is not None and (not isinstance(client, str) or not re.fullmatch(r"[a-f0-9]{32}", client)):
                    return self.reply(400, b"bad client id", "text/plain")
                if path == "/stop":
                    with teleop._control_lock:
                        with teleop.lock:
                            teleop._require_neutral = True
                            teleop.hold_until = max(teleop.hold_until, time.monotonic() + DEADMAN_S)
                        teleop.halt()
                    return self.reply(200, json.dumps(state_of(teleop)).encode(), "application/json")
                if path == "/api/slam":
                    return self._slam_control(body, client)
                if path != "/cmd":
                    with teleop.lock:
                        passive = time.monotonic() < teleop.controller_until and teleop.controller != client
                    if passive:
                        return self.reply(409, b'{"error":"Another dashboard has control."}', "application/json")
                    return self._control(path, body)
                forward = clamp_axis(body.get("forward"))
                turn = clamp_axis(body.get("turn"))
                speed, turnrate = body.get("speed"), body.get("turnrate")
            except (ValueError, TypeError):
                return self.reply(400, b"bad request", "text/plain")
            with teleop.lock:
                now = time.monotonic()
                generation = body.get("robot_generation", 0)
                generation_ok = type(generation) is int and generation == getattr(teleop.robot, "generation", 0)
                available = now >= teleop.controller_until
                active = (not available and client == teleop.controller)
                if generation_ok and available and (client is None or body.get("visible") is not False):
                    # An expired lease cannot be replaced by a held key or joystick.
                    if client is not None:
                        teleop._require_neutral = True
                    teleop.controller, active = client, True
                if active and generation_ok and body.get("visible") is not False:
                    teleop.controller_until = now + CONTROLLER_TIMEOUT_S
                    if now < teleop.hold_until or teleop._require_neutral:
                        if now >= teleop.hold_until and not forward and not turn:
                            teleop._require_neutral = False
                        forward = turn = 0.0
                    if isinstance(speed, (int, float)) and math.isfinite(speed):
                        teleop.speed = min(max(float(speed), 0.02), T.MAX_SPEED)
                    if isinstance(turnrate, (int, float)) and math.isfinite(turnrate):
                        teleop.turn = min(max(float(turnrate), 0.1), T.MAX_TURN)
                    deadline = now + DEADMAN_S
                    teleop.analog = (forward, turn, deadline)
                    held = {(0, 0): math.inf}
                    if forward:
                        held[(forward, 0)] = deadline
                    if turn:
                        held[(0, turn)] = deadline
                    teleop.held = held
                else:
                    active = False
            if active:
                if teleop.trace is not None:
                    teleop.trace("http_cmd", forward=forward, turn=turn, speed=speed, turnrate=turnrate,
                                 status=teleop.status, refusals=teleop.refusals, rearms=teleop.rearms)
                note = getattr(teleop.robot, "note_browser_activity", None)
                if note is not None:
                    note()
            state = state_of(teleop)
            state["control_active"] = active
            self.reply(200, json.dumps(state).encode(), "application/json")

        def _slam_control(self, body, client):
            def respond(status, **fields):
                return self.reply(status, json.dumps(fields).encode(), "application/json")

            action, generation = body.get("action"), body.get("map_generation")
            if type(action) is not int or action not in range(1, 6) or type(generation) is not int or not 0 <= generation <= 65535:
                return respond(400, error="Invalid SLAM request.")
            if not slam_request.acquire(blocking=False):
                return respond(409, error="A SLAM request is already in progress.")
            try:
                robot = teleop.robot
                with teleop.lock:
                    active = client is not None and client == teleop.controller and time.monotonic() < teleop.controller_until
                if not active:
                    return respond(409, error="This dashboard needs control to change SLAM.")
                if body.get("robot_generation") != getattr(robot, "generation", 0):
                    return respond(409, error="The robot connection changed.")
                peer = getattr(robot, "slam_peer", lambda: None)() if getattr(robot, "mode", None) == "real" else None
                state = peer.slam_snapshot()[0] if peer is not None else None
                if state is None:
                    return respond(409, error="Onboard SLAM is unavailable on this connection.")
                if generation != state["map_generation"]:
                    return respond(409, error="The SLAM map generation changed.")
                # Wait for the ACK on this HTTP request. The control tick and STOP keep running.
                ack = peer.slam_control(action, generation)
            except (ConnectionError, OSError, RuntimeError) as error:
                return respond(503, error=str(error))
            finally:
                slam_request.release()
            return respond(202 if ack["accepted"] else 409, **ack)

        def _control(self, path, body):
            robot = teleop.robot
            if path == "/robot/wake":
                accepted = getattr(robot, "request_wake", lambda: False)()
                body = {"status": "waiting"} if accepted else {"error": "Select Robot mode with MAVLink to wake the robot."}
                return self.reply(202 if accepted else 409, json.dumps(body).encode(), "application/json")
            if path == "/robot/address":
                if getattr(robot, "robot_address", None) is None:
                    return self.reply(409, b'{"error":"Robot address cannot be changed in this session."}',
                                      "application/json")
                try:
                    raw = body.get("address")
                    address = ipaddress.IPv4Address(raw.strip()) if isinstance(raw, str) else None
                except ValueError:
                    address = None
                if address is None or address.is_loopback or address.is_multicast or address.is_reserved or address.is_unspecified:
                    return self.reply(400, b'{"error":"Enter a unicast IPv4 address for the robot."}', "application/json")
                teleop.connect_address(str(address))
                return self.reply(200, json.dumps(state_of(teleop)).encode(), "application/json")
            if path == "/park":
                enabled = body.get("enabled")
                if not isinstance(enabled, bool):
                    return self.reply(400, b'{"error":"expected boolean enabled"}', "application/json")
                try:
                    accepted = getattr(robot, "set_park_sound", lambda _: False)(enabled)
                except (ConnectionError, OSError, TimeoutError):
                    accepted = False
                return self.reply(200 if accepted else 503, json.dumps({"onboard": accepted}).encode(),
                                  "application/json")
            elif path == "/mode":
                mode = body.get("mode")
                if not hasattr(robot, "set_mode") or mode not in ("sim", "real"):
                    return self.reply(400, b'{"error":"bad mode"}', "application/json")
                teleop.switch_mode(mode)
            elif path == "/sim/reset":
                if getattr(robot, "mode", "sim") != "sim" or not hasattr(robot, "reset_sim"):
                    return self.reply(409, b'{"error":"not in simulator mode"}', "application/json")
                teleop.halt()
                robot.reset_sim()
                if hub is not None:
                    hub.reset()
            elif path == "/map/clear" and hub is not None:
                hub.clear_map()
            self.reply(200, json.dumps({"mode": getattr(robot, "mode", "sim")}).encode(), "application/json")

    return Handler


def serve(robot, listen, token=None, diagnostics=None, ssl_context=None, debug=None, *, calibration=None,
          quad_palette=None, slam_preview=False):
    host, port = listen.rsplit(":", 1)
    teleop = AnalogTeleop(robot, diagnostics)
    teleop.trace = debug
    teleop.key((0, 0), True)
    worker = threading.Thread(target=teleop.loop, daemon=True)
    worker.start()
    try:
        frames = robot_frames()
    except Exception:  # the page falls back to built-in nominal offsets
        frames = None
    sonar = next((j["xyz"] for j in (frames or {}).get("joints", []) if j["child"] == "sonar_link"), None)
    hub = TelemetryHub(teleop, sonar_offset=(sonar[0], sonar[1]) if sonar else None, calibration=calibration,
                       quad_palette=quad_palette, slam_preview=slam_preview, debug=debug)
    threading.Thread(target=hub.run, daemon=True).start()
    server = ThreadingHTTPServer((host, int(port)), make_handler(teleop, token, hub, frames))
    server.daemon_threads = True
    if ssl_context is not None:
        # a phone that has not accepted the certificate yet aborts handshakes: not worth a traceback
        server.handle_error = lambda request, client_address: None
    if ssl_context is not None:
        server.socket = ssl_context.wrap_socket(server.socket, server_side=True, do_handshake_on_connect=False)
    server.hub = hub
    return teleop, worker, server


TLS_DIR = Path("~/.config/openmbot/teleop-tls").expanduser()


def lan_names():
    """Hostname and every address this host answers on (for the certificate SAN)."""
    names, ips = {"localhost", socket.gethostname()}, {"127.0.0.1"}
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=2).stdout.split()
        ips.update(ip for ip in out if re.fullmatch(r"\d+\.\d+\.\d+\.\d+", ip))
    except (OSError, subprocess.SubprocessError):
        pass
    ips.add(host_ip("0.0.0.0"))
    return sorted(names), sorted(ips)


def make_certificate(directory, names, ips):
    """Create (or reuse) a self-signed cert/key in directory; returns (cert_path, key_path).

    Regenerated when the set of names/addresses changes. Uses `cryptography` if installed, else the
    openssl CLI. Keys stay in the user's config directory and are never part of the repository.
    """
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    cert, key, meta = directory / "cert.pem", directory / "key.pem", directory / "san.json"
    wanted = {"names": sorted(names), "ips": sorted(ips)}
    if cert.exists() and key.exists() and meta.exists() and json.loads(meta.read_text()) == wanted:
        return cert, key
    try:
        import datetime
        import ipaddress
        from cryptography import x509
        from cryptography.hazmat.primitives import hashes, serialization
        from cryptography.hazmat.primitives.asymmetric import ec
        from cryptography.x509.oid import NameOID
        private = ec.generate_private_key(ec.SECP256R1())
        subject = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "OpenMBot teleop")])
        now = datetime.datetime.now(datetime.timezone.utc)
        san = [x509.DNSName(n) for n in names] + [x509.IPAddress(ipaddress.ip_address(i)) for i in ips]
        certificate = (x509.CertificateBuilder().subject_name(subject).issuer_name(subject)
                       .public_key(private.public_key()).serial_number(x509.random_serial_number())
                       .not_valid_before(now - datetime.timedelta(days=1))
                       .not_valid_after(now + datetime.timedelta(days=825))
                       .add_extension(x509.SubjectAlternativeName(san), critical=False)
                       .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
                       .sign(private, hashes.SHA256()))
        key.write_bytes(private.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                              serialization.NoEncryption()))
        cert.write_bytes(certificate.public_bytes(serialization.Encoding.PEM))
    except ImportError:
        san = ",".join([f"DNS:{n}" for n in names] + [f"IP:{i}" for i in ips])
        subprocess.run(["openssl", "req", "-x509", "-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:prime256v1",
                        "-nodes", "-days", "825", "-subj", "/CN=OpenMBot teleop", "-addext",
                        f"subjectAltName={san}", "-keyout", str(key), "-out", str(cert)],
                       check=True, capture_output=True)
    os.chmod(key, 0o600)
    meta.write_text(json.dumps(wanted))
    return cert, key


def tls_context(directory=TLS_DIR):
    names, ips = lan_names()
    cert, key = make_certificate(directory, names, ips)
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(cert, key)
    return context


def new_token(length=8):
    return "".join(secrets.choice(TOKEN_CHARS) for _ in range(length))


def host_ip(host):
    """Best-effort local IP for the URL we print; falls back to loopback."""
    if host not in ("", "0.0.0.0", "::"):
        return host
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect(("10.42.0.1", 9))  # no packets sent, just picks the outgoing interface
        return probe.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        probe.close()


def shutdown(robot, teleop, worker, server):
    if getattr(server, "hub", None) is not None:
        server.hub.running = False
        if server.hub.slam is not None:
            server.hub.slam.close()
    server.shutdown()
    server.server_close()
    teleop.halt()
    time.sleep(0.2)
    teleop.running = False
    worker.join(timeout=1.0)
    try:
        robot.stop()
    except Exception:
        pass


def selftest():
    import urllib.request
    robot = FakeRobot()
    teleop, worker, server = serve(robot, "127.0.0.1:0")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        assert b"<html" in urllib.request.urlopen(base + "/").read()
        request = urllib.request.Request(base + "/cmd", json.dumps({"forward": 1, "speed": 0.1}).encode())
        urllib.request.urlopen(request).read()
        time.sleep(0.2)
        state = json.loads(urllib.request.urlopen(request).read())
        assert state["status"] == "DRIVING" and state["linear"] > 0, state
        time.sleep(DEADMAN_S + 0.2)  # no resend: deadman stops it
        state = json.loads(urllib.request.urlopen(urllib.request.Request(base + "/cmd", b"{}")).read())
        time.sleep(0.15)
        assert teleop.linear == 0.0, state
    finally:
        shutdown(robot, teleop, worker, server)
    print("selftest ok")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", help="robot Link host (default 10.42.0.230)")
    ap.add_argument("--protocol", choices=("mavlink", "link"), default="mavlink",
                    help="real-robot protocol: MAVLink 2 over UDP (default; commands, deadman and telemetry) "
                         "or legacy OpenMBot Link over TCP")
    ap.add_argument("--mavlink-mirror", type=int, action="append", default=[], metavar="PORT",
                    help="mirror received MAVLink to a local UDP port for a read-only viewer; repeat for more viewers")
    ap.add_argument("--port", type=int, help="robot port (default 14550 MAVLink, 7447 Link)")
    ap.add_argument("--key", default="~/.config/openmbot/link.key")
    ap.add_argument("--calibration", type=Path, help="real robot sensor and fusion calibration JSON")
    ap.add_argument("--slam-preview", action="store_true",
                    help="run experimental sonar SLAM on the host and report its estimate in Debug")
    ap.add_argument("--listen", default="127.0.0.1:8080",
                    help="127.0.0.1:8080 (localhost, no token) or 0.0.0.0:8080 for phones (token required)")
    ap.add_argument("--token", help="access token for non-loopback --listen (default: random 8 chars)")
    ap.add_argument("--mode", choices=("sim", "real"),
                    help="start in the simulator or on the real robot (default: real if a robot is "
                         "configured via --host or the key file, else sim); switchable in the page")
    ap.add_argument("--fake", "--sim", dest="fake", action="store_true",
                    help="alias for --mode sim (no robot connection needed)")
    ap.add_argument("--sim-only", action="store_true",
                    help="isolated simulator; no real backend or address switching (Studio programs)")
    ap.add_argument("--https", action="store_true",
                    help="serve HTTPS with a self-signed certificate (~/.config/openmbot/teleop-tls); "
                         "needed for installing the page as an app and for WebXR on a headset")
    ap.add_argument("--debug-log", metavar="FILE",
                    help="write JSON lines: every MAVLink message (type, time_boot_ms, fields), every command sent "
                         "(setpoint, arm, stop) with host time, acks, refusals, /cmd requests and telemetry at 5 Hz")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()
    if args.mavlink_mirror and (args.protocol != "mavlink" or any(not 1 <= port <= 65535 for port in args.mavlink_mirror)):
        ap.error("--mavlink-mirror needs MAVLink and a port between 1 and 65535")
    calibration = _CAL
    quad_palette = {}
    if args.calibration is not None:
        try:
            fields = json.loads(args.calibration.read_text(encoding="utf-8"))
            raw_palette = fields.pop("quad_palette", {})
            quad_palette = {int(code): rgb for code, rgb in raw_palette.items()}
            if any(not 0 <= code <= 255 or not isinstance(rgb, list) or len(rgb) != 3
                   or any(type(channel) is not int or not 0 <= channel <= 255 for channel in rgb)
                   for code, rgb in quad_palette.items()):
                raise ValueError("quad_palette needs 8-bit codes mapped to 8-bit RGB triples")
            calibration = Calibration(**{"gyro_weight": _CAL.gyro_weight, **fields})
        except (OSError, ValueError, TypeError, AttributeError) as error:
            ap.error(f"Cannot load calibration: {error}")
    if args.sim_only and (args.host or args.mode == "real" or args.mavlink_mirror):
        ap.error("--sim-only cannot connect to a real robot")
    host_name = args.host or "10.42.0.230"
    from openmbot.mavlink_mirror import MavlinkMirror
    mirror = MavlinkMirror(args.mavlink_mirror) if args.mavlink_mirror else None
    sim = SimBackend()
    debug = None
    if args.debug_log:
        from openmbot.debug_log import DebugLog
        debug = DebugLog(args.debug_log)
        debug.log("start", argv=sys.argv[1:], host=host_name, protocol=args.protocol)

    def real_factory(address):
        real = make_real_robot(address, args.protocol, os.path.expanduser(args.key), args.port, mirror=mirror)
        real.debug = debug.log if debug is not None else None
        real.diagnostics = LinkDiagnostics(real, host=address)
        return real

    if args.sim_only:
        robot, diagnostics, mode = sim, SimDiagnostics(sim), "sim"
    else:
        real = real_factory(host_name)
        configured = bool(args.host) or os.path.exists(os.path.expanduser(args.key))
        mode = "sim" if args.fake else (args.mode or ("real" if configured else "sim"))
        robot = ModeRobot(sim, real, mode, real_factory=real_factory)
        diagnostics = ModeDiagnostics(robot, SimDiagnostics(sim), real.diagnostics)
    host, _, port = args.listen.rpartition(":")
    token = args.token or (None if host in LOOPBACK else new_token())
    context = tls_context() if args.https else None
    teleop, worker, server = serve(robot, args.listen, token, diagnostics, context, debug.log if debug else None,
                                  calibration=calibration, quad_palette=quad_palette, slam_preview=args.slam_preview)
    scheme = "https" if context else "http"
    where = f"{scheme}://{host_ip(host)}:{port}/" if token else f"{scheme}://{args.listen}/"
    url = where + (f"?token={token}" if token else "")
    print(f"OpenMBot teleop ({mode} mode): open {url}  (Ctrl-C to quit)")
    if context:
        print("First visit shows a certificate warning (self-signed): accept it once on the phone/headset.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        shutdown(robot, teleop, worker, server)
        robot.close()
        if mirror is not None:
            mirror.close()
        if debug is not None:
            debug.close()
    print("teleop ended; robot stopped")


if __name__ == "__main__":
    main()
