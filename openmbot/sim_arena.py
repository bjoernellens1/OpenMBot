"""Simulator arena for the browser teleop: the deterministic sim Robot plus boxes, battery and IMU.

Reuses openmbot.sim.Robot (same kinematics, walls and limits). This subclass adds axis-aligned box
obstacles that the sonar ray-casts against and that stop the chassis on contact, a slowly draining
battery, a planar IMU yaw with a small deterministic drift, a floor colour pattern for the quad
colour sensor and a real-time clock adapter (`sync`) so a web server can step it with wall time.
"""

from dataclasses import dataclass
import math
import random
import time

from .telemetry import tilt_from_accel
from .model import mbot2_spec
from .sim import Robot, Room, _BODY_RADIUS_M, _SONAR_OFFSETS_RAD, _SONAR_RANGE_M

SONAR_HYSTERESIS_M = 0.05
SENSOR_FORWARD_M = mbot2_spec.FRAME["sonar_link"].xyz[0]  # sonar_link: midpoint between the transducers
STEP_S = 0.02
IMU_DRIFT_RPS = 0.0002          # residual gyro bias while moving (rad/s)
# Real device sensor periods (s): encoders polled at 100 Hz, ultrasonic push mode ~30 ms, quad colour
# ~10 Hz, IMU fusion ~196 Hz, battery 1 Hz. Jitter is a deterministic fraction of the period.
SENSOR_PERIOD_S = {"enc": 0.010, "sonar": 0.030, "color": 0.100, "imu": 1 / 196.0, "batt": 1.0}
SENSOR_JITTER = {"enc": 0.08, "sonar": 0.03, "color": 0.05, "imu": 0.02, "batt": 0.0}
SONAR_MIN_RANGE_M = 0.03
SONAR_MAX_INCIDENCE_RAD = math.radians(38.0)   # steeper than this the echo reflects away: no return
SONAR_CONE_RAYS = 31


@dataclass(frozen=True)
class Box:
    """Axis-aligned obstacle: centre (x, y) and half extents, metres."""

    x_m: float
    y_m: float
    half_x_m: float
    half_y_m: float

    def ray_distance(self, ox, oy, dx, dy):
        """Distance along the unit ray (ox, oy) + t (dx, dy) to the box, or inf."""
        near, far = 0.0, math.inf
        for origin, direction, centre, half in ((ox, dx, self.x_m, self.half_x_m),
                                                 (oy, dy, self.y_m, self.half_y_m)):
            low, high = centre - half, centre + half
            if abs(direction) < 1e-12:
                if not low <= origin <= high:
                    return math.inf
                continue
            t1, t2 = (low - origin) / direction, (high - origin) / direction
            near, far = max(near, min(t1, t2)), min(far, max(t1, t2))
            if near > far:
                return math.inf
        return near

    def overlaps_disc(self, x, y, radius):
        cx = min(max(x, self.x_m - self.half_x_m), self.x_m + self.half_x_m)
        cy = min(max(y, self.y_m - self.half_y_m), self.y_m + self.half_y_m)
        return math.hypot(x - cx, y - cy) < radius


DEFAULT_BOXES = (
    Box(1.0, 0.0, 0.12, 0.12),
    Box(-1.4, 1.3, 0.5, 0.08),
    Box(-1.2, -1.7, 0.2, 0.3),
    Box(0.6, 2.2, 0.25, 0.25),
    Box(-2.8, 0.0, 0.08, 0.6),
)


class ArenaRobot(Robot):
    """Sim Robot in a room with box obstacles, wall-clock stepping, battery and IMU."""

    def __init__(self, *, room: Room | None = None, boxes=DEFAULT_BOXES, clock=time.monotonic,
                 sonar_noise=True, sonar_forward_m=SENSOR_FORWARD_M):
        super().__init__(room=room)
        self.sonar_noise = sonar_noise
        self.sonar_forward_m = sonar_forward_m
        self.boxes = tuple(boxes)
        self._clock = clock
        self._wall = clock()
        self.battery_percent = 100.0
        self._rng = random.Random(7)
        self._locked = False            # echo lock for the edge hysteresis
        self._imu_drift = 0.0
        self._next = {k: (0.0 if k != 'batt' else 1.0) for k in SENSOR_PERIOD_S}
        self._tick = {k: 0 for k in SENSOR_PERIOD_S}

    def reset(self):
        """Back to the start pose with a full battery and the lease dropped."""
        self.__init__(room=self._room, boxes=self.boxes, clock=self._clock, sonar_noise=self.sonar_noise,
                      sonar_forward_m=self.sonar_forward_m)

    @property
    def pose(self):
        return self._x, self._y, self._yaw

    @property
    def imu_yaw(self):
        """Gyro-integrated yaw: ideal yaw plus the residual bias drift (rad). The robot re-estimates the
        gyro bias at rest, so it only accrues while moving, at IMU_DRIFT_RPS (about 0.7 deg/min)."""
        return self._yaw + self._imu_drift

    def _blocked(self, x, y):
        return any(box.overlaps_disc(x, y, _BODY_RADIUS_M) for box in self.boxes)

    def advance(self, duration_s: float):
        remaining = duration_s
        while remaining > 1e-12:
            step = min(STEP_S, remaining)
            before = self._x, self._y
            moving = self._v or self._w
            super().advance(step)
            if self._blocked(self._x, self._y):
                self._x, self._y = before
                self._collided = True
                self.stop()
            if moving:
                self._imu_drift += IMU_DRIFT_RPS * step
                self.battery_percent = max(0.0, self.battery_percent - step * (0.004 + 0.05 * abs(self._v)))
            else:
                self.battery_percent = max(0.0, self.battery_percent - step * 0.002)
            remaining -= step

    def sync(self):
        """Advance the simulated clock to wall time (call before every command/sample)."""
        now = self._clock()
        dt, self._wall = max(0.0, now - self._wall), now
        if dt:
            self.advance(min(dt, 0.5))

    def sonar_range(self):
        """Echo range of the first surface in the 15 deg half-angle cone, or None (see _cone_echo)."""
        sx = self._x + self.sonar_forward_m * math.cos(self._yaw)
        sy = self._y + self.sonar_forward_m * math.sin(self._yaw)
        best = self._cone_echo(sx, sy, self._yaw)
        if best is not None and best < SONAR_MIN_RANGE_M:
            return None
        return self._sonar_noise(math.inf if best is None else best)

    def _cone_echo(self, sx, sy, yaw):
        """Nearest surface point inside the cone (31 rays over +-max(_SONAR_OFFSETS_RAD)) whose
        incidence angle to the surface normal is under 38 deg; steeper surfaces return nothing."""
        half = max(_SONAR_OFFSETS_RAD)
        best = math.inf
        for k in range(SONAR_CONE_RAYS):
            angle = yaw + half * (2.0 * k / (SONAR_CONE_RAYS - 1) - 1.0)
            dx, dy = math.cos(angle), math.sin(angle)
            dist, (nx, ny) = self._ray_hit(sx, sy, dx, dy)
            if dist < best and -(dx * nx + dy * ny) >= math.cos(SONAR_MAX_INCIDENCE_RAD):
                best = dist
        return best if best < math.inf else None

    def _sonar_noise(self, best):
        """Realistic range noise: Gaussian 3 mm + 0.5 % of range, and hysteresis at the 3 m limit (an echo is
        lost beyond max + 5 cm and regained within max - 5 cm) so an edge hit does not flicker. best may be inf."""
        if not self.sonar_noise:
            return best if best <= _SONAR_RANGE_M else None
        limit = _SONAR_RANGE_M + (SONAR_HYSTERESIS_M if self._locked else -SONAR_HYSTERESIS_M)
        self._locked = best <= limit
        if not self._locked:
            return None
        return min(max(self._rng.gauss(best, 0.003 + 0.005 * best), 0.0), _SONAR_RANGE_M)

    def _ray_hit(self, ox, oy, dx, dy):
        """(distance, outward surface normal) of the first wall or box along the unit ray."""
        room = self._room
        best, normal = math.inf, (0.0, 0.0)
        if dx:
            t = ((room.max_x_m if dx > 0 else room.min_x_m) - ox) / dx
            best, normal = t, (-1.0 if dx > 0 else 1.0, 0.0)
        if dy:
            t = ((room.max_y_m if dy > 0 else room.min_y_m) - oy) / dy
            if t < best:
                best, normal = t, (0.0, -1.0 if dy > 0 else 1.0)
        for box in self.boxes:
            t = box.ray_distance(ox, oy, dx, dy)
            if t < best:
                hx, hy = ox + t * dx, oy + t * dy
                ex, ey = (hx - box.x_m) / box.half_x_m, (hy - box.y_m) / box.half_y_m
                best = t
                normal = (math.copysign(1.0, ex), 0.0) if abs(ex) >= abs(ey) else (0.0, math.copysign(1.0, ey))
        return best, normal

    def read(self):
        snapshot = super().read()
        from dataclasses import replace
        return replace(snapshot, range_m=self.sonar_range())

    def sync_events(self):
        """Like sync(), but also returns the sensor samples that fell due on the way, each with its own
        device time: [{"kind", "t_us", "pose": (x, y, yaw), ...}] in time order. Sensors tick at
        SENSOR_PERIOD_S (with jitter) on the simulated clock, never all at once."""
        now = self._clock()
        dt, self._wall = max(0.0, now - self._wall), now
        target = self._time + min(dt, 0.5)
        out = []
        while True:
            kind = min(self._next, key=self._next.get)
            due = self._next[kind]
            if due > target:
                break
            if due > self._time:
                self.advance(due - self._time)
            self._tick[kind] += 1
            out.append(self._sample(kind, due))
            period = SENSOR_PERIOD_S[kind]
            jitter = SENSOR_JITTER[kind] * period * math.sin(2.399963 * self._tick[kind])   # deterministic
            self._next[kind] = due + period + jitter
        if target > self._time:
            self.advance(target - self._time)
        return out

    def _sample(self, kind, t):
        x, y, yaw = self.pose
        ev = {"kind": kind, "t_us": int(round(t * 1e6)), "pose": (x, y, yaw)}
        if kind == "enc":
            ev.update(left=self._left_encoder, right=self._right_encoder)
        elif kind == "sonar":
            ev["range_m"] = self.sonar_range()
        elif kind == "color":
            ev["colors"] = self.colors()
        elif kind == "imu":
            ev.update(yaw=self.imu_yaw, gyro=self._w)
        elif kind == "batt":
            ev["percent"] = self.battery_percent
        return ev

    def tilt(self):
        """(roll, pitch) in rad from a simulated accelerometer: level plus a little noise."""
        t = self._time
        ax, ay, az = 0.004 * math.sin(7.1 * t), 0.004 * math.sin(5.3 * t + 1.0), 1.0
        return tilt_from_accel(ax, ay, az)

    def colors(self):
        """The four floor patches under the quad sensor as (r, g, b) 0-255 from the floor track."""
        out = []
        for side in mbot2_spec.QUAD_SPOT_Y:      # the spot frames of the model, straight below the sensor
            px = self._x + mbot2_spec.QUAD_X * math.cos(self._yaw) - side * math.sin(self._yaw)
            py = self._y + mbot2_spec.QUAD_X * math.sin(self._yaw) + side * math.cos(self._yaw)
            out.append(floor_rgb(px, py))
        return out


FLOOR_RGB = (200, 204, 208)
# Coloured track painted on the arena floor: rings and lines (x, y in metres, w = width).
TRACK = (
    {"type": "ring", "x": -0.6, "y": -0.1, "r": 0.55, "w": 0.05, "color": "#101010"},
    {"type": "line", "x1": -2.2, "y1": -1.0, "x2": 1.2, "y2": -1.0, "w": 0.06, "color": "#e63946"},
    {"type": "line", "x1": -2.2, "y1": 0.9, "x2": 1.2, "y2": 0.9, "w": 0.06, "color": "#3a86ff"},
    {"type": "ring", "x": 0.3, "y": 1.6, "r": 0.3, "w": 0.06, "color": "#2fbf71"},
)


def _hex_rgb(color):
    return int(color[1:3], 16), int(color[3:5], 16), int(color[5:7], 16)


def floor_rgb(x, y):
    """Floor colour under (x, y): the first painted track primitive covering it, else the base."""
    for item in TRACK:
        if item["type"] == "ring":
            inside = abs(math.hypot(x - item["x"], y - item["y"]) - item["r"]) <= item["w"] / 2
        else:
            x1, y1, x2, y2 = item["x1"], item["y1"], item["x2"], item["y2"]
            dx, dy = x2 - x1, y2 - y1
            u = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy)))
            inside = math.hypot(x - (x1 + u * dx), y - (y1 + u * dy)) <= item["w"] / 2
        if inside:
            return _hex_rgb(item["color"])
    return FLOOR_RGB
