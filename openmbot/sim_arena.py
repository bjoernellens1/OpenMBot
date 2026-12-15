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

    def __init__(self, *, room: Room | None = None, boxes=DEFAULT_BOXES, clock=time.monotonic, sonar_noise=True):
        super().__init__(room=room)
        self.sonar_noise = sonar_noise
        self.boxes = tuple(boxes)
        self._clock = clock
        self._wall = clock()
        self.battery_percent = 100.0
        self._rng = random.Random(7)
        self._locked = False            # echo lock for the edge hysteresis

    def reset(self):
        """Back to the start pose with a full battery and the lease dropped."""
        self.__init__(room=self._room, boxes=self.boxes, clock=self._clock, sonar_noise=self.sonar_noise)

    @property
    def pose(self):
        return self._x, self._y, self._yaw

    @property
    def imu_yaw(self):
        """Gyro-integrated yaw: ideal yaw plus a slow deterministic drift (rad)."""
        return self._yaw + 0.004 * self._time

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
        """Nearest wall/box echo over the 5-beam fan from the sensor position, or None."""
        sx = self._x + SENSOR_FORWARD_M * math.cos(self._yaw)
        sy = self._y + SENSOR_FORWARD_M * math.sin(self._yaw)
        best = math.inf
        for offset in _SONAR_OFFSETS_RAD:
            angle = self._yaw + offset
            dx, dy = math.cos(angle), math.sin(angle)
            best = min(best, self._room._ray_distance(sx, sy, angle),
                       *(box.ray_distance(sx, sy, dx, dy) for box in self.boxes))
        return self._sonar_noise(best)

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

    def read(self):
        snapshot = super().read()
        from dataclasses import replace
        return replace(snapshot, range_m=self.sonar_range())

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
