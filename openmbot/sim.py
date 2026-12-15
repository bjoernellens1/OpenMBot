"""Deterministic differential-drive robot and rectangular room."""

from dataclasses import dataclass
from itertools import chain
import math

from .model import mbot2_spec
from .sensors import SensorSample


_WHEEL_TRACK_M = mbot2_spec.NOMINAL_WHEEL_TRACK_M
_WHEEL_RADIUS_M = mbot2_spec.NOMINAL_WHEEL_RADIUS_M
_BODY_RADIUS_M = mbot2_spec.BODY_RADIUS_M
_WALL_CONTACT_TOLERANCE_M = 1e-12
_SONAR_RANGE_M = mbot2_spec.SONAR_MAX_RANGE_M
_SONAR_OFFSETS_RAD = tuple(map(math.radians, (-15, -7.5, 0, 7.5, 15)))


@dataclass(frozen=True)
class Room:
    """Axis-aligned walls in metres. The robot starts at the origin."""

    min_x_m: float = -4.0
    max_x_m: float = 2.0
    min_y_m: float = -4.0
    max_y_m: float = 4.0

    def __post_init__(self):
        bounds = self.min_x_m, self.max_x_m, self.min_y_m, self.max_y_m
        if not all(map(math.isfinite, bounds)) or not self._fits(0.0, 0.0):
            raise ValueError("Room walls must be finite and enclose the starting chassis")

    def _fits(self, x, y):
        return (
            self.min_x_m + _BODY_RADIUS_M <= x <= self.max_x_m - _BODY_RADIUS_M
            and self.min_y_m + _BODY_RADIUS_M <= y <= self.max_y_m - _BODY_RADIUS_M
        )

    def _reaches_wall(self, start, end):
        # A segmented arc can round a tangency slightly inside the room.
        bounds = ((self.min_x_m, self.max_x_m), (self.min_y_m, self.max_y_m))
        for before, after, (lower, upper) in zip(start, end, bounds):
            if before < after and upper - _BODY_RADIUS_M - after <= _WALL_CONTACT_TOLERANCE_M:
                return True
            if before > after and after - (lower + _BODY_RADIUS_M) <= _WALL_CONTACT_TOLERANCE_M:
                return True
        return False

    def _wall_hits(self, x, y, dx, dy, *, inset_m=0.0):
        wall_x = self.max_x_m - inset_m if dx > 0 else self.min_x_m + inset_m
        wall_y = self.max_y_m - inset_m if dy > 0 else self.min_y_m + inset_m
        hit_x = (wall_x - x) / dx if dx else math.inf
        hit_y = (wall_y - y) / dy if dy else math.inf
        return (hit_x, wall_x), (hit_y, wall_y)

    def _ray_distance(self, x, y, angle):
        (hit_x, _), (hit_y, _) = self._wall_hits(x, y, math.cos(angle), math.sin(angle))
        return min(hit_x, hit_y)


@dataclass(frozen=True)
class Snapshot:
    time_s: float
    x_m: float
    y_m: float
    yaw_rad: float
    range_m: float | None
    linear_mps: float
    angular_rps: float
    left_encoder_rad: float = 0.0
    right_encoder_rad: float = 0.0
    left_wheel_rad_s: float = 0.0
    right_wheel_rad_s: float = 0.0
    lateral_accel_mps2: float = 0.0
    collided: bool = False


class Robot:
    """Experimental SDK backed by a deterministic robot and room model."""

    def __init__(self, *, room: Room | None = None):
        self._room = Room() if room is None else room
        self._time = self._x = self._y = self._yaw = 0.0
        self._v = self._w = self._expires = 0.0
        self._left_encoder = self._right_encoder = 0.0
        self._collided = False

    @classmethod
    def connect(cls, backend: str = "sim", *, room: Room | None = None):
        if backend != "sim":
            raise NotImplementedError(f"Backend not implemented: {backend}")
        return cls(room=room)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.stop()

    def stop(self):
        self._v = self._w = 0.0
        self._expires = self._time

    @staticmethod
    def _wheel_rates(linear_mps, angular_rps):
        turn = angular_rps * (_WHEEL_TRACK_M / 2)
        return (linear_mps - turn) / _WHEEL_RADIUS_M, (linear_mps + turn) / _WHEEL_RADIUS_M

    def _end_time(self, duration_s):
        end_time = self._time + duration_s
        if duration_s < 0 or not math.isfinite(end_time):
            raise ValueError("Duration must be finite and nonnegative")
        return end_time

    def command_velocity(self, linear_mps: float, angular_rps: float, duration_s: float):
        """Set a velocity with a finite lifetime on the simulated clock."""
        end_time = self._end_time(duration_s)
        lifetime = end_time - self._time
        left, right = self._wheel_rates(linear_mps, angular_rps)
        predicted = (
            self._left_encoder + left * lifetime,
            self._right_encoder + right * lifetime,
            angular_rps * lifetime,
            linear_mps * angular_rps,
        )
        if not all(map(math.isfinite, predicted)):
            raise ValueError("Motion parameters must produce finite motion")
        self._collided = False
        if end_time == self._time:
            self.stop()
            return
        self._v, self._w, self._expires = linear_mps, angular_rps, end_time

    def _position_after(self, seconds):
        half_turn = self._w * seconds / 2
        travel = self._v * seconds
        if half_turn:
            travel *= math.sin(half_turn) / half_turn
        direction = self._yaw + half_turn
        return self._x + travel * math.cos(direction), self._y + travel * math.sin(direction)

    def _arc_cuts(self, limit_s):
        quadrant = math.pi / 2
        index = self._yaw / quadrant
        if self._w > 0:
            edge, step = math.floor(index) + 1, 1
        else:
            edge, step = math.ceil(index) - 1, -1
        while (cut := (edge * quadrant - self._yaw) / self._w) < limit_s:
            yield cut
            edge += step

    def _straight_step(self, seconds):
        vx = self._v * math.cos(self._yaw)
        vy = self._v * math.sin(self._yaw)
        (hit_x, wall_x), (hit_y, wall_y) = self._room._wall_hits(
            self._x, self._y, vx, vy, inset_m=_BODY_RADIUS_M,
        )
        traveled = min(seconds, hit_x, hit_y)
        hit_wall = traveled == hit_x or traveled == hit_y
        x = wall_x if traveled == hit_x else self._x + vx * traveled
        y = wall_y if traveled == hit_y else self._y + vy * traveled
        return traveled, hit_wall, (x, y)

    def _arc_step(self, seconds):
        previous_position = (self._x, self._y)
        if not self._v:
            return seconds, False, previous_position
        # A circle repeats after one turn. Between quadrant cuts both coordinates are monotonic.
        limit = min(seconds, math.tau / abs(self._w))
        previous = 0.0
        for candidate in chain(self._arc_cuts(limit), (limit,)):
            position = self._position_after(candidate)
            if self._room._fits(*position):
                if self._room._reaches_wall(previous_position, position):
                    return candidate, True, position
                previous = candidate
                previous_position = position
                continue
            for _ in range(48):
                midpoint = previous + (candidate - previous) / 2
                position = self._position_after(midpoint)
                if self._room._fits(*position):
                    previous = midpoint
                    previous_position = position
                else:
                    candidate = midpoint
            return previous, True, previous_position
        return seconds, False, self._position_after(seconds)

    def advance(self, duration_s: float):
        """Advance simulated time. Contact with a wall stops both wheels."""
        end_time = self._end_time(duration_s)
        motion = min(end_time, self._expires) - self._time
        if motion > 0:
            if self._v and not self._w:
                traveled, self._collided, position = self._straight_step(motion)
            else:
                traveled, self._collided, position = self._arc_step(motion)
            left, right = self._wheel_rates(self._v, self._w)
            self._x, self._y = position
            end_yaw = self._yaw + self._w * traveled
            self._yaw = math.atan2(math.sin(end_yaw), math.cos(end_yaw))
            self._left_encoder += left * traveled
            self._right_encoder += right * traveled
        self._time = end_time
        if self._collided or self._time >= self._expires:
            self.stop()

    def drive(self, linear_mps: float, angular_rps: float, duration_s: float):
        """Run one finite command and advance the clock through it without sleeping."""
        self.command_velocity(linear_mps, angular_rps, duration_s)
        self.advance(duration_s)

    def read(self) -> Snapshot:
        """Sample the room and ideal wheel and planar IMU state at the current time."""
        distance = min(
            self._room._ray_distance(self._x, self._y, self._yaw + offset)
            for offset in _SONAR_OFFSETS_RAD
        )
        left, right = self._wheel_rates(self._v, self._w)
        return Snapshot(
            self._time, self._x, self._y, self._yaw,
            distance if distance <= _SONAR_RANGE_M else None,
            self._v, self._w, self._left_encoder, self._right_encoder,
            left, right, self._v * self._w, self._collided,
        )

    def read_sensors(self) -> SensorSample:
        """Sample the encoders and range on the current simulation clock."""
        snapshot = self.read()
        return SensorSample(
            snapshot.left_encoder_rad, snapshot.right_encoder_rad,
            snapshot.range_m, snapshot.time_s, "simulation",
        )
