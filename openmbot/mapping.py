"""Portable differential-drive dead reckoning and planar sonar occupancy mapping."""

from dataclasses import dataclass
import math
from typing import TYPE_CHECKING

from .model import mbot2_spec

if TYPE_CHECKING:
    from .sim import Snapshot


@dataclass(frozen=True)
class Observation:
    """Timestamped cumulative wheel angles, instantaneous gyro and optional echo.

    Time is in seconds on one monotonic clock. Forward wheel rotation and
    counterclockwise gyro angles are positive. None represents a missing sample.
    """

    time_s: float
    left_encoder_rad: float
    right_encoder_rad: float
    yaw_rate_rps: float | None
    range_m: float | None

    def __post_init__(self):
        if not math.isfinite(self.time_s) or self.time_s < 0:
            raise ValueError("Observation time must be finite and nonnegative")
        if not all(map(math.isfinite, (self.left_encoder_rad, self.right_encoder_rad))):
            raise ValueError("Wheel encoder angles must be finite")
        if self.yaw_rate_rps is not None and not math.isfinite(self.yaw_rate_rps):
            raise ValueError("Yaw rate must be finite when present")
        if self.range_m is not None and (not math.isfinite(self.range_m) or self.range_m <= 0):
            raise ValueError("Range must be finite and positive when present")

    @classmethod
    def from_snapshot(cls, snapshot: "Snapshot") -> "Observation":
        """Extract only the simulator's sensor readings."""
        return cls(
            snapshot.time_s, snapshot.left_encoder_rad, snapshot.right_encoder_rad,
            snapshot.angular_rps, snapshot.range_m,
        )


@dataclass(frozen=True)
class Calibration:
    """Illustrative simulator defaults, with a centered forward-facing sonar.

    Encoder scales multiply wheel angle deltas. The gyro bias is measured at
    rest and subtracted before scaling. Range bias is added after scaling.
    """

    wheel_track_m: float = mbot2_spec.NOMINAL_WHEEL_TRACK_M
    wheel_radius_m: float = mbot2_spec.NOMINAL_WHEEL_RADIUS_M
    left_encoder_scale: float = 1.0
    right_encoder_scale: float = 1.0
    gyro_scale: float = 1.0
    gyro_bias_rps: float = 0.0
    gyro_weight: float = 0.5
    sonar_max_range_m: float = 3.0
    sonar_beam_width_rad: float = math.pi / 6
    sonar_range_scale: float = 1.0
    sonar_range_bias_m: float = 0.0

    def __post_init__(self):
        for name in (
            "wheel_track_m", "wheel_radius_m", "left_encoder_scale", "right_encoder_scale",
            "gyro_scale", "sonar_max_range_m", "sonar_range_scale",
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if not all(map(math.isfinite, (self.gyro_bias_rps, self.sonar_range_bias_m))):
            raise ValueError("Calibration biases must be finite")
        if not 0 <= self.gyro_weight <= 1:
            raise ValueError("gyro_weight must be between zero and one")
        if not 0 < self.sonar_beam_width_rad <= math.pi:
            raise ValueError("sonar_beam_width_rad must be between zero and pi")


@dataclass(frozen=True)
class Pose:
    """Pose relative to the starting point, in metres and counterclockwise radians."""

    x_m: float
    y_m: float
    yaw_rad: float


class OccupancyGrid:
    """Planar occupancy evidence on a fixed grid of square cells."""

    def __init__(
        self, width: int, height: int, resolution_m: float, origin_x_m: float, origin_y_m: float,
    ):
        if type(width) is not int or type(height) is not int or width <= 0 or height <= 0:
            raise ValueError("Grid width and height must be positive integers")
        geometry = resolution_m, origin_x_m, origin_y_m
        if not all(map(math.isfinite, geometry)) or resolution_m <= 0:
            raise ValueError("Grid geometry must be finite with positive resolution")
        self.width = width
        self.height = height
        self.resolution_m = resolution_m
        self.origin_x_m = origin_x_m
        self.origin_y_m = origin_y_m
        self._evidence: list[int | None] = [None] * (width * height)

    def data(self) -> tuple[int, ...]:
        """Return occupancy 0–100 or -1 for unknown, row-major from the lower left."""
        return tuple(
            -1 if evidence is None else round(100 / (1 + math.exp(-evidence / 4)))
            for evidence in self._evidence
        )

    def _add_echo(self, pose: Pose, distance_m: float, beam_width_rad: float) -> None:
        # A nearest echo clears the preceding sector but only locates a hit
        # somewhere on the range arc. Spread occupied evidence across that arc.
        resolution = self.resolution_m
        half_diagonal = resolution / math.sqrt(2)
        near = distance_m - half_diagonal
        far = distance_m + half_diagonal
        sensor_col = (pose.x_m - self.origin_x_m) / resolution
        sensor_row = (pose.y_m - self.origin_y_m) / resolution
        radius_cells = far / resolution
        first_col = max(0, math.floor(sensor_col - radius_cells))
        last_col = min(self.width - 1, math.floor(sensor_col + radius_cells))
        first_row = max(0, math.floor(sensor_row - radius_cells))
        last_row = min(self.height - 1, math.floor(sensor_row + radius_cells))
        beam_cos = math.cos(beam_width_rad / 2)
        forward_x, forward_y = math.cos(pose.yaw_rad), math.sin(pose.yaw_rad)

        for row in range(first_row, last_row + 1):
            dy = (row + 0.5 - sensor_row) * resolution
            for col in range(first_col, last_col + 1):
                dx = (col + 0.5 - sensor_col) * resolution
                distance = math.hypot(dx, dy)
                forward = dx * forward_x + dy * forward_y
                if distance > far or forward < beam_cos * distance:
                    continue
                index = row * self.width + col
                # Fixed increments in quarter log-odds and a bounded history.
                delta = -3 if distance < near else 4
                self._evidence[index] = max(-16, min(16, (self._evidence[index] or 0) + delta))


class Mapper:
    """Incrementally estimate pose and update one grid from calibrated observations."""

    def __init__(
        self, *, width: int = 120, height: int = 120, resolution_m: float = 0.1,
        origin_x_m: float = -6.0, origin_y_m: float = -6.0,
        calibration: Calibration | None = None,
    ):
        self.grid = OccupancyGrid(width, height, resolution_m, origin_x_m, origin_y_m)
        self.calibration = Calibration() if calibration is None else calibration
        self._pose = Pose(0.0, 0.0, 0.0)
        self._previous: Observation | None = None

    def _integrate(self, previous: Observation, obs: Observation) -> Pose:
        calibration = self.calibration
        elapsed = obs.time_s - previous.time_s
        if elapsed <= 0:
            raise ValueError("Observation times must increase strictly")

        left = (
            (obs.left_encoder_rad - previous.left_encoder_rad)
            * calibration.left_encoder_scale * calibration.wheel_radius_m
        )
        right = (
            (obs.right_encoder_rad - previous.right_encoder_rad)
            * calibration.right_encoder_scale * calibration.wheel_radius_m
        )
        turn = (right - left) / calibration.wheel_track_m
        travel = left / 2 + right / 2
        if previous.yaw_rate_rps is not None and obs.yaw_rate_rps is not None:
            start_rate = (previous.yaw_rate_rps - calibration.gyro_bias_rps) * calibration.gyro_scale
            end_rate = (obs.yaw_rate_rps - calibration.gyro_bias_rps) * calibration.gyro_scale
            gyro_rate = start_rate / 2 + end_rate / 2
            # A stop, collision or command boundary can make instantaneous
            # gyros unrepresentative of the interval. Require steady endpoints
            # and coarse agreement with the interval's measured wheel turn.
            # Two resting endpoints can hide an entire finite turn.
            if (
                start_rate * end_rate > 0
                and math.isclose(start_rate, end_rate, rel_tol=0.1, abs_tol=0.05)
                and math.isclose(gyro_rate, turn / elapsed, rel_tol=0.5, abs_tol=0.05)
            ):
                turn = (1 - calibration.gyro_weight) * turn + calibration.gyro_weight * gyro_rate * elapsed

        # Integrate the constant-curvature arc over this sample interval.
        half_turn = turn / 2
        if half_turn:
            travel *= math.sin(half_turn) / half_turn
        yaw = self._pose.yaw_rad
        heading = yaw + half_turn
        if turn:
            yaw += turn
            yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        return Pose(
            self._pose.x_m + travel * math.cos(heading),
            self._pose.y_m + travel * math.sin(heading),
            yaw,
        )

    def update(self, obs: Observation) -> Pose:
        """Accept one new sample. The first sets wheel baselines at the origin."""
        pose = self._pose if self._previous is None else self._integrate(self._previous, obs)
        if obs.range_m is not None:
            calibration = self.calibration
            distance = obs.range_m * calibration.sonar_range_scale + calibration.sonar_range_bias_m
            if 0 < distance <= calibration.sonar_max_range_m:
                self.grid._add_echo(pose, distance, calibration.sonar_beam_width_rad)
        self._pose = pose
        self._previous = obs
        return pose
