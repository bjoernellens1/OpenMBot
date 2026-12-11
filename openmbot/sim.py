"""Deterministic idealized motion and one wall; no physical robot I/O."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Snapshot:
    time_s: float
    x_m: float
    y_m: float
    yaw_rad: float
    range_m: float | None
    linear_mps: float
    angular_rps: float


class Robot:
    """Minimal experimental SDK, currently supporting simulation only."""

    def __init__(self):
        self._time = self._x = self._y = self._yaw = 0.0
        self._v = self._w = 0.0

    @classmethod
    def connect(cls, backend: str = "sim"):
        if backend != "sim":
            raise NotImplementedError(f"Backend not implemented: {backend}")
        return cls()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.stop()

    def stop(self):
        self._v = self._w = 0.0

    def drive(self, linear_mps: float, angular_rps: float, duration_s: float):
        """Advance ideal simulated time, then stop; no sleeping or hardware."""
        if not all(map(math.isfinite, (linear_mps, angular_rps, duration_s))):
            raise ValueError("Motion parameters must be finite")
        if duration_s < 0:
            raise ValueError("Duration must be nonnegative")
        self._v, self._w = linear_mps, angular_rps
        theta = self._yaw
        end = theta + angular_rps * duration_s
        if abs(angular_rps) < 1e-9:
            self._x += linear_mps * duration_s * math.cos(theta)
            self._y += linear_mps * duration_s * math.sin(theta)
        else:
            radius = linear_mps / angular_rps
            self._x += radius * (math.sin(end) - math.sin(theta))
            self._y += radius * (math.cos(theta) - math.cos(end))
        self._yaw = math.atan2(math.sin(end), math.cos(end))
        self._time += duration_s
        self.stop()

    def read(self) -> Snapshot:
        """Range to a single ideal wall at x=2 m, if in front and in range."""
        forward = math.cos(self._yaw)
        distance = (2.0 - self._x) / forward if abs(forward) > 1e-9 else -1
        return Snapshot(
            self._time, self._x, self._y, self._yaw,
            distance if 0 <= distance <= 3.0 else None,
            self._v, self._w,
        )
