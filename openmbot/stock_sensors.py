"""Read-only mBot2 sensor probes through stock CyberPi Live Mode."""

from collections.abc import Callable
from dataclasses import dataclass
import math
import time

from .f3 import F3Session
from .stock import _read_value


_SENSOR_SCRIPT = b"(mbot2.EM_get_angle(1),mbot2.EM_get_angle(2),mbuild.ultrasonic2.get(1))"
_SENSOR_REPLY_LIMIT = 192
_QUAD_CHANNELS = ("L2", "L1", "R1", "R2")
_QUAD_GRAY_SCRIPT = (
    "(" + ",".join(f'mbuild.quad_rgb_sensor.get_gray("{ch}",1)' for ch in _QUAD_CHANNELS) + ")"
).encode("ascii")
_QUAD_GRAY_REPLY_LIMIT = 192


@dataclass(frozen=True)
class StockSensors:
    """Forward-positive wheel angles and range, stamped on host receipt."""

    left_encoder_rad: float
    right_encoder_rad: float
    range_m: float | None
    received_at_s: float


def read_stock_sensors(
    session: F3Session,
    *,
    request_id: int,
    clock: Callable[[], float] = time.monotonic,
) -> StockSensors:
    """Read both encoders and ultrasonic index 1 using a fresh request ID."""
    result = _read_value(
        session, _SENSOR_SCRIPT, request_id=request_id, reply_limit=_SENSOR_REPLY_LIMIT
    )
    received_at_s = clock()
    if type(result) not in (tuple, list) or len(result) != 3:
        raise ValueError("F3 sensor reply must contain two wheel angles and one range")
    if any(type(value) not in (int, float) or not math.isfinite(value) for value in result):
        raise ValueError("F3 sensor values must be finite numbers")

    left_deg, right_deg, range_cm = result
    # The sensor uses its 300 cm limit for missing echoes in some conditions.
    range_m = range_cm / 100 if 3 <= range_cm < 300 else None
    return StockSensors(math.radians(left_deg), -math.radians(right_deg), range_m, received_at_s)


def read_stock_quad_rgb_gray(session: F3Session, *, request_id: int) -> dict[str, float]:
    """Probe the four reflectance channels of the first Quad RGB module."""
    result = _read_value(
        session, _QUAD_GRAY_SCRIPT, request_id=request_id, reply_limit=_QUAD_GRAY_REPLY_LIMIT,
    )
    if type(result) not in (tuple, list) or len(result) != len(_QUAD_CHANNELS):
        raise ValueError("F3 Quad RGB reply must contain four gray values")
    if any(type(value) not in (int, float) or not 0 <= value <= 100 for value in result):
        raise ValueError("F3 Quad RGB gray values must be numeric and within 0 to 100")
    return dict(zip(_QUAD_CHANNELS, result, strict=True))
