"""Read-only encoder and ultrasonic telemetry from stock CyberPi Live Mode."""

from collections.abc import Callable
from dataclasses import dataclass
import math
import time

from .f3 import F3Session
from .stock import _read_value


_SENSOR_SCRIPT = b"(mbot2.EM_get_angle(1),mbot2.EM_get_angle(2),mbuild.ultrasonic2.get(1))"
_SENSOR_REPLY_LIMIT = 192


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
