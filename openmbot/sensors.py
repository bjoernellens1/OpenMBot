"""Sensor data shared by the SDK backends."""

from dataclasses import dataclass
from typing import Literal


@dataclass(frozen=True)
class SensorSample:
    """Forward-positive wheel angles in radians and range in metres.

    The clock domain identifies simulator sample time or host receipt time.
    None indicates an unavailable channel.
    """

    left_encoder_rad: float | None
    right_encoder_rad: float | None
    range_m: float | None
    timestamp_s: float
    clock_domain: Literal["simulation", "host_receipt"]
