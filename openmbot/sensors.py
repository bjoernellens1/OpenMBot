"""Sensor data shared by the simulator and the stock F3 reader."""

from dataclasses import dataclass
from typing import Literal


@dataclass(frozen=True)
class SensorSample:
    """Forward-positive wheel angles in radians and optional range in metres.

    The timestamp is simulator sample time or stock host receipt time, as
    indicated by the clock domain. None indicates unavailable range.
    """

    left_encoder_rad: float
    right_encoder_rad: float
    range_m: float | None
    timestamp_s: float
    clock_domain: Literal["simulation", "host_receipt"]
