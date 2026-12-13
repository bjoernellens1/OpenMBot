"""Sensor data shared by the simulator and the stock F3 reader."""

from dataclasses import dataclass
from typing import Literal


@dataclass(frozen=True)
class SensorSample:
    """Forward-positive wheel angles in radians and range in metres.

    None indicates an unavailable channel. The timestamp is simulator sample
    time or host receipt time, as indicated by the clock domain.
    """

    left_encoder_rad: float | None
    right_encoder_rad: float | None
    range_m: float | None
    timestamp_s: float
    clock_domain: Literal["simulation", "host_receipt"]
