"""Sensor data shared by the SDK backends."""

from dataclasses import dataclass
from typing import Literal


@dataclass(frozen=True)
class SensorSample:
    """Forward-positive wheel angles in radians and range in metres.

    None indicates an unavailable channel. The timestamp is simulator sample
    time, host receipt time, or the device acquisition time converted to the host clock
    ("device_synced"; see docs/TIMING.md), as indicated by the clock domain. device_time_us is the
    robot's esp_timer stamp of the newest encoder sample and range_device_time_us the range
    sample's; both are None unless the robot supplied them.
    """

    left_encoder_rad: float | None
    right_encoder_rad: float | None
    range_m: float | None
    timestamp_s: float
    clock_domain: Literal["simulation", "host_receipt", "device_synced"]
    device_time_us: int | None = None
    range_device_time_us: int | None = None
