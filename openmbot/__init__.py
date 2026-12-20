"""OpenMBot simulator and robot adapters (MAVLink by default, Link as fallback)."""

from .native_robot import NativeRobot
from .robot_factory import connect_robot
from .sensors import SensorSample
from .sim import Robot
from .stock_robot import StockRobot

__all__ = ["MavlinkRobot", "NativeRobot", "Robot", "SensorSample", "StockRobot", "connect_robot"]


def __getattr__(name):
    if name == "MavlinkRobot":  # lazy: needs the optional pymavlink
        from .mavlink_robot import MavlinkRobot
        return MavlinkRobot
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
