"""Publish read-only native OpenMBot Link telemetry as ROS 2 messages."""

from openmbot import NativeRobot

from .sensor_reader import run_sensor_reader


def main(args=None):
    return run_sensor_reader(
        args, node_name="openmbot_native", backend="Native",
        connect_usb=NativeRobot.connect_usb,
    )
