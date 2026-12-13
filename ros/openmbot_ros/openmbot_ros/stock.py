"""Publish read-only stock F3 telemetry as ROS 2 messages."""

from openmbot import StockRobot

from .sensor_reader import run_sensor_reader


def main(args=None):
    return run_sensor_reader(
        args, node_name="openmbot_stock", backend="Stock",
        connect_usb=StockRobot.connect_usb,
    )
