"""Publish a read-only serial sensor sample as ROS 2 messages."""

import math
from time import monotonic_ns

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState, Range


class _UnsupportedSensors(Exception):
    """The serial peer advertises no supported sensors."""


def run_sensor_reader(args, *, node_name, backend, connect_usb):
    rclpy.init(args=args)
    node = None
    try:
        node = Node(node_name, start_parameter_services=False)
        port = node.declare_parameter("port", "").value
        if not port.strip():
            node.get_logger().error("Set 'port' to an explicit local serial port")
            return 1
        # Illustrative beam width pending hardware calibration.
        field_of_view = node.declare_parameter("sonar_field_of_view_rad", math.pi / 6).value
        if not 0.0 < field_of_view <= math.tau:
            node.get_logger().error("'sonar_field_of_view_rad' must be in (0, 2π]")
            return 1

        joints_publisher = node.create_publisher(JointState, "~/joint_states", 10)
        sonar_publisher = node.create_publisher(Range, "~/sonar/front", 10)
        steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        system_clock = Clock(clock_type=ClockType.SYSTEM_TIME)

        try:
            with connect_usb(port) as robot:
                def publish():
                    try:
                        sample = robot.read_sensors()
                    except NotImplementedError as error:
                        raise _UnsupportedSensors from error
                    # Both serial SDKs record host receipt on the monotonic clock.
                    receipt_ns = round(sample.timestamp_s * 1_000_000_000)
                    age = Duration(nanoseconds=max(0, monotonic_ns() - receipt_ns))
                    stamp = (system_clock.now() - age).to_msg()

                    joints = JointState(
                        name=["left_wheel_joint", "right_wheel_joint"],
                        position=[
                            math.nan if angle is None else angle
                            for angle in (sample.left_encoder_rad, sample.right_encoder_rad)
                        ],
                    )
                    joints.header.stamp = stamp
                    sonar = Range(
                        radiation_type=Range.ULTRASOUND, field_of_view=field_of_view,
                        min_range=0.03, max_range=3.0,
                        range=math.nan if sample.range_m is None else sample.range_m,
                    )
                    sonar.header.stamp = stamp
                    sonar.header.frame_id = "sonar_link"
                    joints_publisher.publish(joints)
                    sonar_publisher.publish(sonar)

                node.create_timer(0.2, publish, clock=steady_clock)
                rclpy.spin(node)
        except _UnsupportedSensors:
            node.get_logger().error(f"{backend} USB reader failed (peer advertises no supported sensors)")
            return 1
        except (OSError, ValueError, ImportError) as error:
            node.get_logger().error(f"{backend} USB reader failed ({type(error).__name__})")
            return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
