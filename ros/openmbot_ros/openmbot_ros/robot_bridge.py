"""Publish the physical mBot2 over Wi-Fi as the same ROS topics as the simulator."""

import math
import os

from geometry_msgs.msg import Quaternion, Twist, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, Range
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from openmbot.native_robot import NativeRobot

from openmbot_ros.bridge import _diagonal, _UNOBSERVED
from openmbot_ros.twin_core import DiffDriveOdometry, MotionGovernor


class RobotBridge(Node):
    def __init__(self, robot=None):
        super().__init__("openmbot_bridge")
        self.declare_parameter("host", "")
        self.declare_parameter("port", 7447)
        self.declare_parameter("key", "~/.config/openmbot/link.key")
        self.declare_parameter("allow_motion", False)
        self.declare_parameter("base_frame", "base_footprint")
        self._allow_motion = self.get_parameter("allow_motion").value
        self._base = self.get_parameter("base_frame").value
        if robot is None:
            key = os.path.expanduser(self.get_parameter("key").value)
            robot = NativeRobot.connect_tcp(
                self.get_parameter("host").value, self.get_parameter("port").value,
                key, timeout_s=3.0, allow_motion=self._allow_motion,
            )
        self._robot = robot
        self._clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._odom_state = DiffDriveOdometry()
        self._governor = MotionGovernor(robot) if self._allow_motion else None

        self._joints = self.create_publisher(JointState, "joint_states", 10)
        self._odom = self.create_publisher(Odometry, "odom", 10)
        self._sonar = self.create_publisher(Range, "sonar/front", 10)
        self._tf = TransformBroadcaster(self)
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(TwistStamped, "cmd_vel", self._on_stamped, best_effort)
        self.create_subscription(Twist, "cmd_vel_unstamped", self._on_twist, best_effort)
        self.create_service(Trigger, "~/stop", self._stop)
        self.create_timer(0.05, self._publish, clock=self._clock)
        self.get_logger().info(
            "Robot backend connected; motion %s" % ("ENABLED" if self._allow_motion else "disabled"),
        )

    def _now_s(self):
        return self._clock.now().nanoseconds / 1e9

    def _on_stamped(self, msg):
        self._command(msg.twist)

    def _on_twist(self, msg):
        self._command(msg)

    def _command(self, twist):
        if self._governor is None:
            return
        try:
            self._governor.command(twist.linear.x, twist.angular.z, self._now_s())
        except Exception as error:  # link failure: keep publishing, report once per command
            self.get_logger().error("Command failed: %s" % error)

    def _stop(self, _, response):
        try:
            if self._governor is not None:
                self._governor.stop()
            response.success = True
            response.message = "Robot stopped" if self._governor else "Motion disabled; nothing to stop"
        except Exception as error:
            response.success = False
            response.message = str(error)
        return response

    def _publish(self):
        if self._governor is not None:
            try:
                self._governor.tick(self._now_s())
            except Exception as error:
                self.get_logger().error("Stop failed: %s" % error)
        try:
            sample = self._robot.read_sensors()
        except Exception as error:
            self.get_logger().error("Sensor read failed: %s" % error)
            return
        stamp = self.get_clock().now().to_msg()
        if sample.left_encoder_rad is not None and sample.right_encoder_rad is not None:
            self._publish_motion(stamp, sample)
        if sample.range_m is not None:
            sonar = Range()
            sonar.header.stamp = stamp
            sonar.header.frame_id = "sonar_link"
            sonar.radiation_type = Range.ULTRASOUND
            sonar.field_of_view = math.radians(30)
            sonar.min_range = 0.03
            sonar.max_range = 3.0
            sonar.range = sample.range_m
            self._sonar.publish(sonar)

    def _publish_motion(self, stamp, sample):
        joints = JointState()
        joints.header.stamp = stamp
        joints.name = ["left_wheel_joint", "right_wheel_joint"]
        joints.position = [sample.left_encoder_rad, sample.right_encoder_rad]
        self._joints.publish(joints)

        state = self._odom_state
        state.update(sample.left_encoder_rad, sample.right_encoder_rad, self._now_s())
        orientation = Quaternion(z=math.sin(state.yaw / 2), w=math.cos(state.yaw / 2))
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = self._base
        odom.pose.pose.position.x = state.x
        odom.pose.pose.position.y = state.y
        odom.pose.pose.orientation = orientation
        odom.pose.covariance = _diagonal(1e-3, 1e-3, _UNOBSERVED, _UNOBSERVED, _UNOBSERVED, 1e-3)
        odom.twist.twist.linear.x = state.linear
        odom.twist.twist.angular.z = state.angular
        odom.twist.covariance = _diagonal(1e-3, _UNOBSERVED, _UNOBSERVED, _UNOBSERVED, _UNOBSERVED, 1e-3)
        self._odom.publish(odom)

        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = self._base
        transform.transform.translation.x = state.x
        transform.transform.translation.y = state.y
        transform.transform.rotation = orientation
        self._tf.sendTransform(transform)

    def destroy_node(self):
        try:
            if self._governor is not None:
                self._governor.stop()
            self._robot.close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    bridge = RobotBridge()
    try:
        rclpy.spin(bridge)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        bridge.destroy_node()
        rclpy.try_shutdown()
