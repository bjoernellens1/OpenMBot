"""Publish the physical mBot2 over Wi-Fi as the same ROS topics as the simulator."""

import math
import os

from geometry_msgs.msg import Quaternion, Twist, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, Imu, JointState, Range
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


from openmbot_ros.bridge import _diagonal, _UNOBSERVED
from openmbot_ros.twin_core import DiffDriveOdometry, LinkSupervisor, MotionGovernor, flu_attitude, open_backend


class RobotBridge(Node):
    def __init__(self, robot=None, connect=None):
        super().__init__("openmbot_bridge")
        self.declare_parameter("host", "")
        self.declare_parameter("protocol", "mavlink")  # "mavlink" (default) or legacy "link"
        self.declare_parameter("port", 0)              # 0 = protocol default (UDP 14550 / TCP 7447)
        self.declare_parameter("mirror_port", 0)       # loopback-only read-only subscriber when nonzero
        self.declare_parameter("key", "~/.config/openmbot/link.key")
        self.declare_parameter("allow_motion", False)
        self.declare_parameter("base_frame", "base_footprint")
        self._allow_motion = self.get_parameter("allow_motion").value
        self._base = self.get_parameter("base_frame").value
        key = os.path.expanduser(self.get_parameter("key").value)
        self._protocol = self.get_parameter("protocol").value
        self._mirror_port = self.get_parameter("mirror_port").value
        if self._mirror_port and (self._allow_motion or self._protocol != "mavlink"):
            raise ValueError("A MAVLink mirror requires motion disabled and protocol=mavlink")

        def open_link(timeout_s):
            if self._mirror_port:
                # Mirror mode is passive: receiving is fed by the loopback subscriber, never by a backend.
                raise RuntimeError("Mirror mode does not open a robot backend")
            connection = open_backend(
                self._protocol, self.get_parameter("host").value, self.get_parameter("port").value,
                key, timeout_s, self._allow_motion,
            )
            if self._telemetry is not None:
                connection.on_datagram = self._telemetry.feed
            return connection

        self._telemetry = None
        if self._protocol == "mavlink" and robot is None:
            from openmbot.mavlink_telemetry import MavlinkTelemetry
            self._telemetry = (MavlinkTelemetry.listen_local(self._mirror_port) if self._mirror_port
                               else MavlinkTelemetry(self.get_parameter("host").value))
        self._connect = connect or open_link
        self._robot = robot
        if self._robot is None and not self._mirror_port:
            self._robot = self._connect(3.0)
        # NOTE: never name this `_clock`: rclpy.Node.get_clock() returns Node._clock.
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._link = LinkSupervisor(backoff_s=1.0)
        self._odom_state = DiffDriveOdometry()
        self._governor = MotionGovernor(self._robot) if self._allow_motion else None

        self._joints = self.create_publisher(JointState, "joint_states", 10)
        self._odom = self.create_publisher(Odometry, "odom", 10)
        self._sonar = self.create_publisher(Range, "sonar/front", 10)
        self._imu = self.create_publisher(Imu, "imu/data", 10)
        self._battery = self.create_publisher(BatteryState, "battery", 10)
        self._tf = TransformBroadcaster(self)
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(TwistStamped, "cmd_vel", self._on_stamped, best_effort)
        self.create_subscription(Twist, "cmd_vel_unstamped", self._on_twist, best_effort)
        self.create_service(Trigger, "~/stop", self._stop)
        self.create_timer(0.05, self._publish, clock=self._steady)
        self.get_logger().info(
            ("Listening for read-only MAVLink on 127.0.0.1:%d" % self._mirror_port) if self._mirror_port
            else "Robot backend connected; motion %s" % ("ENABLED" if self._allow_motion else "disabled"),
        )

    def _now_s(self):
        return self._steady.now().nanoseconds / 1e9

    def _on_stamped(self, msg):
        self._command(msg.twist)

    def _on_twist(self, msg):
        self._command(msg)

    def _command(self, twist):
        if self._governor is None or not self._link.connected:
            return
        try:
            self._governor.command(twist.linear.x, twist.angular.z, self._now_s())
        except Exception as error:  # link failure: the publish tick reconnects
            self._link_lost("Command failed: %s" % error)

    def _link_lost(self, reason):
        if self._link.lost(self._now_s()):
            self.get_logger().error("Link lost (%s); reconnecting every 1 s" % reason)

    def _reconnect(self):
        now = self._now_s()
        if not self._link.attempt_due(now):
            return False
        try:
            robot = self._connect(1.0)
        except Exception as error:
            if self._link.attempt_failed(self._now_s()):
                self.get_logger().warning("Reconnect failed: %s; retrying every 1 s" % error)
            return False
        self._robot = robot
        # Fresh governor: disarmed; motion resumes only on a new nonzero command.
        self._governor = MotionGovernor(robot) if self._allow_motion else None
        self._odom_state.relatch()
        self._link.restored()
        self.get_logger().info("Link reconnected; motion disarmed until a new command")
        return True

    def _stop(self, _, response):
        if not self._link.connected:
            response.success = False
            response.message = "Link down"
            return response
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
        if self._mirror_port:
            if not self._link.connected:
                return  # passive mirror: nothing to reconnect
        elif not self._link.connected and not self._reconnect():
            return
        if self._governor is not None:
            try:
                self._governor.tick(self._now_s())
            except Exception as error:
                self._link_lost("Stop failed: %s" % error)
                return
        try:
            sample = self._telemetry.sensor_sample() if self._mirror_port else self._robot.read_sensors()
        except Exception as error:
            self._link_lost("Sensor read failed: %s" % error)
            return
        stamp = self._sample_stamp(sample)
        snapshot = self._telemetry.snapshot() if self._telemetry is not None else {}
        pose = snapshot.get("pose") if self._mirror_port else None
        if pose is not None or (not self._mirror_port and sample.left_encoder_rad is not None and sample.right_encoder_rad is not None):
            self._publish_motion(stamp, sample, pose)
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
        self._publish_mavlink_extras(stamp, snapshot)

    def _publish_mavlink_extras(self, stamp, snapshot):
        """Imu orientation from ATTITUDE and BatteryState voltage; nothing is published while a stream is stale."""
        if self._telemetry is None:
            return
        orientation = flu_attitude(snapshot)
        if orientation is not None:
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = "imu_link"
            imu.orientation = Quaternion(x=orientation[0], y=orientation[1], z=orientation[2], w=orientation[3])
            imu.orientation_covariance[0] = 0.01  # nominal; not characterised
            imu.angular_velocity_covariance[0] = -1.0     # rates and acceleration are not streamed over MAVLink
            imu.linear_acceleration_covariance[0] = -1.0
            self._imu.publish(imu)
        if snapshot.get("battery_v") is not None:
            battery = BatteryState()
            battery.header.stamp = stamp
            battery.voltage = snapshot["battery_v"]
            battery.present = True
            battery.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
            battery.percentage = float("nan")
            self._battery.publish(battery)

    def _sample_stamp(self, sample):
        """Message stamp: the device acquisition time (docs/TIMING.md) when the sample carries one."""
        now = self.get_clock().now()
        if getattr(sample, "clock_domain", None) == "device_synced":
            age_s = self._now_s() - sample.timestamp_s  # NativeRobot's clock is the host monotonic clock
            if 0.0 <= age_s < 1.0:
                now = now - Duration(seconds=age_s)
        return now.to_msg()

    def _publish_motion(self, stamp, sample, pose=None):
        state = self._odom_state
        if sample.left_encoder_rad is not None and sample.right_encoder_rad is not None:
            joints = JointState()
            joints.header.stamp = stamp
            joints.name = ["left_wheel_joint", "right_wheel_joint"]
            joints.position = [sample.left_encoder_rad, sample.right_encoder_rad]
            self._joints.publish(joints)
            state.update(sample.left_encoder_rad, sample.right_encoder_rad, self._now_s())
        x, y, z, yaw = (pose["x"], pose["y"], pose.get("z", 0.0), pose["yaw"]) if pose else (state.x, state.y, 0.0, state.yaw)
        w, qx, qy, qz = pose["q"] if pose and "q" in pose else (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
        orientation = Quaternion(x=qx, y=qy, z=qz, w=w)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = self._base
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z
        odom.pose.pose.orientation = orientation
        odom.pose.covariance = _diagonal(1e-3, 1e-3, _UNOBSERVED, _UNOBSERVED, _UNOBSERVED, 1e-3)
        odom.twist.twist.linear.x = state.linear
        odom.twist.twist.angular.z = state.angular
        odom.twist.covariance = _diagonal(1e-3, _UNOBSERVED, _UNOBSERVED, _UNOBSERVED, _UNOBSERVED, 1e-3)
        self._odom.publish(odom)

        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = self._base
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = z
        transform.transform.rotation = orientation
        self._tf.sendTransform(transform)

    def destroy_node(self):
        try:
            if self._governor is not None:
                self._governor.stop()
            if self._robot is not None:
                self._robot.close()
        except Exception:
            pass
        if self._telemetry is not None:
            self._telemetry.stop()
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
