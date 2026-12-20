"""Translate the shared simulation SDK to ROS 2 Jazzy messages."""

from array import array
import math

from geometry_msgs.msg import Quaternion, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, JointState, Range
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from openmbot import Robot
from openmbot.mapping import Mapper, Observation


_ODOM_FRAME = "odom"
_BASE_FRAME = "base_link"
_SONAR_FRAME = "sonar_link"
_NS_PER_S = 1_000_000_000
_COMMAND_LIFETIME_NS = 250_000_000
_MAX_LINEAR_MPS = 0.5
_MAX_ANGULAR_RPS = 2.0
_UNOBSERVED = 1.0e6


def _diagonal(*values):
    size = len(values)
    matrix = [0.0] * (size * size)
    matrix[::size + 1] = values
    return matrix


class SimulationBridge(Node):
    def __init__(self):
        super().__init__("openmbot_bridge")
        # The twin launch moves odom to base_footprint and lets robot_state_publisher own
        # the static sensor frames from the URDF; defaults keep the original contract.
        self.declare_parameter("base_frame", _BASE_FRAME)
        self.declare_parameter("static_sonar_tf", True)
        self._base = self.get_parameter("base_frame").value
        self._robot = Robot.connect("sim")
        self._mapper = Mapper()
        self._mapper.update(Observation.from_snapshot(self._robot.read()))
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._system_clock = Clock(clock_type=ClockType.SYSTEM_TIME)
        self._last_step_ns = self._steady_clock.now().nanoseconds
        start = self._system_clock.now()
        self._last_command_stamp_ns = start.nanoseconds
        self._map_load_time = start.to_msg()
        self._tick = 0

        self._odom = self.create_publisher(Odometry, "odom", 10)
        self._imu = self.create_publisher(Imu, "imu/data_raw", 10)
        self._sonar = self.create_publisher(Range, "sonar/front", 10)
        self._map = self.create_publisher(
            OccupancyGrid, "map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._joints = self.create_publisher(JointState, "joint_states", 10)
        self._tf = TransformBroadcaster(self)
        if self.get_parameter("static_sonar_tf").value:
            self._tf_static = StaticTransformBroadcaster(self)
            sonar_transform = TransformStamped()
            sonar_transform.header.stamp = self._map_load_time
            sonar_transform.header.frame_id = _BASE_FRAME
            sonar_transform.child_frame_id = _SONAR_FRAME
            sonar_transform.transform.rotation.w = 1.0
            self._tf_static.sendTransform(sonar_transform)

        self.create_subscription(
            TwistStamped, "cmd_vel", self._command,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.create_subscription(
            Twist, "cmd_vel_unstamped", self._command_unstamped,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.create_service(Trigger, "~/stop", self._stop)
        self.create_timer(0.05, self._publish, clock=self._steady_clock)

    def _command_unstamped(self, msg):
        # Plain Twist publishers (teleop_twist_keyboard) are stamped on receipt.
        stamped = TwistStamped()
        stamped.header.stamp = self._system_clock.now().to_msg()
        stamped.twist = msg
        self._command(stamped)

    def _advance(self):
        now_ns = self._steady_clock.now().nanoseconds
        self._robot.advance((now_ns - self._last_step_ns) / _NS_PER_S)
        self._last_step_ns = now_ns

    def _command(self, msg):
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * _NS_PER_S + stamp.nanosec
        if (
            stamp.nanosec >= _NS_PER_S
            or stamp_ns <= self._last_command_stamp_ns
            or msg.header.frame_id not in ("", _BASE_FRAME)
        ):
            return
        linear, angular = msg.twist.linear, msg.twist.angular
        if (
            any((linear.y, linear.z, angular.x, angular.y))
            or not abs(linear.x) <= _MAX_LINEAR_MPS
            or not abs(angular.z) <= _MAX_ANGULAR_RPS
        ):
            return
        self._advance()
        age_ns = self._system_clock.now().nanoseconds - stamp_ns
        if not 0 <= age_ns < _COMMAND_LIFETIME_NS:
            return
        self._last_command_stamp_ns = stamp_ns
        if linear.x == angular.z == 0.0:
            self._robot.stop()
        else:
            lifetime_s = (_COMMAND_LIFETIME_NS - age_ns) / _NS_PER_S
            self._robot.command_velocity(linear.x, angular.z, lifetime_s)

    def _stop(self, _, response):
        self._advance()
        self._robot.stop()
        # A command already in flight cannot undo this stop.
        self._last_command_stamp_ns = max(
            self._last_command_stamp_ns, self._system_clock.now().nanoseconds,
        )
        response.success = True
        response.message = "Simulator stopped"
        return response

    def _publish(self):
        self._advance()
        stamp = self._system_clock.now().to_msg()
        sample = self._robot.read()
        pose = self._mapper.update(Observation.from_snapshot(sample))

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = _ODOM_FRAME
        odom.child_frame_id = self._base
        odom.pose.pose.position.x = pose.x_m
        odom.pose.pose.position.y = pose.y_m
        odom.pose.pose.orientation = Quaternion(
            z=math.sin(pose.yaw_rad / 2), w=math.cos(pose.yaw_rad / 2),
        )
        odom.pose.covariance = _diagonal(
            1e-4, 1e-4, _UNOBSERVED, _UNOBSERVED, _UNOBSERVED, 1e-4,
        )
        odom.twist.twist.linear.x = sample.linear_mps
        odom.twist.twist.angular.z = sample.angular_rps
        odom.twist.covariance = _diagonal(
            1e-4, _UNOBSERVED, _UNOBSERVED, _UNOBSERVED, _UNOBSERVED, 1e-4,
        )
        self._odom.publish(odom)

        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = odom.child_frame_id
        transform.transform.translation.x = pose.x_m
        transform.transform.translation.y = pose.y_m
        transform.transform.rotation = odom.pose.pose.orientation
        self._tf.sendTransform(transform)

        joints = JointState()
        joints.header.stamp = stamp
        joints.name = ["left_wheel_joint", "right_wheel_joint"]
        joints.position = [sample.left_encoder_rad, sample.right_encoder_rad]
        joints.velocity = [sample.left_wheel_rad_s, sample.right_wheel_rad_s]
        self._joints.publish(joints)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = _BASE_FRAME
        imu.orientation_covariance[0] = -1.0
        imu.angular_velocity.z = sample.angular_rps
        imu.angular_velocity_covariance = _diagonal(_UNOBSERVED, _UNOBSERVED, 1e-6)
        imu.linear_acceleration.y = sample.lateral_accel_mps2
        imu.linear_acceleration_covariance = _diagonal(_UNOBSERVED, 1e-4, _UNOBSERVED)
        self._imu.publish(imu)

        sonar = Range()
        sonar.header.stamp = stamp
        sonar.header.frame_id = _SONAR_FRAME
        sonar.radiation_type = Range.ULTRASOUND
        sonar.field_of_view = self._mapper.calibration.sonar_beam_width_rad
        sonar.min_range = 0.0
        sonar.max_range = self._mapper.calibration.sonar_max_range_m
        sonar.range = math.inf if sample.range_m is None else sample.range_m
        self._sonar.publish(sonar)

        if self._tick % 4 == 0:
            self._publish_map(stamp)
        self._tick += 1

    def _publish_map(self, stamp):
        grid = self._mapper.grid
        msg = OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = _ODOM_FRAME
        msg.info.map_load_time = self._map_load_time
        msg.info.resolution = grid.resolution_m
        msg.info.width = grid.width
        msg.info.height = grid.height
        msg.info.origin.position.x = grid.origin_x_m
        msg.info.origin.position.y = grid.origin_y_m
        msg.info.origin.orientation.w = 1.0
        msg.data = array("b", grid.data())
        self._map.publish(msg)

    def destroy_node(self):
        self._robot.stop()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    bridge = SimulationBridge()
    try:
        rclpy.spin(bridge)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        bridge.destroy_node()
        rclpy.try_shutdown()
