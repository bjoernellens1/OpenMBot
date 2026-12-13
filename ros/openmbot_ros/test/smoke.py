"""Exercise the installed bridge from a separate ROS process in an isolated DDS domain."""

from collections import defaultdict
import math
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, Range
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage


def smoke(node):
    latest = {}
    samples = defaultdict(dict)

    def receive(label, msg):
        latest[label] = msg
        stamp = msg.header.stamp
        samples[(stamp.sec, stamp.nanosec)][label] = msg

    def transforms(label, msg):
        assert len(msg.transforms) == 1, (label, msg.transforms)
        receive(label, msg.transforms[0])

    transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Odometry, "/odom", lambda m: receive("odom", m), 10)
    node.create_subscription(Imu, "/imu/data_raw", lambda m: receive("imu", m), 10)
    node.create_subscription(Range, "/sonar/front", lambda m: receive("sonar", m), 10)
    node.create_subscription(OccupancyGrid, "/map", lambda m: receive("map", m), transient)
    node.create_subscription(TFMessage, "/tf", lambda m: transforms("tf", m), 10)
    node.create_subscription(TFMessage, "/tf_static", lambda m: transforms("static", m), transient)
    best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    publisher = node.create_publisher(TwistStamped, "/cmd_vel", best_effort)
    stop_client = node.create_client(Trigger, "/openmbot_bridge/stop")

    def wait(description, condition, timeout=5.0):
        end = time.monotonic() + timeout
        while not condition():
            if time.monotonic() >= end:
                raise TimeoutError(description)
            rclpy.spin_once(node, timeout_sec=0.02)

    def spin_for(duration):
        end = time.monotonic() + duration
        wait("spin interval", lambda: time.monotonic() >= end, timeout=duration + 1.0)

    def command(*, x=0.0, yaw=0.0, age=0.0):
        msg = TwistStamped()
        msg.header.stamp = (node.get_clock().now() - Duration(seconds=age)).to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = x
        msg.twist.angular.z = yaw
        return msg

    def pose():
        return latest["odom"].pose.pose

    def moving():
        twist = latest["odom"].twist.twist
        return bool(twist.linear.x or twist.angular.z)

    labels = {"odom", "imu", "sonar", "map", "tf"}

    def coherent():
        return next((sample for sample in samples.values() if labels <= sample.keys()), None)

    wait("discover command subscription", lambda: publisher.get_subscription_count() == 1)
    wait("discover stop service", stop_client.service_is_ready)
    wait("receive coherent sensor/map/TF sample and static frame", lambda: coherent() and "static" in latest)
    data = coherent()
    odom, imu, sonar, grid, tf = (data[key] for key in ("odom", "imu", "sonar", "map", "tf"))
    static = latest["static"]
    assert (odom.header.frame_id, odom.child_frame_id) == ("odom", "base_link")
    assert (tf.header.frame_id, tf.child_frame_id) == ("odom", "base_link")
    assert (static.header.frame_id, static.child_frame_id) == ("base_link", "sonar_link")
    assert tf.transform.rotation == odom.pose.pose.orientation
    assert tf.transform.translation.x == odom.pose.pose.position.x
    assert tf.transform.translation.y == odom.pose.pose.position.y
    assert node.count_publishers("/tf") == node.count_publishers("/tf_static") == 1
    assert imu.header.frame_id == "base_link" and imu.orientation_covariance[0] == -1.0
    assert sonar.header.frame_id == "sonar_link" and sonar.radiation_type == Range.ULTRASOUND
    assert math.isclose(sonar.range, 2.0) and math.isclose(sonar.max_range, 3.0)
    assert math.isclose(sonar.field_of_view, math.pi / 6, rel_tol=1e-6)
    assert grid.header.frame_id == "odom" and grid.info.origin.orientation.w == 1.0
    assert len(grid.data) == grid.info.width * grid.info.height
    assert -1 in grid.data and any(val > 50 for val in grid.data)
    print("PASS topic types, common sample time, occupancy data and single TF authority", flush=True)

    initial = pose()
    malformed = command(x=0.4)
    malformed.twist.linear.y = 1.0
    unstamped = TwistStamped()
    unstamped.twist.linear.x = 0.4
    for rejected in (unstamped, command(x=0.4, age=0.5), command(x=0.4, age=-0.5), malformed):
        publisher.publish(rejected)
        spin_for(0.06)
    assert pose() == initial and not moving()
    print("PASS rejection of unstamped, stale, future and non-planar commands", flush=True)

    publisher.publish(command(x=0.4, yaw=0.5, age=0.12))
    wait("fresh motion after rejected commands", moving)
    wait("ideal yaw rate and lateral acceleration", lambda: (
        latest["imu"].angular_velocity.z == 0.5
        and math.isclose(latest["imu"].linear_acceleration.y, 0.2)
    ))
    node.destroy_publisher(publisher)
    wait("motion stopped after command publisher disappeared", lambda: not moving(), timeout=0.75)
    after_loss = pose()
    distance = math.hypot(after_loss.position.x, after_loss.position.y)
    assert 0.0 < distance < 0.06, distance
    spin_for(0.3)
    assert pose() == after_loss and not moving()
    print("PASS publisher loss, remaining command lifetime and stationary recovery", flush=True)

    publisher = node.create_publisher(TwistStamped, "/cmd_vel", best_effort)
    wait("rediscover command subscription", lambda: publisher.get_subscription_count() == 1)
    end = time.monotonic() + 2.0
    while latest["sonar"].range != math.inf and time.monotonic() < end:
        publisher.publish(command(yaw=1.5))
        spin_for(0.05)
    assert latest["sonar"].range == math.inf and moving()
    queued_before_stop = command(yaw=1.5)
    stopped = stop_client.call_async(Trigger.Request())
    wait("stop service response", stopped.done)
    assert stopped.result().success
    queued_age = node.get_clock().now() - Time.from_msg(queued_before_stop.header.stamp)
    assert queued_age.nanoseconds < 250_000_000
    publisher.publish(queued_before_stop)
    wait("stationary after stop service", lambda: not moving(), timeout=0.15)
    stationary = pose()
    spin_for(0.3)
    assert pose() == stationary and not moving()
    publisher.publish(command(yaw=0.5))
    wait("fresh post-stop command", moving)
    publisher.publish(command())
    wait("stationary after zero command", lambda: not moving(), timeout=0.15)
    print("PASS missing sonar echo, manual stop, stale-in-flight rejection and fresh rearm", flush=True)


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("openmbot_dds_smoke")
    try:
        smoke(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
