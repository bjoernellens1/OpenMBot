"""Exercise the installed stock reader over a POSIX PTY and ROS DDS."""

import math
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import sys
import time

import rclpy
from sensor_msgs.msg import JointState, Range

from openmbot.f3 import _encode

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tests"))
from test_f3_stock_usb_pty import ONLINE, SENSOR_SCRIPT, reply


def receive(peer, count, deadline):
    data = bytearray()
    while len(data) < count:
        readable, _, _ = select.select([peer], [], [], max(0.0, deadline - time.monotonic()))
        if not readable:
            raise TimeoutError(f"Received {data.hex()} while waiting for {count} serial bytes")
        chunk = peer.read(count - len(data))
        assert chunk, "Serial peer reached end of stream"
        data.extend(chunk)
    return bytes(data)


def request(peer, script, indices, deadline):
    frame = receive(peer, len(script) + 12, deadline)
    index = frame[6:8]
    body = b"\x28\x01" + index + len(script).to_bytes(2, "little") + script
    assert frame == _encode(body), frame.hex()
    assert index not in indices, "Reused a serial request ID"
    indices.add(index)
    return index


def wait(node, description, condition, timeout):
    deadline = time.monotonic() + timeout
    while not condition():
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(description)
        rclpy.spin_once(node, timeout_sec=min(0.02, remaining))


def witness(node, peer, process):
    joints, ranges = [], []
    joint_sub = node.create_subscription(JointState, "/openmbot_stock/joint_states", joints.append, 10)
    range_sub = node.create_subscription(Range, "/openmbot_stock/sonar/front", ranges.append, 10)

    deadline = time.monotonic() + 8.0
    assert receive(peer, len(ONLINE), deadline) == ONLINE
    indices = set()
    ready = request(peer, b"1", indices, deadline)
    wait(node, "Discover the stock node and both publishers", lambda: (
        ("openmbot_stock", "/") in node.get_node_names_and_namespaces()
        and joint_sub.get_publisher_count() == range_sub.get_publisher_count() == 1
    ), 0.9)
    subscriptions = node.get_subscriber_names_and_types_by_node("openmbot_stock", "/")
    assert {name for name, _ in subscriptions} <= {"/parameter_events"}, subscriptions
    peer.write(reply(ready, b"1"))

    cases = (
        (b"(90, 180, 42.5)", (math.pi / 2, -math.pi), 0.425),
        (b"(-135, -45, 300)", (-3 * math.pi / 4, math.pi / 4), None),
    )
    for count, (payload, positions, distance) in enumerate(cases, start=1):
        index = request(peer, SENSOR_SCRIPT, indices, time.monotonic() + 3.0)
        sent_ns = time.time_ns()
        peer.write(reply(index, payload))
        wait(node, "Receive stock wheel angles and range", lambda: (
            min(len(joints), len(ranges)) >= count
        ), 3.0)

        joint, sonar = joints[count - 1], ranges[count - 1]
        assert joint.name == ["left_wheel_joint", "right_wheel_joint"], joint.name
        assert len(joint.position) == 2 and not joint.velocity and not joint.effort, joint
        assert all(
            math.isclose(actual, expected) for actual, expected in zip(joint.position, positions)
        ), joint
        assert sonar.header.frame_id == "sonar_link" and sonar.radiation_type == Range.ULTRASOUND, sonar
        if distance is None:
            assert math.isnan(sonar.range), sonar
        else:
            assert math.isclose(sonar.range, distance, rel_tol=1e-6), sonar
        stamp = joint.header.stamp
        assert stamp == sonar.header.stamp, (joint.header, sonar.header)
        assert 0 < sent_ns <= stamp.sec * 1_000_000_000 + stamp.nanosec <= time.time_ns(), stamp

    request(peer, SENSOR_SCRIPT, indices, time.monotonic() + 3.0)
    peer.close()
    output, _ = process.communicate(timeout=5.0)
    assert process.returncode > 0 and "Stock USB reader failed" in output, output

    drain_deadline = time.monotonic() + 0.3
    wait(node, "Drain DDS after serial detach", lambda: time.monotonic() >= drain_deadline, 1.0)
    assert len(joints) == len(ranges) == len(cases), (joints, ranges)
    print("PASS stock F3 read-only requests, DDS wheel and range samples, and fail-closed PTY detach")


def main():
    rclpy.init()
    node = rclpy.create_node("openmbot_stock_pty_witness")
    try:
        master, slave = pty.openpty()
        with os.fdopen(master, "r+b", buffering=0) as peer:
            try:
                process = subprocess.Popen(
                    [
                        "ros2", "run", "openmbot_ros", "stock_reader", "--ros-args", "-p",
                        f"port:={os.ttyname(slave)}",
                    ],
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True,
                )
                try:
                    witness(node, peer, process)
                finally:
                    # ros2 run wraps the reader in another process.
                    try:
                        os.killpg(process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    process.wait(timeout=3.0)
                    process.stdout.close()
            finally:
                os.close(slave)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
