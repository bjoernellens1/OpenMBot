"""Exercise the installed native ROS reader over a PTY and two QEMU UARTs."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
import pty
from select import select
import signal
import subprocess
from threading import Event
import time
import tty

import rclpy
from sensor_msgs.msg import JointState, Range

from openmbot import link
from openmbot.sim import Robot, Room
from openmbot.virtual_mbuild import Mbot2Peer
from scripts.probe_link_qemu import connect
from scripts.qemu_mbuild_smoke import _ENCODER_REQUESTS, _RANGE_REQUEST, _read_console, _reply_on_bus


def relay_uart(console, master, stop, requests):
    decoder = link.Decoder()
    while not stop.is_set():
        ready, _, _ = select([master, console], [], [], 0.02)
        if master in ready:
            data = os.read(master, 256)
            if not data:
                raise ConnectionError("PTY closed before detach")
            for byte in data:
                frame = decoder.push(byte)
                if frame is not None:
                    operation, _, _, payload = frame
                    requests.append((operation, payload))
            console.sendall(data)
        if console in ready:
            data = console.recv(256)
            if not data or os.write(master, data) != len(data):
                raise OSError("UART0 closed or PTY write was incomplete")


def wait(node, description, predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while not predicate():
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(description)
        rclpy.spin_once(node, timeout_sec=min(0.02, remaining))


def samples_over_dds(node, console, bus, master):
    joints, ranges, requests = [], [], []
    joint_sub = node.create_subscription(JointState, "/openmbot_native/joint_states", joints.append, 10)
    range_sub = node.create_subscription(Range, "/openmbot_native/sonar/front", ranges.append, 10)
    wait(node, "Discover the native reader and both DDS publishers", lambda: (
        ("openmbot_native", "/") in node.get_node_names_and_namespaces()
        and joint_sub.get_publisher_count() == range_sub.get_publisher_count() == 1
    ))
    subscriptions = node.get_subscriber_names_and_types_by_node("openmbot_native", "/")
    assert {name for name, _ in subscriptions} <= {"/parameter_events"}, subscriptions

    robot = Robot(room=Room(max_x_m=1.5))
    shield = Mbot2Peer(robot)
    stop = Event()
    samples = []
    prior_stamp_ns = 0
    with ThreadPoolExecutor(max_workers=1) as pool:
        relay = pool.submit(relay_uart, console, master, stop, requests)
        try:
            for index, label in enumerate(("rest", "signed_turn", "missing_right_and_range"), start=1):
                if label == "signed_turn":
                    robot.drive(0.0, math.pi / 6, 1.0)
                lossy = label == "missing_right_and_range"
                _reply_on_bus(bus, shield, _ENCODER_REQUESTS[0])
                _reply_on_bus(bus, shield, _ENCODER_REQUESTS[1], corrupt_checksum=lossy)
                range_query_ns = time.time_ns()
                _reply_on_bus(bus, shield, _RANGE_REQUEST, silent=lossy)
                wait(node, f"Receive DDS telemetry for {label}", lambda: min(len(joints), len(ranges)) >= index)
                assert len(joints) == len(ranges) == index, (len(joints), len(ranges))

                joint, sonar = joints[-1], ranges[-1]
                assert joint.name == ["left_wheel_joint", "right_wheel_joint"], joint
                assert len(joint.position) == 2 and not joint.velocity and not joint.effort, joint
                left, right = joint.position
                assert math.isclose(left, 0.0 if label == "rest" else -math.pi / 3), joint
                assert math.isnan(right) if lossy else math.isclose(right, -left), joint
                assert sonar.header.frame_id == "sonar_link" and sonar.radiation_type == Range.ULTRASOUND, sonar
                assert math.isclose(sonar.min_range, 0.03, rel_tol=1e-6) and sonar.max_range == 3.0, sonar
                if lossy:
                    assert math.isnan(sonar.range), sonar
                else:
                    assert math.isclose(sonar.range, robot.read().range_m, abs_tol=0.001), sonar
                stamp = joint.header.stamp
                assert stamp == sonar.header.stamp
                stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                assert prior_stamp_ns < stamp_ns and range_query_ns <= stamp_ns <= time.time_ns(), stamp
                prior_stamp_ns = stamp_ns
                samples.append({
                    "case": label, "left_rad": left, "right_rad": None if lossy else right,
                    "range_m": None if lossy else sonar.range, "header_ns": stamp_ns,
                })

            # Leave a request outstanding when the main thread detaches the PTY.
            _reply_on_bus(bus, shield, _ENCODER_REQUESTS[0], silent=True)
        finally:
            stop.set()
            relay.result(timeout=3.0)

    selectors = (link.ENCODER_STATE, link.RANGE_STATE) * len(samples) + (link.ENCODER_STATE,)
    expected = [(link.HELLO, b"")] + [(link.READ_STATE, bytes((selector,))) for selector in selectors]
    assert requests == expected, requests
    return joints, ranges, samples


def run_reader(node, console, bus):
    master, slave = pty.openpty()
    process = None
    try:
        try:
            tty.setraw(slave)
            process = subprocess.Popen(
                [
                    "ros2", "run", "openmbot_ros", "native_reader", "--ros-args", "-p",
                    f"port:={os.ttyname(slave)}",
                ],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True,
            )
            joints, ranges, samples = samples_over_dds(node, console, bus, master)
        finally:
            os.close(master)
            os.close(slave)

        output, _ = process.communicate(timeout=5.0)
        assert process.returncode == 1 and "Native USB reader failed" in output, output
        drain_deadline = time.monotonic() + 0.3
        wait(node, "Drain DDS after detach", lambda: time.monotonic() >= drain_deadline)
        assert len(joints) == len(ranges) == len(samples), (len(joints), len(ranges))
        return {"samples": samples, "only_read_only_link_requests": True, "fail_closed_on_pty_detach": True}
    finally:
        if process is not None:
            # ros2 run wraps the actual reader process.
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait(timeout=3.0)
            process.stdout.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--uart0", required=True, help="QEMU Link console Unix socket")
    parser.add_argument("--uart2", required=True, help="QEMU mBuild Unix socket")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("openmbot_native_qemu_witness")
    try:
        with connect(args.uart0) as console, connect(args.uart2) as bus:
            _read_console(console, link.STARTUP_DELIMITERS, "public Core native Link boot")
            assert not select([bus], [], [], 0.1)[0], "Unsolicited UART2 traffic during startup"
            report = run_reader(node, console, bus)
        print(json.dumps(report, indent=2, allow_nan=False))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
