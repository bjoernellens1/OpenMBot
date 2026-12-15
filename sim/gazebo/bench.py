"""Run a bounded motion and sensor check against an isolated Gazebo mBot2."""

import argparse
import json
import math
from pathlib import Path
from statistics import median
import subprocess
import threading
import time

import numpy as np

from openmbot.model.mbot2_spec import WHEEL_RADIUS_M, WHEEL_TRACK_M


WORLD = "/world/bench"
ROBOT = "/openmbot"
JOINTS = ("left_wheel_joint", "right_wheel_joint")
CONTACT_TOPIC = f"{ROBOT}/contacts"
RPM_LIMIT = 250 * math.tau / 60


def stamp(message):
    tick = message.header.stamp
    return tick.sec + tick.nsec * 1e-9


def vector(message):
    return [message.x, message.y, message.z]


def quaternion(message):
    return [message.w, message.x, message.y, message.z]


def echo(scan, rng):
    """First near-normal specular return in the beam, with slant distance in metres."""
    ranges = np.asarray(scan.ranges, dtype=float).reshape(scan.vertical_count, scan.count)
    yaw = scan.angle_min + np.arange(scan.count) * scan.angle_step
    pitch = scan.vertical_angle_min + np.arange(scan.vertical_count) * scan.vertical_angle_step
    yy, pp = np.meshgrid(yaw, pitch)
    directions = np.stack((np.cos(pp) * np.cos(yy), np.cos(pp) * np.sin(yy), np.sin(pp)), axis=-1)
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges < scan.range_max)
    points = directions * np.where(valid, ranges, 0.0)[..., None]
    centre = ranges[1:-1, 1:-1]
    normal = np.cross(points[1:-1, 2:] - points[1:-1, :-2], points[2:, 1:-1] - points[:-2, 1:-1])
    incidence = np.abs(np.sum(normal * directions[1:-1, 1:-1], axis=-1))
    # Neighbours must be nearby so a foreground edge is not interpreted as one plane.
    nearby = valid[1:-1, 1:-1].copy()
    for neighbour, finite in ((ranges[1:-1, 2:], valid[1:-1, 2:]),
                              (ranges[1:-1, :-2], valid[1:-1, :-2]),
                              (ranges[2:, 1:-1], valid[2:, 1:-1]),
                              (ranges[:-2, 1:-1], valid[:-2, 1:-1])):
        safe_range = np.where(nearby, centre, 0.0)
        nearby &= finite & (np.abs(np.where(finite, neighbour, 0.0) - safe_range) < 0.03 + 0.08 * safe_range)
    limit = math.radians(15)
    beam = directions[1:-1, 1:-1, 0] >= math.cos(limit)
    magnitude = np.linalg.norm(normal, axis=-1)
    accepted = nearby & beam & (magnitude > 1e-12) & (incidence >= magnitude * math.cos(limit))
    if not np.any(accepted):
        return None
    return round(float(np.clip(np.min(centre[accepted]) + rng.normal(0.0, 0.007),
                               scan.range_min, scan.range_max)), 2)


class Bench:
    def __init__(self, trace):
        import gz.msgs10  # installs the generated gz.msgs package alias
        from gz.msgs import (contacts_pb2, double_pb2, image_pb2, imu_pb2,
                               laserscan_pb2, model_pb2, pose_v_pb2)
        from gz.transport13 import Node

        self.node = Node()
        self.lock = threading.Lock()
        self.trace = trace
        self.rng = np.random.default_rng(42)
        self.samples = {}
        self.ground = {}
        self.clock = 0.0
        self.double = double_pb2.Double
        self.commands = [self.node.advertise(f"{ROBOT}/{side}/cmd_rad_s", self.double)
                         for side in ("left", "right")]
        self.node.subscribe(pose_v_pb2.Pose_V, f"{WORLD}/pose/info", self.on_pose)
        self.node.subscribe(model_pb2.Model, f"{ROBOT}/joints", self.on_joints)
        self.node.subscribe(imu_pb2.IMU, f"{ROBOT}/imu", self.on_imu)
        self.node.subscribe(laserscan_pb2.LaserScan, f"{ROBOT}/sonar/raw", self.on_sonar)
        self.node.subscribe(contacts_pb2.Contacts, CONTACT_TOPIC, self.on_contact)
        for channel in range(4):
            self.node.subscribe(image_pb2.Image, f"{ROBOT}/ground/{channel}",
                                lambda image, channel=channel: self.on_ground(image, channel))

    def record(self, t, kind, value):
        with self.lock:
            self.samples.setdefault(kind, []).append((t, value))
            self.trace.write(json.dumps({"t": t, "kind": kind, "value": value}, allow_nan=False) + "\n")

    def on_pose(self, message):
        for pose in message.pose:
            if pose.name == "openmbot":
                t = stamp(message)
                self.record(t, "truth", [*vector(pose.position), *quaternion(pose.orientation)])
                self.clock = t
                return

    def on_joints(self, message):
        joints = {joint.name.rsplit("::", 1)[-1]: joint.axis1 for joint in message.joint}
        t = stamp(message)
        if all(name in joints for name in JOINTS):
            self.record(t, "wheels", [[joints[name].position, joints[name].velocity] for name in JOINTS])

    def on_imu(self, message):
        self.record(stamp(message), "imu", [vector(message.linear_acceleration), vector(message.angular_velocity)])

    def on_sonar(self, message):
        self.record(stamp(message), "sonar", echo(message, self.rng))

    def on_ground(self, message, channel):
        if len(message.data) < 3 or message.width < 1:
            return
        pixels = np.ndarray((message.height, message.width, 3), dtype=np.uint8,
                            buffer=message.data, strides=(message.step, 3, 1))
        rgb = pixels.mean(axis=(0, 1)).round().astype(int).tolist()
        t = stamp(message)
        with self.lock:
            self.ground[channel] = (t, rgb)
            if len(self.ground) != 4 or any(value[0] != t for value in self.ground.values()):
                return
            spots = [self.ground[i][1] for i in range(4)]
        self.record(t, "rgb", spots)

    def on_contact(self, message):
        self.record(stamp(message), "contact", bool(message.contact))

    def send(self, linear, yaw_rate):
        differential = yaw_rate * WHEEL_TRACK_M / 2.0
        speeds = (linear - differential, linear + differential)
        limit = max(WHEEL_RADIUS_M, max(abs(v) for v in speeds) / RPM_LIMIT)
        for pub, speed in zip(self.commands, speeds):
            pub.publish(self.double(data=speed / limit))

    def drive(self, seconds, *, linear=0.0, yaw_rate=0.0, delay=0.0, gain=1.0, tau=0.0):
        start = self.clock
        self.record(start, "command", [linear, yaw_rate])
        deadline = time.monotonic() + 50
        elapsed = 0.0
        while elapsed < seconds:
            if time.monotonic() > deadline:
                raise TimeoutError("Gazebo simulation clock paused or too slow")
            response = 0.0 if elapsed < delay else gain
            if response and tau:
                response *= -math.expm1(-(elapsed - delay) / tau)
            self.send(response * linear, response * yaw_rate)
            time.sleep(0.006)
            elapsed = self.clock - start
        return start, self.clock


def window(rows, bounds):
    return [(t, value) for t, value in rows if bounds[0] <= t <= bounds[1]]


def summarize(bench, stationary, straight, turn):
    with bench.lock:
        samples = {kind: list(rows) for kind, rows in bench.samples.items()}
    for kind in ("truth", "wheels", "imu", "sonar", "rgb", "contact"):
        if len(samples.get(kind, [])) < 2:
            raise RuntimeError(f"no usable Gazebo messages for {kind}")
    if not any(value for _, value in samples["contact"]):
        raise RuntimeError("no ground contact detected")
    sensor_rates = {}
    for kind in ("wheels", "imu", "sonar", "rgb"):
        readings = samples[kind]
        sensor_rates[kind] = round((len(readings) - 1) / (readings[-1][0] - readings[0][0]), 1)
    idle = window(samples["truth"], stationary)
    forward = window(samples["truth"], straight)
    rotation = window(samples["truth"], turn)
    if min(len(idle), len(forward), len(rotation)) < 2:
        raise RuntimeError("missing timestamped chassis ground truth")
    origin, finish = forward[0][1], forward[-1][1]
    dx = finish[0] - origin[0]
    dy = finish[1] - origin[1]
    qw, qx, qy, qz = rotation[-1][1][3:]
    heading = math.atan2(2 * (qw*qz + qx*qy), 1 - 2 * (qy*qy + qz*qz))
    echoes = [z for _, z in window(samples["sonar"], stationary) if z is not None]
    late_wheels = window(samples["wheels"], (straight[1] - 0.45, straight[1] - 0.05))
    wheel_m_s = WHEEL_RADIUS_M * np.mean([[wheel[1] for wheel in pair] for _, pair in late_wheels], axis=0)
    # Check that the run proves model motion and sensing, with room for contact settling.
    if not (0.15 < dx < 0.40 and abs(dy) < 0.05 and 0.6 < heading < 1.5):
        raise RuntimeError(f"bad chassis motion: forward {dx:.3f}, lateral {dy:.3f}, yaw {heading:.3f}")
    if not echoes or not 1.25 < np.median(echoes) < 1.53:
        raise RuntimeError(f"initial forward wall not observed: {echoes}")
    colour_samples = [spots for _, spots in window(samples["rgb"], straight)]
    if not any(red > 1.4 * blue for spots in colour_samples for red, _, blue in spots):
        raise RuntimeError("quad ground sensor missed the red calibration stripe")
    if abs(idle[-1][1][2] - WHEEL_RADIUS_M) > 0.01:
        raise RuntimeError("chassis did not settle at wheel radius")
    if min(sensor_rates["sonar"], sensor_rates["rgb"]) < 10 or sensor_rates["imu"] < 100 or not 45 <= sensor_rates["wheels"] <= 55:
        raise RuntimeError(f"sensors did not run at usable rates: {sensor_rates}")
    return {"sensor_hz": sensor_rates, "straight_m": round(dx, 4), "lateral_m": round(dy, 4),
            "idle_axle_z_m": round(idle[-1][1][2], 4), "yaw_rad": round(heading, 4),
            "wall_echo_m": round(float(np.median(echoes)), 3),
            "wheel_steady_m_s": wheel_m_s.round(4).tolist(),
            "rgb_example": samples["rgb"][0][1]}


def place_at_ramp():
    request = f'name: "openmbot" position {{ y: -0.85 z: {WHEEL_RADIUS_M + 0.001} }} orientation {{ w: 1 }}'
    service = subprocess.run(
        ["gz", "service", "-s", f"{WORLD}/set_pose/blocking", "--reqtype", "gz.msgs.Pose",
         "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", request],
        capture_output=True, text=True, timeout=9, check=True,
    )
    if "data: true" not in service.stdout:
        raise RuntimeError(f"Gazebo could not place the chassis in the ramp lane: {service.stdout.strip()}")


def check_ramp(bench, stationary, climbing):
    with bench.lock:
        truth = list(bench.samples["truth"])
        imu = list(bench.samples["imu"])
    start = window(truth, stationary)[-1][1]
    end = window(truth, climbing)[-1][1]
    rise = end[2] - start[2]
    uphill = window(imu, (climbing[1] - 0.45, climbing[1] - 0.1))
    pitch = math.degrees(math.asin(min(1.0, abs(median(value[0][0] for _, value in uphill)) / 9.81)))
    if not 0.020 < rise < 0.090 or not 4.0 < pitch < 12.0:
        raise RuntimeError(f"ramp check failed with rise {rise:.3f} m and IMU tilt {pitch:.1f} degrees")
    return {"ramp_rise_m": round(rise, 4), "imu_pitch_deg": round(pitch, 2)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ramp", action="store_true", help="run the ramp lane instead of the flat sequence")
    parser.add_argument("--out", type=Path, required=True, help="new timestamped trace file")
    parser.add_argument("--drive-fit", type=Path, help="effective teleop delay, gain and time constant from fit_drive")
    args = parser.parse_args()
    response = dict(delay=0.0, gain=0.9885, tau=0.10)
    if args.drive_fit is not None:
        fit = json.loads(args.drive_fit.read_text())
        response = dict(delay=fit["delay_s"], gain=fit["gain"], tau=fit["tau_s"])
    with args.out.open("x") as trace:
        if args.ramp:
            place_at_ramp()
        bench = Bench(trace)
        deadline = time.monotonic() + 45
        while bench.clock <= 0.0:
            if time.monotonic() > deadline:
                raise TimeoutError("no world pose received on the selected Gazebo partition")
            time.sleep(0.02)
        try:
            if args.ramp:
                stationary = bench.drive(0.8)
                climbing = bench.drive(3.9, linear=0.16, **response)
                results = check_ramp(bench, stationary, climbing)
            else:
                stationary = bench.drive(0.8)
                straight = bench.drive(2.4, linear=0.12, **response)
                bench.drive(0.55)
                turn = bench.drive(1.25, yaw_rate=0.9)
                bench.drive(0.25)
                results = summarize(bench, stationary, straight, turn)
            print(json.dumps(results, indent=2))
        finally:
            bench.send(0.0, 0.0)
            # Finish callbacks before closing the trace.
            for topic in (f"{WORLD}/pose/info", f"{ROBOT}/joints", f"{ROBOT}/imu",
                          f"{ROBOT}/sonar/raw", CONTACT_TOPIC,
                          *(f"{ROBOT}/ground/{i}" for i in range(4))):
                bench.node.unsubscribe(topic)


if __name__ == "__main__":
    main()
