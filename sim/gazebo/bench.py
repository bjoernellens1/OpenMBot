"""Run a bounded motion and sensor check against an isolated Gazebo mBot2."""

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
from statistics import median
import subprocess
import threading
import time

import numpy as np

from openmbot.model import mbot2_spec as spec
from openmbot.model.mbot2_spec import WHEEL_RADIUS_M
from sim.gazebo.drive_control import DriveController, load_profile
from sim.gazebo.generate import CHASSIS_COLLISIONS


WORLD = "/world/bench"
ROBOT = "/openmbot"
SIDES = ("left", "right")
JOINTS = tuple(f"{side}_wheel_joint" for side in SIDES)
CONTACT_TOPIC = f"{ROBOT}/contacts"
RPM_LIMIT = 250 * math.tau / 60
# The physical ESP32 uses nominal geometry to convert a body command to shield RPM.
SHIELD_RADIUS_M = 0.0325
SHIELD_HALF_TRACK_M = 0.056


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
    def __init__(self, trace, *, wheel_contacts=False, tuning=None, turn=None):
        import gz.msgs10  # installs the generated gz.msgs package alias
        from gz.msgs import (contacts_pb2, double_pb2, double_v_pb2, image_pb2, imu_pb2,
                               laserscan_pb2, model_pb2, pose_v_pb2)
        from gz.transport13 import Node

        self.node = Node()
        self.lock = threading.Lock()
        self.trace = trace
        self.rng = np.random.default_rng(42)
        self.samples = {}
        self.controller = DriveController(tuning, turn=turn) if tuning is not None else None
        self.last_contact = {}
        self.ground = {}
        self.clock = 0.0
        self.double = double_pb2.Double
        self.commands = [self.node.advertise(f"{ROBOT}/{side}/cmd_rad_s", self.double)
                         for side in SIDES]
        for side in SIDES:
            self.node.subscribe(double_v_pb2.Double_V, f"{ROBOT}/{side}/motor",
                                lambda msg, side=side: self.record(msg.data[0], f"motor_{side}", list(msg.data[1:])))
        self.node.subscribe(pose_v_pb2.Pose_V, f"{WORLD}/pose/info", self.on_pose)
        self.node.subscribe(model_pb2.Model, f"{ROBOT}/joints", self.on_joints)
        self.node.subscribe(imu_pb2.IMU, f"{ROBOT}/imu", self.on_imu)
        self.node.subscribe(laserscan_pb2.LaserScan, f"{ROBOT}/sonar/raw", self.on_sonar)
        self.contact_topics = [CONTACT_TOPIC]
        if wheel_contacts:
            names = (*SIDES, *(name for name, *_ in CHASSIS_COLLISIONS))
            self.contact_topics.extend(f"{CONTACT_TOPIC}/{name}" for name in names)
        for topic in self.contact_topics:
            kind = "contact" if topic == CONTACT_TOPIC else f"contact_{topic.rsplit('/', 1)[-1]}"
            self.node.subscribe(contacts_pb2.Contacts, topic,
                                lambda msg, kind=kind: self.on_contact(msg, kind))
        for channel in range(4):
            self.node.subscribe(image_pb2.Image, f"{ROBOT}/ground/{channel}",
                                lambda image, channel=channel: self.on_ground(image, channel))

    def record(self, t, kind, value):
        with self.lock:
            if self.trace is None:
                return
            self.samples.setdefault(kind, []).append((t, value))
            self.trace.write(json.dumps({"t": t, "kind": kind, "value": value}, allow_nan=False) + "\n")

    def close_trace(self):
        with self.lock:
            self.trace.close()
            self.trace = None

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

    def on_contact(self, message, kind):
        t = stamp(message)
        if t - self.last_contact.get(kind, -math.inf) >= 0.01 - 1e-9:
            self.last_contact[kind] = t
            self.record(t, kind, bool(message.contact))

    def send(self, linear, yaw_rate):
        differential = yaw_rate * SHIELD_HALF_TRACK_M
        speeds = (linear - differential, linear + differential)
        limit = max(SHIELD_RADIUS_M, max(abs(v) for v in speeds) / RPM_LIMIT)
        for pub, speed in zip(self.commands, speeds):
            pub.publish(self.double(data=speed / limit))

    def send_profiled(self, linear, yaw_rate):
        if self.controller is None:
            self.send(linear, yaw_rate)
            return
        with self.lock:
            now = self.clock
            # The transport callbacks may receive a sensor packet before the
            # pose-clock packet for that timestamp. Use only causal samples.
            data = [next((sample for sample in reversed(self.samples.get(kind, ())) if sample[0] <= now), None)
                    for kind in ("imu", "wheels", "sonar")]
        command = self.controller.update(now, linear, yaw_rate, *data)
        if command is not None:
            linear_out, yaw_out, diagnostics = command
            self.send(linear_out, yaw_out)
            self.record(now, "controller", [linear_out, yaw_out, diagnostics])

    def drive(self, seconds, *, linear=0.0, yaw_rate=0.0, delay=0.0, gain=1.0, tau=0.0,
              publish=True, until=None):
        start = self.clock
        self.record(start, "command", [linear, yaw_rate] if publish else None)
        deadline = time.monotonic() + 50
        elapsed = 0.0
        while elapsed < seconds and (until is None or not until()):
            if time.monotonic() > deadline:
                raise TimeoutError("Gazebo simulation clock paused or too slow")
            response = 0.0 if elapsed < delay else gain
            if response and tau:
                response *= -math.expm1(-(elapsed - delay) / tau)
            if publish:
                self.send_profiled(response * linear, response * yaw_rate)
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
    response = [(t, WHEEL_RADIUS_M * (pair[0][1] + pair[1][1]) / 2)
                for t, pair in window(samples["wheels"], straight)]
    rise = next((t - straight[0] for t, speed in response if speed >= 0.632 * np.mean(wheel_m_s)), math.inf)
    overshoot = (max(speed for _, speed in response) - np.mean(wheel_m_s)) / np.mean(wheel_m_s)
    if not 0.040 <= rise <= 0.175 or overshoot >= 0.20:
        raise RuntimeError(f"unexpected low-speed step response: rise {rise:.3f} s, overshoot {overshoot:.1%}")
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
            "wheel_rise_63_ms": round(rise * 1000, 1),
            "wheel_overshoot_pct": round(float(overshoot) * 100, 1),
            "rgb_example": samples["rgb"][0][1]}


def place(x, y, yaw=0.0):
    request = (f'name: "openmbot" position {{ x: {x} y: {y} z: {WHEEL_RADIUS_M + 0.001} }} '
               f'orientation {{ w: {math.cos(yaw/2)} z: {math.sin(yaw/2)} }}')
    service = subprocess.run(
        ["gz", "service", "-s", f"{WORLD}/set_pose/blocking", "--reqtype", "gz.msgs.Pose",
         "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", request],
        capture_output=True, text=True, timeout=9, check=True,
    )
    if "data: true" not in service.stdout:
        raise RuntimeError(f"Gazebo could not place the chassis: {service.stdout.strip()}")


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


def measure_motion(truth, wheels, occupied=None):
    """Measure slip and contact clearance on the level lanes using simulated truth."""
    times = np.array([t for t, _ in truth])
    pose = np.array([state for _, state in truth])
    w, x, y, z = pose[:, 3:].T
    up_x = 2 * (x*z - w*y)
    up_y = 2 * (y*z + w*x)
    up_z = 1 - 2 * (x*x + y*y)
    pitch = np.arcsin(np.clip(up_x, -1.0, 1.0))  # nose-up positive
    axle_z = pose[:, 2]
    caster_clearance = axle_z + up_x * spec.CASTER_X_M + up_z * (spec.CASTER_RADIUS_M - WHEEL_RADIUS_M) - spec.CASTER_RADIUS_M
    wheel_clearance = (axle_z - np.abs(up_y) * (spec.HALF_TRACK_M + spec.WHEEL_WIDTH_M / 2)
                       - WHEEL_RADIUS_M * np.sqrt(np.maximum(0, 1 - up_y**2)))
    body_clearance = np.minimum.reduce([
        axle_z + up_x * cx + up_z * (height - WHEEL_RADIUS_M)
        - (np.abs(up_x) * length + np.abs(up_y) * width + np.abs(up_z) * high) / 2
        for _, (length, width, high), cx, height in CHASSIS_COLLISIONS
    ])
    airborne = np.minimum(np.minimum(wheel_clearance, caster_clearance), body_clearance) > 0.002
    if occupied is not None:
        airborne &= ~occupied
    # In these straight tests the forward axis is approximately world X. Account
    # for body pitch rate because the encoders measure wheel rotation relative to it.
    axle_speed = np.gradient(pose[:, 0], times)
    pitch_rate = np.gradient(pitch, times)
    wheel_t = np.array([t for t, _ in wheels])
    wheel_rate = np.array([motor for _, motor in wheels])[:, :, 1].mean(axis=1)
    slip = np.interp(times, wheel_t, wheel_rate) * WHEEL_RADIUS_M
    slip -= axle_speed + pitch_rate * WHEEL_RADIUS_M
    dt = np.diff(times, prepend=times[0])
    return {"peak_nose_up_deg": round(max(0.0, float(np.degrees(pitch.max()))), 2),
            "peak_nose_down_deg": round(max(0.0, float(np.degrees(-pitch.min()))), 2),
            "peak_caster_clearance_mm": round(float(caster_clearance.max() * 1000), 2),
            "caster_clear_ms": round(float(dt[caster_clearance > 0.002].sum() * 1000), 1),
            "drive_wheels_clear_ms": round(float(dt[wheel_clearance > 0.002].sum() * 1000), 1),
            "airborne_ms": round(float(dt[airborne].sum() * 1000), 1),
            "slip_p95_m_s": round(float(np.percentile(np.abs(slip), 95)), 4),
            "chassis_travel_m": round(float(pose[-1, 0] - pose[0, 0]), 4)}


def run_transients(bench, speed_scale):
    results = {}
    for surface, y in (("normal", 0.0), ("slick", 0.9)):
        place(-0.4, y)
        bench.record(bench.clock, "segment", surface)
        bench.drive(0.65)
        forward = bench.drive(0.65, linear=0.60 * speed_scale)
        hard_stop = bench.drive(0.90)
        reversing = bench.drive(0.75, linear=-0.52 * speed_scale)
        reversal = bench.drive(0.90, linear=0.65 * speed_scale)
        expiry = bench.drive(0.50, publish=False)
        with bench.lock:
            truth = list(bench.samples["truth"])
            wheels = list(bench.samples["wheels"])
            motors = [list(bench.samples[f"motor_{side}"]) for side in SIDES]
        expiry_s = []
        for motor in motors:
            last = window(motor, reversal)[-1][1]
            expired = next((t for t, state in window(motor, expiry) if state[0] == 0.0), math.inf)
            delay = expired - expiry[0]
            if last[0] <= 0 or not 0.11 <= delay <= 0.19:
                raise RuntimeError(f"motor target did not expire after command loss: {delay:.3f} s")
            expiry_s.append(round(delay, 3))
        previous = window(truth, (reversing[1] - 0.15, reversing[1]))
        back_speed = (previous[-1][1][0] - previous[0][1][0]) / (previous[-1][0] - previous[0][0])
        ending = window(truth, (reversal[1] - 0.13, reversal[1]))
        recovered_speed = (ending[-1][1][0] - ending[0][1][0]) / (ending[-1][0] - ending[0][0])
        if back_speed >= -0.07 or recovered_speed <= 0.02:
            raise RuntimeError(f"chassis did not reverse direction on {surface}: {back_speed:.3f} to {recovered_speed:.3f} m/s")
        results[surface] = {
            name: measure_motion(window(truth, period), window(wheels, period))
            for name, period in (("start", forward), ("hard_stop", hard_stop), ("reverse_to_forward", reversal))
        }
        results[surface]["chassis_m_s_before_after_reversal"] = [round(back_speed, 3), round(recovered_speed, 3)]
        results[surface]["expiry_s"] = expiry_s
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    scenario = parser.add_mutually_exclusive_group()
    scenario.add_argument("--ramp", action="store_true", help="run the ramp lane instead of the flat sequence")
    scenario.add_argument("--transients", action="store_true", help="run braking, reversal and expiry on both surfaces")
    scenario.add_argument("--limits", action="store_true", help="record the full-speed and contact stress scenarios")
    parser.add_argument("--manoeuvre", help="run one named --limits manoeuvre")
    parser.add_argument("--control-profile", default="direct",
                        help="direct, profile, compensated, adaptive-grip, or a JSON tuning file")
    parser.add_argument("--native-turn-library", type=Path, help="opt-in shared library for gyro/quaternion turn feedback")
    parser.add_argument("--warmup", type=float, default=0.0,
                        help="simulate this many seconds stopped before recording the first scenario")
    parser.add_argument("--surface-label", default="office", choices=("office", "gravel", "sand", "carpet"),
                        help="record the world generator's surface choice for the limit suite")
    parser.add_argument("--transient-speed-scale", type=float, default=1.0,
                        help="scale all moving setpoints in the transient sequence, from 0.65 to 1")
    parser.add_argument("--out", type=Path, required=True, help="new timestamped trace file")
    parser.add_argument("--drive-fit", type=Path, help="effective teleop delay, gain and time constant from fit_drive")
    args = parser.parse_args()
    if args.manoeuvre:
        from sim.gazebo.limits import EXTRA_MANOEUVRES, MANOEUVRES
        choices = {**MANOEUVRES, **EXTRA_MANOEUVRES}
        if not args.limits or args.manoeuvre not in choices:
            parser.error("--manoeuvre needs --limits and one of: " + ", ".join(choices))
    if not math.isfinite(args.warmup) or args.warmup < 0.0:
        parser.error("--warmup must be a finite nonnegative duration")
    if not 0.65 <= args.transient_speed_scale <= 1.0:
        parser.error("--transient-speed-scale must be between 0.65 and 1")
    response = {}
    if args.drive_fit is not None:
        fit = json.loads(args.drive_fit.read_text())
        response = dict(delay=fit["delay_s"], gain=fit["gain"], tau=fit["tau_s"])
    tuning = load_profile(args.control_profile)
    turn = None
    if args.native_turn_library:
        if tuning is None or not tuning.feedback:
            parser.error("--native-turn-library needs a control profile with sensor feedback")
        from sim.gazebo.native_turn import NativeTurn
        turn = NativeTurn(args.native_turn_library.resolve())
    with args.out.open("x") as trace:
        if args.ramp:
            place(0, -0.85)
        bench = Bench(trace, wheel_contacts=args.limits, tuning=tuning, turn=turn)
        deadline = time.monotonic() + 45
        while bench.clock <= 0.0:
            if time.monotonic() > deadline:
                raise TimeoutError("no world pose received on the selected Gazebo partition")
            time.sleep(0.02)
        bench.record(bench.clock, "drive_tuning", asdict(tuning) if tuning is not None else None)
        if turn is not None:
            bench.record(bench.clock, "native_turn", args.native_turn_library.name)
        try:
            if args.warmup > 0.0:
                bench.record(bench.clock, "warmup_s", args.warmup)
                bench.drive(args.warmup)
            if args.limits:
                from sim.gazebo.limits import run_limits
                results = run_limits(bench, args.surface_label, args.manoeuvre)
            elif args.transients:
                results = run_transients(bench, args.transient_speed_scale)
            elif args.ramp:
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
                          f"{ROBOT}/sonar/raw", *bench.contact_topics,
                          *(f"{ROBOT}/{side}/motor" for side in SIDES),
                          *(f"{ROBOT}/ground/{i}" for i in range(4))):
                bench.node.unsubscribe(topic)


if __name__ == "__main__":
    main()
