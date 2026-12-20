"""Gazebo-only navigation trials: sensor-derived occupancy, A*, waypoint control, watchdogs and a gated SLAM correction.

`world CASE OUT.sdf` writes a scene (also OUT.json with its obstacle geometry for scoring). `run CASE TRIAL OUTDIR` drives one
trial against a running isolated Gazebo server. `table RESULTS_DIR...` renders the two result tables. Ground truth is read
only by the scorer; the stack sees fused odometry (an online GroundESKF on the simulated IMU and wheels) and sonar.
"""

import argparse
import json
import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from openmbot.ground_eskf import GroundESKF
from openmbot.model.mbot2_spec import WHEEL_RADIUS_M, WHEEL_TRACK_M
from openmbot.nav.correction import compose, inverse
from openmbot.nav.stack import Goal, NavStack, StackConfig
from openmbot.nav.validity import OdometryNoise
from sim.gazebo import generate
from sim.gazebo.nav_geometry import Box, footprint_clearance

WALL_H = 0.36
SCENES = {
    # name: (arena edges x0 x1 y0 y1, blocks (name, x, y, w, d, yaw), goals (x, y, sweep))
    "detour": ((-0.8, 4.1, -1.5, 1.5), [("blocker", 1.6, 0.0, 0.30, 1.00, 0.0)], [(3.2, 0.0, False)]),
    "open": ((-0.8, 4.6, -1.5, 1.5), [], [(3.6, 0.0, False)]),
    "doorway": ((-0.85, 3.45, -0.75, 2.28),
                [("partition_south", 1.45, -0.36, 0.10, 0.78, 0.0), ("partition_north", 1.45, 1.86, 0.10, 0.84, 0.0),
                 ("return_landmark", 2.93, 1.74, 0.28, 0.30, 0.0)],
                [(0.13, 0.72, False), (1.03, 0.75, True), (2.43, 0.84, True), (2.60, 1.81, True), (2.43, 0.84, False),
                 (1.03, 0.75, True), (0.13, 0.72, False), (0.0, 0.0, True)]),
    "clutter": ((-1.10, 4.60, -0.90, 3.05),
                [("island_west", 1.06, 1.18, 0.56, 1.12, 0.0), ("island_east", 2.48, 1.40, 0.94, 0.94, 0.0),
                 ("angled_screen", 3.59, 1.48, 0.10, 0.76, -0.52), ("narrow_pillar", 0.51, 2.86, 0.18, 0.27, 0.0)],
                [(2.05, 0.0, True), (3.85, 0.0, False), (3.85, 2.48, True), (1.80, 2.48, True), (0.0, 2.48, False),
                 (0.0, 0.0, True)]),
}
# Injected odometry and range faults, taken from the loop-closure evidence (REPORT.md): 7.5 % wheel scale, 0.008 rad/s gyro bias.
BIAS = {"wheel_scale": 1.075, "gyro_bias": 0.008}
TRIALS = {
    # trial: (scene, options)
    "A-detour": ("detour", {}),
    "A-detour-fp32": ("detour", {"use_fp32_residual": True}),
    "A-detour-gravity": ("detour", {"gravity": True}),
    # same routes with the NavStack-only LineSlam variant that takes no single-echo forward updates (sweeps only)
    "A-detour-gravity-noforward": ("detour", {"gravity": True, "no_forward": True}),
    "B-doorway-recorded-noforward": ("doorway", {"no_forward": True}),
    "B-clutter-recorded-noforward": ("clutter", {"no_forward": True}),
    "B-stale-pose": ("open", {"drop_pose_at_x": 1.0}),
    "B-stale-sonar": ("open", {"drop_sonar_at_x": 1.0}),
    "B-doorway-recorded": ("doorway", {}),
    "B-doorway-biased": ("doorway", dict(BIAS)),
    "B-doorway-faulted": ("doorway", dict(BIAS, range_faults=True)),
    "B-clutter-recorded": ("clutter", {}),
    "B-clutter-biased": ("clutter", dict(BIAS)),
}
NAVIGATION_TRIALS = ("A-detour", "A-detour-gravity")
HEALTHY_TRIALS = NAVIGATION_TRIALS + ("B-doorway-recorded", "B-clutter-recorded")   # fault-free routes: must reach every goal
GOAL_GATE_M = 0.20                                                                  # truth goal error that counts as success


def healthy_verdict(r):
    """PASS/FAIL of a fault-free route against the explicit gate: all goals, truth error <= 0.20 m, no contact (A: and a replan)."""
    if r["trial"] not in HEALTHY_TRIALS:
        return None
    ok = (r["goals_reached"] == r["goals_total"] and r["goal_error_m"] <= GOAL_GATE_M and r["contact_samples"] == 0
          and (r["trial"] not in NAVIGATION_TRIALS or r["replans"] >= 1))
    return "PASS" if ok else "FAIL"
SIM_TIMEOUT_S = {"detour": 70, "open": 40, "doorway": 330, "clutter": 330}


def scene_boxes(case):
    edges, blocks, _ = SCENES[case]
    x0, x1, y0, y1 = edges
    walls = [("wall_west", x0 - 0.04, (y0 + y1) / 2, 0.08, y1 - y0 + 0.16, 0.0),
             ("wall_east", x1 + 0.04, (y0 + y1) / 2, 0.08, y1 - y0 + 0.16, 0.0),
             ("wall_south", (x0 + x1) / 2, y0 - 0.04, x1 - x0, 0.08, 0.0),
             ("wall_north", (x0 + x1) / 2, y1 + 0.04, x1 - x0, 0.08, 0.0)]
    return walls + list(blocks)


def build_world(case, out, rtf=1.5):
    tree = generate.build((0.0055, 0.012, 0.00006), None, 0.145, 0.115, 0.11)
    world = tree.getroot().find("world")
    for model in list(world.findall("model")):
        if model.get("name") != "openmbot":
            world.remove(model)
    world.find("physics/real_time_factor").text = str(rtf)
    model = world.find("model[@name='openmbot']")
    for sensor in list(model.findall(".//sensor")):
        if sensor.get("type") == "camera":
            for link in model.findall("link"):
                if sensor in list(link):
                    link.remove(sensor)
    x0, x1, y0, y1 = SCENES[case][0]
    generate.stage(world, "nav_floor", ((x0 + x1) / 2, (y0 + y1) / 2, -0.025, 0, 0, 0),
                   (x1 - x0 + 1, y1 - y0 + 1, 0.05), (0.24, 0.25, 0.27, 1), friction=0.74)
    for name, x, y, w, d, yaw in scene_boxes(case):
        generate.stage(world, name, (x, y, WALL_H / 2, 0, 0, yaw), (w, d, WALL_H), (0.32, 0.53, 0.65, 1), friction=0.8)
    ET.indent(tree.getroot())
    tree.write(out, encoding="utf-8", xml_declaration=True)
    Path(out).with_suffix(".json").write_text(json.dumps(
        {"case": case, "boxes": [dict(name=n, x=x, y=y, w=w, d=d, yaw=yaw) for n, x, y, w, d, yaw in scene_boxes(case)],
         "goals": SCENES[case][2]}, indent=1))


def heading(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


# Error model of the simulated gyro, measured on the 2.4 s rest segment at the start of every recorded run (identical across runs):
# white noise 0.32-0.62 mrad/s per sample at 200 Hz gives an angle random walk of 0.62e-3 * sqrt(0.005 s) = 4.4e-5 rad/sqrt(s); the
# scatter of 0.5 s block means of gyro z (2.3e-5 rad/s) bounds the bias random walk at 2.3e-5 / sqrt(0.5 s) = 3.3e-5 (rad/s)/sqrt(s).
# GroundESKF's own defaults (0.01 and 0.002) are for an unknown real gyro and are ~200x and ~60x larger. The gyro-bias variance is the
# estimator's P[8, 8] at the end of the start-up rest calibration, grown by this random walk; wheel noise is the estimator's.
GYRO_ARW = 4.4e-5
GYRO_BIAS_RW = 3.3e-5
# Roll/pitch error of the fused attitude while driving (acceleration leaks into the gravity update): 0.0072 rad rms (0.4 deg, max 0.03)
# against Gazebo truth over the driving part of an A-detour run with the fixed estimator (the chassis itself stays level within 1e-7 rad).
TILT_RMS = 0.0072


class FusedOdometry:
    """Online GroundESKF on the simulated IMU and wheel samples, as in sim.gazebo.replay (same adaptive profile).

    Optional injected wheel-scale and gyro-bias faults model the evidence's biased variants as input perturbations. The gyro-bias
    fault only starts once the start-up rest calibration (the estimator's `update_gyro_bias` on 20-sample blocks, as its documentation
    prescribes at validated rest) has finished, so it is drift the estimator did not calibrate away."""

    def __init__(self, wheel_scale=1.0, gyro_bias=0.0, gravity=True):
        self.eskf = GroundESKF(adaptive=True)
        self.gravity = gravity
        self.scale, self.bias = wheel_scale, gyro_bias
        self.wheel = None          # latest (t, [[pos, vel], [pos, vel]])
        self.prev_wheel = None
        self.before = None
        self.pose = None
        self.bias_var, self.bias_var_t = 1e-4, 0.0
        self.calibrate_until = -1.0   # sim time up to which the robot rests and the gyro bias is calibrated
        self.block = []
        self.motion = None         # (wheel forward speed, gravity-compensated forward acceleration) for the stall check
        self.noise = OdometryNoise()

    def on_wheels(self, t, pair):
        self.prev_wheel, self.wheel = self.wheel, (t, pair)

    def on_imu(self, t, accel, omega):
        if self.before is None:
            self.before = t
            return None
        dt = t - self.before
        self.before = t
        distance, left, right = None, 0.0, 0.0
        wheel_speed = None
        if self.prev_wheel is not None and t - self.wheel[0] < 0.06:
            t0, a = self.prev_wheel
            t1, b = self.wheel
            left, right = [(y[0] - x[0]) * WHEEL_RADIUS_M / (t1 - t0) for x, y in zip(a, b)]
            distance = self.scale * (left + right) * 0.5 * dt
            wheel_speed = self.scale * (left + right) * 0.5
        calibrating = t < self.calibrate_until
        if calibrating and wheel_speed is not None:
            self.block.append(omega)
            if self.eskf.note_motion(omega, wheel_speed) and len(self.block) >= 20:
                self.eskf.update_gyro_bias(np.mean(self.block[-20:], axis=0))
                self.block = []
        bias = 0.0 if calibrating else self.bias
        if calibrating:
            self.bias_var, self.bias_var_t = float(self.eskf.P[8, 8]), t       # estimator's calibrated gyro-bias variance
        if 0 < dt <= 0.035:
            self.eskf.predict(dt, [omega[0], omega[1], omega[2] + bias], distance,
                              wheel_yaw_rate=(right - left) / WHEEL_TRACK_M, specific_force=accel)
        else:
            self.eskf.predict(max(dt, 1e-3), None, None)
        if self.gravity:
            self.eskf.observe_gravity(-np.asarray(accel) / 9.81)
        w, x, y, z = self.eskf.q
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        self.attitude = (roll, pitch, float(self.eskf.p[2]), False)
        self.pose = (t, float(self.eskf.p[0]), float(self.eskf.p[1]), heading(self.eskf.q))
        forward_accel = accel[0] - 9.81 * 2 * (x * z - w * y)
        self.motion = None if wheel_speed is None else (wheel_speed, forward_accel)
        e = self.eskf
        self.noise = OdometryNoise(sigma_gyro=GYRO_ARW, sigma_bias_rw=GYRO_BIAS_RW, sigma_wheel=e.sigma_wheel,
                                   sigma_wheel0=e.sigma_wheel0,
                                   bias_var=self.bias_var + GYRO_BIAS_RW ** 2 * max(t - self.bias_var_t, 0.0),
                                   tilt_sigma=TILT_RMS)
        return self.pose


def yaw_of(truth):
    return heading(truth[3:7])


def run_trial(trial, outdir, host_timeout_s=420.0, seed=42):
    from sim.gazebo.bench import Bench
    case, opts = TRIALS[trial]
    outdir = Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    boxes = [Box(b["x"], b["y"], b["w"], b["d"], b["yaw"], b["name"]) for b in
             json.loads(Path(outdir / "world.json").read_text())["boxes"]]
    x0, x1, y0, y1 = SCENES[case][0]
    goals = [Goal(x, y, sweep) for x, y, sweep in SCENES[case][2]]
    config = StackConfig(bounds=(x0 - 0.3, x1 + 0.3, y0 - 0.3, y1 + 0.3),
                         slam_forward_updates=not opts.get("no_forward", False),
                         use_fp32_residual=opts.get("use_fp32_residual", False))
    stack = NavStack(goals, config)
    fused = FusedOdometry(opts.get("wheel_scale", 1.0), opts.get("gyro_bias", 0.0), gravity=opts.get("gravity", True))
    rng = np.random.default_rng(seed)
    wall0 = time.monotonic()
    trace = (outdir / "trace.jsonl").open("w")
    raw = (outdir / "raw-sensors.jsonl").open("w")
    bench = Bench(raw)
    deadline = time.monotonic() + 40
    while bench.clock <= 0:
        if time.monotonic() > deadline:
            raise TimeoutError("no Gazebo truth samples")
        time.sleep(0.01)
    cursor = {"imu": 0, "wheels": 0, "sonar": 0}
    faults = {"pose": False, "sonar": False}
    sonar_count = 0
    log = {"truth": [], "score": []}
    stats = dict(path_m=0.0, min_clearance=math.inf, contact_samples=0, max_err_moving=0.0, max_odom_err_moving=0.0,
                 max_err=0.0, moving_s=0.0)
    last_truth = None
    last_step = -1.0
    last_log = -1.0
    warmup_end = bench.clock + 2.5
    fused.calibrate_until = warmup_end
    zero_cmd_log = []          # (clock, reason) first zero after a stop event, for stop distance
    stop_marks = {}
    sim_start = bench.clock
    sim_limit = SIM_TIMEOUT_S[case]
    end_reason = "timeout"
    end_clock = None

    def truth_now():
        with bench.lock:
            rows = bench.samples.get("truth")
            return rows[-1] if rows else None

    def consume(now):
        nonlocal sonar_count
        with bench.lock:
            fresh = {}
            for kind in cursor:
                rows = bench.samples.get(kind, [])
                end = cursor[kind]
                while end < len(rows) and rows[end][0] <= now:
                    end += 1
                fresh[kind] = rows[cursor[kind]:end]
                cursor[kind] = end
        events = [(t, 0, "wheels", v) for t, v in fresh["wheels"]] + [(t, 1, "imu", v) for t, v in fresh["imu"]] \
            + [(t, 2, "sonar", v) for t, v in fresh["sonar"]]
        for t, _, kind, value in sorted(events, key=lambda e: e[:2]):
            if kind == "wheels":
                fused.on_wheels(t, value)
            elif kind == "imu":
                pose = fused.on_imu(t, *value)
                if pose is not None and not faults["pose"] and now >= warmup_end:
                    stack.on_odometry(*pose, att=fused.attitude, motion=fused.motion, noise=fused.noise)
            else:
                sonar_count += 1
                echo = value
                if opts.get("range_faults") and echo is not None:
                    n = sonar_count
                    if 1 <= (n % 97) <= 16:
                        echo = None
                    elif 20 <= n % 71 <= 24:
                        echo = min(3.9, echo + rng.uniform(0.35, 0.65))
                if not faults["sonar"] and now >= warmup_end:
                    stack.on_sonar(t, echo)

    try:
        while True:
            now = bench.clock
            if time.monotonic() - wall0 > host_timeout_s:
                end_reason = "host timeout"
                break
            consume(now)
            if now - last_step >= 0.01 and now >= warmup_end:
                last_step = now
                if stack.odom is not None:
                    ox = stack.odom[1]
                    if "drop_pose_at_x" in opts and not faults["pose"] and ox >= opts["drop_pose_at_x"] and stack.cmd[0] > 0.05:
                        faults["pose"] = True
                        stack.events.append({"t": round(now, 4), "kind": "fault", "what": "fused odometry dropped"})
                    if "drop_sonar_at_x" in opts and not faults["sonar"] and ox >= opts["drop_sonar_at_x"] and stack.cmd[0] > 0.05:
                        faults["sonar"] = True
                        stack.events.append({"t": round(now, 4), "kind": "fault", "what": "sonar dropped"})
                before = len(stack.watchdog.events)
                v, w = stack.step(now) if stack.odom is not None else (0.0, 0.0)
                bench.send(v, w)
                if len(stack.watchdog.events) > before:
                    stop_marks[len(stack.watchdog.events) - 1] = {"clock": now, "truth": truth_now()}
            elif now < warmup_end:
                bench.send(0.0, 0.0)
            tr = truth_now()
            if tr is not None and now - last_log >= 0.05:
                last_log = now
                t, p = tr
                yaw = yaw_of(p)
                if last_truth is not None:
                    stats["path_m"] += math.hypot(p[0] - last_truth[0], p[1] - last_truth[1])
                speed = 0.0 if last_truth is None else math.hypot(p[0] - last_truth[0], p[1] - last_truth[1]) / 0.05
                last_truth = p
                clearance = footprint_clearance(boxes, p[0], p[1], yaw)
                stats["min_clearance"] = min(stats["min_clearance"], clearance)
                stats["contact_samples"] += clearance <= 0.003
                corrected = odom_pose = None
                if stack.odom is not None:
                    corrected = stack.pose_map()
                    err = math.hypot(corrected[0] - p[0], corrected[1] - p[1])
                    odom_err = math.hypot(stack.odom[1] - p[0], stack.odom[2] - p[1])
                    stats["max_err"] = max(stats["max_err"], err)
                    if speed > 0.03:
                        stats["moving_s"] += 0.05
                        stats["max_err_moving"] = max(stats["max_err_moving"], err)
                        stats["max_odom_err_moving"] = max(stats["max_odom_err_moving"], odom_err)
                    odom_pose = stack.odom[1:]
                trace.write(json.dumps({"t": round(now, 3), "truth": [round(p[0], 4), round(p[1], 4), round(yaw, 4)],
                                        "odom": None if odom_pose is None else [round(v, 4) for v in odom_pose],
                                        "corrected": None if corrected is None else [round(v, 4) for v in corrected],
                                        "cmd": [round(stack.cmd[0], 4), round(stack.cmd[1], 4)], "state": stack.state,
                                        "stopped_for": stack.stopped_for or stack.stop_reason,
                                        "clearance": round(clearance, 4)}) + "\n")
            if stack.done:
                end_reason = "goal reached"
                break
            if stack.stop_reason is not None:
                end_reason = stack.stop_reason
                break
            if stack.stopped_for is not None and (faults["pose"] or faults["sonar"]):
                end_reason = f"stopped: {stack.stopped_for}"
                break
            if now - sim_start > sim_limit:
                end_reason = "timeout"
                break
            time.sleep(0.004)
        end_clock = bench.clock
        # Hold zero and observe how far the chassis coasts after the stop.
        settle_start = bench.clock
        before_stop = truth_now()
        while bench.clock - settle_start < 1.0:
            bench.send(0.0, 0.0)
            time.sleep(0.01)
        after = truth_now()
    finally:
        bench.send(0.0, 0.0)
        time.sleep(0.12)
        trace.close()
        bench.close_trace()
    final = truth_now()[1]
    last_goal = goals[-1]
    stop_events = []
    for i, ev in enumerate(stack.watchdog.events):
        mark = stop_marks.get(i)
        entry = {"reason": ev.reason, "expiry_t": ev.expiry_t, "command_t": round(ev.command_t, 4),
                 "latency_s": None if ev.latency is None else round(ev.latency, 4)}
        stop_events.append(entry)
    obstacle_latency = [round(e["t"] - e["sample_t"], 4) for e in stack.events if e["kind"] == "obstacle" and "sample_t" in e]
    stop_distance = None
    if before_stop is not None and after is not None and end_reason.startswith("stopped"):
        stop_distance = round(math.hypot(after[1][0] - before_stop[1][0], after[1][1] - before_stop[1][1]), 4)
    result = {
        "trial": trial, "seed": seed, "scene": case, "options": opts, "end_reason": end_reason,
        "goal_error_m": round(math.hypot(final[0] - last_goal.x, final[1] - last_goal.y), 4),
        "goals_reached": stack.goal_index, "goals_total": len(goals),
        "path_length_m": round(stats["path_m"], 3),
        "min_clearance_m": round(stats["min_clearance"], 4), "contact_samples": int(stats["contact_samples"]),
        "stops": dict(stack.stops), "stop_events": stop_events, "replans": stack.replans,
        "stale_to_stop_latency_s": [e["latency_s"] for e in stop_events if e["latency_s"] is not None],
        "obstacle_to_stop_latency_s": obstacle_latency,
        "stop_distance_after_command_m": stop_distance,
        "max_pose_error_moving_m": round(stats["max_err_moving"], 4),
        "max_odom_error_moving_m": round(stats["max_odom_err_moving"], 4),
        "max_pose_error_m": round(stats["max_err"], 4),
        "final_position_error_m": None,
        "correction": {"verdicts": _verdicts(stack), "final": [round(v, 4) for v in stack.gate.correction],
                       "ambiguous": stack.gate.ambiguous},
        "sim_s": round((end_clock or bench.clock) - sim_start, 2), "wall_s": round(time.monotonic() - wall0, 2),
        "slam_walls": stack.slam.n, "slam_closures": len(stack.slam.events),
    }
    if stack.odom is not None:
        cx, cy, _ = stack.pose_map()
        result["final_position_error_m"] = round(math.hypot(cx - final[0], cy - final[1]), 4)
    result["gate"] = healthy_verdict(result)
    (outdir / "events.json").write_text(json.dumps(stack.events, indent=1))
    write_correction_records(outdir, stack.events)
    (outdir / "result.json").write_text(json.dumps(result, indent=1))
    print(json.dumps(result))
    return result


def write_correction_records(outdir, events):
    """corrections.jsonl: per correction offer its source (sweep / revisit / sweep-no-revisit / forward-suppressed), verdict, innovation,
    SLAM covariance, walls [k, offset, observations, extent] and the truth-derived ideal map<-odom delta (truth (+) odom^-1 on one trace row, relative to the reference) next to the exported one."""
    trace = [json.loads(line) for line in (outdir / "trace.jsonl").open()]
    if not trace:
        return
    times = np.array([r["t"] for r in trace])
    ref = None
    with (outdir / "corrections.jsonl").open("w") as out:
        for e in events:
            if e["kind"] != "correction":
                continue
            r = trace[int(np.argmin(np.abs(times - e["t"])))]
            ideal = compose(tuple(r["truth"]), inverse(tuple(r["odom"]))) if r["truth"] and r.get("odom") else None   # same trace row: no timing skew
            if ref is None and e["verdict"] == "reference":
                ref = ideal
            delta = compose(inverse(ref), ideal) if ref is not None else None
            out.write(json.dumps({
                "t": e["t"], "source": e.get("source"), "verdict": e["verdict"], "reason": e["reason"],
                "innovation": e.get("innovation"), "chi2": e.get("chi2"), "slam_std": e.get("slam_std"),
                "slam_pose": e.get("slam_pose"), "exported_correction": e["correction"],
                "truth_ideal_correction": None if delta is None else [round(v, 4) for v in delta],
                "exported_minus_ideal_m": None if delta is None else round(math.hypot(e["correction"][0] - delta[0], e["correction"][1] - delta[1]), 4),
                "walls": e.get("walls")}) + "\n")


def _verdicts(stack):
    counts = {}
    for e in stack.events:
        if e["kind"] == "correction":
            counts[e["verdict"]] = counts.get(e["verdict"], 0) + 1
    return counts


def table(dirs):
    nav, unsafe = [], []
    for d in dirs:
        for path in sorted(Path(d).glob("*/result.json")):
            r = json.loads(path.read_text())
            (nav if r["trial"] in NAVIGATION_TRIALS else unsafe).append(r)
    lines = ["Navigation success", "",
             "| Trial | Result | Goal err (m) | Path (m) | Min clearance (m) | Contacts | Replans | Stops | Sim/wall (s) |",
             "| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | --- |"]
    for r in nav:
        lines.append(f"| {r['trial']} | {r.get('gate') or '-'}: {r['end_reason']} | {r['goal_error_m']} | {r['path_length_m']} | {r['min_clearance_m']} | "
                     f"{r['contact_samples']} | {r['replans']} | {r['stops'] or '-'} | {r['sim_s']}/{r['wall_s']} |")
    lines += ["", "Safety-failure and unsafe-localization trials", "",
              "| Trial | Result | Stops (reason: latency s) | Stop dist (m) | Max pose err moving (m) | Max odom err moving (m) | Min clearance (m) | Contacts | Correction verdicts | Sim/wall (s) |",
              "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | --- | --- |"]
    for r in unsafe:
        stops = "; ".join(e["reason"] + (f": {e['latency_s']}" if e["latency_s"] is not None else "") for e in r["stop_events"]) or "-"
        lines.append(f"| {r['trial']} | {r.get('gate') or '-'}: {r['end_reason']} | {stops} | {r['stop_distance_after_command_m'] if r['stop_distance_after_command_m'] is not None else '-'} | "
                     f"{r['max_pose_error_moving_m']} | {r['max_odom_error_moving_m']} | {r['min_clearance_m']} | "
                     f"{r['contact_samples']} | {r['correction']['verdicts']} | {r['sim_s']}/{r['wall_s']} |")
    return "\n".join(lines)


def _stat(values, digits=3):
    values = [v for v in values if v is not None]
    if not values:
        return "-"
    return f"{sum(values) / len(values):.{digits}f} ({min(values):.{digits}f}-{max(values):.{digits}f})"


def _count(dicts):
    total = {}
    for d in dicts:
        for k, v in d.items():
            total[k] = total.get(k, 0) + v
    return ", ".join(f"{k} x{v}" for k, v in sorted(total.items())) or "-"


def aggregate(dirs):
    """Per trial over the seed directories (RUNS/s42/TRIAL/result.json ...): mean (min-max). Two tables, as in `table`."""
    groups = {}
    for d in dirs:
        for path in sorted(Path(d).glob("s*/*/result.json")):
            r = json.loads(path.read_text())
            groups.setdefault(r["trial"], []).append(r)
    order = {t: i for i, t in enumerate(TRIALS)}
    nav, unsafe = [], []
    for trial in sorted(groups, key=lambda t: order.get(t, 99)):
        (nav if trial in NAVIGATION_TRIALS else unsafe).append((trial, groups[trial]))

    def common(rs):
        gate = [r.get("gate") for r in rs]
        passed = f"{gate.count('PASS')}/{len(rs)} PASS" if gate[0] else f"{sum(r['end_reason'] == rs[0]['end_reason'] for r in rs)}/{len(rs)} same end"
        ends = _count([{r["end_reason"]: 1} for r in rs])
        return passed, ends
    lines = ["Navigation success (mean (min-max) over seeds)", "",
             "| Trial | Seeds | Gate | End | Goal err (m) | Path (m) | Min clearance (m) | Contacts | Replans | Max pose err moving (m) | Stops | Correction verdicts |",
             "| --- | ---: | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- |"]
    for trial, rs in nav:
        passed, ends = common(rs)
        lines.append(f"| {trial} | {len(rs)} | {passed} | {ends} | {_stat([r['goal_error_m'] for r in rs])} | {_stat([r['path_length_m'] for r in rs], 2)} | "
                     f"{_stat([r['min_clearance_m'] for r in rs])} | {_stat([r['contact_samples'] for r in rs], 0)} | {_stat([r['replans'] for r in rs], 1)} | "
                     f"{_stat([r['max_pose_error_moving_m'] for r in rs])} | {_count([r['stops'] for r in rs])} | {_count([r['correction']['verdicts'] for r in rs])} |")
    lines += ["", "Safety-failure and unsafe-localization trials (mean (min-max) over seeds)", "",
              "| Trial | Seeds | Gate | End | Goal err (m) | Goals reached | Stale->stop latency (s) | Stops | Stop dist (m) | Max pose err moving (m) | Max odom err moving (m) | Min clearance (m) | Contacts | Correction verdicts |",
              "| --- | ---: | --- | --- | ---: | --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | --- |"]
    for trial, rs in unsafe:
        passed, ends = common(rs)
        lat = [v for r in rs for v in r["stale_to_stop_latency_s"]]
        lines.append(f"| {trial} | {len(rs)} | {passed} | {ends} | {_stat([r['goal_error_m'] for r in rs])} | "
                     f"{_stat([r['goals_reached'] for r in rs], 1)}/{rs[0]['goals_total']} | {_stat(lat)} | {_count([r['stops'] for r in rs])} | "
                     f"{_stat([r['stop_distance_after_command_m'] for r in rs])} | {_stat([r['max_pose_error_moving_m'] for r in rs])} | "
                     f"{_stat([r['max_odom_error_moving_m'] for r in rs])} | {_stat([r['min_clearance_m'] for r in rs])} | "
                     f"{_stat([r['contact_samples'] for r in rs], 0)} | {_count([r['correction']['verdicts'] for r in rs])} |")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    world = sub.add_parser("world")
    world.add_argument("case", choices=SCENES)
    world.add_argument("out", type=Path)
    world.add_argument("--rtf", type=float, default=1.5)
    run = sub.add_parser("run")
    run.add_argument("trial", choices=TRIALS)
    run.add_argument("outdir", type=Path)
    run.add_argument("--seed", type=int, default=42)
    tab = sub.add_parser("table")
    tab.add_argument("dirs", nargs="+", type=Path)
    agg = sub.add_parser("aggregate")
    agg.add_argument("dirs", nargs="+", type=Path)
    args = parser.parse_args()
    if args.command == "world":
        build_world(args.case, args.out, args.rtf)
    elif args.command == "run":
        run_trial(args.trial, args.outdir, seed=args.seed)
        # The Gazebo transport threads can abort the interpreter during finalisation; the result files are already written.
        import os
        import sys
        sys.stdout.flush()
        os._exit(0)
    elif args.command == "aggregate":
        print(aggregate(args.dirs))
    else:
        print(table(args.dirs))


if __name__ == "__main__":
    main()
