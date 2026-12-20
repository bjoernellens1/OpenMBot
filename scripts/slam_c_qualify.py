#!/usr/bin/env python3
"""Qualification of the portable C SLAM pipeline (firmware/core/slam) against the Python reference (openmbot/slam_lines.py).

Builds the C pipeline with strict host warnings (optionally with ASan/UBSan) behind tests/slam_pipeline_harness.c, replays the same
sample stream through the C binary and through LineSlam, and compares walls, EKF pose and statistics. Used by
tests/test_slam_pipeline_c.py; run it directly to print the held-out comparison tables of docs/SLAM.md:

    python3 scripts/slam_c_qualify.py [--replay laps lroom] [--seeds 5]
"""

import argparse
import math
import os
import random
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from openmbot import sim_arena, slam, slam_lines as L  # noqa: E402
from openmbot.sim import Room  # noqa: E402

SRC = ROOT / "firmware" / "core" / "slam"
HARNESS = ROOT / "tests" / "slam_pipeline_harness.c"
STRICT = ["-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion", "-Wdouble-promotion", "-Wfloat-equal", "-Wvla"]
SANITIZE = ["-g", "-fsanitize=address,undefined,float-cast-overflow", "-fno-sanitize-recover=all", "-fno-omit-frame-pointer"]
HALF, MAX_INC, SF = L.HALF, L.MAX_INC, L.SENSOR_FORWARD_M
MODEL_SONAR_GEOMETRY_M = (L.SENSOR_FORWARD_M, L.SENSOR_HEIGHT_M)
# Exact historical qualification and device attribution fixtures predate the STEP registration.
HISTORICAL_SONAR_GEOMETRY_M = (0.1065, 0.0605)


def sonar_geom_flags(geometry):
    forward, height = geometry
    return (f"-DSLAM_SONAR_FORWARD_M={forward:.9f}f", f"-DSLAM_SONAR_HEIGHT_M={height:.9f}f")


# -- build --------------------------------------------------------------------------------------------------------------------------
def sanitizer_link_flags():
    """Extra link flags for -fsanitize on hosts whose libasan / libubsan runtime is not in the default path: set SLAM_SAN_LIBDIR to a
    directory holding libasan.so / libubsan.so (symlinks to the runtime libraries are enough)."""
    d = os.environ.get("SLAM_SAN_LIBDIR")
    return ["-L", d, f"-Wl,-rpath,{d}"] if d else []


def build(out_dir, sanitize=False, extra=()):
    """Compile slam_core.c + slam_pipeline.c with the strict flags (-Werror) and link the harness; returns the binary path.
    sanitize: -fsanitize=address,undefined (fatal on the first report)."""
    out_dir = Path(out_dir)
    version = subprocess.check_output(["gcc", "--version"], text=True).lower()
    stack_check = [] if "clang" in version else ["-Wstack-usage=2048"]
    flags = STRICT + stack_check + (SANITIZE if sanitize else []) + list(extra)
    objs = []
    for name in ("slam_core", "slam_pipeline"):
        obj = out_dir / f"{name}{'_san' if sanitize else ''}.o"
        subprocess.run(["gcc", *flags, "-I", str(SRC), "-c", str(SRC / f"{name}.c"), "-o", str(obj)], check=True)
        objs.append(str(obj))
    hobj = out_dir / f"harness{'_san' if sanitize else ''}.o"
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", *(SANITIZE if sanitize else []), "-I", str(SRC), "-c", str(HARNESS),
                    "-o", str(hobj)], check=True)
    suffix = ".exe" if os.name == "nt" else ""
    exe = out_dir / f"harness{'_san' if sanitize else ''}{suffix}"
    subprocess.run(["gcc", *(SANITIZE + sanitizer_link_flags() if sanitize else []), "-o", str(exe), str(hobj), *objs, "-lm"], check=True)
    return exe


# -- streams ------------------------------------------------------------------------------------------------------------------------
def f32(v):
    return float(np.float32(v))


def quat_ypr(yaw, pitch=0.0, roll=0.0):
    """Unit quaternion (w, x, y, z), ZYX order (yaw CCW), rounded to float32."""
    cy, sy, cp, sp, cr, sr = math.cos(0.5 * yaw), math.sin(0.5 * yaw), math.cos(0.5 * pitch), math.sin(0.5 * pitch), math.cos(0.5 * roll), math.sin(0.5 * roll)
    return tuple(f32(v) for v in (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy))


def odo_sample(t_us, x, y, yaw, rng_m, att=None):
    """One sonar sample with the odometry pose (x, y, yaw) and optional attitude att = (roll, pitch, z, jolt): an ("S", ...) event
    (range None / <= 0 = no echo)."""
    roll, pitch, z, jolt = att if att is not None else (0.0, 0.0, 0.0, False)
    return ("S", int(t_us), f32(x), f32(y), f32(z), quat_ypr(yaw, pitch, roll), int(bool(jolt)), f32(rng_m) if rng_m is not None and rng_m > 0.0 else 0.0)


def stream_text(events, nodrain=False):
    """Harness input; nodrain: no slam_step between the lines (the ring has to absorb them)."""
    out = []
    for ev in events:
        if ev[0] in "BEQ":
            out.append(ev[0])
        else:
            _, t, x, y, z, q, jolt, r = ev
            out.append("O %d %.9g %.9g %.9g %.9g %.9g %.9g %.9g %d" % (t, x, y, z, *q, jolt))
            out.append("S %d %.9g" % (t, r))
    if nodrain:
        out = ["+" + ln for ln in out]
    return "\n".join(out) + "\n"


def run_c(exe, events, timeout=600, nodrain=False):
    """Run the harness binary on the events; returns the parsed state."""
    p = subprocess.run([str(exe)], input=stream_text(events, nodrain), capture_output=True, text=True, timeout=timeout)
    if p.returncode != 0 or p.stderr.strip():
        raise RuntimeError(f"harness failed ({p.returncode}): {p.stderr[-2000:]}")
    res = {"lines": [], "after": []}
    for ln in p.stdout.splitlines():
        t = ln.split()
        if t[0] == "POSE":
            res["pose"] = tuple(map(float, t[1:4]))
        elif t[0] == "SPREAD":
            res["spread"] = tuple(map(float, t[1:3]))
        elif t[0] == "CAL":
            res["cal"] = tuple(map(float, t[1:3]))
        elif t[0] == "STATS":
            names = "lines sweeps closures rejected merged skipped fwd_updates gated floor_rejects dropped overflow full".split()
            res["stats"] = {n: int(v) for n, v in zip(names, t[1:13])}
        elif t[0] == "LINE":
            res["lines"].append((float(t[2]), int(t[3]), float(t[4]), float(t[5])))
        elif t[0] == "AFTER":
            res["after"].append((int(t[1]), *map(float, t[2:5])))
        elif t[0] == "REQ":
            res.setdefault("req", []).append((int(t[1]), float(t[2]), float(t[3])))
        elif t[0] == "SIZES":
            res["sizes"] = tuple(map(int, t[1:5]))
        elif t[0] == "STEPS":
            res["max_steps"] = int(t[1])
        elif t[0] == "WALLS":
            res["walls"] = int(t[1])
    return res


def run_py(events, sonar_geometry=MODEL_SONAR_GEOMETRY_M):
    """Replay the same events through LineSlam (float64) with the same quaternion input."""
    s = L.LineSlam(sonar_geometry=sonar_geometry)
    after = []
    for ev in events:
        if ev[0] == "B":
            s.begin_sweep()
        elif ev[0] == "E":
            s.end_sweep()
            after.append((s.n, *s.pose()))
        else:
            _, t, x, y, z, q, jolt, r = ev
            s.add_odometry6(t * 1e-6, x, y, z, q, r if r > 0.0 else None, bool(jolt))
    return {"slam": s, "pose": s.pose(), "spread": s.spread(), "cal": (s.x[3], s.x[4]), "after": after,
            "lines": [(float(s.x[5 + i]), int(s.k[i]), float(s.ext[i, 0]), float(s.ext[i, 1])) for i in range(s.n)],
            "stats": {"lines": s.n, "sweeps": s.sweeps, "closures": len(s.events), "rejected": s.rejected, "merged": s.merged,
                      "skipped": s.skipped, "fwd_updates": s.fwd_updates, "gated": s.gated, "floor_rejects": s.floor_rejects}}


# -- comparison ---------------------------------------------------------------------------------------------------------------------
def match_lines(a, b):
    """Greedy nearest match of lines (c, k, lo, hi) of a to b with the same k. Returns [(i, j, |dc|, max |dext|)], unmatched a, unmatched b."""
    free, pairs, unmatched = set(range(len(b))), [], []
    for i, (c, k, lo, hi) in enumerate(a):
        cands = [(abs(c - b[j][0]), j) for j in free if b[j][1] == k and abs(c - b[j][0]) < 0.25]
        if not cands:
            unmatched.append(i)
            continue
        dc, j = min(cands)
        free.discard(j)
        pairs.append((i, j, dc, max(abs(lo - b[j][2]), abs(hi - b[j][3]))))
    return pairs, unmatched, sorted(free)


def compare(c, p):
    """C vs Python: line matching, EKF pose / calibration difference, per-sweep pose difference, statistics."""
    pairs, ua, ub = match_lines(c["lines"], p["lines"])
    pose_d = (math.hypot(c["pose"][0] - p["pose"][0], c["pose"][1] - p["pose"][1]), math.degrees(abs(L.wrap(c["pose"][2] - p["pose"][2]))))
    sweep_d = [math.hypot(a[1] - b[1], a[2] - b[2]) for a, b in zip(c["after"], p["after"])]
    sweep_n = [abs(a[0] - b[0]) for a, b in zip(c["after"], p["after"])]
    return {"n_c": len(c["lines"]), "n_py": len(p["lines"]), "matched": len(pairs), "only_c": len(ua), "only_py": len(ub),
            "max_dc_m": max((x[2] for x in pairs), default=0.0), "max_dext_m": max((x[3] for x in pairs), default=0.0),
            "pose_pos_m": pose_d[0], "pose_yaw_deg": pose_d[1],
            "max_sweep_pose_m": max(sweep_d, default=0.0), "sweeps_with_line_count_diff": sum(1 for x in sweep_n if x),
            "wheel_scale_d": abs(c["cal"][0] - (1.0 + float(p["cal"][0]))), "gyro_bias_d": abs(c["cal"][1] - float(p["cal"][1])),
            "stats_c": c["stats"], "stats_py": p["stats"]}


# -- synthetic single wall (analytic ranges) ------------------------------------------------------------------------------------------
def synthetic_sweep(wall_bearing, d, start_yaw, seed=0, samples=229, turn_deg=366.0, sigma=(0.003, 0.005), t0_us=100_000_000, x0=0.0, y0=0.0):
    """An in-place counter-clockwise sweep from heading start_yaw over turn_deg at the real sample spacing, facing ONE planar wall with
    unit normal at world bearing wall_bearing through the point at distance d from the start: analytic range (15 deg wide-beam model,
    1/cos shoulders, no echo beyond 38 deg past the cone edge) + Gaussian noise (3 mm + 0.5 %). Returns the events."""
    rng = np.random.default_rng(seed)
    n, step_deg = samples, turn_deg / samples                     # 229 samples over 366 deg = 1.6 deg: the real 32 Hz at 55 deg/s
    nx, ny = math.cos(wall_bearing), math.sin(wall_bearing)
    ev = [("B",)]
    for i in range(n + 1):
        yaw = start_yaw + math.radians(step_deg) * i
        sx, sy = x0 + SF * math.cos(yaw), y0 + SF * math.sin(yaw)
        D = d - nx * sx - ny * sy
        e = max(abs(L.wrap(yaw - wall_bearing)) - HALF, 0.0)
        r = D / math.cos(min(e, 1.5)) if e < MAX_INC else 0.0
        if r > 0.0:
            r = max(r + rng.normal(0.0, sigma[0] + sigma[1] * r), 0.05)
        ev.append(odo_sample(t0_us + i * 31250, x0, y0, yaw, r))
    ev.append(("E",))
    return ev


def single_wall_truth(wall_bearing, start_yaw, turn_deg=366.0):
    """Expected building-frame result of the first sweep: wall index k (normal k * 90 deg) and the final heading."""
    al_rel = L.wrap(wall_bearing - start_yaw)                     # normal bearing in the start frame
    pick = L.wrap(al_rel - round(al_rel / L.HALF_PI) * L.HALF_PI)
    return int(round(al_rel / L.HALF_PI)) % 4, L.wrap(math.radians(turn_deg) - pick)


# -- sim arena rooms ---------------------------------------------------------------------------------------------------------------------
class Clock:
    t = 100.0

    def __call__(self):
        return self.t


def arena_sweeps(room, boxes, stops, seed, scale=1.03, bias=0.002):
    """Drive a sim arena through the truth stops (x, y): turn towards each, drive straight at 0.3 m/s, then one in-place sweep at the stop
    (as the planner does). The odometry is the truth increments with a wheel-scale error and a gyro bias (slam.DriftOdometry), so the
    SLAM has to correct drift. Samples are recorded while driving too (forward range updates). Returns (events, final truth pose, collisions)."""
    clock = Clock()
    arena = sim_arena.ArenaRobot(clock=clock, boxes=boxes, room=room)
    arena.sync()
    arena._rng = random.Random(1000 + seed)
    odo = slam.DriftOdometry(scale, bias)
    ev, collisions = [], 0

    def step(v, w):
        nonlocal collisions
        arena.command_velocity(v, w, 0.15)
        clock.t += 0.1
        for e in arena.sync_events():
            if e["kind"] == "sonar":
                od = odo.update(e["t_us"] * 1e-6, e["pose"])
                ev.append(odo_sample(e["t_us"], od[0], od[1], od[2], e["range_m"]))
        if arena._collided:
            arena._collided, collisions = False, collisions + 1

    def sweep():
        ev.append(("B",))
        for _ in range(72):
            step(0.0, 0.96)
        ev.append(("E",))

    sweep()
    for wx, wy in stops[1:]:
        for _ in range(2000):
            x, y, yaw = arena.pose
            err = slam.wrap(math.atan2(wy - y, wx - x) - yaw)
            if math.hypot(wx - x, wy - y) < 0.08:
                break
            step(0.0 if abs(err) > 0.35 else 0.3, float(np.clip(2.0 * err, -0.9, 0.9)))
        sweep()
    return ev, arena.pose, collisions


def room_truth(room, boxes):
    """Truth wall faces in the building frame (= the world frame, start at the origin and axis-aligned): (k, c, lo, hi, kind).
    A face is seen from the free side: its normal (k * 90 deg) points from the free space onto the surface; c = n . p."""
    faces = [(0, room.max_x_m, room.min_y_m, room.max_y_m, "room"), (2, -room.min_x_m, room.min_y_m, room.max_y_m, "room"),
             (1, room.max_y_m, room.min_x_m, room.max_x_m, "room"), (3, -room.min_y_m, room.min_x_m, room.max_x_m, "room")]
    for b in boxes:
        x0, x1, y0, y1 = b.x_m - b.half_x_m, b.x_m + b.half_x_m, b.y_m - b.half_y_m, b.y_m + b.half_y_m
        faces += [(0, x0, y0, y1, "box"), (2, -x1, y0, y1, "box"), (1, y0, x0, x1, "box"), (3, -y1, x0, x1, "box")]
    return faces


def truth_errors(lines, faces):
    """Offset error of every estimated line to the nearest truth face of the same side with overlapping extent (<= 0.2 m): returns (errors, unmatched)."""
    errs, miss = [], 0
    for c, k, lo, hi in lines:
        best = None
        for fk, fc, flo, fhi, _ in faces:
            # extent along the tangent: see below
            f0, f1 = (flo, fhi)
            if fk in (1, 2):                                   # tangent (-sin a, cos a): tau = y, -x, -y, x for k = 0..3
                f0, f1 = -fhi, -flo
            if fk != k or min(hi, f1) - max(lo, f0) < -0.2:
                continue
            if best is None or abs(c - fc) < abs(best):
                best = c - fc
        if best is None or abs(best) > 0.2:
            miss += 1
        else:
            errs.append(best)
    return errs, miss


def room_case(name, room, boxes, stops, seed, exe):
    ev, truth, collisions = arena_sweeps(room, boxes, stops, seed)
    c, p = run_c(exe, ev), run_py(ev)
    cmp = compare(c, p)
    cmp.update(collisions=collisions, truth_pos_err_c=math.hypot(c['pose'][0] - truth[0], c['pose'][1] - truth[1]),
               truth_pos_err_py=math.hypot(p['pose'][0] - truth[0], p['pose'][1] - truth[1]), samples=sum(1 for e in ev if e[0] == 'S'))
    faces = room_truth(room, boxes)
    ec, mc = truth_errors(c["lines"], faces)
    ep, mp = truth_errors(p["lines"], faces)
    cmp.update(name=name, seed=seed, c_truth_max=max(map(abs, ec), default=0.0), py_truth_max=max(map(abs, ep), default=0.0),
               c_truth_unmatched=mc, py_truth_unmatched=mp, c_truth_walls=len(ec), py_truth_walls=len(ep))
    return cmp


ROOMS = {
    # held-out geometries (not used in the SLAM v3 tuning: default room, laps, lroom)
    "rect+box": (Room(-3.0, 2.5, -2.5, 3.5), (sim_arena.Box(0.9, 1.1, 0.3, 0.2),),
                 [(0.0, 0.0), (-1.5, 1.8), (1.0, -1.5), (-2.0, -1.5), (0.0, 0.0)]),
    "L-shape": (Room(-2.5, 3.0, -3.0, 2.0), (sim_arena.Box(2.0, 1.2, 1.0, 0.8), sim_arena.Box(-1.2, -1.4, 0.25, 0.25)),
                [(0.0, 0.0), (-1.5, 1.0), (1.0, -1.5), (0.0, 1.2), (0.0, 0.0)]),
}


# -- recorded sim drives ----------------------------------------------------------------------------------------------------------
def record_drive(scenario, seed=0, sonar_geometry=MODEL_SONAR_GEOMETRY_M):
    """Run the slam_sim scenario with LineSlam recording every call, and return (events, the run dict). The C pipeline is then driven
    with exactly the same samples, so the scheduler / sweep planner is not part of the comparison."""
    import importlib.util

    spec = importlib.util.spec_from_file_location("slam_sim", ROOT / "scripts" / "slam_sim.py")
    slam_sim = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(slam_sim)
    events = []

    class Recorder(L.LineSlam):
        def begin_sweep(self):
            events.append(("B",))
            super().begin_sweep()

        def end_sweep(self):
            if self.sweeping:
                events.append(("E",))
            super().end_sweep()

        def add_sample(self, t, odo_pose, range_m, att=None):
            events.append(odo_sample(int(round(t * 1e6)), odo_pose[0], odo_pose[1], odo_pose[2], range_m, att))
            super().add_sample(t, odo_pose, range_m, att)

    orig = slam_sim.slam_lines.LineSlam
    slam_sim.slam_lines.LineSlam = Recorder
    try:
        steer = "own" if scenario == "lroom" else "truth"
        run = slam_sim.run_drive(algo="lines", seed=seed, steer=steer, sonar_geometry=sonar_geometry, **slam_sim.SCENARIOS[scenario])
    finally:
        slam_sim.slam_lines.LineSlam = orig
    return events, run


def replay_case(scenario, exe, seed=0, sonar_geometry=MODEL_SONAR_GEOMETRY_M):
    events, run = record_drive(scenario, seed, sonar_geometry)
    # the recorder's float64 timestamps and poses are rounded to the C input precision (us, float32) by odo_sample, so the Python
    # reference is replayed from the rounded stream as well (it is not the recorded run itself)
    c, p = run_c(exe, events), run_py(events, sonar_geometry)
    cmp = compare(c, p)
    tx, ty, tyaw = run["trace"][-1][1]
    live = run["pf"].pose()
    cmp.update(name=scenario, seed=seed, samples=sum(1 for e in events if e[0] == "S"), sweeps=sum(1 for e in events if e[0] == "B"),
               truth_pos_err_c=math.hypot(c["pose"][0] - tx, c["pose"][1] - ty), truth_pos_err_py=math.hypot(p["pose"][0] - tx, p["pose"][1] - ty),
               truth_pos_err_live=math.hypot(live[0] - tx, live[1] - ty),
               truth_yaw_err_c=math.degrees(abs(L.wrap(c["pose"][2] - tyaw))), truth_yaw_err_py=math.degrees(abs(L.wrap(p["pose"][2] - tyaw))))
    faces = room_truth(run["arena"]._room, run["arena"].boxes)
    ec, mc = truth_errors(c["lines"], faces)
    ep, mp = truth_errors(p["lines"], faces)
    cmp.update(c_truth_max=max(map(abs, ec), default=0.0), py_truth_max=max(map(abs, ep), default=0.0), c_truth_unmatched=mc,
               py_truth_unmatched=mp, c_truth_walls=len(ec), py_truth_walls=len(ep))
    return cmp


def row(c):
    return ("| %(name)s | %(seed)s | %(n_c)d / %(n_py)d | %(matched)d | %(max_dc_mm).4f | %(max_dext_mm).4f | %(pose_mm).4f | %(pose_deg).4f | "
            "%(c_truth_mm).1f / %(py_truth_mm).1f | %(c_truth_unmatched)d / %(py_truth_unmatched)d |" % dict(
                c, seed=c.get("seed", "-"), max_dc_mm=1e3 * c["max_dc_m"], max_dext_mm=1e3 * c["max_dext_m"], pose_mm=1e3 * c["pose_pos_m"],
                pose_deg=c["pose_yaw_deg"], c_truth_mm=1e3 * c["c_truth_max"], py_truth_mm=1e3 * c["py_truth_max"]))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--replay", nargs="*", default=[], help="slam_sim scenarios laps / lroom / tilt / sparse, optionally scenario:seed")
    args = ap.parse_args()
    if shutil.which("gcc") is None:
        sys.exit("needs gcc")
    with tempfile.TemporaryDirectory() as td:
        exe = build(td)
        print("| case | seed | walls C / Py | matched | max d offset mm | max d extent mm | pose d mm | yaw d deg | truth err mm C / Py | unmatched vs truth C / Py |")
        print("|---|---|---|---|---|---|---|---|---|---|")
        for name, (room, boxes, stops) in ROOMS.items():
            for seed in range(args.seeds):
                print(row(room_case(name, room, boxes, stops, seed, exe)), flush=True)
        for sc in args.replay:
            name, _, seed = sc.partition(":")
            c = replay_case(name, exe, int(seed or 0))
            print(row(c))
            print({k: v for k, v in c.items() if k not in ("name",)})


if __name__ == "__main__":
    main()
