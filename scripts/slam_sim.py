#!/usr/bin/env python3
"""Scripted exploration drive in the sim arena with sweeps: truth vs drifting odometry vs SLAM.

Prints pose error (RMS / max position, final heading) and map precision / recall against the true arena for the
odometry-only map and the particle-filter map, and saves a top-down PNG. See docs/SLAM.md.

    python3 scripts/slam_sim.py [--particles 60] [--seed 0] [--loop-closure] [--steer own|truth] [--out DIR]
"""

import argparse
import math
import random
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

from openmbot import sim_arena, slam, slam_lines  # noqa: E402
from openmbot.sim_arena import ArenaRobot  # noqa: E402
from test_sparse_map_quality import box_distance, metrics, occupied_cells  # noqa: E402

# A loop through the arena that starts and ends at the origin, clear of the default boxes.
LINE_MARKS = [{"axis": "y", "value": m["y1"], "half_width": m["w"] / 2, "lo": min(m["x1"], m["x2"]), "hi": max(m["x1"], m["x2"]),
               "rgb": sim_arena._hex_rgb(m["color"])} for m in sim_arena.TRACK if m["type"] == "line"]
WAYPOINTS = [(0.3, -1.0), (0.3, -2.5), (-0.6, -3.0), (-2.2, -3.0), (-2.2, -1.0), (-2.0, 0.3), (-1.0, 0.2), (-0.5, 0.7), (0.0, 0.0)]
STEP_S = 0.1
STOP_RANGE_M = 0.25               # own-pose steering: stop and sweep when the sonar sees something this close
BACKOFF_STEPS = 8                # then reverse 0.8 s at 0.15 m/s before steering on


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


def run_drive(waypoints=WAYPOINTS, particles=60, seed=0, loop_closure=False, scale=1.03, gyro_bias_rps=0.0015,
              res=0.04, max_s=600.0, steer="truth", algo="grid", boxes=sim_arena.DEFAULT_BOXES, room=None,
              sweep_m=1.0, planner_kw=None, tilt=None,
              sonar_geometry=(slam_lines.SENSOR_FORWARD_M, slam_lines.SENSOR_HEIGHT_M), **pf_args):
    """Drive the waypoints with a sweep every metre; returns a dict with the trace, both filters and the arena.
    steer="truth" aims with the simulator's ground-truth pose (the tests); steer="own" aims with the filter's own
    slam.pose() and stops and sweeps when the sonar sees something closer than STOP_RANGE_M."""
    clock = Clock()
    sonar_forward_m, sonar_height_m = sonar_geometry
    arena = ArenaRobot(clock=clock, boxes=boxes, room=room, sonar_forward_m=sonar_forward_m)
    arena.sync()
    if algo == "lines":
        arena._rng = random.Random(1000 + seed)            # the seed varies the sonar noise
    odo = slam.DriftOdometry(scale, gyro_bias_rps)
    if algo == "lines":
        pf = slam_lines.LineSlam(marks=LINE_MARKS if loop_closure else None, sonar_geometry=sonar_geometry, **pf_args)
        base = None
    else:
        marks = slam.FloorMarks(sim_arena.floor_rgb) if loop_closure else None
        sonar_offset = (sonar_forward_m, 0.0)
        pf_args.setdefault("sonar_offset", sonar_offset)
        pf = slam.GridSlam(particles, seed=seed, res=res, floor_marks=marks, **pf_args)
        base = slam.GridSlam(1, seed=seed, res=res, sonar_offset=sonar_offset, noise=slam.Noise.none(), match=False)
    filters = [f for f in (pf, base) if f is not None]
    planner = slam.SweepPlanner(distance_m=sweep_m, **(planner_kw or {}))
    seen, trace, queue, target, sweeps, sweeping = set(), [], [], 0, 0, False
    hits, closures = [], []
    collisions, stops, last_range, blocks = 0, 0, None, 0
    while target < len(waypoints) and clock.t - 100.0 < max_s:
        x, y, yaw = arena.pose if steer == "truth" else pf.pose()
        if not queue:
            if steer == "own" and last_range is not None and last_range < STOP_RANGE_M:
                last_range, stops, blocks = None, stops + 1, blocks + 1
                queue, sweeps = planner.profile() + [(-0.15, 0.0, STEP_S)] * BACKOFF_STEPS, sweeps + 1
                planner.swept()
                for f in filters:
                    f.begin_sweep()
                sweeping = True
                if blocks > 3:                      # the same waypoint keeps being blocked: give up on it
                    target, blocks = target + 1, 0
                continue
            if planner.update(odo.pose or (0.0, 0.0, 0.0), *pf.spread()):
                queue, sweeps = planner.profile(), sweeps + 1
                planner.swept()
                for f in filters:
                    f.begin_sweep()
                sweeping = True
            else:
                wx, wy = waypoints[target]
                err = slam.wrap(math.atan2(wy - y, wx - x) - yaw)
                if math.hypot(wx - x, wy - y) < 0.08:
                    target, blocks = target + 1, 0
                    continue
                v = 0.0 if abs(err) > 0.35 else 0.3
                arena.command_velocity(v, float(np.clip(2.0 * err, -0.9, 0.9)), STEP_S * 1.5)
                queue = [None]
        step = queue.pop(0)
        if step is not None:
            arena.command_velocity(step[0], step[1], STEP_S * 1.5)
        clock.t += STEP_S
        for ev in arena.sync_events():
            t = ev["t_us"] * 1e-6
            if ev["kind"] == "sonar":
                last_range = ev["range_m"]
                od = odo.update(t, ev["pose"])
                rng_m, att = ev["range_m"], None
                if tilt:
                    rng_m, att = tilted(tilt, t - 100.0, ev["range_m"], sonar_height_m)
                for f in filters:
                    f.add_sample(t, od, rng_m, att) if att is not None and f is pf else f.add_sample(t, od, ev["range_m"])
                trace.append((t, ev["pose"], od, pf.pose()))
                tx, ty, tyaw = ev["pose"]
                sx, sy = tx + sonar_forward_m * math.cos(tyaw), ty + sonar_forward_m * math.sin(tyaw)
                best = None
                for off in np.radians(np.linspace(-15, 15, 31)):
                    a = tyaw + off
                    dist = min(arena._room._ray_distance(sx, sy, a), *(b.ray_distance(sx, sy, math.cos(a), math.sin(a)) for b in arena.boxes))
                    if dist <= 2.5 and (best is None or dist < best[0]):
                        best = (dist, a)
                if best:
                    if ev["range_m"] is not None:
                        hits.append((sx + best[0] * math.cos(best[1]), sy + best[0] * math.sin(best[1])))
                    seen.add((math.floor((sx + best[0] * math.cos(best[1])) / res), math.floor((sy + best[0] * math.sin(best[1])) / res)))
            elif ev["kind"] == "color":
                pf.update_colors(ev["colors"])
        if arena._collided:
            arena._collided, collisions = False, collisions + 1
        if sweeping and not queue:
            n_ev, before = len(getattr(pf, "events", ())), pf.pose()
            for f in filters:
                f.end_sweep()
            sweeping = False
            for e in getattr(pf, "events", ())[n_ev:]:       # loop closure: pose error against the truth before and after
                tx, ty, tyaw = trace[-1][1]
                e["err_before_m"], e["err_after_m"] = math.hypot(before[0] - tx, before[1] - ty), math.hypot(pf.pose()[0] - tx, pf.pose()[1] - ty)
                closures.append(e)
    for f in filters:
        f.end_sweep()
    return {"arena": arena, "trace": trace, "pf": pf, "base": base, "seen": seen, "sweeps": sweeps,
            "duration_s": clock.t - 100.0, "res": res, "collisions": collisions, "stops": stops, "steer": steer,
            "reached": target, "waypoints": waypoints, "hits": hits, "closures": closures}


# L-shaped room: the default room with a large block in the upper right corner, plus furniture boxes.
L_ROOM_BOXES = (sim_arena.Box(0.75, 2.75, 1.25, 1.25), sim_arena.Box(-1.4, -1.2, 0.4, 0.2), sim_arena.Box(-3.3, 1.2, 0.3, 0.5),
                sim_arena.Box(-1.9, 1.7, 0.25, 0.25), sim_arena.Box(1.2, -2.6, 0.3, 0.3))
L_ROOM_WAYPOINTS = [(0.3, -1.0), (0.3, -2.3), (-0.6, -3.0), (-2.4, -3.0), (-2.4, -1.4), (-2.4, 0.3), (-2.6, 2.3), (-2.6, 3.2),
                    (-1.0, 3.2), (-1.0, 0.8), (0.0, 0.0)]
SCENARIOS = {
    "arena": {},
    "laps": {"waypoints": WAYPOINTS * 3, "scale": 1.05, "gyro_bias_rps": 0.004, "max_s": 1500.0},      # 3 laps, 1.7x the drift
    # closure stress: sweeps only every 2 m (and no uncertainty trigger) over 3 laps with the strong drift, so the pose is
    # metres off before a wall is seen again
    "sparse": {"waypoints": WAYPOINTS * 3, "scale": 1.05, "gyro_bias_rps": 0.004, "max_s": 1500.0, "sweep_m": 2.0,
               "planner_kw": {"sigma_m": 9.0, "sigma_yaw_rad": 9.0}},
    # 6D pose input: 2.5 deg pitch / 1.5 deg roll wobble all the time, a 6 deg bump (jolt flag) 0.4 s every 7 s and a 15 deg nose-down phase of 3 s every 25 s (floor echoes at 0.23 m)
    "tilt": {"tilt": {"wobble_deg": 2.5, "nose_down": (25.0, 3.0, 15.0), "jolt": (7.0, 0.4)}},
    "lroom": {"waypoints": L_ROOM_WAYPOINTS, "boxes": L_ROOM_BOXES, "max_s": 900.0},
}


def tilted(tilt, t, range_m, sonar_height_m=slam_lines.SENSOR_HEIGHT_M):
    """Simulated 6D attitude and the sonar range the tilted chassis really returns: a pitch/roll wobble (`wobble_deg`, 0.7 / 0.9 Hz),
    nose-down phases `nose_down` = (period s, duration s, pitch deg) and the measured slant range, or the floor echo when the beam
    axis hits the floor first. Returns (range, (roll, pitch, z, jolt))."""
    w = math.radians(tilt.get("wobble_deg", 0.0))
    pitch, roll = w * math.sin(2 * math.pi * 0.7 * t), 0.6 * w * math.sin(2 * math.pi * 0.9 * t + 1.0)
    nd = tilt.get("nose_down")
    if nd and t % nd[0] < nd[1] and t > nd[0]:
        pitch = -math.radians(nd[2])
    jolt = False
    jt = tilt.get("jolt")
    if jt and t % jt[0] < jt[1] and t > jt[0]:                         # a bump: 6 deg pitch spike, jolt flag set
        pitch, jolt = math.radians(6.0), True
    if range_m is None:
        range_m = math.inf
    slant = range_m / math.cos(pitch)
    if pitch < 0.0 and sonar_height_m / math.sin(-pitch) < slant:
        slant = sonar_height_m / math.sin(-pitch)                  # floor echo
    return (slant if slant <= 3.0 else None), (roll, pitch, 0.0, jolt)


def pose_errors(trace, which):
    """(RMS position, max position, final heading error) of trace column `which` (2 odometry, 3 SLAM) vs truth."""
    pos = np.array([math.hypot(r[1][0] - r[which][0], r[1][1] - r[which][1]) for r in trace])
    head = abs(slam.wrap(trace[-1][1][2] - trace[-1][which][2]))
    return float(np.sqrt(np.mean(pos ** 2))), float(pos.max()), float(head)


def _seg_dist(pts, segs):
    """Distance of each point (M, 2) to the nearest of the segments (K, 4)."""
    a, b = segs[:, None, :2], segs[:, None, 2:]
    ab = b - a
    t = np.clip(((pts[None] - a) * ab).sum(-1) / np.maximum((ab * ab).sum(-1), 1e-12), 0.0, 1.0)
    return np.hypot(*(a + t[..., None] * ab - pts[None]).transpose(2, 0, 1)).min(0)


def wall_metrics(run, tol=0.05, cell=0.05):
    """Wall map vs the arena: precision = share of the mapped wall length within `tol` of a true surface; recall = share of the
    surface the sonar ever echoed from (unique `cell` cells of the true hit points) within `tol` + cell/2 of a mapped wall."""
    segs = np.array([s[:4] for s in run["pf"].segments()]).reshape(-1, 4)
    arena = run["arena"]
    good = total = 0
    for x0, y0, x1, y1 in segs:
        m = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.02))
        pts = np.linspace((x0, y0), (x1, y1), m)
        good += sum(box_distance(arena, x, y) <= tol for x, y in pts)
        total += m
    cells = {(math.floor(x / cell), math.floor(y / cell)) for x, y in run["hits"]}
    pts = np.array([((i + 0.5) * cell, (j + 0.5) * cell) for i, j in cells]).reshape(-1, 2)
    rec = float(np.mean(_seg_dist(pts, segs) <= tol + cell / 2)) if len(segs) and len(pts) else 0.0
    dup = 0                       # two walls of the same side at the same offset with touching extents
    f = run["pf"]
    for i in range(f.n):
        for j in range(i + 1, f.n):
            if f.k[i] == f.k[j] and abs(f.x[5 + i] - f.x[5 + j]) < tol and max(f.ext[i, 0], f.ext[j, 0]) < min(f.ext[i, 1], f.ext[j, 1]):
                dup += 1
    return {"precision": good / max(total, 1), "recall": rec, "walls": len(segs), "length_m": total * 0.02, "duplicates": dup}


def line_summary(run):
    out = {}
    for name, which in (("odometry", 2), ("slam", 3)):
        rms, mx, head = pose_errors(run["trace"], which)
        out[name] = {"rms_m": rms, "max_m": mx, "heading_deg": math.degrees(head)}
    out["slam"].update(wall_metrics(run))
    pf = run["pf"]
    out["closure"] = {"detected": len(run["closures"]), "rejected": pf.rejected, "merged": pf.merged, "landmarks": pf.n,
                      "before_m": float(np.mean([c["err_before_m"] for c in run["closures"]])) if run["closures"] else 0.0,
                      "after_m": float(np.mean([c["err_after_m"] for c in run["closures"]])) if run["closures"] else 0.0}
    return out


def map_quality(run, filt):
    sm = filt.to_sparse_map()
    return metrics(occupied_cells(sm), run["arena"], run["seen"], run["res"])


def summary(run):
    rows = {}
    for name, which, filt in (("odometry", 2, run["base"]), ("slam", 3, run["pf"])):
        rms, mx, head = pose_errors(run["trace"], which)
        prec, rec, cells = map_quality(run, filt)
        rows[name] = {"rms_m": rms, "max_m": mx, "heading_deg": math.degrees(head), "precision": prec, "recall": rec, "cells": cells}
    return rows


def render(run, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    arena, res = run["arena"], run["res"]
    r = arena._room
    fig, axes = plt.subplots(1, 3, figsize=(18, 6.5))
    tr = np.array([[row[1][0], row[1][1], row[2][0], row[2][1], row[3][0], row[3][1]] for row in run["trace"]])
    panels = (("Truth: arena and true path", None, None), ("Odometry-only map (drifting)", run["base"], (2, 3)),
              ("SLAM map (particle filter)", run["pf"], (4, 5)))
    for ax, (title, filt, cols) in zip(axes, panels):
        ax.set_title(title)
        ax.set_aspect("equal")
        ax.set_xlim(r.min_x_m - 0.2, r.max_x_m + 0.2)
        ax.set_ylim(r.min_y_m - 0.2, r.max_y_m + 0.2)
        ax.plot([r.min_x_m, r.max_x_m, r.max_x_m, r.min_x_m, r.min_x_m], [r.min_y_m, r.min_y_m, r.max_y_m, r.max_y_m, r.min_y_m], "k-", lw=1)
        for b in arena.boxes:
            ax.add_patch(plt.Rectangle((b.x_m - b.half_x_m, b.y_m - b.half_y_m), 2 * b.half_x_m, 2 * b.half_y_m, fc="#cccccc", ec="k", lw=0.8))
        if filt is not None:
            cells = np.array(occupied_cells(filt.to_sparse_map())).reshape(-1, 2)
            ax.scatter((cells[:, 0] + 0.5) * res, (cells[:, 1] + 0.5) * res, s=3, c="#d62828", label="mapped occupied")
            ax.plot(tr[:, 0], tr[:, 1], color="#2a9d8f", lw=1, label="truth")
            ax.plot(tr[:, cols[0]], tr[:, cols[1]], color="#1d3557", lw=1, ls="--", label="estimate")
            ax.legend(loc="lower left", fontsize=8)
        else:
            ax.plot(tr[:, 0], tr[:, 1], color="#2a9d8f", lw=1.5)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def line_row(seed, lc, run):
    r = line_summary(run)
    o, m, c = r["odometry"], r["slam"], r["closure"]
    ok = m["rms_m"] <= 0.10 and m["max_m"] <= 0.20 and m["heading_deg"] <= 3 and m["precision"] >= 0.9 and m["recall"] >= 0.7 and not m["duplicates"] and not run["collisions"]
    return "| %d | %s | %.2f / %.2f / %.0f | %.3f / %.3f / %.2f | %.2f | %.2f | %d / %d / %d | %.3f -> %.3f | %d/%d, %d | %s |" % (
        seed, "yes" if lc else "no", o["rms_m"], o["max_m"], o["heading_deg"], m["rms_m"], m["max_m"], m["heading_deg"], m["precision"], m["recall"],
        c["detected"], c["rejected"], c["merged"], c["before_m"], c["after_m"], run["reached"], len(run["waypoints"]), run["collisions"], "pass" if ok else "FAIL")


LINE_HEADER = ("| seed | colour marks | odometry RMS / max [m] / heading [deg] | SLAM RMS / max [m] / heading [deg] | wall precision | wall recall | "
               "closures / rejected / merged | closure error before -> after [m] | waypoints, collisions | result |\n|---|---|---|---|---|---|---|---|---|---|")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--algo", choices=("lines", "grid"), default="lines", help="v3 wall-line EKF (default) or the v2 grid particle filter")
    ap.add_argument("--scenario", choices=sorted(SCENARIOS), default="arena")
    ap.add_argument("--particles", type=int, default=60)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--loop-closure", action="store_true", help="grid: colour marks; lines: colour-mark fixes on top of the wall-line closure")
    ap.add_argument("--steer", choices=("own", "truth"), default="own", help="aim with the filter's own pose (default) or the ground truth")
    ap.add_argument("--table", action="store_true", help="lines: seeds 0-3 with and without colour marks as a markdown table")
    ap.add_argument("--out", default="/tmp/claude-1000/s/593957970178/scratchpad/slam")
    args = ap.parse_args()
    if args.algo == "lines":
        print(LINE_HEADER if args.table else "")
        for seed, lc in ([(s, lc) for lc in (False, True) for s in range(4)] if args.table else [(args.seed, args.loop_closure)]):
            kw = dict(SCENARIOS[args.scenario])
            run = run_drive(algo="lines", seed=seed, loop_closure=lc, steer=args.steer, **kw)
            print(line_row(seed, lc, run), flush=True)
        return
    run = run_drive(particles=args.particles, seed=args.seed, loop_closure=args.loop_closure, steer=args.steer)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    png = out / ("slam_lc.png" if args.loop_closure else "slam.png")
    render(run, png)
    mem = run["pf"].memory()
    print("drive %.0f s (steer %s, %d/%d waypoints), %d sweeps, %d scans, %d resamples, %d recoveries, %d collisions, %d stops" % (
        run["duration_s"], run["steer"], run["reached"], len(WAYPOINTS), run["sweeps"], run["pf"].scans, run["pf"].resamples,
        run["pf"].recoveries, run["collisions"], run["stops"]))
    print("memory: %.0f kB/particle (dense window %.0f kB), %.2f MB for %d particles, %d blocks, %.0f%% of block references shared" % (
        mem["per_particle"] / 1e3, mem["dense_per_particle"] / 1e3, mem["total"] / 1e6, run["pf"].n, mem["blocks"], 100 * mem["shared"]))
    print("%-9s %8s %8s %9s %9s %7s %6s" % ("", "rms[m]", "max[m]", "head[deg]", "precision", "recall", "cells"))
    for name, r in summary(run).items():
        print("%-9s %8.3f %8.3f %9.1f %9.3f %7.3f %6d" % (name, r["rms_m"], r["max_m"], r["heading_deg"], r["precision"], r["recall"], r["cells"]))
    print("png:", png)


if __name__ == "__main__":
    main()
