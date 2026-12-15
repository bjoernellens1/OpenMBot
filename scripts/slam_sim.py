#!/usr/bin/env python3
"""Scripted exploration drive in the sim arena with sweeps: truth vs drifting odometry vs SLAM.

Prints pose error (RMS / max position, final heading) and map precision / recall against the true arena for the
odometry-only map and the particle-filter map, and saves a top-down PNG. See docs/SLAM.md.

    python3 scripts/slam_sim.py [--particles 60] [--seed 0] [--loop-closure] [--steer own|truth] [--out DIR]
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

from openmbot import sim_arena, slam  # noqa: E402
from openmbot.sim_arena import ArenaRobot  # noqa: E402
from test_sparse_map_quality import metrics, occupied_cells  # noqa: E402

# A loop through the arena that starts and ends at the origin, clear of the default boxes.
WAYPOINTS = [(0.3, -1.0), (0.3, -2.5), (-0.6, -3.0), (-2.2, -3.0), (-2.2, -1.0), (-2.0, 0.3), (-1.0, 0.2), (-0.5, 0.7), (0.0, 0.0)]
STEP_S = 0.1
STOP_RANGE_M = 0.25               # own-pose steering: stop and sweep when the sonar sees something this close
BACKOFF_STEPS = 8                # then reverse 0.8 s at 0.15 m/s before steering on


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


def run_drive(waypoints=WAYPOINTS, particles=60, seed=0, loop_closure=False, scale=1.03, gyro_bias_rps=0.0015,
              res=0.04, max_s=600.0, steer="truth", **pf_args):
    """Drive the waypoints with a sweep every metre; returns a dict with the trace, both filters and the arena.
    steer="truth" aims with the simulator's ground-truth pose (the tests); steer="own" aims with the filter's own
    slam.pose() and stops and sweeps when the sonar sees something closer than STOP_RANGE_M."""
    clock = Clock()
    arena = ArenaRobot(clock=clock)
    arena.sync()
    odo = slam.DriftOdometry(scale, gyro_bias_rps)
    marks = slam.FloorMarks(sim_arena.floor_rgb) if loop_closure else None
    pf = slam.GridSlam(particles, seed=seed, res=res, floor_marks=marks, **pf_args)
    base = slam.GridSlam(1, seed=seed, res=res, noise=slam.Noise.none(), match=False)      # odometry-only map
    planner = slam.SweepPlanner()
    seen, trace, queue, target, sweeps, sweeping = set(), [], [], 0, 0, False
    collisions, stops, last_range, blocks = 0, 0, None, 0
    while target < len(waypoints) and clock.t - 100.0 < max_s:
        x, y, yaw = arena.pose if steer == "truth" else pf.pose()
        if not queue:
            if steer == "own" and last_range is not None and last_range < STOP_RANGE_M:
                last_range, stops, blocks = None, stops + 1, blocks + 1
                queue, sweeps = planner.profile() + [(-0.15, 0.0, STEP_S)] * BACKOFF_STEPS, sweeps + 1
                planner.swept()
                for f in (pf, base):
                    f.begin_sweep()
                sweeping = True
                if blocks > 3:                      # the same waypoint keeps being blocked: give up on it
                    target, blocks = target + 1, 0
                continue
            if planner.update(odo.pose or (0.0, 0.0, 0.0), *pf.spread()):
                queue, sweeps = planner.profile(), sweeps + 1
                planner.swept()
                for f in (pf, base):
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
                for f in (pf, base):
                    f.add_sample(t, od, ev["range_m"])
                trace.append((t, ev["pose"], od, pf.pose()))
                tx, ty, tyaw = ev["pose"]
                sx, sy = tx + slam.SENSOR_FORWARD_M * math.cos(tyaw), ty + slam.SENSOR_FORWARD_M * math.sin(tyaw)
                best = None
                for off in np.radians(np.linspace(-15, 15, 31)):
                    a = tyaw + off
                    dist = min(arena._room._ray_distance(sx, sy, a), *(b.ray_distance(sx, sy, math.cos(a), math.sin(a)) for b in arena.boxes))
                    if dist <= 2.5 and (best is None or dist < best[0]):
                        best = (dist, a)
                if best:
                    seen.add((math.floor((sx + best[0] * math.cos(best[1])) / res), math.floor((sy + best[0] * math.sin(best[1])) / res)))
            elif ev["kind"] == "color":
                pf.update_colors(ev["colors"])
        if arena._collided:
            arena._collided, collisions = False, collisions + 1
        if sweeping and not queue:
            for f in (pf, base):
                f.end_sweep()
            sweeping = False
    for f in (pf, base):
        f.end_sweep()
    return {"arena": arena, "trace": trace, "pf": pf, "base": base, "seen": seen, "sweeps": sweeps,
            "duration_s": clock.t - 100.0, "res": res, "collisions": collisions, "stops": stops, "steer": steer,
            "reached": target}


def pose_errors(trace, which):
    """(RMS position, max position, final heading error) of trace column `which` (2 odometry, 3 SLAM) vs truth."""
    pos = np.array([math.hypot(r[1][0] - r[which][0], r[1][1] - r[which][1]) for r in trace])
    head = abs(slam.wrap(trace[-1][1][2] - trace[-1][which][2]))
    return float(np.sqrt(np.mean(pos ** 2))), float(pos.max()), float(head)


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


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--particles", type=int, default=60)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--loop-closure", action="store_true")
    ap.add_argument("--steer", choices=("own", "truth"), default="own", help="aim with the filter's own pose (default) or the ground truth")
    ap.add_argument("--out", default="/tmp/claude-1000/s/593957970178/scratchpad/slam")
    args = ap.parse_args()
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
