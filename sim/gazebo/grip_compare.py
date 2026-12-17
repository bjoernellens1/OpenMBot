"""Aggregate repeated limit-bench runs of the traction controllers into one table.

Input is a directory of `t-<surface>-<seed>-<manoeuvre>-<controller><repeat>.log` bench
summaries with the matching `.jsonl` traces. The controller names are `fixed`, `adaptive`
and the candidate under test (`--candidate`). Scoring uses simulated truth, which the controllers never see.
"""

import argparse
import json
from pathlib import Path
import re

import numpy as np

from openmbot.model.mbot2_spec import WHEEL_RADIUS_M, WHEEL_TRACK_M
from sim.gazebo.replay import read_segments

COLUMNS = (("chassis_travel_m", "travel m", 3), ("steady", "steady m/s", 3),
           ("peak_abs_chassis_m_s", "peak m/s", 3), ("peak_nose_up_deg", "nose-up deg", 1),
           ("wheel_slip_p95_m_s", "slip p95 m/s", 3), ("yaw_net_deg", "abs yaw deg", 1),
           ("yaw_mismatch_rms", "yaw mismatch rad/s", 2))
LOWER_IS_BETTER = {"peak_nose_up_deg", "wheel_slip_p95_m_s", "yaw_net_deg", "yaw_mismatch_rms"}
NAME = re.compile(r"t-(\w+?)-(\d+)-(\w+?)-([a-z_]+?)(\d+)\.log$")


def trace_metrics(path, segment):
    """Late drive speed and gyro/wheel yaw mismatch before the first stop."""
    trace = dict(read_segments(path))[segment]
    commands = [(t, v) for t, v in sorted(trace["command"]) if v is not None]
    start = next(t for t, v in commands if v[0] or v[1])
    end = next(t for t, v in commands if t > start and v == [0, 0])
    truth, imu, wheels = (sorted(trace[kind], key=lambda sample: sample[0]) for kind in ("truth", "imu", "wheels"))
    if min(len(truth), len(imu), len(wheels)) < 2:
        raise ValueError("the drive needs overlapping truth, IMU and encoder samples")
    stamps = np.array([t for t, _ in truth])
    pose = np.array([v for _, v in truth])
    w, x, y, z = pose[:, 3:].T
    heading = np.column_stack((1 - 2 * (y*y + z*z), 2 * (w*z + x*y), 2 * (x*z - w*y)))
    forward = (np.gradient(pose[:, :3], stamps, axis=0) * heading).sum(axis=1)
    window = (stamps >= start + 0.6 * (end - start)) & (stamps <= end)
    it = np.array([t for t, _ in imu])
    gyro = np.array([v[1][2] for _, v in imu])
    wt = np.array([t for t, _ in wheels])
    left, right = (np.interp(it, wt, [WHEEL_RADIUS_M * v[i][1] for _, v in wheels]) for i in (0, 1))
    span = (it >= max(start, wt[0])) & (it <= min(end, wt[-1]))
    if window.sum() < 2 or span.sum() < 2:
        raise ValueError("not enough overlapping samples to score the drive")
    mismatch = np.sqrt(np.mean(((right - left)[span] / WHEEL_TRACK_M - gyro[span]) ** 2))
    return {"steady": float(np.median(np.abs(forward[window]))), "yaw_mismatch_rms": float(mismatch)}


def collect(directory):
    groups = {}
    for log in sorted(directory.glob("t-*.log")):
        match = NAME.fullmatch(log.name)
        if not match:
            continue
        surface, _seed, manoeuvre, controller, _repeat = match.groups()
        try:
            text = log.read_text()
            row = json.loads(text[text.index("{"):text.rindex("}") + 1])[manoeuvre]
            row.update(trace_metrics(log.with_suffix(".jsonl"), manoeuvre))
            if not all(np.isfinite(row[key]) for key, _, _ in COLUMNS):
                raise ValueError("nonfinite metric")
        except (OSError, ValueError, KeyError, StopIteration, TypeError) as error:
            raise ValueError(f"{log}: incomplete trial: {error}") from error
        row["yaw_net_deg"] = abs(row["yaw_net_deg"])
        groups.setdefault((manoeuvre, surface, controller), []).append(row)
    return groups


def mean_sd(rows, key):
    values = np.array([r[key] for r in rows], float)
    return float(values.mean()), float(values.std())


def table(groups, manoeuvres, surfaces, controllers):
    lines = []
    for manoeuvre in manoeuvres:
        lines += [f"\n{manoeuvre}\n", "| surface | controller | n | " + " | ".join(c[1] for c in COLUMNS) + " |",
                  "|---|---|--:|" + "---:|" * len(COLUMNS)]
        for surface in surfaces:
            for controller in controllers:
                rows = groups.get((manoeuvre, surface, controller))
                if rows:
                    cells = []
                    for key, _, digits in COLUMNS:
                        mean, spread = mean_sd(rows, key)
                        cells.append(f"{mean:.{digits}f} ±{spread:.{digits}f}")
                    lines.append(f"| {surface} | {controller} | {len(rows)} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def regressions(groups, manoeuvres, surfaces, candidate):
    """Candidate means worse than a baseline by more than the pooled spread and 5 %."""
    found = []
    for manoeuvre in manoeuvres:
        for surface in surfaces:
            new = groups.get((manoeuvre, surface, candidate))
            for base in ("fixed", "adaptive"):
                old = groups.get((manoeuvre, surface, base))
                if candidate == base or not new or not old:
                    continue
                for key, label, _ in COLUMNS:
                    (m1, s1), (m0, s0) = mean_sd(new, key), mean_sd(old, key)
                    worse = (m1 - m0) if key in LOWER_IS_BETTER else (m0 - m1)
                    floor = 0.5 if key in ("peak_nose_up_deg", "yaw_net_deg") else 0.01
                    if worse > max(np.hypot(s1, s0), floor) and worse > 0.05 * abs(m0):
                        found.append(f"{manoeuvre} {surface} vs {base}: {label} {m0:.3f} -> {m1:.3f}")
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--manoeuvres", default="full_throttle,split_traction,reversal_split,tip_recovery")
    parser.add_argument("--surfaces", default="office,gravel,sand")
    parser.add_argument("--candidate", default="robust", help="controller name compared with fixed and adaptive")
    args = parser.parse_args()
    try:
        groups = collect(args.directory)
    except ValueError as error:
        parser.error(str(error))
    if not groups:
        parser.error(f"{args.directory} has no complete trials with numbered repeats")
    manoeuvres, surfaces = args.manoeuvres.split(","), args.surfaces.split(",")
    controllers = tuple(dict.fromkeys(("fixed", "adaptive", args.candidate)))
    print(table(groups, manoeuvres, surfaces, controllers))
    baselines = " or ".join(name for name in ("fixed", "adaptive") if name != args.candidate)
    print(f"\nRegressions of {args.candidate} against {baselines} (mean worse than pooled spread and 5 %):")
    print("\n".join(regressions(groups, manoeuvres, surfaces, args.candidate)) or "none")


if __name__ == "__main__":
    main()
