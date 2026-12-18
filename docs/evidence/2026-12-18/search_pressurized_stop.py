"""Tune stock-sensor stop gains against the loaded pressurized shell."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path

import mujoco
import numpy as np

from replay_pressurized_balance import COURSE_CHECKPOINT, replay
from search_pressurized_capture import HOLDOUT, TRAIN, rig_state

DT = 0.0005
BASE = json.loads(COURSE_CHECKPOINT.read_bytes())["stopping"]
BOUNDS = {
    "velocity_filter_s": (0.18, 0.95),
    "encoder_smoothing": (0.0, 0.52),
    "differential_gain": (0.30, 1.5),
    "differential_floor": (0.08, 0.75),
    "differential_limit": (0.08, 0.23),
    "roll_rate_correction": (0.0, 0.16),
    "yaw_rate_correction": (-0.065, 0.23),
    "heading_correction": (-0.16, 0.025),
}
PROFILES = {
    "baseline": {},
    "calm-turn": {"differential_floor": 0.18, "differential_limit": 0.11},
    "filter-encoders": {"encoder_smoothing": 0.32},
    "quick-velocity": {"velocity_filter_s": 0.24},
    "damp-yaw": {"yaw_rate_correction": 0.18, "heading_correction": -0.085},
    "soft-turn": {"differential_gain": 0.48, "differential_floor": 0.23},
    "strong-turn": {"differential_limit": 0.21, "roll_rate_correction": 0.11},
}


def run_trial(job):
    name, gains, scenario, seconds, step = job
    rig, prepared = rig_state(scenario, step)
    row = replay(rig, prepared, scenario, "rigid", seconds, None, brake_gains=gains)
    return row | {"name": name}


def rank(rows, seconds):
    full = [
        row
        for row in rows
        if row["reason"] == "window_complete"
        and row["both_tyres_supported_s"] >= 0.99 * seconds
    ]
    return [
        len(full),
        sum(
            row["terminal_quiet_s"] >= seconds / 3 and row["peak_drift_m"] <= 0.05
            for row in full
        ),
        min(row["quiet_total_s"] for row in rows),
        float(np.mean([row["quiet_total_s"] for row in rows])),
        -float(np.mean([row["mean_hold_error"] for row in rows])),
    ]


def screen(pool, profiles, scenarios, seconds, step=DT):
    jobs = [
        (name, gains, scenario, seconds, step)
        for (name, gains), scenario in product(profiles.items(), scenarios)
    ]
    results = {name: [] for name in profiles}
    for row in pool.map(run_trial, jobs):
        results[row["name"]].append(row)
    return {
        name: {
            "gains": gains,
            "score": rank(results[name], seconds),
            "trials": results[name],
        }
        for name, gains in profiles.items()
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--random-per-parent", type=int, default=3)
    parser.add_argument("--seconds", type=float, default=8.0)
    parser.add_argument("--holdout-seconds", type=float, default=30.0)
    parser.add_argument("--seed", type=int, default=988243)
    args = parser.parse_args()
    if (
        args.workers < 1
        or args.random_per_parent < 0
        or not all(
            np.isfinite(n) and n >= 1 for n in (args.seconds, args.holdout_seconds)
        )
    ):
        parser.error(
            "Require valid worker count, mutation count, and durations of at least one second."
        )
    args.out.mkdir(parents=True, exist_ok=False)
    rng = np.random.default_rng(args.seed)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        history = screen(pool, PROFILES, TRAIN, args.seconds)
        top = sorted(history, key=lambda name: history[name]["score"], reverse=True)[:3]
        print(
            json.dumps({"screen": {name: history[name]["score"] for name in history}}),
            flush=True,
        )
        mutated = {}
        for name in top:
            parent = BASE | history[name]["gains"]
            for child in range(args.random_per_parent):
                mutated[f"{name}-{child}"] = {
                    key: float(
                        np.clip(
                            parent[key] + 0.17 * (upper - lower) * rng.normal(),
                            lower,
                            upper,
                        )
                    )
                    for key, (lower, upper) in BOUNDS.items()
                }
        history.update(screen(pool, mutated, TRAIN, args.seconds))
        top = sorted(history, key=lambda name: history[name]["score"], reverse=True)[:2]
        (args.out / "training.json").write_text(json.dumps(history, indent=2) + "\n")
        print(
            json.dumps({"finalists": {name: history[name]["score"] for name in top}}),
            flush=True,
        )
        holdout = screen(
            pool,
            {name: history[name]["gains"] for name in ("baseline", *top)},
            HOLDOUT,
            args.holdout_seconds,
        )
    report = dict(
        mujoco=mujoco.__version__,
        timestep_s=DT,
        seed=args.seed,
        training_s=args.seconds,
        evaluation_s=args.holdout_seconds,
        training=history,
        holdout=holdout,
        finalists=top,
    )
    (args.out / "stop.json").write_text(json.dumps(report, indent=2) + "\n")
    print(
        json.dumps({"holdout": {name: row["score"] for name, row in holdout.items()}}),
        flush=True,
    )


if __name__ == "__main__":
    main()
