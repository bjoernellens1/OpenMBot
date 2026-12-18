"""Small MAP-Elites search over warm-start capture pulses on a pressurized shell."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, astuple
from functools import lru_cache
from itertools import product
import json
from pathlib import Path

import numpy as np

from release_pressurized_ball import DAMPING_S, PRESSURE_PA, ReleaseRig
from replay_pressurized_balance import (
    CaptureProfile,
    Scenario,
    prepared_release,
    replay,
)

TRAIN = (
    Scenario("training-soft", 3650.0, roll_deg=-0.22, push_y_n=-0.13, noise_seed=43131),
    Scenario(
        "training-nominal", 4100.0, roll_deg=0.34, push_y_n=0.17, noise_seed=43132
    ),
    Scenario(
        "training-firm", 4300.0, damping=DAMPING_S, push_y_n=-0.16, noise_seed=43133
    ),
)
HOLDOUT = (
    Scenario("nominal", PRESSURE_PA, noise_seed=1),
    Scenario("nominal-rolled", PRESSURE_PA, roll_deg=0.40, push_y_n=0.20, noise_seed=2),
    Scenario("soft-rolled", 3200.0, roll_deg=-0.40, push_y_n=-0.20, noise_seed=3),
    Scenario("firm-damped", 4400.0, damping=DAMPING_S, push_y_n=0.20, noise_seed=4),
)
YAW_BINS = (15.0, 35.0, 70.0)
REVERSAL_RATE_BINS = (2.0, 4.0, 7.0)
MINIMUM = np.array((0.12, -0.10, -0.10, 0.0, -0.025))
MAXIMUM = np.array((0.60, 0.10, 0.10, 0.23, 0.10))
MUTATION = np.array((0.09, 0.038, 0.046, 0.075, 0.030))


@lru_cache(maxsize=3)
def rig_state(scenario, dt):
    rig = ReleaseRig(dt, 2, pressure_pa=scenario.pressure_pa)
    return rig, prepared_release(rig, scenario)


def perform(job):
    name, profile, scenario, duration, dt, path = job
    rig, prepared = rig_state(scenario, dt)
    if path:
        with path.open("w") as trace:
            return replay(
                rig, prepared, scenario, "rigid", duration, trace, profile=profile
            ) | {"name": name}
    return replay(rig, prepared, scenario, "rigid", duration, None, profile=profile) | {
        "name": name
    }


def summary(rows, duration):
    full = [
        row
        for row in rows
        if row["reason"] == "window_complete"
        and row["both_tyres_supported_s"] >= 0.99 * duration
    ]
    quiet = [
        row
        for row in full
        if row["terminal_quiet_s"] >= duration / 3.0 and row["peak_drift_m"] <= 0.05
    ]
    return [
        len(quiet),
        len(full),
        float(np.median([r["terminal_quiet_s"] for r in rows])),
        -float(np.median([r["final_drift_m"] for r in rows])),
        -float(np.median([abs(r["heading_deg"]) for r in rows])),
    ]


def cell(rows):
    yaw = np.median([r["accumulated_yaw_deg"] for r in rows])
    reversals = np.median(
        [r["command_reversals"] / max(r["elapsed_s"], 0.02) for r in rows]
    )
    return int(np.digitize(yaw, YAW_BINS)), int(
        np.digitize(reversals, REVERSAL_RATE_BINS)
    )


def search(pool, rng, count, generations, train_seconds):
    archive = {}
    records = {}
    baseline = CaptureProfile()
    labels = {"baseline": baseline}
    for generation in range(generations):
        proposals = {}
        parents = [labels[row["name"]] for row in archive.values()] or [baseline]
        if generation == 0:
            proposals["baseline"] = baseline
        while len(proposals) < count:
            parent = parents[int(rng.integers(len(parents)))]
            vector = np.clip(
                np.asarray(astuple(parent)) + MUTATION * rng.normal(size=5),
                MINIMUM,
                MAXIMUM,
            )
            proposals[f"g{generation}-{len(proposals)}"] = CaptureProfile(
                *map(float, vector)
            )
        labels.update(proposals)
        jobs = [
            (name, profile, scenario, train_seconds, 0.0005, None)
            for (name, profile), scenario in product(proposals.items(), TRAIN)
        ]
        measured = list(pool.map(perform, jobs))
        for name, profile in proposals.items():
            rows = [r for r in measured if r["name"] == name]
            key = cell(rows)
            scores = summary(rows, train_seconds)
            record = dict(
                name=name, profile=asdict(profile), cell=key, score=scores, trials=rows
            )
            records[name] = record
            if key not in archive or scores > archive[key]["score"]:
                archive[key] = record
        print(
            json.dumps(
                dict(
                    generation=generation,
                    cells=len(archive),
                    best=max(archive.values(), key=lambda r: r["score"])["name"],
                )
            ),
            flush=True,
        )
    return records, archive, labels


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--population", type=int, default=5)
    parser.add_argument("--generations", type=int, default=2)
    parser.add_argument("--training-seconds", type=float, default=6.0)
    parser.add_argument("--holdout-seconds", type=float, default=30.0)
    parser.add_argument("--seed", type=int, default=952081)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    if min(args.population, args.generations, args.workers) < 1 or not (
        np.isfinite(args.training_seconds)
        and np.isfinite(args.holdout_seconds)
        and min(args.training_seconds, args.holdout_seconds) >= 0.02
    ):
        parser.error(
            "Use positive search sizes and finite durations of at least one control period."
        )
    args.out.mkdir(parents=True, exist_ok=False)
    trace_dir = args.out / "traces"
    trace_dir.mkdir()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        records, archive, labels = search(
            pool,
            np.random.default_rng(args.seed),
            args.population,
            args.generations,
            args.training_seconds,
        )
        candidate = max(
            (name for name in records if name != "baseline"),
            key=lambda name: records[name]["score"],
            default="baseline",
        )
        partial = dict(
            seed=args.seed,
            training_seconds=args.training_seconds,
            holdout_seconds=args.holdout_seconds,
            yaw_bins_deg=YAW_BINS,
            reversal_rate_bins=REVERSAL_RATE_BINS,
            train_scenarios=[asdict(c) for c in TRAIN],
            holdout_scenarios=[asdict(c) for c in HOLDOUT],
            selection=candidate,
            training=records,
            archive=list(archive.values()),
        )
        (args.out / "training.json").write_text(json.dumps(partial, indent=2) + "\n")
        names = tuple(dict.fromkeys(("baseline", candidate)))
        jobs = [
            (
                name,
                labels[name],
                scenario,
                args.holdout_seconds,
                0.0005,
                trace_dir / f"{name}-{scenario.name}.jsonl",
            )
            for name, scenario in product(names, HOLDOUT)
        ]
        rows = list(pool.map(perform, jobs))
    scores = {
        name: summary([r for r in rows if r["name"] == name], args.holdout_seconds)
        for name in names
    }
    (args.out / "capture.json").write_text(
        json.dumps(partial | dict(holdout=rows, holdout_scores=scores), indent=2) + "\n"
    )
    print(json.dumps(dict(selected=candidate, holdout_scores=scores)), flush=True)


if __name__ == "__main__":
    main()
