"""Rank identical oval-ball policy candidates under two rewards in native MuJoCo."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path

import numpy as np

from sim.mujoco.ball_learning import write_report
from train_oval_ball_mjx import TILT_DEG, native_fitness, rank, robust_fitness, verify


def compare(training, heldout, output, *, worker_count, population, fraction, seed):
    rng = np.random.default_rng(seed)
    candidates = {
        name: np.asarray(weights, dtype=np.float32)
        for name, weights in training["candidates"].items()
    }
    reference = candidates["initial_anchor"]
    # Preserve the shared initial candidates and screen the same draws under both rewards.
    deviation = np.full(reference.shape, 0.055)
    deviation[:, 0] = 0.006
    deviation[:, -2:] = (0.02, 0.014)
    for i, noise in enumerate(rng.normal(size=(population, *reference.shape))):
        candidates[f"sample_{i:02}"] = (reference + deviation * noise).astype(
            np.float32
        )
    jobs = []
    for (name, weights), case in product(candidates.items(), training["cases"]):
        releases = zip(
            case["phase_deg"],
            case["ball_velocity_xy_mps"],
            case["lean_deg"],
            strict=True,
        )
        jobs.extend(
            (name, weights, case, phase, speed, lean, training["horizon_s"], 192, None)
            for phase, speed, lean in releases
        )
    with ProcessPoolExecutor(max_workers=worker_count) as pool:
        rows = list(pool.map(verify, jobs))
        grouped = {
            name: [row for row in rows if row["name"] == name] for name in candidates
        }
        scores = {
            label: {
                name: float(
                    robust_fitness([native_fitness(row, value) for row in records])
                )
                for name, records in grouped.items()
            }
            for label, value in (("survival", 0.0), ("pose", fraction))
        }
        selected = {label: max(arm, key=arm.get) for label, arm in scores.items()}
        print(json.dumps({"selected": selected, "scores": scores}), flush=True)
        trace_dir = output / "holdout-traces"
        trace_dir.mkdir()
        long_jobs = []
        for label, case, moving in product(
            ("survival", "pose"), heldout, (False, True)
        ):
            speed = case["velocity_xy"] if moving else (0.0, 0.0)
            kind = "rolling" if moving else "rest"
            trace = trace_dir / f"{label}-{case['case']}-{kind}.jsonl"
            long_jobs.append(
                (
                    label,
                    candidates[selected[label]],
                    case,
                    case["phase_deg"],
                    speed,
                    TILT_DEG,
                    30.0,
                    768,
                    trace,
                )
            )
        native = list(pool.map(verify, long_jobs))
    summary = {
        k: rank([row for row in native if row["name"] == k], 30.0) for k in selected
    }
    report = dict(
        scope="Paired native reward ablation. Both rewards score the same candidate trajectories.",
        seed=seed,
        fraction=fraction,
        native_choice_s=training["horizon_s"],
        training_cases=training["cases"],
        candidates={n: p.tolist() for n, p in candidates.items()},
        training_scores=scores,
        selected_candidates=selected,
        heldout_summary=summary,
        native_holdout=native,
    )
    write_report(output / "comparison.json", report)
    write_report(
        output / "pose-initializer.json", candidates[selected["pose"]].tolist()
    )
    print(json.dumps(summary), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--training", type=Path, required=True)
    parser.add_argument("--holdout", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=10)
    parser.add_argument("--population", type=int, default=16)
    parser.add_argument("--pose-reward-fraction", type=float, default=0.85)
    parser.add_argument("--seed", type=int, default=861807)
    args = parser.parse_args()
    if (
        args.population < 1
        or args.workers < 1
        or not 0.0 < args.pose_reward_fraction <= 1.0
    ):
        parser.error(
            "Use positive process and population sizes and a pose fraction in (0, 1]."
        )
    args.out.mkdir(parents=True, exist_ok=False)
    compare(
        json.loads(args.training.read_bytes()),
        json.loads(args.holdout.read_bytes())["cases"],
        args.out,
        worker_count=args.workers,
        population=args.population,
        fraction=args.pose_reward_fraction,
        seed=args.seed,
    )


if __name__ == "__main__":
    main()
