"""Refine stock motor timing around measured upward launches."""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from itertools import product
import json
from pathlib import Path

import numpy as np

from screen_ball_backflip import bench
from screen_ball_flip_timing import evaluate

POPS = 24
GENERATIONS = 7


def score(result):
    return (
        result["full_backward_flip"],
        result["upward_launch_with_inversion"],
        result["upward_launch"],
        result["qualifying_airborne_rotation_deg"] * 0.08
        + result["qualifying_airborne_com_rise_m"] * 550.0
        + 0.2 * result["qualifying_airborne_com_upward_mps"]
        + 0.2 * result["supported_com_upward_mps"],
    )


def experiment(task):
    properties, seed_commands, cap, seed, out = task
    trial, initial = bench(*properties, cap, 0.0005, 384)
    rng = np.random.default_rng(seed)
    mean = (seed_commands[:24, 0]).copy()
    spread = np.full(mean.shape, 0.25)
    leader = None
    trace = []
    for generation in range(GENERATIONS):
        candidates = np.clip(rng.normal(mean, spread, (POPS, len(mean))), -1.0, 1.0)
        candidates[0] = mean if leader is None else leader[1]
        if generation == 0:
            candidates[1] = np.r_[0.0, mean[:-1]]
            candidates[2] = np.r_[mean[1:], 0.0]
        scored = []
        for candidate in candidates:
            requested = np.repeat(
                np.r_[candidate, np.zeros(22)][:, None] * cap, 2, axis=1
            )
            result = evaluate(trial, initial, requested)
            scored.append((result, candidate.copy(), requested))
        ranked = sorted(scored, key=lambda row: score(row[0]), reverse=True)
        if leader is None or score(ranked[0][0]) > score(leader[0]):
            leader = ranked[0]
        elite = np.stack([r[1] for r in ranked[:6]])
        mean = 0.25 * mean + 0.75 * elite.mean(axis=0)
        spread = np.maximum(0.09, 0.25 * spread + 0.75 * elite.std(axis=0))
        trace.append(
            dict(
                generation=generation + 1,
                full_flips=sum(r[0]["full_backward_flip"] for r in ranked),
                upward_launches=sum(r[0]["upward_launch"] for r in ranked),
                best=leader[0],
            )
        )
    reports = []
    for dt, tread in ((0.001, 48), (0.0005, 48), (0.0005, 384)):
        verified, settled = bench(*properties, cap, dt, tread)
        reports.append(
            dict(
                dt_s=dt,
                tire_segments=tread,
                report=evaluate(verified, settled, leader[2]),
            )
        )
    result = dict(
        profile=properties,
        cap=cap,
        seed=seed,
        rollout_count=POPS * GENERATIONS,
        history=trace,
        winner=leader[0],
        resolution_replays=reports,
        duty_by_write=leader[2].tolist(),
    )
    (out / f"{properties[0]}-{cap}.json").write_text(
        json.dumps(result, indent=2) + "\n"
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--seeds",
        type=Path,
        required=True,
        help="evidence JSON with amplification seed waveforms",
    )
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    initial = json.loads(args.seeds.read_bytes())["amplification_seeds"]
    jobs = [
        (
            tuple(entry["profile"]),
            np.array(entry["duty_by_write"]),
            cap,
            733919 + index,
            args.out,
        )
        for index, (entry, cap) in enumerate(product(initial, (0.23, 0.60, 0.85, 1.0)))
    ]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = []
        for future in as_completed([pool.submit(experiment, job) for job in jobs]):
            result = future.result()
            results.append(result)
            print(
                json.dumps(
                    {
                        key: result[key]
                        for key in ("profile", "cap", "rollout_count", "winner")
                    }
                ),
                flush=True,
            )
    (args.out / "amplification.json").write_text(
        json.dumps(dict(results=results), indent=2) + "\n"
    )


if __name__ == "__main__":
    main()
