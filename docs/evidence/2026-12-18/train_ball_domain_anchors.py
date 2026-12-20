"""Fit the sensor position and heading gains in native randomized balance trials."""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from itertools import product
import json
from pathlib import Path

import numpy as np

from sim.mujoco.ball_balance import Ball, Trial
from sim.mujoco.ball_learning import replay_suite, seeded_weights, write_report
from train_ball_domain_mjx import native_rank, select_across_models

RELEASES = [(0.0, 0.0), (-0.55, 0.0), (0.55, 0.0)]
SEEDS = {"initializer": (0.0, 0.0), "anchored seed": (-0.012, 0.005)}


def weights_for(heading_gain, position_gain):
    weights = np.pad(seeded_weights(300), ((0, 0), (0, 2)))
    weights[1, -2] = heading_gain
    weights[0, -1] = position_gain
    return weights


def score(task):
    name, gains, cases = task
    weights = weights_for(*gains)
    _, report = select_across_models(
        cases, [(name, weights)], RELEASES, anchored_feedback=True
    )
    return dict(report["aggregate"][0], gains=gains)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=10)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("Use at least one worker.")
    manifest = json.loads(args.domain.read_text())
    args.out.mkdir(parents=True)
    ledger = args.out / "anchor-gain-search.json"
    grid = dict(SEEDS)
    for heading, position in product(
        (-0.006, -0.012, -0.02, -0.03), (0.0, 0.003, 0.006, 0.010)
    ):
        grid[f"heading {heading:g}, position {position:g}"] = heading, position
    result = {
        "scope": "Native balance gain selection across the nine original training ball profiles with a separately registered material holdout.",
        "sample_seed": manifest["seed"],
        "holdout_seed": manifest["holdout_seed"],
        "release_angles_deg": RELEASES,
        "candidates": grid,
        "ranking": [],
    }
    write_report(ledger, result)
    training = manifest["training"]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        tasks = [
            pool.submit(score, (name, gains, training)) for name, gains in grid.items()
        ]
        for task in as_completed(tasks):
            row = task.result()
            result["ranking"].append(row)
            print(
                row["source"],
                row["controlled_starts"],
                row["completed_starts"],
                flush=True,
            )
    order = {name: index for index, name in enumerate(grid)}
    ranking = sorted(
        result["ranking"],
        key=lambda row: (*native_rank(row), -order[row["source"]]),
        reverse=True,
    )
    result["ranking"] = ranking
    winner = ranking[0]["source"]
    result["selected_on_training"] = winner
    compare = {**SEEDS, winner: grid[winner]}
    result["native_holdout"] = {}
    for name, gains in compare.items():
        weights = weights_for(*gains)
        result["native_holdout"][name] = {
            "gains": gains,
            "cases": [
                {
                    "case": row["case"],
                    "replays": replay_suite(
                        Trial(Ball(**row["ball"])), weights, 3.0, anchored_feedback=True
                    ),
                }
                for row in manifest["holdout"]
            ],
        }
    write_report(ledger, result)


if __name__ == "__main__":
    main()
