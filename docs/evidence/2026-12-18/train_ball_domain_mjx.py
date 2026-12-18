"""Fit one short-horizon MJX balance policy across sampled ball profiles."""

import argparse
import json
from pathlib import Path
from time import perf_counter

import jax
import numpy as np

from sim.mujoco.ball_balance import Ball, Trial
from sim.mujoco.ball_learning import (
    make_rollout,
    make_training_model,
    replay_suite,
    seeded_weights,
    select_by_native_replay,
    starts,
)


def select_across_models(cases, candidates, angles):
    duration = 3.0
    evaluated = {}
    for row in cases:
        _, scores = select_by_native_replay(
            Trial(Ball(**row["ball"])), candidates, angles, duration
        )
        evaluated[row["case"]] = scores["candidates"]
    ranking = []
    for index, (source, _) in enumerate(candidates):
        column = [rows[index] for rows in evaluated.values()]
        trials = [trial for row in column for trial in row["replays"]]
        ranking.append(
            {
                "source": source,
                "controlled_starts": sum(
                    trial["reason"] == "window_complete"
                    and trial["peak_abs_heading_change_deg"] < 5.0
                    for trial in trials
                ),
                "completed_starts": sum(row["completed_starts"] for row in column),
                "min_hold_s": min(row["min_hold_s"] for row in column),
                "mean_hold_s": float(np.mean([row["mean_hold_s"] for row in column])),
                "peak_abs_heading_change_deg": max(
                    row["peak_abs_heading_change_deg"] for row in column
                ),
            }
        )
    index = max(
        range(len(ranking)),
        key=lambda i: (
            ranking[i]["controlled_starts"],
            ranking[i]["completed_starts"],
            ranking[i]["min_hold_s"],
            ranking[i]["mean_hold_s"],
            -ranking[i]["peak_abs_heading_change_deg"],
        ),
    )
    return candidates[index][1], {
        "source": ranking[index]["source"],
        "duration_s": duration,
        "heading_limit_deg": 5.0,
        "aggregate": ranking,
        "by_case": evaluated,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=724711)
    parser.add_argument("--writes", type=int, default=120)
    args = parser.parse_args()
    if jax.default_backend() not in ("gpu", "rocm", "cuda"):
        parser.error("A GPU backend is required.")
    if args.writes < 1:
        parser.error("Use a positive number of motor writes per trial.")
    domain = json.loads(args.domain.read_text())
    materials = list(
        dict.fromkeys(row["contact_profile"] for row in domain["training"])
    )
    cases = [
        [row for row in domain["training"] if row["contact_profile"] == material][index]
        for index, material in enumerate(materials)
    ]
    angles = [(0.0, 0.0), (-0.55, 0.0), (0.55, 0.0)]
    population, writes, generations = 8, args.writes, 2
    worlds = []
    for row in cases:
        trial = Trial(Ball(**row["ball"]))
        if not trial.geometry()["valid"]:
            raise ValueError(
                f"{row['case']} has no collision-clear three-contact initialization"
            )
        model = make_training_model(trial.model, fast_solver=True)
        data, motors = starts(trial, angles)
        worlds.append((make_rollout(trial, model, writes), data, motors))

    args.out.mkdir(parents=True)
    target = args.out / "mjx-material-policy.json"
    result = {
        "scope": "Short-horizon balance training using separate MJX batches per ball model. Each candidate is evaluated on all training models.",
        "devices": [str(device) for device in jax.devices()],
        "seed": args.seed,
        "sample_seed": domain["seed"],
        "ball_models": cases,
        "release_angles_deg": angles,
        "population": population,
        "world_evaluations_per_generation": population * len(angles) * len(worlds),
        "writes_per_world": writes,
        "solver": {"iterations": 5, "line_search_iterations": 12},
        "generations": [],
    }

    def save():
        target.write_text(json.dumps(result, indent=2) + "\n")

    save()
    rng = np.random.default_rng(args.seed)
    initializer = seeded_weights(300)
    mean = initializer.copy()
    best = mean.copy()
    best_score = -np.inf
    candidates = {initializer.tobytes(): ("initializer", initializer)}
    for generation in range(generations):
        proposals = (
            mean + 0.065 * rng.standard_normal((population, *mean.shape))
        ).astype(np.float32)
        proposals[0] = best
        proposals[1] = 0.0
        holds, scores = [], []
        for row, (rollout, data, motors) in zip(cases, worlds, strict=True):
            start = perf_counter()
            hold, score = (
                np.asarray(part) for part in rollout(data, motors, proposals)
            )
            holds.append(hold)
            scores.append(score)
            print(
                generation,
                row["case"],
                jax.devices()[0],
                round(perf_counter() - start, 3),
                flush=True,
            )
        scores = np.concatenate(scores, axis=1)
        robust = 0.6 * scores.min(axis=1) + 0.4 * scores.mean(axis=1)
        order = np.argsort(robust)[::-1]
        for rank, index in enumerate(order[:2], start=1):
            proposal = proposals[index].copy()
            candidates.setdefault(
                proposal.tobytes(), (f"generation {generation} rank {rank}", proposal)
            )
        if robust[order[0]] > best_score:
            best, best_score = proposals[order[0]].copy(), robust[order[0]]
        mean = 0.25 * mean + 0.75 * np.mean(proposals[order[:2]], axis=0)
        result["generations"].append(
            {
                "generation": generation,
                "best_score": float(robust[order[0]]),
                "leader_support_s_by_material_and_release": np.stack(holds)[
                    :, order[0], :
                ].tolist(),
            }
        )
        result["weights"] = best.tolist()
        save()

    result["mjx_best_weights"] = result["weights"]
    result["native_candidates"] = {
        name: weights.tolist() for name, weights in candidates.values()
    }
    best, result["native_selection"] = select_across_models(
        cases, list(candidates.values()), angles
    )
    result["weights"] = best.tolist()
    result["native_holdout"] = []
    for row in domain["holdout"]:
        trial = Trial(Ball(**row["ball"]))
        result["native_holdout"].append(
            {
                "case": row["case"],
                "ball": row["ball"],
                "replays": replay_suite(trial, best, 3.0),
                "initializer": replay_suite(trial, initializer, 3.0),
            }
        )
    save()


if __name__ == "__main__":
    main()
