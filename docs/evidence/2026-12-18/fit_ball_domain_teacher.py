"""Fit an anchored stock-sensor policy to native MuJoCo teacher actions."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path
import jax
import jax.numpy as jnp
import numpy as np
from sim.mujoco.ball_balance import Trial, Ball
from sim.mujoco.ball_learning import seeded_weights, replay_suite, write_report
from train_ball_domain_mjx import native_rank, select_across_models

ANGLES = ((0.0, 0.0), (-0.55, 0.0), (0.55, 0.0))


def validate(job):
    name, weights, cases = job
    _, result = select_across_models(
        cases, [(name, weights)], ANGLES, anchored_feedback=True
    )
    return result["aggregate"][0]


def fit_grid(features, targets, reference):
    scale = jnp.maximum(jnp.sqrt(jnp.mean(features**2, axis=0)), 0.025)
    x = features / scale
    base = (x.T @ (targets - features @ reference.T)) / x.shape[0]
    gram = (x.T @ x) / x.shape[0]
    eye = jnp.eye(x.shape[1])
    penalties = (0.003, 0.02, 0.08, 0.30)
    fitted = {}
    for penalty in penalties:
        full = (jnp.linalg.solve(gram + penalty * eye, base) / scale[:, None]).T
        for blend in (0.25, 0.60, 1.0):
            fitted[f"distilled lambda {penalty:g}, blend {blend:g}"] = np.asarray(
                reference + blend * full
            )
    return fitted


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=Path, required=True)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=9)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("Use at least one worker.")
    if jax.default_backend() not in ("rocm", "gpu", "cuda"):
        parser.error(f"GPU required, got {jax.devices()}")
    args.out.mkdir(parents=True)
    domains = json.loads(args.domain.read_text())
    with np.load(args.data / "training-stock-feedback.npz") as samples:
        train = {
            k: jnp.asarray(samples[k], dtype=jnp.float32)
            for k in ("features", "targets")
        }
    with np.load(args.data / "holdout-stock-feedback.npz") as samples:
        holdout = {k: samples[k] for k in ("features", "targets")}
    original = np.pad(seeded_weights(300), ((0, 0), (0, 2)))
    reference = original.copy()
    reference[1, -2] = -0.012
    reference[0, -1] = 0.005
    candidates = {"initializer": original, "anchored seed": reference}
    candidates.update(
        fit_grid(train["features"], train["targets"], jnp.asarray(reference))
    )
    work = [
        (name, weights, domains["training"]) for name, weights in candidates.items()
    ]
    with ProcessPoolExecutor(
        max_workers=args.workers, mp_context=multiprocessing.get_context("spawn")
    ) as workers:
        compared = list(workers.map(validate, work))
    compared.sort(key=native_rank, reverse=True)
    winner = compared[0]["source"]
    controls = dict.fromkeys(("initializer", "anchored seed", winner))
    heldout = {}
    for name in controls:
        weights = candidates[name]
        teacher_mse = float(
            np.mean((holdout["features"] @ weights.T - holdout["targets"]) ** 2)
        )
        heldout[name] = {
            "weights": weights.tolist(),
            "teacher_mse": teacher_mse,
            "cases": [
                dict(
                    case=row["case"],
                    replays=replay_suite(
                        Trial(Ball(**row["ball"])), weights, 3.0, anchored_feedback=True
                    ),
                )
                for row in domains["holdout"]
            ],
        }
    write_report(
        args.out / "native-teacher-fit.json",
        {
            "devices": [str(d) for d in jax.devices()],
            "training_samples": int(train["features"].shape[0]),
            "heldout_samples": int(holdout["features"].shape[0]),
            "training_ranking": compared,
            "selected_on_training": winner,
            "native_holdout": heldout,
        },
    )
    print("selected", winner, compared[0], flush=True)
