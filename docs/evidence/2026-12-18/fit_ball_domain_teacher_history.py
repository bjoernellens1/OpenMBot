"""Fit causal motor corrections to recent stock-sensor observations."""

import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path
import jax
import jax.numpy as jnp
import numpy as np
from sim.mujoco.ball_balance import Trial, Ball
from sim.mujoco.ball_learning import native_replay, seeded_weights, write_report
from train_ball_domain_mjx import native_rank

TAPS = (0, 1, 3, 7, 15)
TRAIN_ANGLES = ((0.0, 0.0), (-0.55, 0.0), (0.55, 0.0))
HOLDOUT_ANGLES = (
    (0.0, 0.0),
    (-0.42, 0.37),
    (0.44, -0.33),
    (-0.78, -0.31),
    (0.73, 0.41),
)


def native_rows(case, policy, angles, duration=3.0):
    weights, history = policy
    trial = Trial(Ball(**case["ball"]))
    rows = []
    for angle in angles:
        stack = deque(maxlen=max(TAPS) + 1)

        def correction(features, tick):
            stack.appendleft(features.copy())
            observations = np.concatenate(
                [stack[min(lag, len(stack) - 1)] for lag in TAPS]
            )
            return history @ observations

        rows.append(
            native_replay(
                trial,
                weights,
                angle,
                duration,
                anchored_feedback=True,
                feedback_offset=correction,
            )
        )
    return rows


def summary(rows):
    return dict(
        controlled_starts=sum(
            r["reason"] == "window_complete" and r["peak_abs_heading_change_deg"] < 5
            for r in rows
        ),
        completed_starts=sum(r["reason"] == "window_complete" for r in rows),
        min_hold_s=min(r["hold_s"] for r in rows),
        mean_hold_s=float(np.mean([r["hold_s"] for r in rows])),
        peak_abs_heading_change_deg=max(r["peak_abs_heading_change_deg"] for r in rows),
        worst_endpoint_displacement_m=max(r["sphere_displacement_m"] for r in rows),
    )


def validation(job):
    label, policy, cases, duration = job
    scores = summary(
        [
            row
            for case in cases
            for row in native_rows(case, policy, TRAIN_ANGLES, duration)
        ]
    )
    return dict(source=label, **scores)


def fit_grid(x, y, base, lengths):
    indices = np.arange(len(x))
    starts = np.repeat(np.cumsum(lengths) - lengths, lengths)
    history = jnp.asarray(
        np.concatenate([x[np.maximum(starts, indices - lag)] for lag in TAPS], axis=-1)
    )
    scale = jnp.maximum(jnp.sqrt(jnp.mean(history**2, axis=0)), 0.025)
    values = history / scale
    res = jnp.asarray(y - x @ base.T)
    gram = values.T @ values / len(x)
    cross = values.T @ res / len(x)
    eye = jnp.eye(values.shape[1])
    fit = {}
    for penalty in (0.02, 0.10, 0.30):
        solution = (jnp.linalg.solve(gram + penalty * eye, cross) / scale[:, None]).T
        for amplitude in (0.25, 0.60):
            fit[f"history lambda {penalty:g}, blend {amplitude:g}"] = (
                base,
                np.asarray(amplitude * solution),
            )
    return fit


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=Path, required=True)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--linear-fit", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--verify-seconds", type=float, default=3.0)
    parser.add_argument("--tire-segments", type=int, default=Ball.tire_segments)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("Use at least one worker.")
    if not np.isfinite(args.verify_seconds) or args.verify_seconds <= 0.0:
        parser.error("Use a finite positive hold duration.")
    if args.tire_segments < Ball.tire_segments:
        parser.error(f"Use at least {Ball.tire_segments} tyre collision segments.")
    if jax.default_backend() not in ("rocm", "gpu", "cuda"):
        parser.error(f"GPU required, got {jax.devices()}")
    args.out.mkdir(parents=True)
    domains = json.loads(args.domain.read_text())
    for split in ("training", "holdout"):
        domains[split] = [
            dict(case, ball=dict(case["ball"], tire_segments=args.tire_segments))
            for case in domains[split]
        ]
    with np.load(args.data / "training-stock-feedback.npz") as samples:
        x, y = samples["features"], samples["targets"]
        if "episode_lengths" in samples:
            lengths = samples["episode_lengths"]
        else:
            lengths = np.full(len(x) // 150, 150, dtype=int)
    if np.any(lengths <= 0) or lengths.sum() != len(x) or len(y) != len(x):
        parser.error(
            "Training episode lengths must partition the feature and target rows."
        )
    seed = np.pad(seeded_weights(300), ((0, 0), (0, 2)))
    seed[1, -2] = -0.012
    seed[0, -1] = 0.005
    previous = json.loads(args.linear_fit.read_text())
    previous_best = np.asarray(
        previous["native_holdout"][previous["selected_on_training"]]["weights"]
    )
    empty = np.zeros((2, seed.shape[1] * len(TAPS)), dtype=np.float32)
    candidates = {
        "anchored seed": (seed, empty),
        "linear teacher fit": (previous_best, empty),
    }
    candidates.update(fit_grid(x, y, seed, lengths))
    jobs = [
        (label, weights, domains["training"], args.verify_seconds)
        for label, weights in candidates.items()
    ]
    with ProcessPoolExecutor(
        max_workers=args.workers, mp_context=multiprocessing.get_context("spawn")
    ) as workers:
        compared = list(workers.map(validation, jobs))
    compared.sort(key=native_rank, reverse=True)
    winner = compared[0]["source"]
    holdout = {}
    for name in dict.fromkeys(("anchored seed", "linear teacher fit", winner)):
        policy = candidates[name]
        rows = [
            row
            for case in domains["holdout"]
            for row in native_rows(case, policy, HOLDOUT_ANGLES, args.verify_seconds)
        ]
        holdout[name] = dict(
            weights=policy[0].tolist(),
            history=policy[1].tolist(),
            trials=len(rows),
            **summary(rows),
        )
    write_report(
        args.out / "native-teacher-history-fit.json",
        {
            "devices": [str(d) for d in jax.devices()],
            "verify_seconds": args.verify_seconds,
            "tire_segments": args.tire_segments,
            "training_episodes": len(lengths),
            "training_samples": len(x),
            "taps_motor_writes": TAPS,
            "training_ranking": compared,
            "selected_on_training": winner,
            "native_holdout": holdout,
        },
    )
    print("history policy selected", winner, compared[0], flush=True)
