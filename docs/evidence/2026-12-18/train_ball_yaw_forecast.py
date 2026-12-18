"""Fit a causal yaw-peak forecast around the stock-sensor stopped controller."""

import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
import multiprocessing
from pathlib import Path
from statistics import median

import numpy as np

from replay_trained_ball_stop import CHECKPOINT_PATH, YawPeakGuard, run
from sim.mujoco import ball_course

TAPS = (1, 2, 4, 8)
LABEL_TICKS = range(10, 41, 5)
BLENDS = (0.0, 0.35, 0.70)
DT = 0.0005
TREAD = 768


class Stationary:
    pause_windows = ()
    turn_count = turn_deg = brake_s = stop_s = path_m = 0

    def reference(self, elapsed):
        return 0.0, 0.0


class ForecastGuard(YawPeakGuard):
    """Use a bounded residual to forecast yaw across the existing actuator delay."""

    def __init__(self, trial, residual=None, blend=0.0, collect=False):
        super().__init__()
        self.trial = trial
        self.residual = residual
        self.blend = blend
        self.collect = collect
        self.history = deque(maxlen=max(TAPS) + 1)
        self.samples = []
        self.labels = {}

    def sample(self, yaw_rate):
        super().sample(yaw_rate)
        self.history.appendleft(self.rate)
        if self.collect:
            self.labels[self.trial.drive.tick_ms] = float(self.trial.data.qvel[5])

    def features(self, target, tilt, gyro):
        return np.array(
            (
                self.rate,
                self.lookahead_s * self.acceleration,
                *(
                    self.rate - self.history[min(tap, len(self.history) - 1)]
                    for tap in TAPS
                ),
                0.5 * (target[0] - target[1]),
                tilt[0],
                gyro[0],
            )
        )

    def forecast(self, target, tilt, gyro):
        previous = super().forecast(target, tilt, gyro)
        features = self.features(target, tilt, gyro)
        if self.collect:
            self.samples.append((self.trial.drive.tick_ms, features))
        if self.blend:
            previous += self.blend * np.clip(self.residual @ features, -0.08, 0.08)
        return previous

    def corpus(self):
        features, answers = [], []
        for tick, sample in self.samples:
            if abs(sample[0]) <= 0.025 or tick + LABEL_TICKS[-1] not in self.labels:
                continue
            sign = np.copysign(1.0, sample[0])
            peak = sign * max(
                sign * self.labels[tick + offset] for offset in LABEL_TICKS
            )
            features.append(sample)
            answers.append(peak)
        return features, answers


def scenario(task, *, trace=None):
    case, blend, residual, collect, crosscheck = task
    original = ball_course.replay
    profile = json.loads(CHECKPOINT_PATH.read_bytes())
    config = dict(
        profile["configuration"],
        early_filter=profile["early_filter"],
        fast=profile["fast_profiles"]["fast-roll-yaw"],
        tuned=next(
            p for p in profile["tuned_candidates"] if p["name"] == "combined-center"
        ),
    )
    rng = np.random.default_rng(case["push_seed"])
    angle = rng.uniform(-np.pi, np.pi)
    pushes = [(8.0, 0.15, 0.17 * np.cos(angle), 0.17 * np.sin(angle))]
    if crosscheck:
        second = rng.uniform(-np.pi, np.pi)
        pushes.append((20.0, 0.16, 0.19 * np.cos(second), 0.19 * np.sin(second)))
    holder = []

    def make_guard(trial):
        guard = ForecastGuard(trial, residual, blend, collect)
        holder.append(guard)
        return guard

    def replay(course, checkpoint, **arguments):
        return original(
            course,
            dict(checkpoint, tire_segments=TREAD),
            **arguments,
            tilt=(0.44, -0.33),
            sphere_pushes=pushes,
        )

    ball_course.replay = replay
    try:
        report = run(
            profile["lateral_velocity"],
            profile["lateral_velocity_gain"],
            90.0,
            DT,
            case["noise_seed"],
            True,
            "fast-roll-yaw",
            config,
            0,
            route=Stationary(),
            hold_seconds=30.0,
            ball_properties=case["ball"],
            motor_scale=case["motor_scale"] if crosscheck else 1.0,
            learned_wheel_rate=True,
            wheel_rate_common_fraction=0.25,
            yaw_guard_factory=make_guard,
            encoder_recentering=True,
            trace=trace,
        )
    finally:
        ball_course.replay = original
    return dict(
        case=case["case"],
        blend=blend,
        report=report,
        corpus=holder[0].corpus() if collect else None,
    )


def fit(corpus):
    import jax
    import jax.numpy as jnp

    if jax.default_backend() not in ("rocm", "gpu", "cuda"):
        raise RuntimeError(f"GPU required for the fit, got {jax.devices()}")
    x, y = corpus
    x = jnp.asarray(x)
    prior = x[:, 0] + x[:, 1]
    normalizer = jnp.maximum(jnp.sqrt(jnp.mean(x**2, axis=0)), 0.005)
    a = x / normalizer
    correlation = a.T @ a / len(x)
    cross = a.T @ (jnp.asarray(y) - prior) / len(x)
    coefficients = jnp.linalg.solve(correlation + 0.15 * jnp.eye(a.shape[1]), cross)
    return np.asarray(coefficients / normalizer), list(map(str, jax.devices()))


def data(rows):
    x, y = [], []
    for row in rows:
        features, labels = row["corpus"]
        x.extend(features)
        y.extend(labels)
    return np.asarray(x), np.asarray(y)


def errors(rows, coefficients):
    x, y = data(rows)
    previous = x[:, 0] + x[:, 1]
    learned = previous + np.clip(x @ coefficients, -0.08, 0.08)
    return dict(
        samples=len(y),
        prior_rms_deg_s=float(np.rad2deg(np.sqrt(np.mean((previous - y) ** 2)))),
        learned_rms_deg_s=float(np.rad2deg(np.sqrt(np.mean((learned - y) ** 2)))),
    )


def summary(rows):
    reports = [r["report"] for r in rows]
    return dict(
        trials=len(rows),
        supported=sum(r["reason"] == "window_complete" for r in reports),
        quiet_stops=sum(r["terminal_quiet_s"] >= 2.0 for r in reports),
        median_terminal_quiet_s=median(r["terminal_quiet_s"] for r in reports),
        worst_heading_error_deg=max(abs(r["heading_deg"]) for r in reports),
        worst_stop_drift_m=max(r["stop_drift_m"] for r in reports),
        quiet_s_by_case={r["case"]: r["report"]["terminal_quiet_s"] for r in rows},
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=10)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    domain = json.loads(args.domain.read_bytes())
    context = multiprocessing.get_context("spawn")
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=context) as pool:
        training = list(
            pool.map(
                scenario, [(case, 0.0, None, True, True) for case in domain["training"]]
            )
        )
        holdout = list(
            pool.map(
                scenario, [(case, 0.0, None, True, False) for case in domain["holdout"]]
            )
        )
        residual, devices = fit(data(training))
        validation = {
            "training": errors(training, residual),
            "holdout": errors(holdout, residual),
        }
        print(json.dumps(dict(devices=devices, validation=validation)), flush=True)
        compared = list(
            pool.map(
                scenario,
                [
                    (case, blend, residual, False, True)
                    for case, blend in product(domain["training"], BLENDS[1:])
                ],
            )
        )
        scores = {
            str(b): summary([r for r in [*training, *compared] if r["blend"] == b])
            for b in BLENDS
        }
        selected = max(
            BLENDS,
            key=lambda b: tuple(
                scores[str(b)][k]
                for k in ("supported", "quiet_stops", "median_terminal_quiet_s")
            ),
        )
        # Retain the strongest non-baseline variant as a diagnostic even if training rejected it.
        challenger = max(
            BLENDS[1:],
            key=lambda b: tuple(
                scores[str(b)][k]
                for k in ("supported", "quiet_stops", "median_terminal_quiet_s")
            ),
        )
        print(
            json.dumps(dict(selected=selected, challenger=challenger, training=scores)),
            flush=True,
        )
        predicted = list(
            pool.map(
                scenario,
                [
                    (case, challenger, residual, False, False)
                    for case in domain["holdout"]
                ],
            )
        )
    result = dict(
        devices=devices,
        fit=validation,
        residual=residual.tolist(),
        selection_on_training=selected,
        challenger=challenger,
        training=scores,
        holdout={"baseline": summary(holdout), "challenger": summary(predicted)},
    )
    print(json.dumps(result["holdout"]), flush=True)
    (args.out / "yaw-forecast.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
