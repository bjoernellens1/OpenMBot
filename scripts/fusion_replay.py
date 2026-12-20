"""Reproduce the fixed/adaptive 6DoF comparison on seeded synthetic traces."""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass

import numpy as np

from openmbot.ground_eskf import GroundESKF, q_exp, q_mul, q_normalize, rot_from_q

DT = 0.02
G = 9.80665
STEPS = 800


@dataclass(frozen=True)
class Sample:
    gyro: np.ndarray | None
    distance: float | None
    contact: bool
    wheel_yaw: float | None
    body_down: np.ndarray | None


def make_trace(seed, scenario):
    """Generate body-frame sensor readings and independent scoring truth."""
    rng = np.random.default_rng(seed)
    q = np.array([1.0, 0.0, 0.0, 0.0])
    p = np.zeros(3)
    last_v = np.zeros(3)
    samples, truth_p, truth_q = [], [], []
    disturbed = scenario != "nominal"
    for i in range(STEPS):
        t = i * DT
        # The body forward direction climbs and descends while the robot turns.
        rate = np.array([0.04 * math.sin(t), 0.12 * math.cos(0.65 * t), 0.28 * math.sin(0.55 * t)])
        q = q_normalize(q_mul(q, q_exp(rate * DT)))
        rotation = rot_from_q(q)
        speed = 0.23 + 0.06 * math.sin(0.8 * t)
        lifted = disturbed and 410 <= i < 445
        gyro_lost = disturbed and 590 <= i < 605
        slip = disturbed and (180 <= i < 250 or 510 <= i < 560)
        if scenario == "stalled_wheels" and slip:
            speed *= 0.12
        if lifted or gyro_lost:
            speed = 0.0
        velocity = speed * rotation[:, 0]
        p = p + velocity * DT
        accel = (velocity - last_v) / DT if i else np.zeros(3)
        last_v = velocity

        gyro = rate + rng.normal(0.0, 0.003, 3)
        distance = (speed + (0.32 if slip else 0.0)) * DT + rng.normal(0.0, 0.00015)
        wheel_yaw = rate[2] + rng.normal(0.0, 0.012)
        if slip:
            wheel_yaw += 1.10 if i < 250 else -1.10

        body_down = rotation.T @ (np.array([0.0, 0.0, -1.0]) - accel / G)
        body_down += rng.normal(0.0, 0.006, 3)
        if disturbed and 310 <= i < 354:
            body_down += np.array([0.16, -0.035, -0.18])
        if not (i % 2 == 0) or (disturbed and (465 <= i < 485 or gyro_lost)):
            body_down = None

        samples.append(Sample(None if gyro_lost else gyro, None if lifted else distance,
                              not lifted, None if lifted else wheel_yaw, body_down))
        truth_p.append(p)
        truth_q.append(q)
    return samples, (np.array(truth_p), np.array(truth_q))


def score(samples, truth, adaptive):
    filt = GroundESKF(adaptive=adaptive)
    positions, rotations = [], []
    min_eigen = math.inf
    gravity_rejects = wheel_holds = 0
    for sample in samples:
        filt.predict(DT, sample.gyro, sample.distance, sample.contact, wheel_yaw_rate=sample.wheel_yaw)
        if sample.body_down is not None:
            gravity_rejects += not filt.observe_gravity(sample.body_down)
        wheel_holds += filt.wheel_confidence == 0.0
        min_eigen = min(min_eigen, float(np.linalg.eigvalsh(filt.P)[0]))
        positions.append(filt.p)
        rotations.append(filt.q)
    p, q = map(np.array, (positions, rotations))
    p_truth, q_truth = truth
    height = p[:, 2] - p_truth[:, 2]
    angle = 2.0 * np.arccos(np.clip(np.abs(np.sum(q * q_truth, axis=1)), 0.0, 1.0))
    return {
        "position_rmse_m": float(np.sqrt(np.mean(np.sum((p - p_truth) ** 2, axis=1)))),
        "height_rmse_m": float(np.sqrt(np.mean(height ** 2))),
        "rotation_rmse_deg": float(np.degrees(np.sqrt(np.mean(angle ** 2)))),
        "minimum_covariance_eigenvalue": min_eigen,
        "gravity_rejections": int(gravity_rejects),
        "wheel_holds": int(wheel_holds),
    }


def compare(seeds):
    results = []
    for seed in seeds:
        for scenario in ("nominal", "moving_slip", "stalled_wheels"):
            samples, truth = make_trace(seed, scenario)
            results.append({
                "seed": seed,
                "scenario": scenario,
                "fixed": score(samples, truth, False),
                "adaptive": score(samples, truth, True),
            })
    return results


def validate(results):
    for run in results:
        fixed, adaptive = run["fixed"], run["adaptive"]
        for metrics in (fixed, adaptive):
            if not all(math.isfinite(value) for value in metrics.values()):
                raise ValueError(f"non-finite replay metrics for seed {run['seed']}")
            if metrics["minimum_covariance_eigenvalue"] < -1e-10:
                raise ValueError(f"non-PSD covariance for seed {run['seed']}")
        if run["scenario"] == "nominal":
            limit = fixed["position_rmse_m"] + 0.015
        elif run["scenario"] == "moving_slip":
            # Rotation disagreement detects a loss of trust. It gives no
            # independent measure of how much forward motion remains.
            limit = fixed["position_rmse_m"] + 0.03
        else:
            limit = 0.8 * fixed["position_rmse_m"]
        if run["scenario"] != "nominal" and adaptive["wheel_holds"] <= fixed["wheel_holds"]:
            raise ValueError(f"missed the inconsistent encoders for seed {run['seed']}")
        if adaptive["position_rmse_m"] > limit:
            raise ValueError(f"position error outside the {run['scenario']} replay budget for seed {run['seed']}")
        if adaptive["rotation_rmse_deg"] > fixed["rotation_rmse_deg"] + 1.0:
            raise ValueError(f"orientation error outside the {run['scenario']} replay budget for seed {run['seed']}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=[12, 21, 37, 58, 91])
    parser.add_argument("--verify", action="store_true", help="Require the replay acceptance bounds")
    args = parser.parse_args(argv)
    results = compare(args.seeds)
    if args.verify:
        try:
            validate(results)
        except ValueError as error:
            parser.exit(1, f"{error}\n")
    print(json.dumps(results, sort_keys=True, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
