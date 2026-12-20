"""Fit the effective straight-drive response from real teleop debug captures."""

import argparse
import json
from pathlib import Path

import numpy as np

from openmbot.model.mbot2_spec import WHEEL_RADIUS_M

# WHEEL_DISTANCE encodes angle times the firmware nominal radius (docs/MAVLINK.md).
MAVLINK_WHEEL_RADIUS_M = 0.0325


def load_runs(path):
    commands, wheels = [], []
    with path.open() as stream:
        for line in stream:
            if '"tx_setpoint"' not in line and '"msg":"WHEEL_DISTANCE"' not in line:
                continue
            row = json.loads(line)
            if row["kind"] == "tx_setpoint":
                commands.append((row["t"], row["vx"], row["yaw_rate"]))
            elif row["kind"] == "rx" and row.get("msg") == "WHEEL_DISTANCE" and row["count"] == 2:
                wheels.append((row["t"], row["time_usec"] * 1e-6, *row["distance"][:2]))
    if len(commands) < 2 or len(wheels) < 2:
        return

    commands = np.asarray(commands)
    wheels = np.asarray(wheels)
    # Device time controls the velocity denominator. Receipt time aligns commands and
    # responses, so the fitted delay includes transport and the acquisition window.
    elapsed = np.diff(wheels[:, 1])
    valid = (elapsed >= 0.012) & (elapsed <= 0.25)
    valid &= (np.diff(wheels[:, 0]) >= 0) & (np.diff(wheels[:, 0]) <= 0.30)
    indices = np.flatnonzero(valid)
    stamps = (wheels[indices, 0] + wheels[indices + 1, 0]) * 0.5
    angular_speeds = np.diff(wheels[:, 2:], axis=0)[indices] / (elapsed[indices, None] * MAVLINK_WHEEL_RADIUS_M)
    wheel_speeds = angular_speeds * WHEEL_RADIUS_M
    # Break at long gaps in TX. An expired setpoint cannot be held indefinitely.
    outside = (np.abs(commands[:, 2]) > 0.20) | (np.abs(commands[:, 1]) > 0.18)
    breaks = (np.diff(commands[:, 0]) > 0.25) | (outside[:-1] != outside[1:])
    for segment in np.split(commands, np.flatnonzero(breaks) + 1):
        if segment[-1, 0] - segment[0, 0] < 0.9 or np.max(np.abs(segment[:, 1])) < 0.055:
            continue
        if np.max(np.abs(segment[:, 2])) > 0.20 or np.max(np.abs(segment[:, 1])) > 0.18:
            continue
        mask = (stamps >= segment[0, 0] - 0.3) & (stamps <= segment[-1, 0] + 0.30)
        t, v = stamps[mask], wheel_speeds[mask]
        if len(t) < 12 or np.max(np.abs(v)) > 1.1 or np.max(np.abs(v.mean(axis=1))) < 0.04:
            continue
        yield segment[:, :2], t, v.mean(axis=1)


def predict(run, delay, tau):
    commands, stamps, _ = run
    start = min(stamps[0], commands[0, 0]) - 0.12
    grid = np.arange(start, stamps[-1] + 0.011, 0.01)
    indices = np.searchsorted(commands[:, 0], grid - delay, side="right") - 1
    requested = commands[indices, 1]
    requested[indices < 0] = 0.0
    # Packet gap handling mirrors the selection limit above.
    requested[grid - delay > commands[-1, 0] + 0.25] = 0.0
    response = [0.0]
    alpha = float(-np.expm1(-0.01 / tau))
    previous = 0.0
    for velocity in requested[1:].tolist():
        previous += alpha * (velocity - previous)
        response.append(previous)
    return np.interp(stamps, grid, response)


def fit(runs):
    target = np.concatenate([run[2] for run in runs])
    best = None
    for delay in np.arange(0.0, 0.26, 0.02):
        for tau in np.arange(0.04, 0.42, 0.02):
            prediction = np.concatenate([predict(run, delay, tau) for run in runs])
            power = np.dot(prediction, prediction)
            if power <= 0.0:
                continue
            gain = np.clip(np.dot(prediction, target) / power, 0.75, 1.25)
            rmse = np.sqrt(np.mean((gain * prediction - target) ** 2))
            candidate = (float(rmse), float(delay), float(tau), float(gain))
            best = candidate if best is None else min(best, candidate)
    if best is None:
        raise ValueError("the tuning runs contain no usable command response")
    return best


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", type=Path, nargs="+", required=True)
    parser.add_argument("--holdout", type=Path, nargs="+", required=True)
    args = parser.parse_args()
    if {p.resolve() for p in args.train} & {p.resolve() for p in args.holdout}:
        parser.error("tuning and held-out captures must be distinct files")
    training = [run for path in args.train for run in load_runs(path)]
    held_out = [run for path in args.holdout for run in load_runs(path)]
    if not training or not held_out:
        parser.error("each group needs at least one usable straight-drive interval")
    error, delay, tau, gain = fit(training)
    measured = np.concatenate([run[2] for run in held_out])
    raw = np.concatenate([predict(run, 0.0, 0.04) for run in held_out])
    tuned = np.concatenate([predict(run, delay, tau) * gain for run in held_out])
    print(json.dumps({
        "training_runs": len(training), "holdout_runs": len(held_out),
        "training_samples": sum(len(run[2]) for run in training),
        "holdout_samples": len(measured),
        "delay_s": delay, "tau_s": tau, "gain": gain, "train_rmse_m_s": error,
        "holdout_untuned_rmse_m_s": float(np.sqrt(np.mean((raw - measured) ** 2))),
        "holdout_tuned_rmse_m_s": float(np.sqrt(np.mean((tuned - measured) ** 2))),
    }, indent=2))


if __name__ == "__main__":
    main()
