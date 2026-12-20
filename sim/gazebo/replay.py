"""Score OpenMBot ESKF profiles on the same Gazebo sensor trace."""

import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np

from openmbot.ground_eskf import GroundESKF, WheelFusionTuning
from openmbot.model.mbot2_spec import WHEEL_RADIUS_M, WHEEL_TRACK_M


GAZEBO_WHEEL_TUNING = WheelFusionTuning(
    yaw_agree=0.25, yaw_reject=1.70, yaw_recovery_s=0.08,
    longitudinal_agree=0.12, longitudinal_reject=0.34, longitudinal_horizon_s=0.44,
)


def score(trace, adaptive, wheel_tuning=None):
    if not trace.get("command") or any(len(trace.get(kind, ())) < 2 for kind in ("imu", "wheels", "truth")):
        raise ValueError("the trace needs a command and overlapping IMU, wheel and chassis samples")
    imu, wheels, truth = (sorted(trace[kind]) for kind in ("imu", "wheels", "truth"))
    src_t = np.array([t for t, _ in wheels])
    truth_t = np.array([t for t, _ in truth])
    truth_states = np.array([state for _, state in truth])
    start = max(trace["command"][0][0], truth_t[0])
    imu = [(t, sample) for t, sample in imu if start <= t <= truth_t[-1]]
    times = np.array([t for t, _ in imu])
    dt = np.diff(times)
    if len(times) < 2 or np.any(dt <= 0.0) or np.any(np.diff(src_t) <= 0.0):
        raise ValueError("the trace needs increasing sensor timestamps and overlapping streams")

    # Use the most recently completed encoder interval. Linear interpolation
    # here would let the estimator use future samples during a slip transient.
    angles = np.array([state for _, state in wheels])[:, :, 0]
    rates = WHEEL_RADIUS_M * np.diff(angles, axis=0) / np.diff(src_t)[:, None]
    received = np.searchsorted(src_t[1:], times, side="right") - 1
    index = np.maximum(0, received)
    fresh = (received >= 0) & (times - src_t[1:][index] <= 0.06)

    reference = np.column_stack([np.interp(times, truth_t, component) for component in truth_states[:, :3].T])
    right = np.clip(np.searchsorted(truth_t, times), 1, len(truth_t) - 1)
    closest = np.where(times - truth_t[right - 1] < truth_t[right] - times, right - 1, right)
    filter_ = GroundESKF(p0=reference[0], q0=truth_states[closest[0], 3:],
                         adaptive=adaptive, wheel_tuning=wheel_tuning)
    distances, angles, trust = [], [], []
    for i, elapsed in enumerate(dt, start=1):
        accel, gyro = imu[i][1]
        left, right = rates[index[i]]
        if elapsed > 0.035:
            # Missing IMU interval: hold translation and rotation for the gap.
            filter_.predict(elapsed, None, None)
        else:
            filter_.predict(elapsed, gyro, (left + right) * 0.5 * elapsed if fresh[i] else None,
                            wheel_yaw_rate=(right - left) / WHEEL_TRACK_M, specific_force=accel)
        filter_.observe_gravity(-np.asarray(accel) / 9.81)
        cos_half_angle = np.clip(abs(np.dot(filter_.q, truth_states[closest[i], 3:])), 0.0, 1.0)
        distances.append(np.linalg.norm(filter_.p - reference[i]))
        angles.append(np.degrees(2 * np.arccos(cos_half_angle)))
        if fresh[i]:
            trust.append(filter_.wheel_confidence)
    return {
        "samples": len(distances),
        "position_rms_m": round(float(np.sqrt(np.mean(np.square(distances)))), 4),
        "position_final_m": round(float(distances[-1]), 4),
        "orientation_rms_deg": round(float(np.sqrt(np.mean(np.square(angles)))), 3),
        "minimum_wheel_confidence": round(min(trust, default=0.0), 3),
    }


def read_segments(path):
    trace = defaultdict(list)
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            trace[row["kind"]].append((row["t"], row["value"]))
    if not trace["command"]:
        raise ValueError("the trace needs a command or initial stationary interval")
    markers = sorted(trace["segment"])
    if not markers:
        # Older bench traces started a new lane with a pose reset and no marker.
        # Detect a reset for segment scoring only and start again at the next command.
        truth = sorted(trace["truth"])
        for previous, current in zip(truth, truth[1:]):
            if np.linalg.norm(np.subtract(current[1][:3], previous[1][:3])) > 0.25:
                next_command = next((t for t, _ in trace["command"] if t >= current[0]), None)
                if next_command is not None:
                    markers.append((current[0], f"lane_{len(markers) + 2}"))
        if markers:
            markers.insert(0, (trace["command"][0][0], "lane_1"))
    if not markers:
        yield path.stem, trace
        return
    ends = [t for t, _ in markers[1:]] + [float("inf")]
    for (begin, name), end in zip(markers, ends):
        yield name, {kind: [(t, value) for t, value in rows if begin <= t < end]
                     for kind, rows in trace.items()}


def evaluate(path, tuning=GAZEBO_WHEEL_TUNING):
    return {name: {"fixed": score(trace, False),
                   "adaptive": score(trace, True),
                   "gazebo_tuned": score(trace, True, wheel_tuning=tuning)}
            for name, trace in read_segments(path)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--wheel-tuning", type=Path, help="override the Gazebo tuning with a JSON object")
    args = parser.parse_args()
    tuning = GAZEBO_WHEEL_TUNING
    if args.wheel_tuning:
        tuning = WheelFusionTuning(**json.loads(args.wheel_tuning.read_text()))
    results = evaluate(args.trace, tuning)
    print(json.dumps(next(iter(results.values())) if len(results) == 1 else results, indent=2))


if __name__ == "__main__":
    main()
