"""Score the fixed and adaptive OpenMBot ESKF on the same Gazebo trace."""

import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np

from openmbot.ground_eskf import GroundESKF
from openmbot.model.mbot2_spec import WHEEL_RADIUS_M, WHEEL_TRACK_M


def score(trace, adaptive):
    imu, wheels, truth = (sorted(trace[kind]) for kind in ("imu", "wheels", "truth"))
    src_t = np.array([t for t, _ in wheels])
    truth_t = np.array([t for t, _ in truth])
    truth_states = np.array([state for _, state in truth])
    start = trace["command"][0][0]
    mask = (max(start, src_t[0], truth_t[0]), min(src_t[-1], truth_t[-1]))
    imu = [(t, sample) for t, sample in imu if mask[0] <= t <= mask[1]]
    times = np.array([t for t, _ in imu])
    if len(times) < 2:
        raise ValueError("the trace needs overlapping IMU, wheel and chassis samples")
    angles = np.array([state for _, state in wheels])[:, :, 0]
    distance = WHEEL_RADIUS_M * np.column_stack([np.interp(times, src_t, side) for side in angles.T])
    reference = np.column_stack([np.interp(times, truth_t, component) for component in truth_states[:, :3].T])
    first_pose = truth_states[np.argmin(np.abs(truth_t - times[0]))]
    filter_ = GroundESKF(p0=reference[0], q0=first_pose[3:], adaptive=adaptive)
    distances, angles, trust = [], [], []
    for i, dt in enumerate(np.diff(times), start=1):
        if not 0 < dt <= 0.1:
            raise ValueError("IMU stamps must increase with no gap above 100 ms")
        accel, gyro = imu[i][1]
        left, right = distance[i] - distance[i - 1]
        mean = (left + right) * 0.5
        filter_.predict(dt, gyro, mean, wheel_yaw_rate=(right - left) / (dt * WHEEL_TRACK_M))
        filter_.observe_gravity(-np.asarray(accel) / 9.81)
        nearest = np.argmin(np.abs(truth_t - times[i]))
        cos_half_angle = np.clip(abs(np.dot(filter_.q, truth_states[nearest, 3:])), 0.0, 1.0)
        distances.append(np.linalg.norm(filter_.p - reference[i]))
        angles.append(np.degrees(2 * np.arccos(cos_half_angle)))
        trust.append(filter_.wheel_confidence)
    return {
        "samples": len(distances),
        "position_rms_m": round(float(np.sqrt(np.mean(np.square(distances)))), 4),
        "orientation_rms_deg": round(float(np.sqrt(np.mean(np.square(angles)))), 3),
        "minimum_wheel_confidence": round(min(trust), 3),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    args = parser.parse_args()
    trace = defaultdict(list)
    with args.trace.open() as stream:
        for line in stream:
            row = json.loads(line)
            trace[row["kind"]].append((row["t"], row["value"]))
    print(json.dumps({key: score(trace, adaptive=adaptive)
                      for key, adaptive in (("fixed", False), ("adaptive", True))}, indent=2))


if __name__ == "__main__":
    main()
