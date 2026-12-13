"""Evaluate accelerometer cues on separate tuning and held-out simulator traces."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import random

from scripts.odometry_baselines import _HELD_OUT, _STEP_US, angle_error, calibrate, load_inputs
from scripts.planar_ekf import evaluate


_GRAVITY = 9.80665
_CUES = ("stationary", "tilt", "impact", "slip")

# These intervals belong to the sensor fixture. The detector sees only its measurements.
_EXPOSURES = {
    "tuning": (712, (0.50, 0.84), (6.51, 6.55)),
    "straight_and_stop": (73011, (1.72, 2.18), (5.20, 5.24)),
    "turn_and_reverse": (73012, (2.59, 2.94), (6.62, 6.66)),
    "loop_with_slip": (73013, (14.20, 14.56), (19.16, 19.20)),
    "dropout_and_resume": (73014, (2.67, 3.08), (7.89, 7.94)),
}


@dataclass(frozen=True)
class InertialFrame:
    forward: float
    lateral: float
    up: float
    truth_cues: tuple[str, ...]


def slip_windows(name):
    if name not in _HELD_OUT:
        return []
    windows = []
    first_us = 0
    for segment in _HELD_OUT[name][1]:
        last_us = first_us + segment.ticks * _STEP_US
        if segment.fault == "left_spin":
            windows.append((first_us, last_us))
        first_us = last_us
    return windows


def synthesize_accelerometer(rows, exposure, slip_intervals):
    seed, tilt_interval, impact_interval = exposure
    rng = random.Random(seed)
    previous_pose = rows[0].truth
    previous_local_v = (0.0, 0.0)
    previous_us = rows[0].time_us
    stationary_since = previous_us
    frames = []
    for row in rows:
        seconds = row.time_us / 1e6
        stationary = True
        forward_accel = lateral_accel = 0.0
        if row.time_us > previous_us:
            dt = (row.time_us - previous_us) * 1e-6
            dx, dy = row.truth.x_m - previous_pose.x_m, row.truth.y_m - previous_pose.y_m
            yaw_delta = angle_error(row.truth.yaw_rad, previous_pose.yaw_rad)
            yaw = previous_pose.yaw_rad + yaw_delta / 2
            c, s = math.cos(yaw), math.sin(yaw)
            local_v = ((c * dx + s * dy) / dt, (-s * dx + c * dy) / dt)
            forward_accel = (local_v[0] - previous_local_v[0]) / dt - yaw_delta * local_v[1] / dt
            lateral_accel = (local_v[1] - previous_local_v[1]) / dt + yaw_delta * local_v[0] / dt
            stationary = math.hypot(*local_v) < 0.01 and abs(yaw_delta / dt) < 0.02
            previous_local_v = local_v
        previous_pose = row.truth
        previous_us = row.time_us
        if not stationary:
            stationary_since = row.time_us

        tilted = tilt_interval[0] <= seconds < tilt_interval[1]
        impact = impact_interval[0] <= seconds < impact_interval[1]
        slipping = any(first < row.time_us <= last for first, last in slip_intervals)
        roll = math.radians(19) if tilted else 0.0
        sampled = (
            forward_accel + rng.gauss(0, 0.024),
            lateral_accel + _GRAVITY * math.sin(roll) + rng.gauss(0, 0.024),
            _GRAVITY * math.cos(roll) + (4.4 if impact else 0.0) + rng.gauss(0, 0.024),
        )
        conditions = (stationary and row.time_us - stationary_since >= 150_000,
                      tilted, impact, slipping)
        frames.append(InertialFrame(*sampled, tuple(label for label, yes in zip(_CUES, conditions) if yes)))
    return frames


class CueDetector:
    """Evaluate body-frame gravity and acceleration alongside fresh wheel deltas."""

    def __init__(self, calibration):
        self.calibration = calibration
        self.wheels = None
        self.wheel_velocity = None
        self.stationary_since = None
        self.impact_until_us = 0

    def detect(self, row, sample, bias):
        calibration = self.calibration
        now = row.time_us
        wheel_acceleration = None
        wheel_turn = None
        if row.left_rad is not None and row.right_rad is not None:
            current = (now, row.left_rad, row.right_rad)
            if self.wheels is not None:
                last_us, left, right = self.wheels
                dt = (now - last_us) * 1e-6
                if dt <= 0.080:
                    vl = (row.left_rad - left) * calibration.left_encoder_scale * calibration.wheel_radius_m / dt
                    vr = (row.right_rad - right) * calibration.right_encoder_scale * calibration.wheel_radius_m / dt
                    velocity = (vl + vr) / 2
                    wheel_turn = (vr - vl) / calibration.wheel_track_m
                    if self.wheel_velocity is not None:
                        wheel_acceleration = (velocity - self.wheel_velocity[1]) / dt
                    self.wheel_velocity = (now, velocity, wheel_turn)
                else:
                    self.wheel_velocity = None
            self.wheels = current

        corrected_gyro = None if row.yaw_rate_rps is None else row.yaw_rate_rps - bias
        impact = sample.up - _GRAVITY > 2.8
        if impact:
            self.impact_until_us = now + 120_000
        # The vertical component tests gravity before a horizontal force can look like tilt.
        tilted = (not impact and sample.up < _GRAVITY * math.cos(math.radians(12))
                  and math.hypot(sample.forward, sample.lateral) > 1.7)
        speed = self.wheel_velocity
        stationary = (
            speed is not None and now - speed[0] <= 65_000 and abs(speed[1]) < 0.012 and abs(speed[2]) < 0.10
            and corrected_gyro is not None and abs(corrected_gyro) < 0.050
            and math.hypot(sample.forward, sample.lateral, sample.up - _GRAVITY) < 0.16
        )
        if not stationary:
            self.stationary_since = None
        elif self.stationary_since is None:
            self.stationary_since = now
        settled = self.stationary_since is not None and now - self.stationary_since >= 150_000
        slip = (
            not tilted and now >= self.impact_until_us and wheel_acceleration is not None
            and wheel_turn is not None and corrected_gyro is not None
            and abs(wheel_turn - corrected_gyro) > 0.18
            and abs(wheel_acceleration - sample.forward) > 0.22
        )
        flags = tuple(label for label, yes in zip(_CUES, (settled, tilted, impact, slip)) if yes)
        return flags, tilted or now < self.impact_until_us


def assess(name, rows, calibration):
    frames = synthesize_accelerometer(rows, _EXPOSURES[name], slip_windows(name))
    detector = CueDetector(calibration)
    tally = {name: {"hits": 0, "false_positives": 0, "misses": 0} for name in _CUES}
    all_scales, impact_tilt_scales = [], []
    for row, frame in zip(rows, frames):
        flags, disturbed = detector.detect(row, frame, calibration.gyro_bias_rps)
        all_scales.append(8.0 if disturbed or "slip" in flags else 1.0)
        impact_tilt_scales.append(8.0 if disturbed else 1.0)
        for name in _CUES:
            if name in flags:
                tally[name]["hits" if name in frame.truth_cues else "false_positives"] += 1
            elif name in frame.truth_cues:
                tally[name]["misses"] += 1
    return tally, all_scales, impact_tilt_scales


def summarize_counts(counts):
    hits, extra, misses = (counts[key] for key in ("hits", "false_positives", "misses"))
    return {**counts, "precision": hits / (hits + extra) if hits + extra else None,
            "recall": hits / (hits + misses) if hits + misses else None}


def run(recordings):
    calibration = calibrate(recordings["tuning"])
    tuning, _, _ = assess("tuning", recordings["tuning"], calibration)
    combined = {cue: dict.fromkeys(tuning[cue], 0) for cue in _CUES}
    cases = {}
    for name, rows in recordings.items():
        if name == "tuning":
            continue
        counts, scales, impact_tilt = assess(name, rows, calibration)
        for cue in _CUES:
            for outcome, count in counts[cue].items():
                combined[cue][outcome] += count
        cases[name] = {
            "detector": {cue: summarize_counts(counts[cue]) for cue in _CUES},
            "inflated_wheel_updates": sum(scale > 1 and row.left_rad is not None for row, scale in zip(rows, scales)),
            "frozen_ekf": evaluate(rows, calibration),
            "cue_ekf": evaluate(rows, calibration, wheel_noise_scales=scales),
            "tilt_impact_only_ekf": evaluate(rows, calibration, wheel_noise_scales=impact_tilt),
        }
    aggregate = {cue: summarize_counts(combined[cue]) for cue in _CUES}
    metric = "absolute_position_rmse_m"
    slip = cases["loop_with_slip"]
    def passes(candidate, cues):
        improves = slip[candidate][metric] < 0.9 * slip["frozen_ekf"][metric]
        preserves = all(case[candidate][metric] <= case["frozen_ekf"][metric] + 0.005
                        for name, case in cases.items() if name != "loop_with_slip")
        reliable = all((aggregate[name]["precision"] or 0) >= 0.90 for name in cues)
        return improves and preserves and reliable

    return {
        "tuning": {cue: summarize_counts(tuning[cue]) for cue in _CUES},
        "held_out_detector": aggregate,
        "cases": cases,
        "simulation_promotion_gate_passed": {
            "all_cues": passes("cue_ekf", ("tilt", "impact", "slip")),
            "tilt_impact_only": passes("tilt_impact_only_ekf", ("tilt", "impact")),
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--traces", required=True, type=Path)
    args = parser.parse_args()
    print(json.dumps(run(load_inputs(args.traces)), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
