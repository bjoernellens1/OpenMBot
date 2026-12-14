"""Float64 planar EKF candidate evaluated against the frozen C5 recordings."""

import argparse
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
from statistics import median
from time import perf_counter_ns

import numpy as np

from openmbot.mapping import Calibration, Pose
from scripts.odometry_baselines import angle_error, calibrate, load_inputs, metrics, run


@dataclass(frozen=True)
class Estimate:
    time_us: int
    pose: Pose
    velocity_mps: float
    gyro_bias_rps: float
    covariance: tuple[tuple[float, ...], ...]
    wheel_age_us: int | None
    admitted_wheel_age_us: int | None
    gyro_age_us: int | None
    quality: str
    wheel_update: str


class PlanarEkf:
    """Track [x, y, yaw, forward velocity, gyro bias] in a local odom frame."""

    def __init__(self, calibration: Calibration):
        self.calibration = calibration
        self.state = np.zeros(5, dtype=np.float64)
        self.state[4] = calibration.gyro_bias_rps * calibration.gyro_scale
        self.covariance = np.diag([0.0025, 0.0025, 0.0025, 0.04, 0.0004])
        self.identity = np.eye(5)
        self.time_us: int | None = None
        self.gyro: float | None = None
        self.gyro_us: int | None = None
        self.wheels: tuple[int, float, float] | None = None
        self.admitted_wheel_us: int | None = None
        self.wheel_yaw_rate = 0.0
        self.gyro_integral = 0.0
        self.gyro_window_us = 0
        self.accepted = 0
        self.rejected = 0
        self.yaw_rejected = 0
        self.rebaselined = 0
        self.minimum_eigenvalue = float("inf")

    def _predict(self, interval_us):
        dt = interval_us * 1e-6
        gyro = self.gyro
        wheel_age = self.time_us - self.wheels[0] if self.wheels else math.inf
        rate = self.wheel_yaw_rate if wheel_age <= 120_000 else 0.0
        if gyro is not None:
            rate = gyro - self.state[4]
            self.gyro_integral += gyro * dt
            self.gyro_window_us += interval_us
        yaw_step = rate * dt
        heading = self.state[2] + yaw_step / 2
        sine, cosine = math.sin(heading), math.cos(heading)
        travel = self.state[3] * dt
        self.state[:3] += (travel * cosine, travel * sine, yaw_step)
        self.state[2] = angle_error(self.state[2], 0.0)

        jacobian = self.identity.copy()
        jacobian[0, 2], jacobian[1, 2] = -travel * sine, travel * cosine
        jacobian[0, 3], jacobian[1, 3] = dt * cosine, dt * sine
        if gyro is not None:
            jacobian[2, 4] = -dt
            jacobian[0, 4] = -jacobian[0, 2] * dt / 2
            jacobian[1, 4] = -jacobian[1, 2] * dt / 2
        yaw_noise = 0.0009 if gyro is not None else 0.04
        process_noise = np.diag([0.0001, 0.0001, yaw_noise, 0.22, 0.00004]) * dt
        self.covariance = jacobian @ self.covariance @ jacobian.T + process_noise

    def _correct(self, observed, jacobian, noise, gate):
        innovation = observed - jacobian @ self.state
        projected = jacobian @ self.covariance @ jacobian.T + noise
        cross_covariance = self.covariance @ jacobian.T
        solved = np.linalg.solve(projected, innovation)
        if innovation @ solved > gate:
            return False
        gain = np.linalg.solve(projected, cross_covariance.T).T
        self.state += gain @ innovation
        self.state[2] = angle_error(self.state[2], 0.0)
        remaining = self.identity - gain @ jacobian
        self.covariance = remaining @ self.covariance @ remaining.T + gain @ noise @ gain.T
        self.covariance = (self.covariance + self.covariance.T) / 2
        return True

    def _wheel_update(self, timestamp_us, left_rad, right_rad, noise_scale):
        previous, self.wheels = self.wheels, (timestamp_us, left_rad, right_rad)
        integrated, duration = self.gyro_integral, self.gyro_window_us
        self.gyro_integral = 0.0
        self.gyro_window_us = 0
        if previous is None:
            return "baseline"
        interval = timestamp_us - previous[0]
        if interval > 160_000:
            # An average over a substantial dropout cannot observe current speed.
            self.rebaselined += 1
            self.wheel_yaw_rate = 0.0
            return "gap"
        elapsed = interval * 1e-6
        calibration = self.calibration
        left_scale = calibration.left_encoder_scale * calibration.wheel_radius_m
        right_scale = calibration.right_encoder_scale * calibration.wheel_radius_m
        track = calibration.wheel_track_m
        left = (left_rad - previous[1]) * left_scale / elapsed
        right = (right_rad - previous[2]) * right_scale / elapsed
        speed, turn = (left + right) / 2, (right - left) / track
        have_gyro_interval = duration == interval

        # Differences of two quantized angles from each wheel contribute to
        # both speed and yaw. Transform their variances together.
        angle_delta_var = math.radians(1.0)**2 / 6.0
        left_var = angle_delta_var * (left_scale / elapsed)**2
        right_var = angle_delta_var * (right_scale / elapsed)**2
        speed_var = (left_var + right_var) / 4 + 0.000144
        speed_h = self.identity[[3]]
        if have_gyro_interval:
            bias_var = (left_var + right_var) / track**2 + 0.000225
            covariance = (left_var - right_var) / (2 * track)
            noise = np.array([[speed_var, covariance], [covariance, bias_var]]) * noise_scale
            observed = np.array([speed, integrated / elapsed - turn])
            if self._correct(observed, self.identity[[3, 4]], noise, gate=9.21):
                self.wheel_yaw_rate = turn
                self.accepted += 1
                self.admitted_wheel_us = timestamp_us
                return "joint"
            self.yaw_rejected += 1

        # A slip-driven yaw disagreement can coexist with a plausible speed.
        self.wheel_yaw_rate = 0.0
        if self._correct(np.array([speed]), speed_h, np.array([[speed_var * noise_scale]]), gate=6.63):
            if not have_gyro_interval:
                self.wheel_yaw_rate = turn
            self.accepted += 1
            self.admitted_wheel_us = timestamp_us
            return "speed"
        self.rejected += 1
        return "rejected"

    def update(self, time_us, left_rad, right_rad, yaw_rate_rps, *, wheel_noise_scale=1.0):
        if self.time_us is not None:
            if time_us <= self.time_us:
                raise ValueError("estimator timestamps must increase strictly")
            self._predict(time_us - self.time_us)
        self.time_us = time_us
        wheel_update = "none"
        if left_rad is not None and right_rad is not None:
            if not math.isfinite(wheel_noise_scale) or wheel_noise_scale < 1:
                raise ValueError("the wheel noise multiplier must be finite and at least one")
            wheel_update = self._wheel_update(time_us, left_rad, right_rad, wheel_noise_scale)
        self.gyro = yaw_rate_rps * self.calibration.gyro_scale if yaw_rate_rps is not None else None
        if yaw_rate_rps is not None:
            self.gyro_us = time_us
        if not (np.isfinite(self.state).all() and np.isfinite(self.covariance).all()
                and np.allclose(self.covariance, self.covariance.T, atol=1e-12, rtol=0)):
            raise ValueError("EKF produced a nonfinite state or an invalid covariance")
        minimum = float(np.linalg.eigvalsh(self.covariance)[0])
        if minimum < -1e-10:
            raise ValueError("EKF covariance is not positive semidefinite")
        self.minimum_eigenvalue = min(self.minimum_eigenvalue, minimum)
        wheel_age = time_us - self.wheels[0] if self.wheels else None
        gyro_age = time_us - self.gyro_us if self.gyro_us is not None else None
        admitted_age = time_us - self.admitted_wheel_us if self.admitted_wheel_us is not None else None
        wheels_fresh = admitted_age is not None and admitted_age <= 80_000
        gyro_fresh = gyro_age is not None and gyro_age <= 20_000
        quality = "fused" if wheels_fresh and gyro_fresh else "predicted" if wheels_fresh or gyro_fresh else "stale"
        return Estimate(time_us, Pose(*map(float, self.state[:3])), float(self.state[3]), float(self.state[4]),
                        tuple(tuple(map(float, row)) for row in self.covariance),
                        wheel_age, admitted_age, gyro_age, quality, wheel_update)


def evaluate(rows, calibration, reference=None, *, wheel_noise_scales=None):
    estimator = PlanarEkf(calibration)
    poses = []
    timing = []
    normalized_pose_error = []
    quality = dict.fromkeys(("fused", "predicted", "stale"), 0)
    for index, row in enumerate(rows):
        scale = 1.0 if wheel_noise_scales is None else wheel_noise_scales[index]
        start = perf_counter_ns()
        estimate = estimator.update(row.time_us, row.left_rad, row.right_rad, row.yaw_rate_rps,
                                    wheel_noise_scale=scale)
        timing.append((perf_counter_ns() - start) / 1000)
        if reference is not None:
            reference.append(asdict(estimate))
        poses.append(estimate.pose)
        quality[estimate.quality] += 1
        error = np.array([estimate.pose.x_m - row.truth.x_m, estimate.pose.y_m - row.truth.y_m,
                          angle_error(estimate.pose.yaw_rad, row.truth.yaw_rad)])
        pose_covariance = np.array(estimate.covariance)[:3, :3]
        normalized_pose_error.append(float(error @ np.linalg.solve(pose_covariance, error)))
    summary = metrics(rows, poses, sum(row.left_rad is not None for row in rows), sum(timing) * 1000)
    timing.sort()
    summary.update(
        accepted_wheel_updates=estimator.accepted,
        rejected_wheel_updates=estimator.rejected,
        rejected_joint_updates=estimator.yaw_rejected,
        wheel_rebaselines=estimator.rebaselined,
        quality_counts=quality,
        min_covariance_eigenvalue=estimator.minimum_eigenvalue,
        mean_pose_normalized_squared_error=sum(normalized_pose_error) / len(normalized_pose_error),
        final_gyro_bias_rps=float(estimator.state[4]),
        timing_us={f"p{p}": timing[math.ceil(p * len(timing) / 100) - 1] for p in (50, 95, 99)},
        maximum_update_us=timing[-1],
        persistent_numeric_array_bytes=estimator.state.nbytes + estimator.covariance.nbytes
            + estimator.identity.nbytes,
    )
    return summary


_ABS_POS = "absolute_position_rmse_m"
_REL_POS = "relative_position_rmse_m_at_1s"
_ABS_HEAD = "heading_rmse_rad"
_REL_HEAD = "relative_heading_rmse_rad_at_1s"


def accuracy_gate(name, reference, candidate):
    wheel, fused = reference["wheel_only"], reference["encoder_gyro_mapper"]
    if name in ("straight_and_stop", "turn_and_reverse"):
        margins = {_ABS_POS: 0.01, _REL_POS: 0.01, _ABS_HEAD: 0.03, _REL_HEAD: 0.03}
        return all(candidate[key] <= min(wheel[key], fused[key]) + margin
                   for key, margin in margins.items())
    if name == "loop_with_slip":
        improved = candidate[_ABS_POS] <= 0.8 * fused[_ABS_POS] or candidate[_ABS_HEAD] <= 0.8 * fused[_ABS_HEAD]
        return improved and candidate[_ABS_POS] <= fused[_ABS_POS] + 0.02 and candidate[_ABS_HEAD] <= fused[_ABS_HEAD] + 0.03
    return candidate[_ABS_POS] <= fused[_ABS_POS] + 0.015 and candidate[_ABS_HEAD] <= fused[_ABS_HEAD] + 0.05


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--traces", type=Path, required=True, help="frozen F0/F1 tuning and held-out traces")
    parser.add_argument("--save-reference", type=Path, help="save gated per-sample float64 output for O2")
    args = parser.parse_args()
    recordings = load_inputs(args.traces)
    calibration = calibrate(recordings["tuning"])
    report = run(recordings)
    report["numeric_precision"] = "float64"
    reference_samples = {}
    for name, reference in report["cases"].items():
        samples = reference_samples.setdefault(name, []) if args.save_reference else None
        candidate = evaluate(recordings[name], calibration, samples)
        candidate["frozen_accuracy_gate_passed"] = accuracy_gate(name, reference, candidate)
        reference["planar_ekf"] = candidate
    report["held_out_accuracy_gate_passed"] = all(
        case["planar_ekf"]["frozen_accuracy_gate_passed"] for case in report["cases"].values()
    )
    report["input_trace_sha256"] = hashlib.sha256(args.traces.read_bytes()).hexdigest()
    if args.save_reference and report["held_out_accuracy_gate_passed"]:
        with args.save_reference.open("x", encoding="utf-8") as file:
            json.dump({
                "format": "openmbot.planar_ekf_reference",
                "version": 1,
                "precision": "float64",
                "input_trace_sha256": report["input_trace_sha256"],
                "calibration": asdict(calibration),
                "cases": reference_samples,
            }, file, allow_nan=False)
            file.write("\n")
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report["held_out_accuracy_gate_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
