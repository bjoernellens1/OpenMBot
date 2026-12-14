"""Screen the fixed-size C float32 kernel against frozen F2 estimates."""

import argparse
import ctypes as c
from dataclasses import asdict, replace
import hashlib
import json
import math
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from time import perf_counter_ns

import numpy as np

from openmbot.mapping import Calibration
from scripts.odometry_baselines import angle_error, load_inputs
from scripts.planar_ekf import PlanarEkf


_KERNEL = Path(__file__).resolve().parents[1] / "firmware/feasibility/planar_ekf"
_UNAVAILABLE = 2**64 - 1
_WHEEL_DECISIONS = ("none", "baseline", "gap", "joint", "speed", "rejected")
_AGE_FIELDS = ("wheel_age_us", "admitted_wheel_age_us", "gyro_age_us")
_STATE = ("x_m", "y_m", "yaw_rad", "velocity_mps", "gyro_bias_rps")
_LIMITS = {"position_m": 0.001, "heading_rad": 0.001, "velocity_mps": 0.001}


class CCalibration(c.Structure):
    _fields_ = [(name, c.c_float) for name in (
        "left_metres_per_degree", "right_metres_per_degree", "track_m", "gyro_scale", "initial_bias_rps",
    )]


class CSample(c.Structure):
    _fields_ = [
        ("time_us", c.c_uint64), ("left_deg", c.c_int32), ("right_deg", c.c_int32),
        ("gyro_urad_s", c.c_int32), ("available", c.c_uint32),
    ]


class COutput(c.Structure):
    _fields_ = [("state", c.c_float * 5), ("covariance", (c.c_float * 5) * 5)]
    _fields_ += [(name, c.c_uint64) for name in _AGE_FIELDS] + [("wheel_update", c.c_uint32)]


def build_kernel(compiler, workspace):
    shim = workspace / "size.c"
    shim.write_text('#include "planar_ekf.h"\nsize_t ekf_bytes(void) { return sizeof(planar_ekf_t); }\n')
    module = workspace / "planar_ekf.so"
    subprocess.run(
        [compiler, "-std=c11", "-O2", "-fPIC", "-shared", "-Wall", "-Wextra", "-Werror",
         "-ffp-contract=off", "-I", str(_KERNEL), str(_KERNEL / "planar_ekf.c"), str(shim),
         "-lm", "-o", str(module)],
        check=True,
    )
    kernel = c.CDLL(str(module))
    kernel.ekf_bytes.argtypes = []
    kernel.ekf_bytes.restype = c.c_size_t
    kernel.planar_ekf_init.argtypes = [c.c_void_p, c.POINTER(CCalibration)]
    kernel.planar_ekf_init.restype = None
    kernel.planar_ekf_update.argtypes = [c.c_void_p, c.POINTER(CSample), c.POINTER(COutput)]
    kernel.planar_ekf_update.restype = c.c_bool
    return kernel


def encode(row):
    wheels = row.left_rad is not None and row.right_rad is not None
    gyro = row.yaw_rate_rps is not None
    left = round(math.degrees(row.left_rad)) if wheels else 0
    right = round(math.degrees(row.right_rad)) if wheels else 0
    if wheels and (abs(math.radians(left) - row.left_rad) > 1e-10
                   or abs(math.radians(right) - row.right_rad) > 1e-10):
        raise ValueError("the witness requires whole-degree encoder inputs")
    rate = round(row.yaw_rate_rps * 1_000_000) if gyro else 0
    if not all(-2**31 <= value < 2**31 for value in (left, right, rate)):
        raise ValueError("sample exceeds the kernel's signed input range")
    return CSample(row.time_us, left, right, rate, int(wheels) | (int(gyro) << 1))


def initialized_state(kernel, calibration):
    state_bytes = kernel.ekf_bytes()
    state = (c.c_uint64 * ((state_bytes + 7) // 8))()
    configured = CCalibration(
        calibration.wheel_radius_m * calibration.left_encoder_scale * math.pi / 180,
        calibration.wheel_radius_m * calibration.right_encoder_scale * math.pi / 180,
        calibration.wheel_track_m, calibration.gyro_scale,
        calibration.gyro_bias_rps * calibration.gyro_scale,
    )
    kernel.planar_ekf_init(state, c.byref(configured))
    return state


def compare(kernel, rows, expected_rows, calibration, *, encode_sample=encode):
    step = kernel.planar_ekf_update
    state = initialized_state(kernel, calibration)
    actual = COutput()
    output_arg = c.byref(actual)
    samples = disagreements = covariance_failures = 0
    min_eigenvalue = math.inf
    maxima = dict.fromkeys((*_LIMITS, "gyro_bias_rps", "covariance_diagonal_limit_fraction"), 0.0)
    timing_ns = []
    for row, expected in zip(rows, expected_rows, strict=True):
        if expected["time_us"] != row.time_us:
            raise ValueError("reference time differs from the original observations")
        input_arg = c.byref(encode_sample(row))
        start = perf_counter_ns()
        updated = step(state, input_arg, output_arg)
        timing_ns.append(perf_counter_ns() - start)
        if not updated:
            raise ValueError(f"kernel rejected sample {samples}")
        samples += 1

        wanted = tuple(expected["pose"][key] for key in _STATE[:3]) + tuple(expected[key] for key in _STATE[3:])
        errors = {
            "position_m": math.hypot(actual.state[0] - wanted[0], actual.state[1] - wanted[1]),
            "heading_rad": abs(angle_error(actual.state[2], wanted[2])),
            "velocity_mps": abs(actual.state[3] - wanted[3]),
            "gyro_bias_rps": abs(actual.state[4] - wanted[4]),
        }
        age_match = all(getattr(actual, key) == (_UNAVAILABLE if expected[key] is None else expected[key])
                        for key in _AGE_FIELDS)
        disagreements += not age_match or _WHEEL_DECISIONS[actual.wheel_update] != expected["wheel_update"]
        covariance = np.array(actual.covariance, dtype=np.float64)
        diagonal = np.diag(expected["covariance"])
        ratio = np.abs(np.diag(covariance) - diagonal) / (np.abs(diagonal) * 0.01 + 1e-8)
        errors["covariance_diagonal_limit_fraction"] = float(max(ratio))
        symmetric = np.array_equal(covariance, covariance.T)
        lowest = float(np.linalg.eigvalsh(covariance)[0])
        min_eigenvalue = min(min_eigenvalue, lowest)
        covariance_failures += not symmetric or lowest < -1e-10
        for key, error in errors.items():
            maxima[key] = max(maxima[key], error)

    if not samples or step(state, input_arg, output_arg):
        raise ValueError("kernel must reject a duplicate sample timestamp")
    timing_ns.sort()
    passed = (not disagreements and not covariance_failures
              and maxima["covariance_diagonal_limit_fraction"] <= 1
              and all(maxima[key] <= limit for key, limit in _LIMITS.items()))
    return {
        "samples": samples,
        "maximum_errors": maxima,
        "decision_disagreements": disagreements,
        "covariance_failures": covariance_failures,
        "minimum_covariance_eigenvalue": min_eigenvalue,
        "kernel_state_bytes": kernel.ekf_bytes(),
        "host_call_us": {f"p{p}": timing_ns[math.ceil(p * samples / 100) - 1] / 1000
                         for p in (50, 95, 99, 100)},
        "equivalence_passed": passed,
    }


def rejected_wheel_prediction(kernel):
    calibration = Calibration()
    report = {}
    for name, with_gyro, left, right, decision in (
        ("wheel_outlier", False, 0, 2000, "rejected"),
        ("joint_rejection_then_gyro_loss", True, -80, 80, "speed"),
    ):
        state = initialized_state(kernel, calibration)
        reference = PlanarEkf(calibration)
        actual = COutput()
        cases = (
            CSample(0, 0, 0, 0, 3 if with_gyro else 1),
            CSample(40000, 0, 0, 0, 3 if with_gyro else 1),
            CSample(80000, left, right, 0, 1),
            CSample(120000, 0, 0, 0, 0),
            CSample(160000, left - 8, right + 8, 0, 1),
            CSample(200000, 0, 0, 0, 0),
        )
        c_yaw, f64_yaw, decisions = [], [], []
        for sample in cases:
            if not kernel.planar_ekf_update(state, c.byref(sample), c.byref(actual)):
                raise ValueError(f"kernel did not produce an estimate for {name}")
            estimate = reference.update(sample.time_us,
                                        math.radians(sample.left_deg) if sample.available & 1 else None,
                                        math.radians(sample.right_deg) if sample.available & 1 else None,
                                        0.0 if sample.available & 2 else None)
            c_yaw.append(actual.state[2])
            f64_yaw.append(estimate.pose.yaw_rad)
            decisions.append((_WHEEL_DECISIONS[actual.wheel_update], estimate.wheel_update))
        held = [angle_error(yaw[3], yaw[2]) for yaw in (c_yaw, f64_yaw)]
        recovered = [angle_error(yaw[5], yaw[4]) for yaw in (c_yaw, f64_yaw)]
        report[name] = {"wheel_decisions": decisions[2], "recovery_decisions": decisions[4],
                        "yaw_change_after_rejection_rad": held, "yaw_change_after_recovery_rad": recovered,
                        "passed": (decisions[2] == (decision, decision) and decisions[4] == ("speed", "speed")
                                   and all(abs(change) <= 1e-6 for change in held)
                                   and all(change > 0.01 for change in recovered))}
    return report


def rollover_sample(row):
    sample = encode(row)
    if sample.available & 1:
        # Both wheels on the frozen turn-and-reverse trace pass 200 degrees
        # in both directions. Move that crossing to the signed wire boundary.
        midpoint = 1 << 31
        offset = midpoint - 1 - 200
        sample.left_deg = (sample.left_deg + offset + midpoint) % (2 * midpoint) - midpoint
        sample.right_deg = (sample.right_deg + offset + midpoint) % (2 * midpoint) - midpoint
    return sample


def rollover_crossings(rows):
    left, right = [], []
    for row in rows:
        sample = rollover_sample(row)
        if sample.available & 1:
            left.append(sample.left_deg)
            right.append(sample.right_deg)

    report = {}
    for side, angles in (("left", left), ("right", right)):
        deltas = [end - start for start, end in zip(angles, angles[1:])]
        report[side] = {"forward": sum(delta < -(1 << 31) for delta in deltas),
                        "reverse": sum(delta > (1 << 31) for delta in deltas)}
    if not all(report[side][direction] for side in report for direction in ("forward", "reverse")):
        raise ValueError("rollover replay must cross the signed boundary in both directions on both wheels")
    return report


def continuous_loop(rows, repeats):
    offset_us = 2**54
    step_us = rows[1].time_us - rows[0].time_us
    last_wheels = next(row for row in reversed(rows) if row.left_rad is not None)
    left_ticks, right_ticks = (round(math.degrees(angle)) for angle in (last_wheels.left_rad, last_wheels.right_rad))
    for repeat in range(repeats):
        for row in rows:
            left = (None if row.left_rad is None else
                    math.radians(repeat * left_ticks + round(math.degrees(row.left_rad))))
            right = (None if row.right_rad is None else
                     math.radians(repeat * right_ticks + round(math.degrees(row.right_rad))))
            yield replace(row, time_us=offset_us + row.time_us, left_rad=left, right_rad=right)
        offset_us += rows[-1].time_us + step_us


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--traces", required=True, type=Path)
    parser.add_argument("--reference", required=True, type=Path)
    parser.add_argument("--cc", default="cc")
    args = parser.parse_args()
    rows = load_inputs(args.traces)
    reference_bytes = args.reference.read_bytes()
    reference = json.loads(reference_bytes)
    input_digest = hashlib.sha256(args.traces.read_bytes()).hexdigest()
    if (reference.get("format"), reference.get("version"), reference.get("precision"),
            reference.get("input_trace_sha256")) != ("openmbot.planar_ekf_reference", 1, "float64", input_digest):
        raise ValueError("use the frozen float64 reference matching the original traces")
    if reference["cases"].keys() != rows.keys() - {"tuning"}:
        raise ValueError("reference must include all four held-out trajectories")

    calibration = Calibration(**reference["calibration"])
    with TemporaryDirectory(prefix="mbot-f32-") as work:
        kernel = build_kernel(args.cc, Path(work))
        reports = {name: compare(kernel, rows[name], expected, calibration)
                   for name, expected in reference["cases"].items()}
        turns = rows["turn_and_reverse"]
        crossings = rollover_crossings(turns)
        rollover = compare(kernel, turns, reference["cases"]["turn_and_reverse"], calibration,
                           encode_sample=rollover_sample)
        rollover["signed_crossings"] = crossings
        rejection = rejected_wheel_prediction(kernel)
        long_rows = list(continuous_loop(rows["loop_with_slip"], 32))
        f64 = PlanarEkf(calibration)
        long_reference = (asdict(f64.update(row.time_us, row.left_rad, row.right_rad, row.yaw_rate_rps))
                          for row in long_rows)
        long_report = compare(kernel, long_rows, long_reference, calibration)
    long_report["simulated_duration_s"] = (long_rows[-1].time_us - long_rows[0].time_us) / 1e6
    long_report["initial_tick_us"] = long_rows[0].time_us
    frozen_passed = all(report["equivalence_passed"] for report in reports.values())
    passed = (frozen_passed and rollover["equivalence_passed"] and long_report["equivalence_passed"]
              and all(case["passed"] for case in rejection.values()))
    print(json.dumps({
        "trace_sha256": input_digest,
        "reference_sha256": hashlib.sha256(reference_bytes).hexdigest(),
        "held_out_trajectories": reports,
        "signed_encoder_rollover": rollover,
        "rejected_wheel_prediction": rejection,
        "continuous_loop_stress": long_report,
        "frozen_equivalence_passed": frozen_passed,
        "passed": passed,
    }, indent=2, allow_nan=False))
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
