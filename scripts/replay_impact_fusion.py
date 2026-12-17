"""Compare the offline 6DoF estimator with and without contact-derived wheel holds."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np

from replay_impacts import TRIALS, capture_rows, update_detector

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from openmbot.ground_eskf import GroundESKF  # noqa: E402
from openmbot.impact import ImpactDetector, WHEEL_FRESH  # noqa: E402


def compare_capture(rows, accel_scale):
    nominal = GroundESKF(adaptive=True)
    gated = GroundESKF(adaptive=True)
    detector = ImpactDetector(accel_scale)
    hold_s = held_encoder_travel_m = 0.0
    holds = 0
    first_detection_us = None
    pre_hold_position_delta_m = 0.0
    previous = None
    for row in rows:
        t_us = int(row["t_us"])
        if previous is not None:
            previous_us = int(previous["t_us"])
            dt = (t_us - previous_us) * 1e-6
            if dt <= 0.0:
                continue
            if dt <= 0.25:
                gyro = np.deg2rad(row["g"].astype(float) / 65.5)
                fresh = int(previous["flags"]) & WHEEL_FRESH
                distance = float(previous["wheel_v"]) * 1e-3 * dt if fresh else None
                yaw_rate = float(previous["wheel_w"]) * 1e-3 if fresh else None
                # Use only decisions available at the start of this interval.
                trusted = detector.wheel_trusted(previous_us)
                nominal.predict(dt, gyro, distance, wheel_yaw_rate=yaw_rate)
                gated.predict(dt, gyro, distance if trusted else None,
                              wheel_yaw_rate=yaw_rate if trusted else None)
                if first_detection_us is None:
                    pre_hold_position_delta_m = max(pre_hold_position_delta_m,
                                                    float(np.linalg.norm(nominal.p - gated.p)))
                if not trusted and distance is not None:
                    hold_s += dt
                    held_encoder_travel_m += abs(distance)
        event = update_detector(detector, row)
        if event is not None and event.wheel_hold_until_us is not None:
            holds += 1
            if first_detection_us is None:
                first_detection_us = event.detected_us
        previous = row
    return {
        "holds": holds,
        "duration_s_on_fresh_wheels": hold_s,
        "withheld_raw_encoder_travel_m": held_encoder_travel_m,
        "pre_detection_position_delta_m": pre_hold_position_delta_m,
        "final_position_delta_m": float(np.linalg.norm(nominal.p - gated.p)),
        "final_quaternion_equal": np.array_equal(nominal.q, gated.q),
        "nominal_position_variance_m2": float(np.trace(nominal.P[:3, :3])),
        "gated_position_variance_m2": float(np.trace(gated.P[:3, :3])),
        "gated_min_covariance_eigenvalue": float(np.min(np.linalg.eigvalsh(gated.P))),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recordings", type=Path, required=True)
    args = parser.parse_args()
    report = {}
    ok = True
    for name, (label, scale) in TRIALS.items():
        result = compare_capture(capture_rows(args.recordings / (name + ".npz")), scale)
        report[name] = {"label": label, **result}
        ok &= (result["final_quaternion_equal"] and result["gated_min_covariance_eigenvalue"] > 0
               and result["pre_detection_position_delta_m"] == 0.0)
        if label == "contact":
            ok &= (result["holds"] == 1 and
                   result["gated_position_variance_m2"] > result["nominal_position_variance_m2"])
        elif label == "clear":
            ok &= result["holds"] == 0 and result["final_position_delta_m"] == 0.0
    print(json.dumps(report, indent=2))
    return not ok


if __name__ == "__main__":
    raise SystemExit(main())
