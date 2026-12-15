"""Measure motor-target, encoder and IMU acceleration agreement in Gazebo traces."""

import argparse
import json
from pathlib import Path

import numpy as np

from openmbot.model.mbot2_spec import WHEEL_RADIUS_M
from sim.gazebo.replay import read_segments


STEP_S = 0.02
MAX_LAG_STEPS = 6


def correlation(first, second):
    if min(np.std(first), np.std(second)) < 1e-8:
        return None
    return float(np.corrcoef(first, second)[0, 1])


def match_lag(reference, response):
    # Keep the reference window the same for every lag so features near either
    # edge of the recording cannot bias the comparison.
    end = len(reference) - MAX_LAG_STEPS
    candidates = []
    for steps in range(MAX_LAG_STEPS + 1):
        r = correlation(reference[:end], response[steps:end + steps])
        if r is not None:
            candidates.append((r, -steps))
    if not candidates:
        return None
    coefficient, negative_steps = max(candidates)
    return {"r": round(coefficient, 3), "response_lag_ms": round(-negative_steps * STEP_S * 1000)}


def launch_signals(trace):
    commands = [(t, v) for t, v in sorted(trace["command"]) if v is not None]
    index, (start, command) = next((i, (t, v)) for i, (t, v) in enumerate(commands)
                                   if abs(v[0]) >= 0.08 and abs(v[1]) < 0.1)
    end = min(start + 1.0, commands[index + 1][0] if index + 1 < len(commands) else float("inf"))
    direction = np.sign(command[0])
    streams = {kind: sorted(trace[kind], key=lambda sample: sample[0])
               for kind in ("motor_left", "motor_right", "wheels", "imu", "truth")}
    start = max(start - 0.04, *(rows[0][0] for rows in streams.values()))
    end = min(end, *(rows[-1][0] for rows in streams.values()))
    times = np.arange(start, end, STEP_S)
    if len(times) < 20:
        raise ValueError("the launch needs at least 0.4 seconds of overlapping samples")

    def resample(kind, column):
        return np.interp(times, [t for t, _ in streams[kind]], column)

    def smooth(signal):
        return np.convolve(signal, np.ones(5) / 5.0, mode="valid")

    target = np.mean([resample(kind, [v[0] for _, v in streams[kind]])
                      for kind in ("motor_left", "motor_right")], axis=0)
    wheel = resample("wheels", [0.5 * (v[0][1] + v[1][1]) for _, v in streams["wheels"]])
    # FLU body +X projection of gravity, using truth attitude for offline
    # analysis only. The live controller estimates pitch from IMU samples.
    gravity_x = [2.0 * 9.81 * (w * y - x * z)
                 for _, (_, _, _, w, x, y, z) in streams["truth"]]
    body = resample("imu", [v[0][0] for _, v in streams["imu"]]) + resample("truth", gravity_x)
    return (times[2:-2],
            smooth(direction * WHEEL_RADIUS_M * np.gradient(target, STEP_S)),
            smooth(direction * WHEEL_RADIUS_M * np.gradient(wheel, STEP_S)),
            smooth(direction * body))


def analyze_launch(trace):
    times, target, wheel, body = launch_signals(trace)
    residual = wheel - body
    caps = [v["acceleration_cap_m_s2"] for t, (_, _, v) in trace.get("controller", ())
            if times[0] <= t <= times[-1] and "acceleration_cap_m_s2" in v]
    simultaneous = correlation(wheel, body)
    return {
        "samples": len(target),
        "motor_to_encoder": match_lag(target, wheel),
        "motor_to_imu": match_lag(target, body),
        "encoder_imu_r_at_zero_lag": None if simultaneous is None else round(simultaneous, 3),
        "encoder_minus_imu_rms_m_s2": round(float(np.sqrt(np.mean(residual**2))), 3),
        "encoder_minus_imu_p95_m_s2": round(float(np.percentile(residual, 95)), 3),
        "minimum_controller_cap_m_s2": round(min(caps), 3) if caps else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("traces", nargs="+", type=Path)
    parser.add_argument("--segment", default="full_throttle")
    args = parser.parse_args()
    results = {}
    for path in args.traces:
        trace = dict(read_segments(path)).get(args.segment)
        if trace is None:
            parser.error(f"{path} has no segment named {args.segment!r}")
        try:
            results[path.stem] = analyze_launch(trace)
        except (KeyError, IndexError, StopIteration, ValueError) as error:
            parser.error(f"cannot analyze the launch in {path}: {error}")
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
