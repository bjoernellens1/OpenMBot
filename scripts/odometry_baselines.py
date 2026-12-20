"""Compare the existing wheel and wheel/gyro odometry on timed simulated recordings."""

import argparse
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path
import random
from statistics import median
from time import perf_counter_ns

from openmbot.mapping import Calibration, Mapper, Observation, Pose
from openmbot.sim import Robot, Room


_STEP_US = 10_000
_WHEEL_DIVISOR = 4
_TRACE_VERSION = 1
_TUNING_SEED = 217


@dataclass(frozen=True)
class Segment:
    ticks: int
    linear_mps: float = 0.0
    angular_rps: float = 0.0
    fault: str = ""


_HELD_OUT = {
    "straight_and_stop": (7301, (
        Segment(100), Segment(385, 0.23), Segment(90), Segment(220, -0.13), Segment(100),
    )),
    "turn_and_reverse": (7302, (
        Segment(90), Segment(210, 0.19, 0.7), Segment(135, 0.0, -0.78),
        Segment(210, -0.16, -0.43), Segment(90),
    )),
    "loop_with_slip": (7303, (
        Segment(70), Segment(300, 0.2), Segment(157, 0.0, 1.0),
        Segment(300, 0.2), Segment(157, 0.0, 1.0, "left_spin"),
        Segment(300, 0.2), Segment(157, 0.0, 1.0), Segment(300, 0.2),
        Segment(157, 0.0, 1.0), Segment(100),
    )),
    "dropout_and_resume": (7304, (
        Segment(80), Segment(150, 0.19), Segment(88, 0.19, 0.72, "encoders_missing"),
        Segment(116, 0.19, 0.72), Segment(95, 0.12, -0.58, "gyro_missing"),
        Segment(205, 0.17), Segment(100),
    )),
}


@dataclass(frozen=True)
class Sample:
    time_us: int
    truth: Pose
    encoder_poll: bool
    left_rad: float | None
    right_rad: float | None
    yaw_rate_rps: float | None


def make_trace(segments, seed):
    """Sample independent simulator pose and inject noise into sensor reads only."""
    robot = Robot(room=Room(-10, 10, -10, 10))
    rng = random.Random(seed)
    wheel_scale = (1.018, 0.986)
    gyro_bias = 0.028
    initial = robot.read()
    rows = [Sample(0, Pose(initial.x_m, initial.y_m, initial.yaw_rad), True,
                   0.0, 0.0, gyro_bias + rng.gauss(0.0, 0.008))]
    raw_left = raw_right = 0.0
    previous = initial
    tick = 0
    for segment in segments:
        robot.command_velocity(segment.linear_mps, segment.angular_rps, segment.ticks * _STEP_US / 1e6)
        for _ in range(segment.ticks):
            tick += 1
            robot.advance(_STEP_US / 1e6)
            state = robot.read()
            left_delta = state.left_encoder_rad - previous.left_encoder_rad
            right_delta = state.right_encoder_rad - previous.right_encoder_rad
            raw_left += left_delta * (1.55 if segment.fault == "left_spin" else 1.0) / wheel_scale[0]
            raw_right += right_delta / wheel_scale[1]
            previous = state

            poll = tick % _WHEEL_DIVISOR == 0
            left = right = None
            if poll and segment.fault != "encoders_missing":
                left = math.radians(round(math.degrees(raw_left + rng.gauss(0.0, 0.006))))
                right = math.radians(round(math.degrees(raw_right + rng.gauss(0.0, 0.006))))
            rate = None
            if segment.fault != "gyro_missing":
                rate = state.angular_rps + gyro_bias + rng.gauss(0.0, 0.008)
            rows.append(Sample(tick * _STEP_US, Pose(state.x_m, state.y_m, state.yaw_rad),
                               poll, left, right, rate))
    return rows


def calibrate(rows):
    """Fit static bias and wheel scales on a separate stationary/straight run."""
    bias = median(row.yaw_rate_rps for row in rows if row.time_us < 1_800_000)
    first, last = rows[200], rows[600]
    distance = math.hypot(last.truth.x_m - first.truth.x_m, last.truth.y_m - first.truth.y_m)
    nominal = Calibration()
    return replace(nominal, gyro_bias_rps=bias,
                   left_encoder_scale=distance / ((last.left_rad - first.left_rad) * nominal.wheel_radius_m),
                   right_encoder_scale=distance / ((last.right_rad - first.right_rad) * nominal.wheel_radius_m))


def baseline(rows, calibration):
    """Use the production Mapper without feeding sonar or reference pose to it."""
    mapper = Mapper(width=1, height=1, calibration=calibration)
    pose = Pose(0.0, 0.0, 0.0)
    estimates = []
    elapsed_ns = updates = 0
    for row in rows:
        if row.left_rad is not None and row.right_rad is not None:
            start = perf_counter_ns()
            pose = mapper.update(Observation(row.time_us / 1e6, row.left_rad, row.right_rad,
                                             row.yaw_rate_rps, None))
            elapsed_ns += perf_counter_ns() - start
            updates += 1
        estimates.append(pose)
    return estimates, updates, elapsed_ns


def angle_error(estimated, truth):
    delta = estimated - truth
    return math.atan2(math.sin(delta), math.cos(delta))


def relative_pose(first, second):
    cosine, sine = math.cos(first.yaw_rad), math.sin(first.yaw_rad)
    dx, dy = second.x_m - first.x_m, second.y_m - first.y_m
    return Pose(cosine * dx + sine * dy, -sine * dx + cosine * dy,
                angle_error(second.yaw_rad, first.yaw_rad))


def metrics(rows, estimates, updates, elapsed_ns):
    truth = [row.truth for row in rows]
    error_m = [math.hypot(a.x_m - b.x_m, a.y_m - b.y_m) for a, b in zip(estimates, truth)]
    error_rad = [abs(angle_error(a.yaw_rad, b.yaw_rad)) for a, b in zip(estimates, truth)]
    steps = 1_000_000 // _STEP_US
    relative_m, relative_rad = [], []
    for i in range(len(rows) - steps):
        a = relative_pose(estimates[i], estimates[i + steps])
        b = relative_pose(truth[i], truth[i + steps])
        relative_m.append(math.hypot(a.x_m - b.x_m, a.y_m - b.y_m))
        relative_rad.append(abs(angle_error(a.yaw_rad, b.yaw_rad)))

    def rmse(values):
        return math.sqrt(math.fsum(v * v for v in values) / len(values))

    return {
        "absolute_position_rmse_m": rmse(error_m),
        "relative_position_rmse_m_at_1s": rmse(relative_m),
        "heading_rmse_rad": rmse(error_rad),
        "relative_heading_rmse_rad_at_1s": rmse(relative_rad),
        "endpoint_error_m": error_m[-1],
        "endpoint_heading_error_rad": error_rad[-1],
        "return_to_origin_m": math.hypot(estimates[-1].x_m, estimates[-1].y_m),
        "ground_truth_return_to_origin_m": math.hypot(truth[-1].x_m, truth[-1].y_m),
        "fresh_encoder_fraction": updates / sum(row.encoder_poll for row in rows),
        "odometry_update_mean_us": elapsed_ns / (1000 * updates),
    }


def build_inputs():
    tuning = make_trace((Segment(200), Segment(400, 0.19), Segment(100)), _TUNING_SEED)
    return {"tuning": tuning, **{
        name: make_trace(segments, seed) for name, (seed, segments) in _HELD_OUT.items()
    }}


def load_inputs(path):
    with path.open(encoding="utf-8") as file:
        recording = json.load(file)
    if (recording.get("format"), recording.get("version")) != ("openmbot.odometry_baselines", _TRACE_VERSION):
        raise ValueError("unsupported odometry benchmark recording")
    cases = recording["cases"]
    if cases.keys() != {"tuning", *_HELD_OUT}:
        raise ValueError("the recording must contain the tuning and four held-out cases")
    inputs = {}
    for name, frames in cases.items():
        rows = [Sample(**{**row, "truth": Pose(**row["truth"])}) for row in frames]
        if len(rows) <= 1_000_000 // _STEP_US or any(
            row.time_us != index * _STEP_US for index, row in enumerate(rows)
        ):
            raise ValueError(f"{name} must span more than one second on the common time grid")
        inputs[name] = rows
    return inputs


def run(inputs):
    # The estimators do not see ground truth or reuse held-out data for calibration.
    calibration = calibrate(inputs["tuning"])
    report = {
        "trace_version": _TRACE_VERSION,
        "clock": "simulator_monotonic_us",
        "tuning_seed": _TUNING_SEED,
        "calibration": asdict(calibration),
        "gyro_period_us": _STEP_US,
        "encoder_period_us": _STEP_US * _WHEEL_DIVISOR,
        "cases": {},
    }
    for name, (seed, _) in _HELD_OUT.items():
        rows = inputs[name]
        wheel = baseline(rows, replace(calibration, gyro_weight=0))
        fused = baseline(rows, calibration)
        report["cases"][name] = {
            "held_out_seed": seed,
            "samples": len(rows),
            "wheel_only": metrics(rows, *wheel),
            "encoder_gyro_mapper": metrics(rows, *fused),
        }
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    traces = parser.add_mutually_exclusive_group()
    traces.add_argument("--save-traces", type=Path, help="save the exact tuning and held-out inputs")
    traces.add_argument("--use-traces", type=Path, help="replay a saved odometry benchmark recording")
    args = parser.parse_args()
    inputs = load_inputs(args.use_traces) if args.use_traces else build_inputs()
    report = run(inputs)
    if args.save_traces:
        with args.save_traces.open("x", encoding="utf-8") as file:
            json.dump({
                "format": "openmbot.odometry_baselines",
                "version": _TRACE_VERSION,
                "cases": {name: [asdict(row) for row in rows] for name, rows in inputs.items()},
            }, file, allow_nan=False)
            file.write("\n")
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
