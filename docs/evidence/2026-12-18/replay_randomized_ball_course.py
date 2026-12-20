"""Test a novel continuous speed and steering schedule in native MuJoCo."""

import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path

import numpy as np

from sim.mujoco.ball_course import (
    COURSE_CHECKPOINT,
    Course,
    PausedCourse,
    replay,
    write_report,
)
from sim.mujoco.ball_compliance import INFLATABLE


def ramp(fraction):
    fraction = max(0.0, min(1.0, fraction))
    return 0.5 - 0.5 * math.cos(math.pi * fraction)


class RandomizedCourse(Course):
    def __init__(self, seed, turns=12):
        rng = np.random.default_rng(seed)
        self.turn_count = turns
        self.ramp_s = 6.0
        self.start = [16.0]
        self.turns = []
        self.speeds = [float(rng.choice((0.009, 0.012)))]
        remaining = 0.0
        for _ in range(self.turn_count):
            magnitude = int(rng.integers(25, 84))
            sign = int(rng.choice((-1, 1)))
            if abs(remaining + sign * magnitude) > 135.0:
                sign = -sign
            turn = sign * magnitude
            yaw = sign * float(rng.uniform(1.0, 1.6))
            span = abs(turn / yaw) + 3.0
            self.turns.append(
                dict(
                    start_s=self.start[-1],
                    angle_deg=turn,
                    yaw_rate_deg_s=yaw,
                    span_s=span,
                )
            )
            self.start.append(self.start[-1] + span + float(rng.uniform(9.0, 19.0)))
            self.speeds.append(0.009 if self.speeds[-1] == 0.012 else 0.012)
            remaining += turn
        self.turn_deg = remaining
        self.brake_s = self.start[-1] + 8.0
        self.stop_s = self.brake_s + self.ramp_s
        points = np.linspace(0, self.stop_s, 1 + round(self.stop_s / 0.05))
        self.path_m = float(
            np.trapezoid([self.reference(t)[0] for t in points], points)
        )

    def reference(self, elapsed):
        interval = bisect_right(self.start, elapsed) - 1
        rate = 0.0
        if interval < 0 or interval >= self.turn_count:
            speed = self.speeds[max(0, interval)]
        else:
            turn = self.turns[interval]
            local = elapsed - turn["start_s"]
            rate = (
                turn["yaw_rate_deg_s"]
                * ramp(local / 3.0)
                * ramp((turn["span_s"] - local) / 3.0)
            )
            speed = self.speeds[interval] + (
                self.speeds[interval + 1] - self.speeds[interval]
            ) * ramp((local - 10.0) / 7.0)
        speed *= ramp((elapsed - 1.5) / self.ramp_s) * (
            1.0 - ramp((elapsed - self.brake_s) / self.ramp_s)
        )
        return min(0.012, max(0.0, speed)), rate


class RandomizedPausedCourse(PausedCourse):
    """Stop between selected turns using the same clock as the standard course."""

    def __init__(self, base, pause_seconds, pause_every):
        self.base = base
        self.ramp_s = base.ramp_s
        self.extra_s = pause_seconds + self.ramp_s
        self.turn_count = base.turn_count
        self.turn_deg = base.turn_deg
        self.path_m = base.path_m
        windows = []
        heading = 0.0
        for index, turn in enumerate(base.turns[:-1], start=1):
            heading += turn["angle_deg"]
            if index % pause_every == 0:
                hold = (
                    turn["start_s"]
                    + turn["span_s"]
                    + 4.0
                    + self.ramp_s
                    + len(windows) * self.extra_s
                )
                windows.append((hold, hold + pause_seconds, heading))
        self.pause_windows = tuple(windows)
        total_pause = len(windows) * self.extra_s
        self.brake_s = base.brake_s + total_pause
        self.stop_s = base.stop_s + total_pause


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seed", type=int, required=True)
    p.add_argument("--noise-seed", type=int)
    p.add_argument("--dt", type=float, default=0.001)
    p.add_argument(
        "--diameter",
        type=int,
        default=INFLATABLE.diameter_mm,
        help="ball diameter in mm",
    )
    p.add_argument(
        "--mass", type=float, default=INFLATABLE.mass_kg, help="ball mass in kg"
    )
    p.add_argument("--turns", type=int, default=12)
    p.add_argument(
        "--pause-every", type=int, default=0, help="stop after this many turns"
    )
    p.add_argument("--pause-seconds", type=float, default=20.0)
    p.add_argument("--hold-seconds", type=float, default=60.0)
    p.add_argument("--trace", action="store_true")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    if (
        args.turns < 1
        or args.pause_every < 0
        or args.pause_seconds <= 0
        or args.hold_seconds <= 0
    ):
        p.error(
            "turns and hold durations must be positive, and pause frequency must be nonnegative"
        )
    if args.diameter <= 0 or not math.isfinite(args.mass) or args.mass <= 0:
        p.error("ball diameter and mass must be positive")
    base = RandomizedCourse(args.seed, args.turns)
    route = (
        RandomizedPausedCourse(base, args.pause_seconds, args.pause_every)
        if args.pause_every
        else base
    )
    print(
        "Route",
        route.turn_count,
        "turns,",
        route.stop_s,
        "s before final hold,",
        route.path_m,
        "m requested",
        flush=True,
    )
    args.out.mkdir(exist_ok=False)
    policy = json.loads(COURSE_CHECKPOINT.read_text())
    noise = (0.03, 0.003, 0.012) if args.noise_seed is not None else (0.0, 0.0, 0.0)
    options = dict(
        dt=args.dt,
        stop_window_s=args.hold_seconds,
        imu_noise=noise,
        noise_seed=args.noise_seed or 0,
        ball_properties=dict(diameter_mm=args.diameter, mass_kg=args.mass),
    )
    if args.trace:
        with (args.out / "trace.jsonl").open("w") as stream:
            result = replay(route, policy, trace=stream, **options)
    else:
        result = replay(route, policy, **options)
    result["route_seed"] = args.seed
    result["segments"] = base.turns
    result["segment_speed_mps"] = base.speeds
    write_report(args.out / "course.json", result)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
