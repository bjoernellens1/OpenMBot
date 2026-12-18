"""Test a novel continuous speed and steering schedule in native MuJoCo."""

import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path

import numpy as np

from sim.mujoco.ball_course import COURSE_CHECKPOINT, Course, replay, write_report


def ramp(fraction):
    fraction = max(0.0, min(1.0, fraction))
    return 0.5 - 0.5 * math.cos(math.pi * fraction)


class RandomizedCourse(Course):
    def __init__(self, seed):
        rng = np.random.default_rng(seed)
        self.turn_count = 12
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


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seed", type=int, required=True)
    p.add_argument("--noise-seed", type=int)
    p.add_argument("--dt", type=float, default=0.001)
    p.add_argument("--trace", action="store_true")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    route = RandomizedCourse(args.seed)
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
        dt=args.dt, stop_window_s=60.0, imu_noise=noise, noise_seed=args.noise_seed or 0
    )
    if args.trace:
        with (args.out / "trace.jsonl").open("w") as stream:
            result = replay(route, policy, trace=stream, **options)
    else:
        result = replay(route, policy, **options)
    result["route_seed"] = args.seed
    result["segments"] = route.turns
    result["segment_speed_mps"] = route.speeds
    write_report(args.out / "course.json", result)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
