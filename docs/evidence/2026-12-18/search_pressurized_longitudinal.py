"""Search signed common-duty pushes after a stock-sensor shell capture."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from dataclasses import dataclass
from functools import lru_cache
from itertools import product
import json
from pathlib import Path

import mujoco
import numpy as np

from release_pressurized_ball import ReleaseRig
from replay_pressurized_balance import Scenario, prepared_release, replay

PULSE_ONSET = 2.5


@dataclass(frozen=True)
class Pulse:
    duty: float
    seconds: float
    absolute: bool = False

    def command(self, command, elapsed, _roll, _heading, _gyro):
        phase = np.clip((elapsed - PULSE_ONSET) / self.seconds, 0.0, 1.0)
        adjustment = (
            self.duty - np.mean(command) if self.absolute and self.duty else self.duty
        )
        return command + adjustment * np.sin(np.pi * phase) ** 2


@lru_cache(maxsize=2)
def loaded(dt, pressure, seed):
    trial = Scenario("training-shell", pressure, noise_seed=seed)
    rig = ReleaseRig(dt, 2, pressure_pa=trial.pressure_pa)
    return trial, rig, prepared_release(rig, trial, transfer_load=True)


def run_trial(job):
    profile, dt, gains, pressure, seed, directory = job
    scenario, rig, initial = loaded(dt, pressure, seed)
    filename = f"duty{profile.duty:+.2f}-width{profile.seconds:g}-dt{dt:g}.jsonl"
    path = directory / filename
    with path.open("w") if profile.absolute else nullcontext() as trace:
        stats = replay(
            rig,
            initial,
            scenario,
            "rigid",
            8.0,
            trace,
            profile=profile,
            brake_gains=gains,
            transfer_load=True,
        )
    if profile.absolute:
        with path.open() as trace:
            samples = [json.loads(line) for line in trace]
        before = [row for row in samples if row["time_s"] < PULSE_ONSET]
        pulse = [
            row
            for row in samples
            if PULSE_ONSET <= row["time_s"] < PULSE_ONSET + profile.seconds
        ]
        if before and pulse:
            start = before[-1]["forward_progress_m"]
            stats["pulse_forward_progress_m"] = pulse[-1]["forward_progress_m"] - start
            stats["pulse_peak_common_duty"] = float(
                max(abs(np.mean(row["applied_duty"])) for row in pulse)
            )
            stats["pulse_max_mean_abs_wheel_speed_rad_s"] = float(
                max(np.mean(np.abs(row["wheel_rate_rad_s"])) for row in pulse)
            )
    return stats | {
        "timestep_s": dt,
        "pulse_duty": profile.duty,
        "pulse_s": profile.seconds,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stop-report", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--pressure-pa", type=float, default=4150.0)
    parser.add_argument("--seed", type=int, default=553108)
    parser.add_argument(
        "--absolute",
        action="store_true",
        help="temporarily set the common channel instead of adding to it",
    )
    args = parser.parse_args()
    if not np.isfinite(args.pressure_pa) or args.pressure_pa <= 0.0:
        parser.error("Require a finite, positive simulated gauge pressure.")
    stop = json.loads(args.stop_report.read_bytes())
    finalist = stop["finalists"][0]
    gains = stop["training"][finalist]["gains"]
    magnitude = 0.23 if args.absolute else 0.11
    profiles = [
        Pulse(0.0, 1.0, args.absolute),
        *(
            Pulse(duty, duration, args.absolute)
            for duty, duration in product((-magnitude, magnitude), (0.45, 1.1))
        ),
    ]
    args.out.mkdir(parents=True, exist_ok=False)
    rows = []
    jobs = product(
        profiles,
        (0.0005, 0.00025),
        (gains,),
        (args.pressure_pa,),
        (args.seed,),
        (args.out,),
    )
    with ProcessPoolExecutor(max_workers=6) as pool:
        for row in pool.map(run_trial, jobs):
            rows.append(row)
            print(
                row["pulse_duty"],
                row["pulse_s"],
                row["timestep_s"],
                row["reason"],
                round(row["final_forward_progress_m"], 4),
                flush=True,
            )
    report = dict(
        mujoco=mujoco.__version__,
        finalist=finalist,
        pulse_onset_s=PULSE_ONSET,
        seed=args.seed,
        absolute_common_duty=args.absolute,
        results=rows,
    )
    (args.out / "longitudinal.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
