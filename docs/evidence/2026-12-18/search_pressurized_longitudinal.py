"""Search signed common-duty pushes after a stock-sensor shell capture."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from functools import lru_cache
from itertools import product
import json
from pathlib import Path

import mujoco
import numpy as np

from release_pressurized_ball import ReleaseRig
from replay_pressurized_balance import Scenario, prepared_release, replay


@dataclass(frozen=True)
class Pulse:
    duty: float
    seconds: float

    def correction(self, elapsed, _roll, _heading, _gyro):
        phase = np.clip((elapsed - 2.5) / self.seconds, 0.0, 1.0)
        return self.duty * np.sin(np.pi * phase) ** 2


@lru_cache(maxsize=2)
def loaded(dt, pressure, seed):
    trial = Scenario("training-shell", pressure, noise_seed=seed)
    rig = ReleaseRig(dt, 2, pressure_pa=trial.pressure_pa)
    return trial, rig, prepared_release(rig, trial, transfer_load=True)


def run_trial(job):
    profile, dt, gains, pressure, seed = job
    scenario, rig, initial = loaded(dt, pressure, seed)
    stats = replay(
        rig,
        initial,
        scenario,
        "rigid",
        8.0,
        None,
        profile=profile,
        brake_gains=gains,
        transfer_load=True,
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
    args = parser.parse_args()
    if not np.isfinite(args.pressure_pa) or args.pressure_pa <= 0.0:
        parser.error("Require a finite, positive simulated gauge pressure.")
    stop = json.loads(args.stop_report.read_bytes())
    finalist = stop["finalists"][0]
    gains = stop["training"][finalist]["gains"]
    profiles = [
        Pulse(0.0, 1.0),
        *(
            Pulse(duty, duration)
            for duty, duration in product((-0.11, 0.11), (0.45, 1.1))
        ),
    ]
    args.out.mkdir(parents=True, exist_ok=False)
    rows = []
    jobs = product(
        profiles, (0.0005, 0.00025), (gains,), (args.pressure_pa,), (args.seed,)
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
        pulse_onset_s=2.5,
        seed=args.seed,
        results=rows,
    )
    (args.out / "longitudinal.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
