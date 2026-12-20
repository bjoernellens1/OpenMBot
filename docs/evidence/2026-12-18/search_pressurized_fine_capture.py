"""Screen stock-sensor lateral feedback on the finer pressurized shell."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from itertools import product
import json
from pathlib import Path

import mujoco

from release_pressurized_ball import ReleaseRig
from replay_pressurized_balance import prepared_release, replay
from search_pressurized_capture import HOLDOUT
from search_pressurized_stop import rank

DT = 0.0005
SUBDIVISIONS = 3
PROFILES = {
    "coarse-finalist": {},
    "roll-angle": {"roll_correction": -0.19},
    "roll-rate": {"roll_rate_correction": 0.15},
    "early-countersteer": {
        "roll_correction": -0.16,
        "roll_rate_correction": 0.13,
        "differential_floor": 0.34,
    },
    "roll-over-heading": {
        "heading_correction": -0.038,
        "yaw_rate_correction": 0.070,
        "roll_correction": -0.145,
    },
    "strong-differential": {"differential_gain": 0.60, "yaw_rate_correction": 0.16},
}


def run_trial(job):
    label, gains, scenario, initial, guided_work_j = job
    rig = ReleaseRig(DT, SUBDIVISIONS, pressure_pa=scenario.pressure_pa)
    rig.model.opt.gravity[2] = -9.81
    rig.guided_load_work_j = guided_work_j
    row = replay(
        rig,
        initial,
        scenario,
        "rigid",
        8.0,
        None,
        brake_gains=gains,
        transfer_load=True,
    )
    return row | {"profile": label}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stop-report", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    stop = json.loads(args.stop_report.read_bytes())
    finalist = stop["finalists"][0]
    gains = stop["training"][finalist]["gains"]
    profiles = {name: gains | updates for name, updates in PROFILES.items()}
    nominal = HOLDOUT[0]
    scenarios = (
        nominal,
        replace(nominal, name="small-lateral-push", push_y_n=0.16, noise_seed=330194),
    )
    args.out.mkdir(parents=True, exist_ok=False)
    rig = ReleaseRig(DT, SUBDIVISIONS, pressure_pa=nominal.pressure_pa)
    print("Preparing shared guided state", len(rig.nodes), "nodes", flush=True)
    initial = prepared_release(rig, nominal, transfer_load=True)
    jobs = [
        (name, profile, scenario, initial, rig.guided_load_work_j)
        for (name, profile), scenario in product(profiles.items(), scenarios)
    ]
    measured = {name: [] for name in profiles}
    with ProcessPoolExecutor(max_workers=8) as pool:
        for row in pool.map(run_trial, jobs):
            measured[row["profile"]].append(row)
            print(
                row["profile"],
                row["scenario"],
                row["reason"],
                round(row["elapsed_s"], 4),
                flush=True,
            )
    scores = {name: rank(rows, 8.0) for name, rows in measured.items()}
    report = dict(
        mujoco=mujoco.__version__,
        timestep_s=DT,
        vertices=len(rig.nodes),
        source_stop_profile=finalist,
        seconds=8.0,
        gains=profiles,
        scores=scores,
        training=measured,
        best=max(scores, key=scores.get),
    )
    (args.out / "fine-capture.json").write_text(json.dumps(report, indent=2) + "\n")
    print(report["best"], scores[report["best"]], flush=True)


if __name__ == "__main__":
    main()
