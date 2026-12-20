"""Compare sampled control from native and shared loaded shell states."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from math import isfinite
from pathlib import Path

import mujoco

from release_pressurized_ball import STATE, ReleaseRig
from replay_pressurized_balance import prepared_release, replay
from search_pressurized_capture import HOLDOUT

COARSE = 0.0005
REFINED = 0.00025


def compare(job):
    scenario, source_dt, solver_dt, gains, seconds, transfer_load = job
    source = ReleaseRig(source_dt, 2, pressure_pa=scenario.pressure_pa)
    initial = prepared_release(source, scenario, transfer_load=transfer_load)
    if source_dt == solver_dt:
        rig = source
    else:
        rig = ReleaseRig(solver_dt, 2, pressure_pa=scenario.pressure_pa)
        rig.model.opt.gravity[:] = source.model.opt.gravity
        rig.guided_load_work_j = source.guided_load_work_j
    state, position, attitude, loads, collision = initial
    mujoco.mj_setState(rig.model, rig.data, state, STATE)
    rig.data.qacc_warmstart.fill(0.0)
    mujoco.mj_getState(rig.model, rig.data, state, STATE)
    # Keep the loads measured during preparation's final integration step. With
    # the discrete solver, mj_forward alone does not produce those contact forces.
    row = replay(
        rig,
        (state, position, attitude, loads, collision),
        scenario,
        "rigid",
        seconds,
        None,
        brake_gains=gains,
        transfer_load=transfer_load,
    )
    return row | {"preparation_dt_s": source_dt, "integration_dt_s": solver_dt}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stop-report", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--seconds", type=float, default=8.0)
    parser.add_argument(
        "--same-timestep",
        action="store_true",
        help="prepare and release at each timestep independently",
    )
    parser.add_argument(
        "--transfer-load",
        action="store_true",
        help="load the shell before removing the guide",
    )
    args = parser.parse_args()
    if not isfinite(args.seconds) or args.seconds <= 0.0:
        parser.error("Require a finite, positive replay duration.")
    stop = json.loads(args.stop_report.read_bytes())
    finalist = stop["finalists"][0]
    gains = stop["training"][finalist]["gains"]
    cases = (HOLDOUT[0], HOLDOUT[2], HOLDOUT[3])
    points = product(
        cases,
        (COARSE, REFINED),
        (COARSE, REFINED),
        (gains,),
        (args.seconds,),
        (args.transfer_load,),
    )
    if args.same_timestep:
        points = (job for job in points if job[1] == job[2])
    args.out.mkdir(parents=True, exist_ok=False)
    rows = []
    with ProcessPoolExecutor(max_workers=8) as pool:
        for row in pool.map(compare, points):
            rows.append(row)
            print(
                row["scenario"],
                row["preparation_dt_s"],
                row["integration_dt_s"],
                row["reason"],
                round(row["elapsed_s"], 4),
                flush=True,
            )
    report = dict(
        mujoco=mujoco.__version__, finalist=finalist, seconds=args.seconds, results=rows
    )
    (args.out / "matched.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
