"""Screen position, velocity, and lean targets on the pressurized shell."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from itertools import product
import json
from pathlib import Path

import mujoco
import numpy as np

from release_pressurized_ball import ReleaseRig
from replay_pressurized_balance import matched_course, prepared_release, replay
from search_pressurized_capture import HOLDOUT, TRAIN, rig_state
from sim.mujoco.ball_course import FIRST_SPEED


@lru_cache(maxsize=2)
def guided_rig(scenario, dt):
    rig = ReleaseRig(dt, 2, pressure_pa=scenario.pressure_pa)
    return rig, prepared_release(rig, scenario, transfer_load=True)


def run_trial(job):
    (scenario, dt), (lead, velocity_fraction, lean), brake_gains, seconds, guided = job
    build = guided_rig if guided else rig_state
    rig, prepared = build(scenario, dt)
    row = replay(
        rig,
        prepared,
        scenario,
        "rigid",
        seconds,
        None,
        course=matched_course(0.0 if guided else 12.0),
        brake_gains=brake_gains,
        anchor_lead=lead,
        velocity_fraction=velocity_fraction,
        lean_deg=lean,
        transfer_load=guided,
    )
    return row | {
        "anchor_lead_s": lead,
        "velocity_fraction": velocity_fraction,
        "lean_deg": lean,
        "timestep_s": dt,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stop-report", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--workers", default=4, type=int)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--velocity",
        action="store_true",
        help="screen velocity feedback with a 1.5 s position lead",
    )
    mode.add_argument(
        "--lean",
        action="store_true",
        help="screen a pitch reference after guided shell loading",
    )
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("Require at least one rollout worker.")
    stop = json.loads(args.stop_report.read_bytes())
    finalist = stop["finalists"][0]
    gains = stop["training"][finalist]["gains"]
    cases = [(scenario, 0.0005) for scenario in TRAIN[:2]]
    profiles = [(None, 0.0, 0.0)]
    if args.lean:
        cases = [(HOLDOUT[0], dt) for dt in (0.0005, 0.00025)]
        profiles = [(0.0, 0.0, lean) for lean in (0.0, -6.0, -3.0, 3.0, 6.0)]
    elif args.velocity:
        profiles.extend(
            (1.5, fraction, 0.0) for fraction in (-0.75, -0.40, 0.0, 0.40, 0.75)
        )
    else:
        profiles.extend((lead, 0.0, 0.0) for lead in (0.0, 0.5, 1.5, 3.0))
    seconds = 9.0
    args.out.mkdir(parents=True, exist_ok=False)
    jobs = product(cases, profiles, (gains,), (seconds,), (args.lean,))
    results = []
    with (
        ProcessPoolExecutor(max_workers=args.workers) as pool,
        (args.out / "trials.jsonl").open("w", buffering=1) as journal,
    ):
        for row in pool.map(run_trial, jobs):
            results.append(row)
            journal.write(json.dumps(row) + "\n")
            print(
                row["scenario"],
                row["timestep_s"],
                row["anchor_lead_s"],
                row["velocity_fraction"],
                row["lean_deg"],
                row["reason"],
                row["measured_forward_speed_mps"][0],
                flush=True,
            )
    scores = []
    for lead, fraction, lean in profiles:
        rows = [
            r
            for r in results
            if (r["anchor_lead_s"], r["velocity_fraction"], r["lean_deg"])
            == (lead, fraction, lean)
        ]
        kept = sum(
            1
            for r in rows
            if r["both_tyres_supported_s"] >= 0.99 * seconds
            and r["reason"] == "window_complete"
        )
        rates = [r["measured_forward_speed_mps"][0] or 0.0 for r in rows]
        score = [
            kept,
            -max(abs(v - FIRST_SPEED) for v in rates),
            -float(np.mean([r["peak_path_error_m"] for r in rows])),
        ]
        scores.append(
            {
                "anchor_lead_s": lead,
                "velocity_fraction": fraction,
                "lean_deg": lean,
                "score": score,
            }
        )
    report = dict(
        mujoco=mujoco.__version__,
        timesteps_s=sorted({dt for _, dt in cases}),
        seconds=seconds,
        guided_load=args.lean,
        stop_profile=finalist,
        target_speed_mps=FIRST_SPEED,
        scores=scores,
        results=results,
    )
    (args.out / "launch.json").write_text(json.dumps(report, indent=2) + "\n")
    print(max(scores, key=lambda row: row["score"]), flush=True)


if __name__ == "__main__":
    main()
