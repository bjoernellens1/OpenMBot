"""Screen a moving stop target for forward launch on the pressurized shell."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path

import mujoco
import numpy as np

from replay_pressurized_balance import matched_course, replay
from search_pressurized_capture import TRAIN, rig_state
from sim.mujoco.ball_course import FIRST_SPEED


def run_trial(job):
    scenario, profile, brake_gains, seconds = job
    lead, velocity_fraction = profile
    rig, prepared = rig_state(scenario, 0.0005)
    row = replay(
        rig,
        prepared,
        scenario,
        "rigid",
        seconds,
        None,
        course=matched_course(12.0),
        brake_gains=brake_gains,
        anchor_lead=lead,
        velocity_fraction=velocity_fraction,
    )
    return row | {"anchor_lead_s": lead, "velocity_fraction": velocity_fraction}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stop-report", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--workers", default=4, type=int)
    parser.add_argument(
        "--velocity",
        action="store_true",
        help="screen velocity feedback with a 1.5 s position lead",
    )
    args = parser.parse_args()
    stop = json.loads(args.stop_report.read_bytes())
    finalist = stop["finalists"][0]
    gains = stop["training"][finalist]["gains"]
    profiles = [(None, 0.0)]
    if args.velocity:
        profiles.extend((1.5, fraction) for fraction in (-0.75, -0.40, 0.0, 0.40, 0.75))
    else:
        profiles.extend((lead, 0.0) for lead in (0.0, 0.5, 1.5, 3.0))
    seconds = 9.0
    args.out.mkdir(parents=True, exist_ok=False)
    jobs = product(TRAIN[:2], profiles, (gains,), (seconds,))
    results = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for row in pool.map(run_trial, jobs):
            results.append(row)
            print(
                row["scenario"],
                row["anchor_lead_s"],
                row["velocity_fraction"],
                row["reason"],
                row["measured_forward_speed_mps"][0],
                flush=True,
            )
    scores = []
    for lead, fraction in profiles:
        rows = [
            r
            for r in results
            if (r["anchor_lead_s"], r["velocity_fraction"]) == (lead, fraction)
        ]
        kept = sum(
            r["both_tyres_supported_s"] >= 0.99 * seconds
            and r["reason"] == "window_complete"
            for r in rows
        )
        rates = [r["measured_forward_speed_mps"][0] or 0.0 for r in rows]
        score = [
            kept,
            -max(abs(v - FIRST_SPEED) for v in rates),
            -float(np.mean([r["peak_path_error_m"] for r in rows])),
        ]
        scores.append(
            {"anchor_lead_s": lead, "velocity_fraction": fraction, "score": score}
        )
    report = dict(
        mujoco=mujoco.__version__,
        timestep_s=0.0005,
        seconds=seconds,
        stop_profile=finalist,
        target_speed_mps=FIRST_SPEED,
        scores=scores,
        results=results,
    )
    (args.out / "launch.json").write_text(json.dumps(report, indent=2) + "\n")
    print(max(scores, key=lambda row: row["score"]), flush=True)


if __name__ == "__main__":
    main()
