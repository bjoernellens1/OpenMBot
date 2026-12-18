"""Measure and replay paired out-of-round and rolling placement starts."""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from itertools import product
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from sim.mujoco import ball_course
from sim.mujoco.ball_balance import Ball, Trial
from sim.mujoco.ball_controls import support_signature
from train_ball_yaw_forecast import DT, TREAD, scenario

VARIANTS = ((False, False), (True, False), (False, True), (True, True))


def sample(case, rng, ovality_range):
    ovality = float(rng.uniform(*ovality_range))
    angle = rng.uniform(-np.pi, np.pi)
    speed = rng.uniform(0.006, 0.025)
    return dict(
        case,
        axis_scale=(1.0 + ovality, 1.0, 1.0 / (1.0 + ovality)),
        phase_deg=Rotation.random(random_state=rng)
        .as_euler("xyz", degrees=True)
        .tolist(),
        velocity_xy=(float(speed * np.cos(angle)), float(speed * np.sin(angle))),
    )


def passive(ball, phase, velocity, trace):
    trial = Trial(ball, DT, ball_phase_deg=phase)
    trial.reset(ball_velocity_xy=velocity)
    model, data = trial.model, trial.data
    force = np.zeros(6)
    initial = data.qpos[trial.ball_qpos : trial.ball_qpos + 2].copy()
    first_loss = None
    peak = 0.0
    before_loss = np.zeros(2)
    for tick in range(1201):
        if tick:
            mujoco.mj_step(model, data, trial.physics_per_tick)
            mujoco.mj_forward(model, data)
        mask = support_signature(trial, force)
        if first_loss is None and (mask < 0 or mask & 3 != 3):
            first_loss = data.time
        displacement = data.qpos[trial.ball_qpos : trial.ball_qpos + 2] - initial
        peak = max(peak, float(np.linalg.norm(displacement)))
        if first_loss is None:
            before_loss = displacement.copy()
        if tick % 5 == 0:
            trace.write(
                json.dumps(
                    dict(
                        time_s=data.time,
                        qpos=data.qpos.tolist(),
                        displacement_xy_m=displacement.tolist(),
                        support=mask,
                    )
                )
                + "\n"
            )
        if mask < 0:
            break
    return dict(
        first_two_tyre_or_clearance_loss_s=first_loss,
        hold_observed_s=data.time,
        displacement_xy_m=displacement.tolist(),
        peak_displacement_m=peak,
        displacement_before_first_loss_xy_m=before_loss.tolist(),
    )


def replay(task):
    case, (oval, moving), out, preload = task
    name = f"{case['case']}-{'oval' if oval else 'round'}-{'rolling' if moving else 'rest'}"
    if preload:
        name += "-preloaded"
    phase = case["phase_deg"] if oval else (0.0, 0.0, 0.0)
    velocity = case["velocity_xy"] if moving else (0.0, 0.0)
    ball = Ball(
        **case["ball"],
        tire_segments=TREAD,
        axis_scale=case["axis_scale"] if oval else None,
    )
    motion = None
    if not preload:
        with (out / f"{name}-passive.jsonl").open("w") as trace:
            motion = passive(ball, phase, velocity, trace)
    previous = ball_course.replay

    def initialize(route, checkpoint, **arguments):
        arguments["ball_properties"] = dict(
            arguments["ball_properties"], axis_scale=ball.axis_scale
        )
        return previous(
            route,
            checkpoint,
            **arguments,
            ball_phase_deg=phase,
            ball_velocity_xy=velocity,
            preload=preload,
        )

    ball_course.replay = initialize
    try:
        with (out / f"{name}-controlled.jsonl").open("w") as trace:
            controlled = scenario((case, 0.0, None, False, False), trace=trace)[
                "report"
            ]
    finally:
        ball_course.replay = previous
    return dict(
        name=name,
        case=case["case"],
        ovality=oval,
        rolling_start=moving,
        preloaded=preload,
        phase_deg=phase,
        initial_velocity_xy_mps=velocity,
        passive=motion,
        controlled=controlled,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=748201)
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument(
        "--ovality",
        type=float,
        nargs=2,
        default=(0.005, 0.025),
        metavar=("MIN", "MAX"),
        help="fractional semiaxis changes in the volume-preserving shape sweep",
    )
    parser.add_argument(
        "--compare-preload",
        action="store_true",
        help="compare two release preparations on the same oval balls",
    )
    args = parser.parse_args()
    if (
        not all(map(np.isfinite, args.ovality))
        or not 0.0 <= args.ovality[0] <= args.ovality[1]
    ):
        parser.error("Use a finite nonnegative increasing ovality range.")
    args.out.mkdir(parents=True, exist_ok=False)
    parameters = json.loads(args.domain.read_bytes())
    rng = np.random.default_rng(args.seed)
    cases = [sample(case, rng, args.ovality) for case in parameters["holdout"]]
    if args.compare_preload:
        tasks = product(
            cases, ((True, False), (True, True)), (args.out,), (False, True)
        )
    else:
        tasks = product(cases, VARIANTS, (args.out,), (False,))
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = []
        for future in as_completed([pool.submit(replay, task) for task in tasks]):
            result = future.result()
            results.append(result)
            print(
                result["name"],
                result["controlled"]["hold_s"],
                result["controlled"]["reason"],
                result["controlled"]["terminal_quiet_s"],
                flush=True,
            )
    (args.out / "placement-drift.json").write_text(
        json.dumps(
            dict(
                seed=args.seed,
                ovality_range=args.ovality,
                cases=cases,
                results=sorted(results, key=lambda row: row["name"]),
            ),
            indent=2,
        )
        + "\n"
    )


if __name__ == "__main__":
    main()
