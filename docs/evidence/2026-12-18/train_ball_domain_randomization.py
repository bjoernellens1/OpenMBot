"""Select one stock-sensor controller across randomized inflatable-ball models."""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path

import numpy as np

import encoder_recentering
from replay_randomized_ball_course import RandomizedCourse, RandomizedPausedCourse
from replay_trained_ball_stop import CHECKPOINT_PATH, run
from sim.mujoco import ball_course
from sim.mujoco.ball_balance import Ball
from sim.mujoco.ball_compliance import measure

MATERIALS = {
    # Tyre, caster and floor friction, contact time, and damping ratio.
    "firm-lower-grip": (
        (0.52, 0.68),
        (0.27, 0.39),
        (0.49, 0.66),
        (0.058, 0.071),
        (0.30, 0.41),
    ),
    "medium-grip": (
        (0.63, 0.79),
        (0.32, 0.44),
        (0.59, 0.76),
        (0.068, 0.083),
        (0.34, 0.46),
    ),
    "soft-higher-grip": (
        (0.72, 0.91),
        (0.39, 0.52),
        (0.67, 0.85),
        (0.080, 0.096),
        (0.38, 0.52),
    ),
}
SIZE_STRATA_MM = ((535, 575), (575, 616), (616, 666))
HOLDOUT_STRATA_MM = ((525, 553), (643, 676))
CANDIDATES = {"wheel-estimate": 0.0, "recenter-weak": -0.08, "recenter": -0.16}
SETTINGS = (
    "tire_friction",
    "caster_friction",
    "ground_friction",
    "contact_time_s",
    "contact_damping_ratio",
)


def sample_cases(seed, *, holdout):
    rng = np.random.default_rng(seed)
    if holdout:
        strata = HOLDOUT_STRATA_MM
    else:
        strata = SIZE_STRATA_MM
    cases = []
    for material, intervals in MATERIALS.items():
        for index, (lower, upper) in enumerate(strata):
            diameter = int(rng.integers(lower, upper))
            ball = {
                "diameter_mm": diameter,
                "mass_kg": round(
                    float(rng.uniform(1.23, 1.65)) * (diameter / 600) ** 2, 4
                ),
                "inertia_factor": round(float(rng.uniform(0.61, 2 / 3)), 5),
                **{
                    key: round(float(rng.uniform(*interval)), 5)
                    for key, interval in zip(SETTINGS, intervals, strict=True)
                },
            }
            cases.append(
                {
                    "case": f"{material}-{index + 1}",
                    "contact_profile": material,
                    "ball": ball,
                    "route_seed": int(rng.integers(1, 2**31)),
                    "noise_seed": int(rng.integers(1, 2**31)),
                    "push_seed": int(rng.integers(1, 2**31)),
                    "motor_scale": round(float(rng.uniform(0.94, 1.06)), 4),
                }
            )
    return cases


def replay(task):
    case, candidate, gain, folder = task
    schedule = case.get("course", {})
    base = RandomizedCourse(case["route_seed"], schedule.get("turns", 2))
    route = RandomizedPausedCourse(
        base, schedule.get("pause_seconds", 14.0), schedule.get("pause_every", 1)
    )
    rng = np.random.default_rng(case["push_seed"])
    turn = base.turns[0]
    push_times = [
        turn["start_s"] + 0.45 * turn["span_s"],
        route.stop_s + float(rng.uniform(8.0, 17.0)),
    ]
    pushes = []
    for start in push_times:
        direction = rng.uniform(-np.pi, np.pi)
        amplitude = rng.uniform(0.10, 0.22)
        pushes.append(
            (
                start,
                float(rng.uniform(0.12, 0.18)),
                float(amplitude * np.cos(direction)),
                float(amplitude * np.sin(direction)),
            )
        )
    weights = json.loads(CHECKPOINT_PATH.read_text())
    config = dict(
        weights["configuration"],
        early_filter=weights["early_filter"],
        fast=weights["fast_profiles"]["fast-roll-yaw"],
        tuned=next(
            p for p in weights["tuned_candidates"] if p["name"] == "combined-center"
        ),
    )
    original_replay = ball_course.replay
    original_gain = encoder_recentering.GAIN_PER_M

    def with_disturbances(*args, **kwargs):
        return original_replay(*args, **kwargs, sphere_pushes=pushes)

    ball_course.replay = with_disturbances
    if gain:
        encoder_recentering.GAIN_PER_M = gain
    try:
        report = run(
            weights["lateral_velocity"],
            weights["lateral_velocity_gain"],
            90.0,
            0.001,
            case["noise_seed"],
            True,
            "fast-roll-yaw",
            config,
            route.turn_count,
            route=route,
            hold_seconds=schedule.get("hold_seconds", 45.0),
            ball_properties=case["ball"],
            motor_scale=case["motor_scale"],
            yaw_peak_guard=True,
            learned_wheel_rate=True,
            wheel_rate_common_fraction=0.25,
            encoder_recentering=bool(gain),
        )
    finally:
        ball_course.replay = original_replay
        encoder_recentering.GAIN_PER_M = original_gain
    quiet = [row["terminal_quiet_s"] for row in report["pauses"]] + [
        report["terminal_quiet_s"]
    ]
    worst_drift = max(
        [row["drift_m"] for row in report["pauses"]] + [report["stop_drift_m"]]
    )
    result = {
        "case": case["case"],
        "candidate": candidate,
        "gain_per_m": gain,
        "sphere_pushes": pushes,
        "passed_stops": sum(t >= 2.0 for t in quiet),
        "quiet_s": quiet,
        "worst_drift_m": worst_drift,
        "report": report,
    }
    (folder / f"{case['case']}-{candidate}.json").write_text(
        json.dumps(result, indent=2) + "\n"
    )
    return result


def evaluate(cases, candidates, folder, workers):
    folder.mkdir()
    tasks = [
        (case, name, gain, folder)
        for case in cases
        for name, gain in candidates.items()
    ]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        rows = []
        for job in as_completed([pool.submit(replay, task) for task in tasks]):
            row = job.result()
            print(
                folder.name,
                row["case"],
                row["candidate"],
                row["report"]["reason"],
                row["quiet_s"],
                flush=True,
            )
            rows.append(row)
    return sorted(rows, key=lambda row: (row["candidate"], row["case"]))


def rank(rows, candidates):
    ranking = []
    for name in candidates:
        group = [row for row in rows if row["candidate"] == name]
        ranking.append(
            {
                "candidate": name,
                "finished": sum(
                    row["report"]["reason"] == "window_complete" for row in group
                ),
                "passed_stops": sum(row["passed_stops"] for row in group),
                "worst_drift_m": max(row["worst_drift_m"] for row in group),
            }
        )
    return sorted(
        ranking,
        key=lambda row: (
            -row["finished"],
            -row["passed_stops"],
            row["worst_drift_m"],
            row["candidate"],
        ),
    )


def save_ledger(path, result):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(result, indent=2) + "\n")
    temporary.replace(path)


def endurance(seed, out, workers):
    sampled = sample_cases(seed, holdout=False)
    cases = [sampled[index] for index in (0, 4, 8)]
    for case in cases:
        case["course"] = {
            "turns": 24,
            "pause_seconds": 20.0,
            "pause_every": 4,
            "hold_seconds": 180.0,
        }
        case["contact_measurement"] = measure(Ball(**case["ball"], tire_segments=384))
    controls = {key: CANDIDATES[key] for key in ("wheel-estimate", "recenter")}
    result = dict(seed=seed, cases=cases, variants=controls)
    ledger = out / "material-endurance.json"
    save_ledger(ledger, result)
    result["replays"] = evaluate(cases, controls, out / "replays", workers)
    result["ranking"] = rank(result["replays"], controls)
    save_ledger(ledger, result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=724701)
    parser.add_argument("--holdout-seed", type=int, default=725113)
    parser.add_argument("--workers", type=int, default=10)
    parser.add_argument(
        "--endurance",
        action="store_true",
        help="compare two checkpoints on new 24-turn ball profiles",
    )
    args = parser.parse_args()
    if (
        args.seed < 0
        or args.holdout_seed < 0
        or args.seed == args.holdout_seed
        or args.workers < 1
    ):
        parser.error("Use distinct nonnegative seeds and at least one worker.")
    args.out.mkdir(parents=True)
    if args.endurance:
        endurance(args.seed, args.out, args.workers)
        return
    training = sample_cases(args.seed, holdout=False)
    holdout = sample_cases(args.holdout_seed, holdout=True)
    for case in [*training, *holdout]:
        case["contact_measurement"] = measure(Ball(**case["ball"], tire_segments=384))
    result = {
        "scope": "Native MuJoCo learning screen. Simulated contact profiles use local compliance and friction proxies.",
        "seed": args.seed,
        "holdout_seed": args.holdout_seed,
        "material_intervals": {
            name: dict(zip(SETTINGS, bounds, strict=True))
            for name, bounds in MATERIALS.items()
        },
        "training": training,
        "holdout": holdout,
        "candidates": CANDIDATES,
    }
    ledger = args.out / "domain-randomization.json"
    save_ledger(ledger, result)
    fitted = evaluate(training, CANDIDATES, args.out / "training", args.workers)
    result["training_ranking"] = rank(fitted, CANDIDATES)
    winner = result["training_ranking"][0]["candidate"]
    result["selected_on_training"] = winner
    save_ledger(ledger, result)
    promoted = {
        name: gain
        for name, gain in CANDIDATES.items()
        if name in (winner, "wheel-estimate", "recenter")
    }
    tested = evaluate(holdout, promoted, args.out / "holdout", args.workers)
    result["heldout_ranking"] = rank(tested, promoted)
    save_ledger(ledger, result)


if __name__ == "__main__":
    main()
