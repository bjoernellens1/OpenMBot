"""Train together on oval-ball releases with the MJX convex contact extension."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
import multiprocessing
from pathlib import Path
from time import perf_counter

import jax
import mujoco
import numpy as np

from screen_ball_initial_drift import sample
from sim.mujoco.ball_balance import Ball, Trial, WRITE_DT
from sim.mujoco.ball_learning import (
    ANCHOR_FEATURES,
    FEATURE_NAMES,
    make_training_model,
    native_replay,
    seeded_weights,
    starts,
    write_report,
)
from sim.mujoco.mjx_ellipsoid import register_ellipsoid_contacts
from train_ball_domain_mjx import material_batch

OVALITY = (0.005, 0.025)
TILT_DEG = (0.44, -0.33)


def apply_floor_fit(trial, fit):
    """Preserve the reference rolling-resistance ratio and angular decay time."""
    model = trial.model
    ball, floor = trial.ball_geom, trial.floor
    matched = ((model.pair_geom1 == ball) & (model.pair_geom2 == floor)) | (
        (model.pair_geom1 == floor) & (model.pair_geom2 == ball)
    )
    rolling, damping = fit["fitted_parameters"]
    model.pair_friction[matched, 3:5] = (
        rolling * trial.ball.radius / fit["reference_radius_m"]
    )
    spin = int(model.joint("sphere_free").dofadr[0]) + 3
    model.dof_damping[spin : spin + 3] = (
        damping * model.body_inertia[trial.sphere] / fit["reference_inertia_kg_m2"]
    )


def make_worlds(materials, rng, releases, *, ovality_range=OVALITY, floor_fit=None):
    material_names = tuple(dict.fromkeys(row["contact_profile"] for row in materials))
    cases = []
    worlds = []
    for i, material in enumerate(material_names):
        material_row = [row for row in materials if row["contact_profile"] == material][
            i
        ]
        first = sample(material_row, rng, ovality_range)
        others = [sample(material_row, rng, ovality_range) for _ in range(releases - 1)]
        ball = Ball(**first["ball"], axis_scale=first["axis_scale"])
        trial = Trial(ball)
        if floor_fit is not None:
            apply_floor_fit(trial, floor_fit)
        phases = [row["phase_deg"] for row in (first, *others)]
        velocities = [(0.0, 0.0), *(row["velocity_xy"] for row in others)]
        angles = np.r_[np.zeros((1, 2)), rng.uniform(-0.6, 0.6, (releases - 1, 2))]
        data, motors = starts(
            trial,
            angles,
            ball_velocities_xy=velocities,
            ball_phases_deg=phases,
            preload=True,
        )
        model = make_training_model(trial.model, fast_solver=True)
        worlds.append((trial, model, data, motors))
        cases.append(
            {
                "case": first["case"],
                "ball": first["ball"],
                "axis_scale": first["axis_scale"],
                "phase_deg": phases,
                "ball_velocity_xy_mps": velocities,
                "lean_deg": angles.tolist(),
            }
        )
        if floor_fit is not None:
            cases[-1]["floor_fit"] = floor_fit
    return cases, worlds


def robust_fitness(values, axis=-1):
    return (
        0.4 * np.mean(values, axis=axis)
        + 0.4 * np.quantile(values, 0.25, axis=axis)
        + 0.2 * np.min(values, axis=axis)
    )


def native_fitness(row, pose_fraction):
    return (
        (1 - pose_fraction) * (row["hold_s"] + row["posture_quality_s"])
        + pose_fraction * row["pose_quality_s"]
        - row["duty_cost_s"]
    )


def train(batch, report, out, *, rng, population, generations, initializer=None):
    baseline = np.pad(seeded_weights(300), ((0, 0), (0, len(ANCHOR_FEATURES))))
    anchor = baseline.copy()
    anchor[0, -1], anchor[1, -2] = 0.005, -0.012
    if initializer is not None:
        anchor = np.asarray(initializer, dtype=np.float32)
    mean = anchor.copy()
    spread = np.full_like(mean, 0.06)
    spread[:, 0] = 0.012
    spread[:, -2:] = (0.018, 0.013)
    best = anchor.copy()
    best_score = -np.inf
    candidates = {"initializer": baseline, "initial_anchor": anchor}
    for generation in range(generations):
        proposals = (
            mean + spread * rng.standard_normal((population, *mean.shape))
        ).astype(np.float32)
        proposals[:3] = [baseline, anchor, best]
        start = perf_counter()
        hold, fitness = (np.asarray(value) for value in batch(proposals))
        hold = hold.transpose((1, 0, 2)).reshape(population, -1)
        fitness = fitness.transpose((1, 0, 2)).reshape(population, -1)
        score = robust_fitness(fitness, axis=1)
        order = np.argsort(-score, kind="stable")
        leader = order[0]
        if score[leader] > best_score:
            best, best_score = proposals[leader].copy(), float(score[leader])
        elite = proposals[order[: max(3, population // 4)]]
        mean = 0.25 * mean + 0.75 * elite.mean(axis=0)
        spread = np.maximum(0.006, 0.45 * spread + 0.55 * elite.std(axis=0))
        for index in order:
            candidate = proposals[index]
            if not any(
                np.array_equal(candidate, saved) for saved in candidates.values()
            ):
                candidates[f"generation_{generation}"] = candidate.copy()
                break
        row = dict(
            generation=generation,
            leader_support_s=hold[leader].tolist(),
            initializer_support_s=hold[0].tolist(),
            leader_fitness=float(score[leader]),
            initializer_fitness=float(score[0]),
            elapsed_s=perf_counter() - start,
        )
        report["generations"].append(row)
        report["gpu_winner"] = best.tolist()
        report["candidates"] = {
            name: weights.tolist() for name, weights in candidates.items()
        }
        write_report(out / "training.json", report)
        print(json.dumps(row), flush=True)
    return candidates


def verify(job):
    name, weights, case, phase, speed, angle, duration, tread, trace_path = job
    ball = Ball(**case["ball"], axis_scale=case["axis_scale"], tire_segments=tread)
    trial = Trial(ball, dt=0.0005, ball_phase_deg=phase)
    if "floor_fit" in case:
        apply_floor_fit(trial, case["floor_fit"])
    kwargs = dict(preload=True, anchored_feedback=True, ball_velocity_xy=speed)
    if trace_path is None:
        replay = native_replay(trial, weights, angle, duration, **kwargs)
    else:
        with trace_path.open("w") as trace:
            replay = native_replay(
                trial, weights, angle, duration, trace=trace, **kwargs
            )
    return dict(
        name=name,
        case=case["case"],
        release_velocity_xy_mps=speed,
        phase_deg=phase,
        **replay,
    )


def rank(rows, duration):
    full = [row for row in rows if row["reason"] == "window_complete"]
    controlled = [
        row
        for row in full
        if row["peak_abs_heading_change_deg"] < 5.0
        and row["peak_drift_m"] < 0.05
        and row["terminal_quiet_s"] >= duration / 3.0
    ]
    return [
        len(controlled),
        len(full),
        float(np.median([row["hold_s"] for row in rows])),
        -float(np.median([row["peak_drift_m"] for row in rows])),
        -float(np.median([row["peak_abs_heading_change_deg"] for row in rows])),
    ]


def verify_all(
    training,
    heldout,
    candidates,
    out,
    *,
    workers,
    pose_reward_fraction=0.0,
    validation_duration=4.0,
):
    # Rank candidate changes on the training shapes at a finer solver step.
    train_jobs = []
    for (name, weights), case in product(candidates.items(), training):
        releases = zip(
            case["phase_deg"],
            case["ball_velocity_xy_mps"],
            case["lean_deg"],
            strict=True,
        )
        train_jobs.extend(
            (name, weights, case, phase, speed, angle, validation_duration, 192, None)
            for phase, speed, angle in releases
        )
    with ProcessPoolExecutor(
        max_workers=workers, mp_context=multiprocessing.get_context("spawn")
    ) as pool:
        native = list(pool.map(verify, train_jobs))
        groups = {
            name: [row for row in native if row["name"] == name] for name in candidates
        }
        scores = {
            name: rank(rows, validation_duration) for name, rows in groups.items()
        }
        pose_scores = {}
        if pose_reward_fraction:
            pose_scores = {
                name: float(
                    robust_fitness(
                        [native_fitness(row, pose_reward_fraction) for row in rows]
                    )
                )
                for name, rows in groups.items()
            }
        winner = max(
            scores,
            key=lambda name: (
                *scores[name][:2],
                pose_scores.get(name, 0.0),
                *scores[name][2:],
            ),
        )
        trace_dir = out / "holdout-traces"
        trace_dir.mkdir()
        long_jobs = []
        for name, case, moving in product(
            dict.fromkeys(("initializer", winner)), heldout, (False, True)
        ):
            speed = case["velocity_xy"] if moving else (0.0, 0.0)
            kind = "rolling" if moving else "rest"
            trace_path = trace_dir / f"{name}-{case['case']}-{kind}.jsonl"
            long_jobs.append(
                (
                    name,
                    candidates[name],
                    case,
                    case["phase_deg"],
                    speed,
                    TILT_DEG,
                    30.0,
                    768,
                    trace_path,
                )
            )
        held = list(pool.map(verify, long_jobs))
    result = dict(
        training_rank=scores,
        training_pose_fitness=pose_scores,
        native_selection_duration_s=validation_duration,
        selected=winner,
        native_training=native,
        heldout_summary={
            name: rank([r for r in held if r["name"] == name], 30.0)
            for name in dict.fromkeys(("initializer", winner))
        },
        native_holdout=held,
    )
    write_report(out / "native.json", result)
    print(
        json.dumps(
            dict(
                selected=winner,
                native_training=scores,
                heldout=result["heldout_summary"],
            )
        ),
        flush=True,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=Path, required=True)
    parser.add_argument("--holdout", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--generations", type=int, default=5)
    parser.add_argument("--population", type=int, default=12)
    parser.add_argument("--releases", type=int, default=4)
    parser.add_argument("--writes", type=int, default=120)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--seed", type=int, default=728815)
    parser.add_argument(
        "--floor-fit",
        type=Path,
        help="use a measured shell rolling fit in the reduced contact model",
    )
    parser.add_argument(
        "--training-ovality-scale",
        type=float,
        default=1.0,
        help="scale the training semiaxis variation while keeping the held-out shapes",
    )
    parser.add_argument(
        "--pose-reward-fraction",
        type=float,
        default=0.0,
        help="trade survival credit for floor position, heading and motion credit",
    )
    parser.add_argument(
        "--initializer",
        type=Path,
        help="JSON file containing a 2-by-13 policy weight array",
    )
    args = parser.parse_args()
    if (
        args.population < 4
        or args.releases < 2
        or min(args.generations, args.writes, args.workers) < 1
    ):
        parser.error(
            "Use a positive run length, at least four policies, and two releases."
        )
    if not np.isfinite(args.training_ovality_scale) or args.training_ovality_scale < 0:
        parser.error("Use a finite nonnegative training ovality scale.")
    if not 0.0 <= args.pose_reward_fraction <= 1.0:
        parser.error("Use a pose reward fraction in [0, 1].")
    initializer = None
    if args.initializer:
        initializer = np.asarray(
            json.loads(args.initializer.read_bytes()), dtype=np.float32
        )
        if (
            initializer.shape != (2, len(FEATURE_NAMES) + len(ANCHOR_FEATURES))
            or not np.isfinite(initializer).all()
        ):
            parser.error("Use a finite 2-by-13 policy weight array.")
    if jax.default_backend() not in ("rocm", "gpu", "cuda"):
        parser.error("A GPU backend is required.")
    args.out.mkdir(parents=True, exist_ok=False)
    domain = json.loads(args.domain.read_bytes())
    heldout = json.loads(args.holdout.read_bytes())["cases"]
    floor_fit = None
    if args.floor_fit:
        source = json.loads(args.floor_fit.read_bytes())
        floor_fit = {
            key: source[key]
            for key in (
                "fitted_parameters",
                "reference_radius_m",
                "reference_inertia_kg_m2",
            )
        }
        heldout = [dict(case, floor_fit=floor_fit) for case in heldout]
    rng = np.random.default_rng(args.seed)
    register_ellipsoid_contacts()
    ovality_range = tuple(bound * args.training_ovality_scale for bound in OVALITY)
    cases, worlds = make_worlds(
        domain["training"],
        rng,
        args.releases,
        ovality_range=ovality_range,
        floor_fit=floor_fit,
    )
    batch = material_batch(
        worlds,
        args.writes,
        hold_position=True,
        anchored_feedback=True,
        pose_reward_fraction=args.pose_reward_fraction,
    )
    report = dict(
        backend=jax.default_backend(),
        devices=list(map(str, jax.devices())),
        mujoco=mujoco.__version__,
        seed=args.seed,
        features=list(FEATURE_NAMES + ANCHOR_FEATURES),
        population=args.population,
        episodes_per_generation=args.population * len(worlds) * args.releases,
        horizon_s=args.writes * WRITE_DT,
        pose_reward_fraction=args.pose_reward_fraction,
        training_ovality_range=ovality_range,
        floor_fit=floor_fit,
        search_initializer=initializer.tolist() if initializer is not None else None,
        cases=cases,
        generations=[],
    )
    print(
        json.dumps({key: value for key, value in report.items() if key != "cases"}),
        flush=True,
    )
    candidates = train(
        batch,
        report,
        args.out,
        rng=rng,
        population=args.population,
        generations=args.generations,
        initializer=initializer,
    )
    verify_all(
        cases,
        heldout,
        candidates,
        args.out,
        workers=args.workers,
        pose_reward_fraction=args.pose_reward_fraction,
        validation_duration=max(4.0, args.writes * WRITE_DT),
    )


if __name__ == "__main__":
    main()
