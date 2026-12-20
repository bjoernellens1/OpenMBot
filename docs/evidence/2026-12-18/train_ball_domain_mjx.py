"""Fit one short-horizon MJX balance policy across sampled ball profiles."""

import argparse
import json
from pathlib import Path
from time import perf_counter

import jax
import jax.numpy as jnp
import numpy as np

from sim.mujoco.ball_balance import Ball, Trial
from sim.mujoco.ball_learning import (
    ANCHOR_FEATURES,
    FEATURE_NAMES,
    HELD_OUT,
    balance_pitch_target,
    make_balance_episode,
    make_rollout,
    make_training_model,
    replay_suite,
    seeded_weights,
    select_by_native_replay,
    starts,
    write_report,
)


def material_batch(worlds, writes, *, hold_position, anchored_feedback=False,
                   pose_reward_fraction=0.):
    models = [model for _, model, _, _ in worlds]
    if any(model.nhfield for model in models):
        raise ValueError(
            "Material batching requires a plane floor without heightfields."
        )
    # This static radius table is used for heightfield collision patches only.
    # The dynamic geom_rbound and the rest of each ball model remain per world.
    radius_table = models[0]._impl.geom_rbound_hfield
    models = [
        model.replace(_impl=model._impl.replace(geom_rbound_hfield=radius_table))
        for model in models
    ]
    flattened = [jax.tree.flatten(model) for model in models]
    topology = flattened[0][1]
    if any(tree != topology for _, tree in flattened):
        raise ValueError(
            "Material batching requires the same robot and contact topology."
        )
    packed, axes = [], []
    for leaves in zip(*(leaves for leaves, _ in flattened), strict=True):
        same = all(np.array_equal(leaves[0], leaf) for leaf in leaves[1:])
        packed.append(leaves[0] if same else jnp.stack(leaves))
        axes.append(None if same else 0)
    batched = jax.tree.unflatten(topology, packed)
    model_axes = jax.tree.unflatten(topology, axes)
    episode = make_balance_episode(
        worlds[0][0],
        writes,
        hold_position=hold_position,
        anchored_feedback=anchored_feedback,
        pose_reward_fraction=pose_reward_fraction,
    )
    releases = jax.vmap(episode, in_axes=(None, 0, 0, None, None))
    candidates = jax.vmap(releases, in_axes=(None, None, None, 0, None))
    evaluate = jax.vmap(candidates, in_axes=(model_axes, 0, 0, None, 0))
    data = jax.tree.map(
        lambda *arrays: jnp.stack(arrays), *(world[2] for world in worlds)
    )
    motors = jax.tree.map(
        lambda *arrays: jnp.stack(arrays), *(world[3] for world in worlds)
    )
    pitch = jnp.asarray([balance_pitch_target(world[0]) for world in worlds])

    @jax.jit
    def batch(weights):
        return evaluate(batched, data, motors, weights, pitch)

    return batch


def native_rank(row):
    return (
        row["controlled_starts"],
        row["completed_starts"],
        row["min_hold_s"],
        row["mean_hold_s"],
        -row["peak_abs_heading_change_deg"],
        -row["worst_endpoint_displacement_m"],
    )


def select_across_models(cases, candidates, angles, *, anchored_feedback=False):
    duration = 3.0
    evaluated = {}
    for row in cases:
        _, scores = select_by_native_replay(
            Trial(Ball(**row["ball"])),
            candidates,
            angles,
            duration,
            anchored_feedback=anchored_feedback,
            ball_velocities_xy=row.get("release_ball_velocities_xy_mps"),
        )
        evaluated[row["case"]] = scores["candidates"]
    ranking = []
    for index, (source, _) in enumerate(candidates):
        column = [rows[index] for rows in evaluated.values()]
        trials = [trial for row in column for trial in row["replays"]]
        ranking.append(
            {
                "source": source,
                "controlled_starts": sum(
                    trial["reason"] == "window_complete"
                    and trial["peak_abs_heading_change_deg"] < 5.0
                    for trial in trials
                ),
                "completed_starts": sum(row["completed_starts"] for row in column),
                "min_hold_s": min(row["min_hold_s"] for row in column),
                "mean_hold_s": float(np.mean([row["mean_hold_s"] for row in column])),
                "peak_abs_heading_change_deg": max(
                    row["peak_abs_heading_change_deg"] for row in column
                ),
                "worst_endpoint_displacement_m": max(
                    trial["sphere_displacement_m"] for trial in trials
                ),
            }
        )
    index = max(range(len(ranking)), key=lambda i: native_rank(ranking[i]))
    return candidates[index][1], {
        "source": ranking[index]["source"],
        "duration_s": duration,
        "heading_limit_deg": 5.0,
        "aggregate": ranking,
        "by_case": evaluated,
    }


def initial_velocities(seed, count, maximum):
    rng = np.random.default_rng(seed)
    bearing = rng.uniform(-np.pi, np.pi, count)
    speed = rng.uniform(0.25 * maximum, maximum, count)
    speed[0] = 0.0
    return np.column_stack((speed * np.cos(bearing), speed * np.sin(bearing))).tolist()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=724711)
    parser.add_argument("--writes", type=int, default=120)
    parser.add_argument("--population", type=int, default=8)
    parser.add_argument(
        "--max-placement-speed",
        type=float,
        default=0.0,
        help="maximum randomized rolling speed at reset in m/s",
    )
    parser.add_argument(
        "--tire-segments",
        type=int,
        default=Ball.tire_segments,
        help="circumferential tyre collision segments in training and native verification",
    )
    parser.add_argument(
        "--hold-position",
        action="store_true",
        help="score ball displacement and heading departure alongside balance",
    )
    parser.add_argument(
        "--batch-materials",
        action="store_true",
        help="evaluate all ball models together on the GPU",
    )
    parser.add_argument(
        "--anchored-feedback",
        action="store_true",
        help="give the policy integrated gyro heading and cumulative mean wheel angle",
    )
    args = parser.parse_args()
    if jax.default_backend() not in ("gpu", "rocm", "cuda"):
        parser.error("A GPU backend is required.")
    if args.writes < 1:
        parser.error("Use a positive number of motor writes per trial.")
    if args.population < 4:
        parser.error("Use at least four policies per generation.")
    if args.tire_segments < Ball.tire_segments:
        parser.error(f"Use at least {Ball.tire_segments} tyre collision segments.")
    if not np.isfinite(args.max_placement_speed) or args.max_placement_speed < 0.0:
        parser.error("Use a finite nonnegative placement speed.")
    domain = json.loads(args.domain.read_text())
    materials = list(
        dict.fromkeys(row["contact_profile"] for row in domain["training"])
    )
    sampled = [
        [row for row in domain["training"] if row["contact_profile"] == material][index]
        for index, material in enumerate(materials)
    ]
    cases = [
        dict(row, ball=dict(row["ball"], tire_segments=args.tire_segments))
        for row in sampled
    ]
    angles = [(0.0, 0.0), (-0.55, 0.0), (0.55, 0.0)]
    if args.max_placement_speed:
        for row in cases:
            row["release_ball_velocities_xy_mps"] = initial_velocities(
                row["push_seed"] + args.seed, len(angles), args.max_placement_speed
            )
    population, writes, generations = args.population, args.writes, 2
    worlds = []
    for row in cases:
        trial = Trial(Ball(**row["ball"]))
        if not trial.geometry()["valid"]:
            raise ValueError(
                f"{row['case']} has no collision-clear three-contact initialization"
            )
        model = make_training_model(trial.model, fast_solver=True)
        data, motors = starts(
            trial, angles, ball_velocities_xy=row.get("release_ball_velocities_xy_mps")
        )
        worlds.append((trial, model, data, motors))
    if args.batch_materials:
        batch = material_batch(
            worlds,
            writes,
            hold_position=args.hold_position,
            anchored_feedback=args.anchored_feedback,
        )
    else:
        runners = [
            (
                make_rollout(
                    trial,
                    model,
                    writes,
                    hold_position=args.hold_position,
                    anchored_feedback=args.anchored_feedback,
                ),
                data,
                motors,
            )
            for trial, model, data, motors in worlds
        ]

    args.out.mkdir(parents=True)
    target = args.out / "mjx-material-policy.json"
    result = {
        "scope": "Short-horizon balance training. Each candidate is evaluated on all training ball models.",
        "devices": [str(device) for device in jax.devices()],
        "seed": args.seed,
        "sample_seed": domain["seed"],
        "ball_models": cases,
        "release_angles_deg": angles,
        "max_placement_speed_mps": args.max_placement_speed,
        "population": population,
        "world_evaluations_per_generation": population * len(angles) * len(worlds),
        "writes_per_world": writes,
        "tire_segments": args.tire_segments,
        "hold_position_reward": args.hold_position,
        "batched_materials": args.batch_materials,
        "features": list(
            FEATURE_NAMES + (ANCHOR_FEATURES if args.anchored_feedback else ())
        ),
        "solver": {"iterations": 5, "line_search_iterations": 12},
        "generations": [],
    }

    def save():
        write_report(target, result)

    save()
    rng = np.random.default_rng(args.seed)
    initializer = seeded_weights(300)
    if args.anchored_feedback:
        initializer = np.pad(initializer, ((0, 0), (0, len(ANCHOR_FEATURES))))
    anchor_seed = initializer.copy()
    if args.anchored_feedback:
        anchor_seed[1, -2] = -0.012
        anchor_seed[0, -1] = 0.005
    mean = anchor_seed.copy()
    best = anchor_seed.copy()
    best_score = -np.inf
    candidates = {initializer.tobytes(): ("initializer", initializer)}
    if args.anchored_feedback:
        candidates[anchor_seed.tobytes()] = ("anchored seed", anchor_seed)
    spread = np.full_like(mean, 0.065)
    if args.anchored_feedback:
        spread[:, -2:] = (0.020, 0.012)
    for generation in range(generations):
        proposals = (
            mean + spread * rng.standard_normal((population, *mean.shape))
        ).astype(np.float32)
        proposals[0] = best
        proposals[1] = 0.0
        if args.anchored_feedback:
            proposals[2] = initializer
        if args.batch_materials:
            start = perf_counter()
            holds, score_rows = (np.asarray(part) for part in batch(proposals))
            print(
                generation,
                "material-batch",
                jax.devices()[0],
                round(perf_counter() - start, 3),
                flush=True,
            )
            scores = score_rows.transpose((1, 0, 2)).reshape(population, -1)
        else:
            holds, score_rows = [], []
            for row, (rollout, data, motors) in zip(cases, runners, strict=True):
                start = perf_counter()
                hold, score = (
                    np.asarray(part) for part in rollout(data, motors, proposals)
                )
                holds.append(hold)
                score_rows.append(score)
                print(
                    generation,
                    row["case"],
                    jax.devices()[0],
                    round(perf_counter() - start, 3),
                    flush=True,
                )
            scores = np.concatenate(score_rows, axis=1)
        robust = 0.6 * scores.min(axis=1) + 0.4 * scores.mean(axis=1)
        order = np.argsort(robust)[::-1]
        for rank, index in enumerate(order[:2], start=1):
            proposal = proposals[index].copy()
            candidates.setdefault(
                proposal.tobytes(), (f"generation {generation} rank {rank}", proposal)
            )
        if robust[order[0]] > best_score:
            best, best_score = proposals[order[0]].copy(), robust[order[0]]
        mean = 0.25 * mean + 0.75 * np.mean(proposals[order[:2]], axis=0)
        result["generations"].append(
            {
                "generation": generation,
                "best_score": float(robust[order[0]]),
                "leader_support_s_by_material_and_release": np.stack(holds)[
                    :, order[0], :
                ].tolist(),
            }
        )
        result["weights"] = best.tolist()
        save()

    result["mjx_best_weights"] = result["weights"]
    result["native_candidates"] = {
        name: weights.tolist() for name, weights in candidates.values()
    }
    best, result["native_selection"] = select_across_models(
        cases,
        list(candidates.values()),
        angles,
        anchored_feedback=args.anchored_feedback,
    )
    result["weights"] = best.tolist()
    result["native_holdout"] = []
    for row in domain["holdout"]:
        ball = dict(row["ball"], tire_segments=args.tire_segments)
        trial = Trial(Ball(**ball))
        velocities = None
        if args.max_placement_speed:
            velocities = initial_velocities(
                row["push_seed"] + args.seed,
                len(HELD_OUT) + 1,
                args.max_placement_speed,
            )
        result["native_holdout"].append(
            {
                "case": row["case"],
                "ball": ball,
                "release_ball_velocities_xy_mps": velocities,
                "replays": replay_suite(
                    trial,
                    best,
                    3.0,
                    anchored_feedback=args.anchored_feedback,
                    ball_velocities_xy=velocities,
                ),
                "initializer": replay_suite(
                    trial,
                    initializer,
                    3.0,
                    anchored_feedback=args.anchored_feedback,
                    ball_velocities_xy=velocities,
                ),
            }
        )
    save()


if __name__ == "__main__":
    main()
