"""Explore stock-length motor pulses timed to ball loading and release."""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
import gzip
from itertools import product
import json
from pathlib import Path

import numpy as np

from screen_ball_backflip import bench, rollout


PULSE_WRITES = (1, 2, 3, 5, 8)
HORIZON_WRITES = 46
FLIGHT_BUDGET = 72
MATERIALS = ((0.054, 0.4), (0.054, 0.20), (0.090, 0.14))
SIZES = ((450, 1.05), (600, 1.45))


def preparations(limit):
    schedules = {"rest": np.zeros((HORIZON_WRITES, 2))}
    for direction in (-1.0, 1.0):
        for width in (3, 6, 9):
            actions = np.zeros(HORIZON_WRITES)
            actions[:width] = direction
            actions[width + 2 : 2 * width + 2] = -direction
            actions[2 * width + 4 : 3 * width + 4] = direction
            schedules[f"pump-{direction:+g}-{width}"] = np.repeat(
                actions[:, None] * limit, 2, axis=1
            )
    return schedules


def opportunities(phases):
    """Retain a clock grid and exact writes around support unloading peaks."""
    eligible = [
        row
        for row in phases
        if row["supported"] and row["near_top"] and row["write"] <= 34
    ]
    by_write = {row["write"]: row for row in eligible}
    starts = {0, *[row["write"] for row in eligible if row["write"] % 5 == 0]}
    unloading = []
    for row in eligible:
        previous = by_write.get(row["write"] - 1)
        if previous is None:
            continue
        depth = row["support_depth_m"] + row["floor_depth_m"]
        old_depth = previous["support_depth_m"] + previous["floor_depth_m"]
        if old_depth > depth:
            unloading.append((old_depth - depth, row["upward_mps"], row["write"]))
    picks = sorted(unloading, reverse=True)[:3]
    for _, _, center in picks:
        starts.update(
            write for write in (center - 1, center, center + 1) if write in by_write
        )
    return sorted(starts), [write for _, _, write in picks]


def pulse(preparation, start, duration, direction, aftermath, cap):
    commands = preparation.copy()
    commands[start:] = 0.0
    end = start + duration
    commands[start:end] = direction * cap
    if aftermath == "counter":
        commands[end : end + duration] = -direction * cap
    return commands


def evaluate(trial, initial, schedule, start_write=0):
    launch = {}
    report = rollout(
        trial, initial, schedule, 1, launch=launch, launch_from_s=start_write * 0.020
    )
    return {**report, **launch}


def rank(result):
    return (
        result["full_backward_flip"],
        result["upward_launch_with_inversion"],
        result["upward_launch"],
        result["inverted_in_air"],
        600.0 * result["qualifying_airborne_com_rise_m"]
        + 2.0 * result["qualifying_airborne_com_upward_mps"]
        + 0.010 * result["peak_airborne_backward_deg"]
        + 0.025 * result["qualifying_airborne_rotation_deg"]
        + 0.002 * result["peak_backward_deg"]
        + 0.35 * result["supported_com_upward_mps"],
    )


def compare_resolution(properties, cap, schedule, start_write):
    trials = []
    for dt, tread in ((0.001, 48), (0.0005, 48), (0.0005, 384)):
        trial, initial = bench(*properties, cap, dt, tread)
        trials.append(
            dict(
                dt_s=dt,
                tire_segments=tread,
                result=evaluate(trial, initial, schedule, start_write),
            )
        )
    return trials


def experiment(task):
    properties, cap, out, seed, refinement_count = task
    out.mkdir()
    trial, initial = bench(*properties, cap)
    rng = np.random.default_rng(seed)
    candidates = []
    seen = set()
    durations = Counter()
    flight_durations = Counter()
    timing_by_preparation = {}
    schedules = preparations(cap)

    def test(commands, metadata, ledger):
        signature = commands.tobytes()
        if signature in seen:
            return
        seen.add(signature)
        result = evaluate(trial, initial, commands, metadata.get("start_write", 0))
        row = dict(**metadata, result=result)
        ledger.write(json.dumps(row) + "\n")
        candidates.append((result, commands, metadata))
        if metadata["stage"] != "preparation":
            duration = metadata["pulse_writes"]
            durations[duration] += 1
            if result["upward_launch"]:
                flight_durations[duration] += 1

    with gzip.open(out / "candidate-ledger.jsonl.gz", "wt", compresslevel=2) as ledger:
        for name, actions in schedules.items():
            phases = []
            rollout(trial, initial, actions, 1, phases=phases)
            starts, release = opportunities(phases)
            timing_by_preparation[name] = dict(
                tested_start_writes=starts, rebound_centers=release
            )
            test(actions, dict(stage="preparation", preparation=name), ledger)
            for start, duration, direction, aftermath in product(
                starts, PULSE_WRITES, (-1, 1), ("coast", "counter")
            ):
                commands = pulse(actions, start, duration, direction, aftermath, cap)
                test(
                    commands,
                    dict(
                        stage="timing",
                        preparation=name,
                        start_write=start,
                        pulse_writes=duration,
                        direction=direction,
                        aftermath=aftermath,
                    ),
                    ledger,
                )
            ledger.flush()
            print(
                json.dumps(
                    dict(
                        profile=properties,
                        duty_cap=cap,
                        preparation=name,
                        completed_rollouts=len(seen),
                    )
                ),
                flush=True,
            )
        # Keep the preparation and refine switches around the best launches on the 20 ms grid.
        timed = [row for row in candidates if row[2]["stage"] == "timing"]
        leaders = sorted(timed, key=lambda row: rank(row[0]), reverse=True)[:8]
        for index in range(refinement_count):
            _, _, recipe = leaders[index % len(leaders)]
            name = recipe["preparation"]
            start = int(np.clip(recipe["start_write"] + rng.integers(-2, 3), 0, 35))
            duration = int(np.clip(recipe["pulse_writes"] + rng.integers(-2, 3), 1, 8))
            direction, aftermath = recipe["direction"], recipe["aftermath"]
            amplitude = float(rng.choice((0.60, 0.75, 0.90, 1.0)))
            commands = pulse(
                schedules[name], start, duration, direction, aftermath, cap * amplitude
            )
            test(
                commands,
                dict(
                    stage="refinement",
                    preparation=name,
                    start_write=start,
                    pulse_writes=duration,
                    direction=direction,
                    aftermath=aftermath,
                    pulse_fraction=amplitude,
                ),
                ledger,
            )
    winner, actions, recipe = max(candidates, key=lambda row: rank(row[0]))
    shortest = sorted(
        (
            row
            for row in candidates
            if row[2]["stage"] != "preparation" and row[0]["upward_launch"]
        ),
        key=lambda row: (
            row[2]["pulse_writes"],
            -row[0]["qualifying_airborne_com_rise_m"],
        ),
    )
    with (out / "best-trace.jsonl").open("w") as trace:
        repeated = {}
        replay = rollout(
            trial,
            initial,
            actions,
            1,
            trace=trace,
            launch=repeated,
            launch_from_s=recipe.get("start_write", 0) * 0.020,
        )
    if {**replay, **repeated} != winner:
        raise RuntimeError(
            "The timed launch candidate did not replay deterministically"
        )
    shortest_witness = None
    if shortest:
        selected, short_actions, short_recipe = shortest[0]
        shortest_witness = dict(
            result=selected,
            recipe=short_recipe,
            duty_by_write=short_actions.tolist(),
            resolution_replays=compare_resolution(
                properties, cap, short_actions, short_recipe["start_write"]
            ),
        )
    result = dict(
        profile=properties,
        duty_cap=cap,
        rollout_count=len(seen),
        seed=seed,
        preparations=timing_by_preparation,
        tested_pulse_lengths=durations,
        upward_launch_pulse_lengths=flight_durations,
        in_air_inversions=sum(row[0]["inverted_in_air"] for row in candidates),
        full_flips=sum(row[0]["full_backward_flip"] for row in candidates),
        best=dict(
            result=winner,
            recipe=recipe,
            duty_by_write=actions.tolist(),
            resolution_replays=compare_resolution(
                properties, cap, actions, recipe.get("start_write", 0)
            ),
        ),
        shortest_upward_launch=shortest_witness,
    )
    (out / "timing.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument(
        "--profile-count", type=int, default=len(MATERIALS) * len(SIZES) * 2
    )
    parser.add_argument("--refinement-rollouts", type=int, default=FLIGHT_BUDGET)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    profiles = [
        (
            (diameter, mass, contact, damping),
            cap,
            args.out / f"case-{index:02d}",
            732109 + index,
            args.refinement_rollouts,
        )
        for index, ((diameter, mass), (contact, damping), cap) in enumerate(
            product(SIZES, MATERIALS, (0.23, 1.0))
        )
    ][: args.profile_count]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = []
        for f in as_completed([pool.submit(experiment, task) for task in profiles]):
            result = f.result()
            results.append(result)
            print(
                json.dumps(
                    {
                        key: result[key]
                        for key in (
                            "profile",
                            "duty_cap",
                            "rollout_count",
                            "full_flips",
                            "upward_launch_pulse_lengths",
                            "in_air_inversions",
                        )
                    },
                    indent=None,
                ),
                flush=True,
            )
    (args.out / "timing-screen.json").write_text(
        json.dumps(
            dict(
                results=sorted(
                    results, key=lambda row: (row["profile"], row["duty_cap"])
                ),
                total_rollouts=sum(row["rollout_count"] for row in results),
                full_flips=sum(row["full_flips"] for row in results),
                write_interval_s=0.020,
            ),
            indent=2,
        )
        + "\n"
    )


if __name__ == "__main__":
    main()
