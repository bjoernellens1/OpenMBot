"""Recheck motor pulse length and timing against no-pulse controls."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path

import numpy as np

from screen_ball_backflip import bench
from screen_ball_flip_timing import evaluate, preparations, pulse


def schedules(cap, recipe):
    preparation = preparations(cap)[recipe["preparation"]]
    start = recipe["start_write"]
    duration = recipe["pulse_writes"]
    direction = recipe["direction"]
    active = pulse(
        preparation,
        start,
        duration,
        direction,
        recipe["aftermath"],
        cap * recipe.get("pulse_fraction", 1.0),
    )
    omitted = active.copy()
    omitted[start : start + duration] = 0.0
    prefix_only = active.copy()
    prefix_only[start:] = 0.0
    pulse_only = active.copy()
    pulse_only[:start] = 0.0
    onset = start
    while onset > 0 and np.sign(active[onset - 1, 0]) == direction:
        onset -= 1
    return dict(
        active=active,
        omitted=omitted,
        prefix_only=prefix_only,
        pulse_only=pulse_only,
        contiguous_kick_writes=start + duration - onset,
    )


def probe(task):
    properties, cap, recipe = task
    variants = schedules(cap, recipe)
    trial, initial = bench(*properties, cap, 0.0005, 384)
    start = recipe["start_write"]
    active = evaluate(trial, initial, variants["active"], start)
    row = dict(
        recipe=recipe,
        active=active,
        contiguous_kick_writes=variants["contiguous_kick_writes"],
    )
    if active["upward_launch"]:
        omitted = evaluate(trial, initial, variants["omitted"], start)
        prefix_only = evaluate(trial, initial, variants["prefix_only"], start)
        row.update(
            omitted=omitted,
            prefix_only=prefix_only,
            burst_dependent=not omitted["upward_launch"]
            and not prefix_only["upward_launch"],
        )
    return row


def verify(properties, cap, row):
    recipe = row["recipe"]
    variants = schedules(cap, recipe)
    checked = []
    for dt, tread in ((0.001, 48), (0.0005, 48), (0.0005, 384)):
        trial, initial = bench(*properties, cap, dt, tread)
        comparison = {
            label: evaluate(trial, initial, variants[label], recipe["start_write"])
            for label in ("active", "omitted", "prefix_only", "pulse_only")
        }
        passed = comparison["active"]["upward_launch"] and not any(
            comparison[label]["upward_launch"] for label in ("omitted", "prefix_only")
        )
        checked.append(
            dict(dt_s=dt, tire_segments=tread, burst_dependent=passed, **comparison)
        )
    diameter, mass, contact, _ = properties
    normal_damping = 0.4 if contact < 0.07 else 0.36
    trial, initial = bench(diameter, mass, contact, normal_damping, cap, 0.0005, 384)
    normal_contact = evaluate(trial, initial, variants["active"], recipe["start_write"])
    return dict(
        recipe=recipe,
        contiguous_kick_writes=variants["contiguous_kick_writes"],
        verified_all_resolutions=all(r["burst_dependent"] for r in checked),
        damping_control=normal_damping,
        damping_control_result=normal_contact,
        resolution_replays=checked,
        duty_by_write=variants["active"].tolist(),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--case", type=Path, required=True, help="timing.json from the phase search"
    )
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    source = json.loads(args.case.read_bytes())
    properties, cap = tuple(source["profile"]), source["duty_cap"]
    witness = source["shortest_upward_launch"]
    if witness is None:
        parser.error("this case has no upward launch to audit")
    original = witness["recipe"]
    center = original["start_write"]
    frames = range(max(0, center - 4), min(35, center + 4) + 1)
    tasks = [
        (
            properties,
            cap,
            dict(
                original,
                start_write=start,
                pulse_writes=duration,
                pulse_fraction=amplitude,
                aftermath=aftermath,
            ),
        )
        for start, duration, amplitude, aftermath in product(
            frames, range(1, 9), (0.75, 0.90, 1.0), ("coast", "counter")
        )
    ]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(probe, tasks))
    qualifying = sorted(
        [row for row in rows if row.get("burst_dependent")],
        key=lambda r: (
            r["contiguous_kick_writes"],
            r["recipe"]["pulse_writes"],
            -r["active"]["qualifying_airborne_com_rise_m"],
        ),
    )
    verified = [verify(properties, cap, row) for row in qualifying[:12]]
    shortest = next((row for row in verified if row["verified_all_resolutions"]), None)
    if shortest:
        trial, initial = bench(*properties, cap, 0.0005, 384)
        expected = shortest["resolution_replays"][-1]["active"]
        assert (
            evaluate(
                trial,
                initial,
                np.array(shortest["duty_by_write"]),
                shortest["recipe"]["start_write"],
            )
            == expected
        )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    report = dict(
        profile=properties,
        duty_cap=cap,
        candidate_schedules=len(rows),
        fine_resolution_upward_launches=sum(
            row["active"]["upward_launch"] for row in rows
        ),
        fine_resolution_burst_dependent=len(qualifying),
        tested_starts=list(frames),
        shortest_verified=shortest,
        best_fine=qualifying[:12],
        tested_across_resolutions=verified,
    )
    args.out.write_text(json.dumps(report, indent=2) + "\n")
    print(
        json.dumps(
            {
                key: report[key]
                for key in (
                    "profile",
                    "candidate_schedules",
                    "fine_resolution_burst_dependent",
                )
            },
            indent=None,
        ),
        flush=True,
    )


if __name__ == "__main__":
    main()
