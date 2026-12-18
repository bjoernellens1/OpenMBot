"""Find the smallest simulated clear geometry and compare sports-ball sizes."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path

import mujoco
import numpy as np

from sim.mujoco.ball_balance import Ball, Trial, SUPPORTS


def geometry(task):
    diameter, tread = task
    trial = Trial(Ball(diameter_mm=diameter, tire_segments=tread))
    return dict(diameter_mm=diameter, tire_segments=tread, **trial.geometry())


def release(task):
    diameter, mass, inertia, time_constant, damping, tread, dt = task
    ball = Ball(
        diameter_mm=diameter,
        mass_kg=mass,
        inertia_factor=inertia,
        contact_time_s=time_constant,
        contact_damping_ratio=damping,
        tire_segments=tread,
    )
    trial = Trial(ball, dt)
    release_rows = []
    for tilt in ((0.0, 0.0), (0.44, -0.33)):
        trial.reset(roll_deg=tilt[0], pitch_deg=tilt[1])
        min_clearance = min(trial.gap(geom) for geom in trial.chassis_geoms)
        first_chassis = None
        first_floor = None
        first_loss = None
        end = 0.0
        for _ in range(1500):
            trial.data.ctrl[:] = 0.0
            mujoco.mj_step(trial.model, trial.data, trial.physics_per_tick)
            mujoco.mj_forward(trial.model, trial.data)
            end = trial.data.time
            clearance = min(trial.gap(geom) for geom in trial.chassis_geoms)
            min_clearance = min(min_clearance, clearance)
            row = trial.trace(np.zeros(2))
            floor_pairs = [pair for pair in row["unwanted_support"] if "floor" in pair]
            if first_floor is None and floor_pairs:
                first_floor = dict(time_s=end, parts=floor_pairs)
            if first_chassis is None and clearance <= 0.0:
                nearest = min(trial.chassis_geoms, key=trial.gap)
                first_chassis = dict(
                    time_s=end,
                    clearance_m=clearance,
                    part=trial.model.geom(nearest).name,
                )
            if first_loss is None and set(row["support"]) != set(SUPPORTS):
                first_loss = dict(time_s=end, support=row["support"])
            if first_loss and (first_chassis or first_floor):
                break
        release_rows.append(
            dict(
                tilt_deg=tilt,
                minimum_clearance_m=min_clearance,
                first_ball_chassis_contact=first_chassis,
                first_robot_floor_contact=first_floor,
                first_support_loss=first_loss,
                tracked_s=end,
            )
        )
    return dict(
        diameter_mm=diameter,
        mass_kg=mass,
        inertia_factor=inertia,
        contact_time_s=time_constant,
        contact_damping_ratio=damping,
        tire_segments=tread,
        dt_s=dt,
        releases=release_rows,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out", type=Path, required=True, help="path for the JSON report"
    )
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        scan = list(pool.map(geometry, product(range(145, 176), (48, 384))))
        mins = {
            tread: min(
                r["diameter_mm"]
                for r in scan
                if r["valid"] and r["tire_segments"] == tread
            )
            for tread in (48, 384)
        }
        choices = (*range(min(mins.values()), 171), 175, 185, 200)
        sizes = [(d, 0.35) for d in choices] + [(220, 0.43), (240, 0.62)]
        cases = [
            (d, m, 2.0 / 3.0, time, damping, 384, dt)
            for d, m in sizes
            for time, damping in ((0.006, 1.0), (0.072, 0.38))
            for dt in (0.001, 0.0005)
        ]
        print("geometric minima", mins, flush=True)
        releases = list(pool.map(release, cases))
    args.out.write_text(
        json.dumps(dict(geometry=scan, releases=releases), indent=2) + "\n"
    )
