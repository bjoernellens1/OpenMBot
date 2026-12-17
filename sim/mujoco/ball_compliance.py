"""Measure contact compression and rebound for a free hollow sphere."""

import argparse
from dataclasses import asdict
import json
import math

import mujoco
import numpy as np

from sim.mujoco.ball_balance import Ball, Trial
from sim.mujoco.ball_controls import support_signature


INFLATABLE = Ball(diameter_mm=450, mass_kg=1.05, inertia_factor=2/3,
                  contact_time_s=.072, contact_damping_ratio=.38)


def measure(ball, drop_height_m=.05, dt=.001):
    """Drop the sphere alone, then measure its compression under the stock robot."""
    trial = Trial(ball, dt)
    model, data = trial.model, trial.data
    ball_height = trial.ball_qpos + 2
    ball_vertical_rate = int(model.joint("sphere_free").dofadr[0]) + 2

    data.qpos[trial.base_qpos] += 3.
    data.qpos[ball_height] = ball.radius + drop_height_m
    mujoco.mj_forward(model, data)
    touched_floor = False
    first_rebound = None
    for _ in range(round(1.25/dt)):
        mujoco.mj_step(model, data)
        floor_contact = any(
            {contact.geom1, contact.geom2} == {trial.floor, trial.ball_geom}
            for contact in data.contact
        )
        if floor_contact:
            touched_floor = True
        elif touched_floor and data.qvel[ball_vertical_rate] > 0.:
            height = float(data.qpos[ball_height] - ball.radius)
            first_rebound = max(first_rebound or 0., height)
        elif first_rebound is not None and data.qvel[ball_vertical_rate] < 0.:
            break
    rebound = first_rebound or 0.
    if not touched_floor:
        raise RuntimeError("The sphere never contacted the floor within the drop window")

    trial.reset()
    normal_force = np.zeros(6)
    chassis_contact = False
    supported_steps = 0
    for _ in range(round(.7/dt)):
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        support = support_signature(trial, normal_force)
        chassis_contact |= support < 0
        supported_steps += support >= 0 and support & 3 == 3

    return {
        "ball": asdict(ball),
        "physics_step_s": dt,
        "drop_height_m": drop_height_m,
        "first_rebound_height_m": rebound,
        "effective_restitution": math.sqrt(rebound/drop_height_m),
        "loaded_floor_contact_compression_m": float(ball.radius - data.qpos[ball_height]),
        "loaded_two_tyre_support_s": supported_steps*dt,
        "loaded_chassis_contact": chassis_contact,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--diameter", type=int, default=INFLATABLE.diameter_mm)
    parser.add_argument("--mass", type=float, default=INFLATABLE.mass_kg)
    parser.add_argument("--contact-time-s", type=float, default=INFLATABLE.contact_time_s)
    parser.add_argument("--contact-damping-ratio", type=float, default=INFLATABLE.contact_damping_ratio)
    parser.add_argument("--tire-segments", type=int, default=INFLATABLE.tire_segments)
    parser.add_argument("--drop-height-m", type=float, default=.05)
    parser.add_argument("--dt", type=float, choices=(.001, .0005, .00025), default=.001)
    args = parser.parse_args()
    values = (args.diameter, args.mass, args.contact_time_s, args.contact_damping_ratio, args.drop_height_m)
    if not all(math.isfinite(value) and value > 0. for value in values):
        parser.error("Sphere and drop parameters must be finite and positive")
    if args.tire_segments < Ball.tire_segments:
        parser.error(f"Use at least {Ball.tire_segments} tyre collision segments")
    ball = Ball(diameter_mm=args.diameter, mass_kg=args.mass, inertia_factor=2/3,
                contact_time_s=args.contact_time_s, contact_damping_ratio=args.contact_damping_ratio,
                tire_segments=args.tire_segments)
    print(json.dumps(measure(ball, args.drop_height_m, args.dt), indent=2))


if __name__ == "__main__":
    main()
