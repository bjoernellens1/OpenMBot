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


def measure_elastic(profile_name: str = "nominal", *, dt: float = 0.001, depress_m: float = 0.008):
    """Run drop, static compression, heave ring-down, wheel-coupling, and energy audit."""
    from sim.mujoco.ball_elastic import ElasticBallConfig, ElasticTrial, ball_from_profile
    from sim.mujoco.ball_profiles import provisional_profiles
    from sim.mujoco.ball_sysid import PassiveCapture, identify_ringdown

    profile = provisional_profiles()[profile_name]
    ball = ball_from_profile(profile)
    elastic = ElasticBallConfig.from_profile(profile)

    with ElasticTrial(ball, elastic, dt) as trial:
        model, data = trial.model, trial.data
        ball_height = trial.ball_qpos + 2
        ball_vz_dof = trial.ball_dof + 2

        # 1. Free-ball drop test (5 cm).
        drop_height_m = 0.05
        data.qpos[trial.base_qpos] += 3.0
        data.qpos[ball_height] = ball.radius + drop_height_m
        mujoco.mj_forward(model, data)
        touched_floor = False
        first_rebound = None
        for _ in range(round(1.25 / dt)):
            mujoco.mj_step(model, data)
            floor_contact = any(
                {contact.geom1, contact.geom2} == {trial.floor, trial.ball_geom}
                for contact in data.contact
            )
            if floor_contact:
                touched_floor = True
            elif touched_floor and data.qvel[ball_vz_dof] > 0.0:
                first_rebound = max(first_rebound or 0.0, float(data.qpos[ball_height] - ball.radius))
            elif first_rebound is not None and data.qvel[ball_vz_dof] < 0.0:
                break
        rebound = first_rebound or 0.0

        # 2. Loaded static equilibrium + passive energy balance + heave depress-and-release.
        trial.reset()
        for _ in range(round(0.6 / dt)):
            mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        eq_z = float(data.xpos[trial.chassis][2])
        eq_ball_comp = float(ball.radius - data.qpos[ball_height])
        eq_heave = float(data.qpos[trial.mode_qpos[0]])

        # Apply clean initial vertical depression to chassis and release passively.
        data.qpos[trial.base_qpos + 2] -= depress_m
        data.qvel[:] = 0.0
        mujoco.mj_forward(model, data)
        e0 = trial.elastic_energy_j()["total_mechanical_j"]
        max_energy_rise = 0.0
        prev_e = e0
        times, z_trace = [], []
        n_steps = round(1.2 / dt)
        sample_stride = max(1, round(0.005 / dt))
        for step in range(n_steps):
            if step % sample_stride == 0:
                times.append(step * dt)
                z_trace.append(float(data.xpos[trial.chassis][2]))
            mujoco.mj_step(model, data)
            e_now = trial.elastic_energy_j()["total_mechanical_j"]
            max_energy_rise = max(max_energy_rise, e_now - prev_e)
            prev_e = e_now
        e_final = prev_e

        capture = PassiveCapture(
            time_s=np.asarray(times),
            signal=np.asarray(z_trace),
            signal_kind="disp_z_m",
            sample_rate_hz=1.0 / (sample_stride * dt),
            gap_count=0,
            source=f"elastic_sim_{profile_name}",
        )
        try:
            rd = identify_ringdown(capture, ball_mass_kg=ball.mass_kg, min_peaks=2)
            ringdown_summary = {
                "natural_freq_hz": rd.natural_freq_hz,
                "damping_ratio": rd.damping_ratio,
                "peak_count": rd.peak_count,
            }
        except ValueError as exc:
            ringdown_summary = {"error": str(exc)}

        # 3. Wheel-to-wheel coupling probe: apply +2 N downward on left wheel region, measure modal tilt/right load.
        trial.reset()
        for _ in range(round(0.3 / dt)):
            mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        loads_before = np.zeros(3)
        support_signature(trial, np.zeros(6), normal_loads=loads_before)
        q_before = data.qpos[trial.mode_qpos].copy()

        left_body = trial.support_bodies[0]
        for _ in range(round(0.08 / dt)):
            data.xfrc_applied[left_body, 2] = -2.0
            mujoco.mj_step(model, data)
        data.xfrc_applied[left_body, 2] = 0.0
        mujoco.mj_forward(model, data)
        loads_after = np.zeros(3)
        support_signature(trial, np.zeros(6), normal_loads=loads_after)
        q_after = data.qpos[trial.mode_qpos].copy()

    return {
        "profile": profile_name,
        "physics_step_s": dt,
        "first_rebound_height_m": rebound,
        "effective_restitution": math.sqrt(max(rebound, 0.0) / drop_height_m),
        "static_floor_compression_m": eq_ball_comp,
        "static_heave_mode_m": eq_heave,
        "static_chassis_z_m": eq_z,
        "heave_ringdown": ringdown_summary,
        "energy_initial_j": e0,
        "energy_final_j": e_final,
        "energy_net_change_j": e_final - e0,
        "max_single_step_energy_rise_j": max_energy_rise,
        "unilateral_modal_shift_m": (q_after - q_before).tolist(),
        "unilateral_load_shift_n": (loads_after - loads_before).tolist(),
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
