"""Screen motor-only backward rotation from loaded equilibrium on an inflatable ball."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from functools import lru_cache
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from sim.mujoco.ball_balance import SHIELD_DT, WRITE_DT, Trial
from sim.mujoco.ball_compliance import INFLATABLE
from sim.mujoco.ball_controls import loaded_equilibrium
from sim.mujoco.drive import ShieldDrive


@lru_cache(maxsize=4)
def bench(
    diameter, mass, contact_time, damping, duty_limit, dt=0.001, tire_segments=48
):
    ball = replace(
        INFLATABLE,
        diameter_mm=diameter,
        mass_kg=mass,
        contact_time_s=contact_time,
        contact_damping_ratio=damping,
        tire_segments=tire_segments,
    )
    trial = Trial(ball, dt)
    trial.plant = replace(trial.plant, duty_limit=duty_limit)
    trial.drive = ShieldDrive(trial.plant)
    return trial, loaded_equilibrium(trial)


def rollout(
    trial,
    initial,
    knots,
    write_span,
    *,
    trace=None,
    launch=None,
    phases=None,
    launch_from_s=0.0,
    trace_interval_ticks=None,
):
    trial.reset()
    model, data, drive = trial.model, trial.data, trial.drive
    data.qpos[:] = initial
    drive.reset(data.qpos[trial.wheel_angles])
    mujoco.mj_forward(model, data)
    robot_xy = data.xipos[trial.chassis, :2].copy()
    ball_xy = data.xpos[trial.sphere, :2].copy()
    front = data.xmat[trial.chassis].reshape(3, 3)[:, 0]
    previous = math.atan2(-front[2], front[0])
    backward = peak_backward = peak_air_backward = 0.0
    air_ticks = longest_air_ticks = 0
    peak_rise = air_start_pitch = air_start_height = 0.0
    peak_upward_speed = 0.0
    inverted_in_air = took_off_above_ball = full_flip = False
    inverted_this_flight = False
    in_flip_plane = True
    peak_ball_drift = peak_robot_drift = 0.0
    track_launch = launch is not None or phases is not None
    previous_height = float(data.subtree_com[trial.chassis, 2])
    launch_origin = flight_rise = flight_vertical_speed = 0.0
    best_air_rise = best_air_speed = best_supported_speed = 0.0
    upward_launch = False
    qualifying_launch_takeoff_s = None
    peak_hop_rotation = longest_hop_ticks = 0.0
    hop_with_inversion = False
    near_top_at_release = False
    stop = "window_complete"
    ticks_per_write = round(WRITE_DT / SHIELD_DT)
    if trace_interval_ticks is None:
        trace_interval_ticks = ticks_per_write
    action_ticks = write_span * ticks_per_write
    stroke_ticks = action_ticks * len(knots)
    for tick in range(stroke_ticks + 600):
        if tick % ticks_per_write == 0:
            action = knots[tick // action_ticks] if tick < stroke_ticks else np.zeros(2)
            drive.command(action, data.qpos[trial.wheel_angles])
        data.ctrl[:] = drive.advance(data.qvel[trial.wheel_rates])
        mujoco.mj_step(model, data, trial.physics_per_tick)
        mujoco.mj_fwdPosition(model, data)
        rotation = data.xmat[trial.chassis].reshape(3, 3)
        front = rotation[:, 0]
        pitch = math.atan2(-front[2], front[0])
        backward -= math.degrees(math.remainder(pitch - previous, math.tau))
        previous = pitch
        on_ball = on_floor = chassis_hit_ball = False
        tire_depth = 0.0
        for contact in data.contact:
            one, two = contact.geom
            if contact.dist > 0.0:
                continue
            if trial.ball_geom in (one, two):
                other = two if one == trial.ball_geom else one
                if other != trial.floor:
                    on_ball = True
                    chassis_hit_ball |= other not in trial.supports
                    if track_launch and other in trial.supports:
                        tire_depth = max(tire_depth, -contact.dist)
            elif trial.floor in (one, two):
                on_floor = True
        center = data.xipos[trial.chassis]
        sphere = data.xpos[trial.sphere]
        ball_drift = float(np.linalg.norm(sphere[:2] - ball_xy))
        peak_ball_drift = max(peak_ball_drift, ball_drift)
        peak_robot_drift = max(
            peak_robot_drift, float(np.linalg.norm(center[:2] - robot_xy))
        )
        # A yaw or roll excursion can wind the projected pitch through 360 degrees.
        in_flip_plane &= abs(front[1]) < 0.5 and rotation[1, 1] > 0.7
        air = not on_floor and not on_ball
        if track_launch:
            com = data.subtree_com[trial.chassis]
            height = float(com[2])
            speed_up = (height - previous_height) / SHIELD_DT
            near_top = (
                height > sphere[2] + 0.7 * trial.ball.radius
                and np.linalg.norm(com[:2] - sphere[:2]) < 0.65 * trial.ball.radius
            )
            in_place = peak_ball_drift <= 0.10 and peak_robot_drift <= 0.15
            if (
                on_ball
                and not chassis_hit_ball
                and near_top
                and in_flip_plane
                and in_place
            ):
                best_supported_speed = max(best_supported_speed, speed_up)
            if air:
                if air_ticks == 0:
                    launch_origin = height
                    flight_rise = flight_vertical_speed = 0.0
                    takeoff_s = data.time
                    near_top_at_release = (
                        near_top and takeoff_s > launch_from_s + 1.0e-10
                    )
                if near_top_at_release and in_flip_plane and in_place:
                    flight_rise = max(flight_rise, height - launch_origin)
                    flight_vertical_speed = max(flight_vertical_speed, speed_up)
                    if air_ticks + 1 >= 20:
                        best_air_rise = max(best_air_rise, flight_rise)
                        best_air_speed = max(best_air_speed, flight_vertical_speed)
                        if flight_rise >= 0.001 and flight_vertical_speed >= 0.05:
                            if qualifying_launch_takeoff_s is None:
                                qualifying_launch_takeoff_s = takeoff_s
                            upward_launch = True
                            peak_hop_rotation = max(
                                peak_hop_rotation, backward - air_start_pitch
                            )
                            longest_hop_ticks = max(longest_hop_ticks, air_ticks + 1)
                            hop_with_inversion |= rotation[2, 2] < -0.90
            if phases is not None and (tick + 1) % ticks_per_write == 0:
                phases.append(
                    dict(
                        write=(tick + 1) // ticks_per_write,
                        supported=bool(
                            on_ball and not chassis_hit_ball and not on_floor
                        ),
                        near_top=bool(near_top and in_flip_plane and in_place),
                        upward_mps=speed_up,
                        support_depth_m=float(tire_depth),
                        floor_depth_m=max(0.0, trial.ball.radius - float(sphere[2])),
                        backward_deg=backward,
                    )
                )
            previous_height = height
        if not on_floor and in_flip_plane:
            peak_backward = max(peak_backward, backward)
        if air:
            if air_ticks == 0:
                air_start_pitch = backward
                air_start_height = center[2]
                above_ball = center[2] > sphere[2] + 0.7 * trial.ball.radius
                inverted_this_flight = False
            air_ticks += 1
            if above_ball and in_flip_plane:
                longest_air_ticks = max(longest_air_ticks, air_ticks)
                peak_air_backward = max(peak_air_backward, backward - air_start_pitch)
                peak_rise = max(peak_rise, center[2] - air_start_height)
                peak_upward_speed = max(peak_upward_speed, data.qvel[2])
                if air_ticks >= 20:
                    took_off_above_ball = True
                if rotation[2, 2] < -0.90 and air_ticks >= 20:
                    inverted_in_air = inverted_this_flight = True
                if (
                    inverted_this_flight
                    and backward >= 350.0
                    and rotation[2, 2] > 0.90
                    and peak_ball_drift <= 0.10
                    and peak_robot_drift <= 0.15
                ):
                    full_flip = True
        else:
            air_ticks = 0
        if trace is not None and (
            tick % trace_interval_ticks == 0 or chassis_hit_ball or on_floor
        ):
            trace.write(
                json.dumps(
                    dict(
                        time_s=data.time,
                        qpos=data.qpos.tolist(),
                        backward_deg=backward,
                        air=air,
                        on_ball=on_ball,
                        on_floor=on_floor,
                        in_flip_plane=bool(in_flip_plane),
                        robot_com_height_m=float(data.subtree_com[trial.chassis, 2]),
                        motor_duty=drive.duty.tolist(),
                    )
                )
                + "\n"
            )
        if chassis_hit_ball or on_floor:
            stop = "chassis_ball_contact" if chassis_hit_ball else "robot_floor_contact"
            break
    if launch is not None:
        launch.update(
            supported_com_upward_mps=best_supported_speed,
            qualifying_airborne_com_upward_mps=best_air_speed,
            qualifying_airborne_com_rise_m=best_air_rise,
            upward_launch=upward_launch,
            qualifying_launch_takeoff_s=qualifying_launch_takeoff_s,
            qualifying_airborne_rotation_deg=peak_hop_rotation,
            qualifying_airborne_duration_s=longest_hop_ticks * SHIELD_DT,
            upward_launch_with_inversion=bool(hop_with_inversion),
        )
    return dict(
        full_backward_flip=full_flip,
        inverted_in_air=inverted_in_air,
        took_off_above_ball=took_off_above_ball,
        peak_backward_deg=peak_backward,
        peak_airborne_backward_deg=peak_air_backward,
        max_air_s=longest_air_ticks * SHIELD_DT,
        rise_after_takeoff_m=peak_rise,
        peak_airborne_axle_upward_speed_mps=peak_upward_speed,
        peak_ball_drift_m=peak_ball_drift,
        peak_robot_drift_m=peak_robot_drift,
        reason=stop,
    )


def score(report, objective):
    if objective == "launch":
        return (
            report["full_backward_flip"],
            report["inverted_in_air"],
            1000.0 * report["rise_after_takeoff_m"]
            + 20.0 * report["peak_airborne_axle_upward_speed_mps"]
            + 0.03 * report["peak_airborne_backward_deg"],
        )
    return (
        report["full_backward_flip"],
        report["inverted_in_air"],
        report["peak_airborne_backward_deg"]
        + 0.17 * report["peak_backward_deg"]
        + 125.0 * report["rise_after_takeoff_m"],
    )


def search(task):
    (
        properties,
        span,
        seed,
        generations,
        population,
        duty_limit,
        objective,
        shared_duty,
    ) = task
    trial, initial = bench(*properties, duty_limit)
    rng = np.random.default_rng(seed)
    mean = np.zeros((10, 1 if shared_duty else 2))
    spread = np.full_like(mean, 0.75)
    history = []
    limit = trial.drive.duty_limit
    best = None
    largest_pitch = None

    def commands(candidate):
        return np.broadcast_to(candidate * limit, (len(candidate), 2))

    for generation in range(generations):
        proposals = np.clip(rng.normal(mean, spread, (population, *mean.shape)), -1, 1)
        if generation == 0:
            for index, value in enumerate((0.0, 1.0, -1.0)):
                proposals[index] = value
            proposals[3, ::2], proposals[3, 1::2] = 1.0, -1.0
            proposals[4] = -proposals[3]
            proposals[5, :3], proposals[5, 3:] = 1.0, -1.0
            proposals[6] = -proposals[5]
        else:
            proposals[0] = best[1]
        ranked = sorted(
            (
                (rollout(trial, initial, commands(candidate), span), candidate)
                for candidate in proposals
            ),
            key=lambda row: score(row[0], objective),
            reverse=True,
        )
        leader = ranked[0]
        if best is None or score(leader[0], objective) > score(best[0], objective):
            best = leader
        peak = max(ranked, key=lambda row: row[0]["peak_backward_deg"])
        if (
            largest_pitch is None
            or peak[0]["peak_backward_deg"] > largest_pitch[0]["peak_backward_deg"]
        ):
            largest_pitch = peak
        elite = np.array(
            [candidate for _, candidate in ranked[: max(2, population // 4)]]
        )
        mean = 0.25 * mean + 0.75 * elite.mean(axis=0)
        spread = np.maximum(0.15, 0.25 * spread + 0.75 * elite.std(axis=0))
        history.append(
            dict(
                generation=generation + 1,
                full_flips=sum(r["full_backward_flip"] for r, _ in ranked),
                airborne_inversions=sum(r["inverted_in_air"] for r, _ in ranked),
                best=best[0],
            )
        )
    result = dict(
        ball=asdict(trial.ball),
        writes_per_knot=span,
        seed=seed,
        history=history,
        max_duty=limit,
        best=best[0],
        duty_knots=commands(best[1]).tolist(),
        most_backward_pitch=largest_pitch[0],
        most_backward_duty_knots=commands(largest_pitch[1]).tolist(),
    )
    print(
        json.dumps(
            {
                key: result[key]
                for key in ("ball", "writes_per_knot", "best", "most_backward_pitch")
            }
        ),
        flush=True,
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--generations", type=int, default=3)
    parser.add_argument("--population", type=int, default=24)
    parser.add_argument(
        "--objective", choices=("rotation", "launch"), default="rotation"
    )
    parser.add_argument("--duty-limit", type=float, default=0.23)
    parser.add_argument(
        "--springier", action="store_true", help="use lower-damping contact proxies"
    )
    parser.add_argument(
        "--shared-duty", action="store_true", help="command both wheels together"
    )
    args = parser.parse_args()
    if args.generations < 1 or args.population < 7 or args.workers < 1:
        parser.error("use at least one generation, seven candidates and one worker")
    if not 0.0 < args.duty_limit <= 1.0:
        parser.error("use a duty cap above zero and at most one")
    args.out.mkdir(parents=True, exist_ok=False)
    damping = (0.20, 0.14) if args.springier else (0.40, 0.36)
    profiles = [
        (diameter, mass, contact_time, ratio)
        for diameter, mass in ((450, 1.05), (600, 1.45))
        for contact_time, ratio in zip((0.054, 0.090), damping, strict=True)
    ]
    jobs = [
        (
            profile,
            span,
            151 + 10 * index + span,
            args.generations,
            args.population,
            args.duty_limit,
            args.objective,
            args.shared_duty,
        )
        for index, profile in enumerate(profiles)
        for span in (4, 8)
    ]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = list(pool.map(search, jobs))
    leader = max(results, key=lambda row: score(row["best"], args.objective))
    ball = leader["ball"]
    trial, initial = bench(
        ball["diameter_mm"],
        ball["mass_kg"],
        ball["contact_time_s"],
        ball["contact_damping_ratio"],
        args.duty_limit,
    )
    knots = np.array(leader["duty_knots"])
    with (args.out / "best-trace.jsonl").open("w") as trace:
        repeated = rollout(
            trial, initial, knots, leader["writes_per_knot"], trace=trace
        )
    if repeated != leader["best"]:
        raise RuntimeError("The winning candidate did not replay deterministically")
    report = dict(
        mujoco=mujoco.__version__,
        objective=args.objective,
        shared_duty=args.shared_duty,
        episodes=len(jobs) * args.population * args.generations,
        leader=leader,
        results=results,
    )
    (args.out / "backflip-screen.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
