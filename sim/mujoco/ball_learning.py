"""Learn a sensor-feedback policy in parallel MJX ball rollouts; replay it in MuJoCo."""

import argparse
from dataclasses import asdict, replace
import json
from math import atan2, degrees, isfinite, remainder, tau
from pathlib import Path
from time import perf_counter

try:
    import jax
    import jax.numpy as jnp
except ModuleNotFoundError:
    jax = jnp = None
import mujoco
try:
    from mujoco import mjx
except ImportError:
    mjx = None
import numpy as np

from sim.mujoco.ball_balance import Ball, SHIELD_DT, Trial, WRITE_DT
from sim.mujoco.ball_controls import HELD_OUT, imu_attitude_at_rest, preload_placement, support_signature
if jax is not None and mjx is not None:
    from sim.mujoco.mjx_drive import raw_tick, snapshot
else:
    raw_tick = snapshot = None


TICKS_PER_WRITE = round(WRITE_DT / SHIELD_DT)
FEATURE_NAMES = ("bias", "roll", "pitch_error", "roll_rate", "pitch_rate", "yaw_rate",
                 "wheel_mean", "wheel_difference", "wheel_mean_x_roll",
                 "wheel_mean_x_yaw_rate", "wheel_mean_x_roll_rate")
ANCHOR_FEATURES = ("heading_change", "wheel_displacement")
# Scaling gives perturbations comparable magnitudes across features.
FEATURE_SCALE = (1., 10., 10., 1., 1., 1., .08, .08, 1., .08, .08)
BASELINE = Path(__file__).resolve().parents[2] / "docs/evidence/2026-12-17/stock-ball-balance.json"


def attitude(xp, qpos):
    w, x, y, z = qpos[3:7]
    up_x, up_y, up_z = 2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)
    return xp.arctan2(up_y, up_z), xp.arctan2(up_x, xp.hypot(up_y, up_z))


def observation(xp, qpos, qvel, measured_wheels, last_encoder, pitch_target, *, imu=None):
    if imu is None:
        # The ideal fused gravity observation is the same assumption used in B2.
        imu = attitude(xp, qpos), qvel[3:6]
    (roll, pitch), (gx, gy, gz) = imu
    encoder = xp.rint(xp.rad2deg(qpos[measured_wheels]))
    rates = xp.deg2rad(encoder - last_encoder) / WRITE_DT
    mean, diff = xp.mean(rates), (rates[1] - rates[0])/2
    features = xp.stack((xp.ones_like(roll), roll, pitch - pitch_target, gx, -gy, gz,
                         mean, diff, mean*roll, mean*gz, mean*gx))
    return features * xp.asarray(FEATURE_SCALE), encoder


def duty_command(xp, weights, features, cap):
    common, differential = weights @ features
    return xp.clip(xp.stack((common-differential, common+differential)), -cap, cap)


def seeded_weights(diameter):
    """Initialize from the existing B2 policy when this sphere was screened."""
    evidence = json.loads(BASELINE.read_text())
    weights = np.zeros((2, len(FEATURE_NAMES)), dtype=np.float32)
    rows = evidence["B2"]["results"]
    if str(diameter) in rows:
        gains = np.asarray(rows[str(diameter)]["best"]["gains"])
        weights[0, [2, 4, 6]] = gains[:3] / np.asarray(FEATURE_SCALE)[[2, 4, 6]]
        weights[1, [1, 3, 5]] = gains[3:] / np.asarray(FEATURE_SCALE)[[1, 3, 5]]
    return weights


def _planar_front(qpos):
    w, x, y, z = qpos[3:7]
    return jnp.array((1 - 2 * (y * y + z * z), 2 * (x * y + w * z)))


def _anchor_observation(xp, features, qpos, qvel, encoder, origin, yaw, previous_rate, *, imu=None):
    if imu is None:
        imu = attitude(xp, qpos), qvel[3:6]
    (roll, pitch), (_, gy, gz) = imu
    rate = (gy * xp.sin(roll) + gz * xp.cos(roll)) / xp.cos(pitch)
    yaw += .5 * WRITE_DT * (previous_rate + rate)
    travel = xp.deg2rad(xp.mean(encoder - origin))
    return xp.concatenate((features, xp.stack((10. * yaw, travel)))), yaw, rate


def stationary_pose_quality(xp, yaw, displacement, ball_velocity, yaw_rate):
    """Score the stopped task by the ball and chassis motion in floor coordinates."""
    cost = ((yaw / xp.deg2rad(5.))**2 + xp.sum((displacement / .05)**2) +
            xp.sum((ball_velocity / .02)**2) + (yaw_rate / xp.deg2rad(4.))**2)
    return 1. / (1. + cost)


def make_balance_episode(trial, writes, *, hold_position=False, anchored_feedback=False,
                         pose_reward_fraction=0.):
    """Build a single episode using a model with the trial's robot topology."""
    addresses = jnp.asarray(trial.wheel_angles)
    rates = jnp.asarray(trial.wheel_rates)
    advance = raw_tick(trial.drive)
    cap = trial.plant.duty_limit
    left, right, caster = trial.supports
    sphere_rate = int(trial.model.joint("sphere_free").dofadr[0])
    score_pose = pose_reward_fraction > 0.
    if not 0. <= pose_reward_fraction <= 1. or (score_pose and not hold_position):
        raise ValueError("A pose reward fraction must be in [0, 1] and needs hold_position.")

    def support(data):
        contact = data._impl.contact
        a, b = contact.geom.T
        sphere = (a == trial.ball_geom) | (b == trial.ball_geom)
        floor = (a == trial.floor) | (b == trial.floor)
        other = jnp.where(a == trial.ball_geom, b, a)
        # All stock sphere pairs are elliptic, so the first constraint row
        # of each contact is its normal force.
        addresses = jnp.asarray(contact.efc_address)
        active = (addresses >= 0) & (contact.dist < contact.includemargin)
        loaded = active & (data._impl.efc_force[jnp.maximum(addresses, 0)] > .01)
        chassis = jnp.any(active & ((floor & ~sphere)
                          | (sphere & ~floor & (other != left) & (other != right) & (other != caster))))
        return (~chassis & jnp.any(loaded & sphere & (other == left))
                         & jnp.any(loaded & sphere & (other == right)))

    def rollout(model, data, motor, weights, pitch_target):
        origin_encoder = jnp.rint(jnp.rad2deg(data.qpos[addresses]))
        if hold_position:
            front = _planar_front(data.qpos)
            origin = data.qpos[trial.ball_qpos:trial.ball_qpos+2]
        initial = (data, motor, origin_encoder, jnp.bool_(True), jnp.int32(0),
                   jnp.float32(0.), jnp.float32(0.), jnp.float32(0.))

        def write(carry):
            data, motor, encoder, live, ticks, reward, yaw, previous_rate = carry
            features, encoder = observation(jnp, data.qpos, data.qvel, addresses, encoder, pitch_target)
            if anchored_feedback:
                features, yaw, previous_rate = _anchor_observation(
                    jnp, features, data.qpos, data.qvel, encoder, origin_encoder, yaw, previous_rate
                )
            command = duty_command(jnp, weights, features, cap)

            def tick(carry, _):
                data, motor, live, ticks = carry
                motor, torque = advance(motor, jnp.where(live, command, 0.), data.qvel[rates])
                data = mjx.step(model, data.replace(ctrl=torque))
                # mjx.step's forces describe the starting pose of this tick.
                live = live & support(data)
                return (data, motor, live, ticks + live), None

            (data, motor, live, ticks), _ = jax.lax.scan(
                tick, (data, motor, live, ticks), None, length=TICKS_PER_WRITE)
            cost = .2*features[1]**2 + .07*features[2]**2 + .02*jnp.sum(features[3:6]**2)
            if hold_position:
                heading = _planar_front(data.qpos)
                yaw_error = jnp.arctan2(
                    front[0] * heading[1] - front[1] * heading[0], front @ heading
                )
                displacement = data.qpos[trial.ball_qpos:trial.ball_qpos+2] - origin
                cost += (yaw_error / jnp.deg2rad(5.))**2 + jnp.sum((displacement / .05)**2)
            quality = .2*jnp.exp(-cost)
            if score_pose:
                pose = stationary_pose_quality(
                    jnp, yaw_error, displacement, data.qvel[sphere_rate:sphere_rate+2],
                    data.qvel[5],
                )
                quality = (1.-pose_reward_fraction)*quality + pose_reward_fraction*pose
            reward += jnp.where(live, quality - .01*jnp.sum(command**2), 0.)
            return data, motor, encoder, live, ticks, reward, yaw, previous_rate

        def pending(state):
            index, carry = state
            return (index < writes) & carry[3]

        def advance_write(state):
            index, carry = state
            return index + 1, write(carry)

        _, (data, _, _, live, ticks, reward, _, _) = jax.lax.while_loop(
            pending, advance_write, (jnp.int32(0), initial))
        # Account for the final post-integration pose in the hold duration.
        valid_end = support(mjx.forward(model, data))
        ticks = jnp.maximum(0, ticks - (live & ~valid_end))
        return (ticks * SHIELD_DT,
                ((1.-pose_reward_fraction)*ticks + reward*TICKS_PER_WRITE) * SHIELD_DT)

    return rollout


def balance_pitch_target(trial):
    """Use a round-ball reference so a policy cannot infer the current ball phase."""
    reference = trial
    if trial.ball.axis_scale is not None:
        reference = Trial(replace(trial.ball, axis_scale=None), trial.model.opt.timestep)
    return float(imu_attitude_at_rest(reference)[1])


def make_rollout(trial, model, writes, *, hold_position=False, anchored_feedback=False):
    episode = make_balance_episode(
        trial, writes, hold_position=hold_position, anchored_feedback=anchored_feedback
    )
    pitch_target = balance_pitch_target(trial)

    def rollout(data, motor, weights):
        return episode(model, data, motor, weights, pitch_target)

    return jax.jit(jax.vmap(jax.vmap(rollout, in_axes=(0, 0, None)), in_axes=(None, None, 0)))


def reset_release(trial, angle, velocity):
    kwargs = {"ball_velocity_xy": velocity} if any(velocity) else {}
    trial.reset(roll_deg=angle[0], pitch_deg=angle[1], **kwargs)


def starts(trial, angles, *, ball_velocities_xy=None, ball_phases_deg=None, preload=False):
    data, motors = [], []
    angles = tuple(angles)
    if ball_velocities_xy is None:
        ball_velocities_xy = [(0., 0.)] * len(angles)
    if ball_phases_deg is None:
        ball_phases_deg = [None] * len(angles)
    for angle, velocity, phase in zip(angles, ball_velocities_xy, ball_phases_deg, strict=True):
        release = trial if phase is None else Trial(trial.ball, trial.model.opt.timestep, ball_phase_deg=phase)
        reset_release(release, angle, velocity)
        if preload:
            preload_placement(release)
        data.append(mjx.put_data(release.model, release.data, impl="jax"))
        motors.append(snapshot(release.drive))
    return tuple(jax.tree.map(lambda *arrays: jnp.stack(arrays), *rows) for rows in (data, motors))


def native_replay(trial, weights, angle, duration, *, feedback_offset=None, trace=None,
                  anchored_feedback=False, ball_velocity_xy=(0., 0.), preload=False):
    reset_release(trial, angle, ball_velocity_xy)
    if preload:
        preload_placement(trial)
    data, model, drive = trial.data, trial.model, trial.drive
    pitch_target = balance_pitch_target(trial)
    last_encoder = np.rint(np.rad2deg(data.qpos[trial.wheel_angles]))
    origin_encoder = last_encoder.copy()
    sensed_yaw = previous_rate = 0.
    force = np.zeros(6)
    count = 0
    peak = 0.
    reason = "window_complete"
    ball_start = data.xpos[trial.sphere, :2].copy()
    chassis_frame = data.xmat[trial.chassis]
    previous_yaw = atan2(chassis_frame[3], chassis_frame[0])
    heading = peak_heading = quiet = peak_drift = pose_quality_s = posture_quality_s = duty_cost_s = 0.
    sphere_rate = int(model.joint("sphere_free").dofadr[0])
    displacement = np.zeros(2)
    for tick in range(round(duration / SHIELD_DT)):
        if tick % TICKS_PER_WRITE == 0:
            features, last_encoder = observation(
                np, data.qpos, data.qvel, trial.wheel_angles, last_encoder, pitch_target)
            if anchored_feedback:
                features, sensed_yaw, previous_rate = _anchor_observation(
                    np, features, data.qpos, data.qvel, last_encoder, origin_encoder,
                    sensed_yaw, previous_rate
                )
            if feedback_offset is None:
                command = duty_command(np, weights, features, drive.duty_limit)
            else:
                common, differential = weights @ features + feedback_offset(features, tick)
                command = np.clip((common-differential, common+differential),
                                  -drive.duty_limit, drive.duty_limit)
            drive.command(command, data.qpos[trial.wheel_angles])
        data.ctrl[:] = drive.advance(data.qvel[trial.wheel_rates])
        mujoco.mj_step(model, data, trial.physics_per_tick)
        mujoco.mj_forward(model, data)
        mask = support_signature(trial, force)
        roll, _ = attitude(np, data.qpos)
        peak = max(peak, abs(float(roll)))
        supported = mask >= 0 and mask & 3 == 3
        displacement = data.xpos[trial.sphere, :2] - ball_start
        peak_drift = max(peak_drift, float(np.linalg.norm(displacement)))
        if trace is not None and (tick % TICKS_PER_WRITE == 0 or not supported):
            trace.write(json.dumps({"time_s": (tick+1)*SHIELD_DT, "qpos": data.qpos.tolist(),
                                    "sphere_xy_m": displacement.tolist(),
                                    "duty": drive.duty.tolist(), "support": mask}) + "\n")
        if not supported:
            quiet = 0.
            reason = "chassis_contact" if mask < 0 else "driven_tire_liftoff"
            break
        yaw = atan2(chassis_frame[3], chassis_frame[0])
        heading += remainder(yaw - previous_yaw, tau)
        previous_yaw = yaw
        peak_heading = max(peak_heading, abs(heading))
        calm = (np.linalg.norm(data.qvel[sphere_rate:sphere_rate+2]) < .02 and
                abs(degrees(heading)) < 5. and abs(degrees(data.qvel[5])) < 4.)
        quiet = quiet+SHIELD_DT if calm else 0.
        if tick % TICKS_PER_WRITE == TICKS_PER_WRITE-1:
            pose_quality_s += WRITE_DT * stationary_pose_quality(
                np, heading, displacement, data.qvel[sphere_rate:sphere_rate+2], data.qvel[5],
            )
            posture_cost = .2*features[1]**2 + .07*features[2]**2 + .02*np.sum(features[3:6]**2)
            posture_cost += (heading / np.deg2rad(5.))**2 + np.sum((displacement / .05)**2)
            posture_quality_s += WRITE_DT * .2*np.exp(-posture_cost)
            duty_cost_s += WRITE_DT * .01*np.sum(command**2)
        count += 1
    return {"start_deg": list(angle), "hold_s": count * SHIELD_DT, "reason": reason,
            "peak_abs_roll_deg": np.rad2deg(peak),
            "heading_change_deg": degrees(heading),
            "peak_abs_heading_change_deg": degrees(peak_heading),
            "sphere_displacement_m": float(np.linalg.norm(displacement)),
            "peak_drift_m": peak_drift, "terminal_quiet_s": quiet,
            "pose_quality_s": pose_quality_s, "posture_quality_s": posture_quality_s,
            "duty_cost_s": duty_cost_s}


def write_report(path, report):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def checkpoint_weights(checkpoint):
    if checkpoint["features"] != list(FEATURE_NAMES):
        raise ValueError("checkpoint features do not match this policy")
    weights = np.asarray(checkpoint["weights"], dtype=np.float32)
    if weights.shape != (2, len(FEATURE_NAMES)) or not np.isfinite(weights).all():
        raise ValueError("checkpoint must contain two finite policy weight rows")
    return weights


def replay_suite(trial, weights, duration, *, anchored_feedback=False, ball_velocities_xy=None):
    angles = [(0., 0.), *HELD_OUT]
    if ball_velocities_xy is None:
        ball_velocities_xy = [(0., 0.)] * len(angles)
    return [native_replay(trial, weights, angle, duration, anchored_feedback=anchored_feedback,
                          ball_velocity_xy=velocity)
            for angle, velocity in zip(angles, ball_velocities_xy, strict=True)]


def select_by_native_replay(trial, candidates, angles, duration, *, anchored_feedback=False,
                            ball_velocities_xy=None):
    """Prefer complete native runs before scoring shorter support intervals."""
    results = []
    for source, weights in candidates:
        if ball_velocities_xy is None and not anchored_feedback:
            rows = [native_replay(trial, weights, angle, duration) for angle in angles]
        else:
            velocities = [(0., 0.)] * len(angles) if ball_velocities_xy is None else ball_velocities_xy
            rows = [
                native_replay(trial, weights, angle, duration, anchored_feedback=anchored_feedback,
                              ball_velocity_xy=velocity)
                for angle, velocity in zip(angles, velocities, strict=True)
            ]
        holds = [row["hold_s"] for row in rows]
        completed = sum(row["reason"] == "window_complete" for row in rows)
        peak_heading = max(row["peak_abs_heading_change_deg"] for row in rows)
        results.append({"source": source, "completed_starts": completed, "min_hold_s": min(holds),
                        "mean_hold_s": float(np.mean(holds)),
                        "peak_abs_heading_change_deg": peak_heading,
                        "replays": rows})
    winner = max(range(len(results)), key=lambda index: (
        results[index]["completed_starts"], results[index]["min_hold_s"], results[index]["mean_hold_s"],
        -results[index]["peak_abs_heading_change_deg"],
    ))
    return candidates[winner][1], {
        "source": results[winner]["source"], "duration_s": duration, "candidates": results,
    }


def replay_checkpoint(path, out, duration):
    checkpoint = json.loads(path.read_text())
    weights = checkpoint_weights(checkpoint)
    trial = Trial(Ball(**checkpoint["ball"]))
    if checkpoint["duty_cap"] != trial.plant.duty_limit:
        raise ValueError("checkpoint duty cap does not match the stock replay model")
    out.mkdir(parents=True, exist_ok=False)
    report = {
        "checkpoint": str(path),
        "mujoco": mujoco.__version__,
        "ball": asdict(trial.ball),
        "duty_cap": trial.plant.duty_limit,
        "native_replay_s": duration,
        "native_replay": replay_suite(trial, weights, duration),
    }
    write_report(out / "replay.json", report)
    print(json.dumps(report), flush=True)


def make_training_model(native_model, fast_solver):
    """Keep the native verifier's solver settings independent of MJX training."""
    model = mjx.put_model(native_model, impl="jax")
    if fast_solver:
        model = model.replace(opt=model.opt.replace(iterations=5, ls_iterations=12))
    return model


def train(args):
    trial = Trial(Ball(diameter_mm=args.diameter, mass_kg=args.mass,
                       inertia_factor=args.inertia_factor, contact_time_s=args.contact_time_s,
                       contact_damping_ratio=args.contact_damping_ratio, tire_segments=args.tire_segments))
    if not trial.geometry()["valid"]:
        raise ValueError("the sphere does not have a collision-clear three-contact start")
    model = make_training_model(trial.model, args.fast_solver)
    angles = [(0., 0.), (-args.perturb, 0.), (args.perturb, 0.),
              (0., -args.perturb), (0., args.perturb)]
    data, motor = starts(trial, angles)
    rollout = make_rollout(trial, model, args.writes)
    rng = np.random.default_rng(args.seed)
    mean = seeded_weights(args.diameter)
    if args.resume:
        mean = checkpoint_weights(json.loads(args.resume.read_text()))

    spread = np.full_like(mean, args.spread)
    best = mean.copy()
    best_score = -np.inf
    verify_candidates = args.select_native or args.fast_solver
    candidates = {best.tobytes(): ("initial", best)} if verify_candidates else None
    args.out.mkdir(parents=True, exist_ok=False)
    report = {"backend": jax.default_backend(), "devices": [str(d) for d in jax.devices()],
              "mujoco": mujoco.__version__, "jax": jax.__version__,
              "ball": asdict(trial.ball), "duty_cap": trial.plant.duty_limit, "seed": args.seed,
              "features": list(FEATURE_NAMES), "angles_deg": angles,
              "write_interval_s": WRITE_DT, "physics_dt_s": SHIELD_DT,
              "mjx_solver": {"iterations": int(model.opt.iterations),
                             "line_search_iterations": int(model.opt.ls_iterations)},
              "writes_per_trial": args.writes, "population": args.population, "iterations": []}
    target = args.out / "policy.json"

    for generation in range(args.generations):
        proposals = (mean + spread*rng.standard_normal((args.population, *mean.shape))).astype(np.float32)
        proposals[0] = best
        start = perf_counter()
        hold, fitness = (np.asarray(x) for x in rollout(data, motor, proposals))
        score = .6*np.min(fitness, axis=1) + .4*np.mean(fitness, axis=1)
        ranking = np.argsort(score)[::-1]
        leader = ranking[0]
        if score[leader] > best_score:
            best, best_score = proposals[leader].copy(), score[leader]
        if candidates is not None:
            proposal = proposals[leader]
            candidates.setdefault(proposal.tobytes(), (f"generation {generation}", proposal.copy()))
        elite = proposals[ranking[:max(2, args.population // 5)]]
        mean = .25*mean + .75*np.mean(elite, axis=0)
        spread = np.maximum(.006, .25*spread + .75*np.std(elite, axis=0))
        result = {"generation": generation, "score": float(score[leader]),
                  "mjx_hold_s": hold[leader].tolist(), "elapsed_s": perf_counter()-start}
        report["iterations"].append(result)
        report["weights"] = best.tolist()
        write_report(target, report)
        print(json.dumps(result), flush=True)

    duration = args.replay_seconds
    if candidates is not None:
        best, report["native_selection"] = select_by_native_replay(
            trial, list(candidates.values()), angles, duration)
        report["mjx_best_weights"] = report["weights"]
        report["weights"] = best.tolist()
    report["native_replay_s"] = duration
    report["native_replay"] = replay_suite(trial, best, duration)
    write_report(target, report)
    print(json.dumps({"native_replay": report["native_replay"]}), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--diameter", type=int, default=300, help="sphere diameter in mm")
    parser.add_argument("--mass", type=float, default=.35, help="sphere mass in kg")
    parser.add_argument("--inertia-factor", type=float, default=.4, help="I / (mass * radius**2)")
    parser.add_argument("--contact-time-s", type=float, default=Ball.contact_time_s,
                        help="MuJoCo sphere contact time constant in seconds")
    parser.add_argument("--contact-damping-ratio", type=float, default=Ball.contact_damping_ratio,
                        help="MuJoCo sphere contact damping ratio")
    parser.add_argument("--tire-segments", type=int, default=Ball.tire_segments,
                        help="circumferential segments of the tyre collision mesh")
    parser.add_argument("--writes", type=int, default=75)
    parser.add_argument("--population", type=int, default=24)
    parser.add_argument("--generations", type=int, default=10)
    parser.add_argument("--seed", type=int, default=151)
    parser.add_argument("--perturb", type=float, default=.6, help="training perturbation magnitude in degrees")
    parser.add_argument("--spread", type=float, default=.065)
    parser.add_argument("--replay-seconds", type=float, default=3.)
    parser.add_argument("--select-native", action="store_true",
                        help="select among the initializer and MJX generation leaders in native MuJoCo")
    parser.add_argument("--fast-solver", action="store_true",
                        help="use a smaller MJX solver budget and select the checkpoint in native MuJoCo")
    checkpoint = parser.add_mutually_exclusive_group()
    checkpoint.add_argument("--resume", type=Path)
    checkpoint.add_argument("--replay-only", type=Path, metavar="POLICY",
                            help="replay an MJX checkpoint on its saved sphere using native MuJoCo")
    parser.add_argument("--require-gpu", action="store_true")
    args = parser.parse_args()
    if not isfinite(args.replay_seconds) or args.replay_seconds <= 0:
        parser.error("use a finite, positive replay duration")
    if args.replay_only:
        replay_checkpoint(args.replay_only, args.out, args.replay_seconds)
        return
    if args.population < 4 or min(args.writes, args.generations) <= 0 or not 0 < args.spread < float("inf"):
        parser.error("use at least four candidates and positive write, generation and spread settings")
    if args.diameter <= 0 or not isfinite(args.mass) or args.mass <= 0 or not 0 < args.inertia_factor <= 2/3:
        parser.error("use positive sphere dimensions and an inertia factor in (0, 2/3]")
    if not all(isfinite(value) and value > 0. for value in (args.contact_time_s, args.contact_damping_ratio)):
        parser.error("use a finite, positive sphere contact time and damping ratio")
    if args.tire_segments < Ball.tire_segments:
        parser.error(f"use at least {Ball.tire_segments} tyre collision segments")
    if args.require_gpu and jax.default_backend() not in ("gpu", "rocm", "cuda"):
        parser.error("a GPU backend is required")
    train(args)


if __name__ == "__main__":
    main()
