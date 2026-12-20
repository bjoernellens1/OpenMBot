"""Bounded local dynamics and nonlinear control probes for mBot2 on a free sphere."""

import argparse
import gzip
from itertools import product
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.linalg import eig
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from sim.mujoco.ball_balance import Ball, SHIELD_DT, Trial, WRITE_DT


DIAMETERS_MM = (200, 250, 300)
ACTIONS = ((.23, .23), (-.23, -.23), (-.23, .23), (.23, -.23))
PITCH_ROLL = ((-3., 0.), (3., 0.), (0., -3.), (0., 3.))
HELD_OUT = ((-5., 0.), (5., 0.), (0., -5.), (0., 5.))
HORIZON_S = 2.
CANDIDATES = 80


def local_modes(trial):
    """Linearize one physics step with ideal wheel torques as an upper-bound input."""
    trial.reset()
    m, d = trial.model, trial.data
    nx = 2 * m.nv + m.na
    axes = {"roll": 3, "pitch": 4, "yaw": 5}
    body_dof = m.jnt_dofadr[m.joint("floating_base").id]
    jacobians = []
    for sample_ms in (0, 100):
        if sample_ms:
            mujoco.mj_step(m, d, sample_ms)
            mujoco.mj_forward(m, d)
        force = np.zeros(6)
        loaded = support_signature(trial, force) == 7
        for epsilon in (1e-6, 1e-5):
            a = np.empty((nx, nx))
            b = np.empty((nx, m.nu))
            mujoco.mjd_transitionFD(m, d, epsilon, True, a, b, None, None)
            values, left, right = eig(a, left=True, right=True)
            unstable = []
            input_scale = np.linalg.norm(b, axis=0)
            for i in np.argsort(abs(values))[::-1]:
                if abs(values[i]) <= 1.00001:
                    break
                projection = abs(left[:, i].conj() @ b) / input_scale
                mode = right[:, i]
                attitude = np.array([abs(mode[body_dof + index]) for index in axes.values()])
                axis = max(axes, key=lambda key: abs(mode[body_dof + axes[key]]))
                unstable.append({
                    "rate_per_s": float(np.log(abs(values[i])) / m.opt.timestep),
                    "angle_axis": axis,
                    "body_angle_component": float(attitude.max()),
                    "relative_torque_projection": projection.tolist(),
                })
            jacobians.append({
                "sample_ms": sample_ms,
                "epsilon": epsilon,
                "three_loaded_contacts": loaded,
                "acceleration_residual_norm": float(np.linalg.norm(d.qacc)),
                "unstable_modes": unstable,
            })
    return jacobians


def support_signature(trial, force, *, normal_loads=None):
    """Return the existing support mask and optionally sum loads in support order."""
    loaded = 0
    collision = False
    if normal_loads is not None:
        normal_loads.fill(0.)
    for i, contact in enumerate(trial.data.contact):
        if contact.efc_address < 0:
            continue
        geoms = set(map(int, contact.geom))
        if trial.ball_geom in geoms:
            other = (geoms - {trial.ball_geom}).pop()
            if other in trial.supports:
                mujoco.mj_contactForce(trial.model, trial.data, i, force)
                index = trial.supports.index(other)
                if normal_loads is not None:
                    normal_loads[index] += force[0]
                if force[0] > .01:
                    loaded |= 1 << index
            elif other != trial.floor:
                collision = True
        elif trial.floor in geoms:
            collision = True
        if collision and normal_loads is None:
            return -1
    return -1 if collision else loaded


def loaded_equilibrium(trial):
    """Fit a resting pose with both tyres and the caster supporting the chassis."""
    trial.reset()
    model, data = trial.model, trial.data
    nominal = data.qpos.copy()
    orientation = Rotation.from_quat(nominal[3:7], scalar_first=True)
    sphere_rate = int(model.joint("sphere_free").dofadr[0])
    weights = np.full(model.nv, .05)
    weights[:3] = 1.
    weights[sphere_rate:sphere_rate+3] = 1.
    scale = np.array((.002, .002, .001, .012, .012, .001, .035, .035))
    force = np.zeros(6)

    def residual(parameters):
        delta = scale * parameters
        data.qpos[:] = nominal
        data.qpos[:3] += delta[:3]
        rotation = Rotation.from_rotvec((delta[3], delta[4], 0.)) * orientation
        data.qpos[3:7] = rotation.as_quat(scalar_first=True)
        data.qpos[trial.ball_qpos+2] += delta[5]
        data.qpos[trial.wheel_angles] += delta[6:]
        mujoco.mj_forward(model, data)
        return data.qacc * weights

    candidates = []
    for depth, phase in product((-.6, -1.3, -2.5), (-.5, 0., .5)):
        start = (0., 0., depth, 0., 0., .5*depth, phase, phase)
        fit = least_squares(residual, start, bounds=(-5., 5.), jac="3-point",
                            xtol=2e-9, ftol=2e-9, max_nfev=170)
        error = np.linalg.norm(residual(fit.x))
        if support_signature(trial, force) == 7:
            candidates.append((error, data.qpos.copy()))
    trial.reset()
    if not candidates:
        raise ValueError(f"No loaded tyre and caster equilibrium for the {trial.ball.diameter_mm} mm sphere")
    return min(candidates, key=lambda candidate: candidate[0])[1]


def preload_placement(trial):
    """Fit contact compression at the prescribed chassis lean and ball phase."""
    model, data = trial.model, trial.data
    original = data.qpos.copy()
    velocity = data.qvel.copy()
    axle = trial.base_qpos
    ball_z = trial.ball_qpos+2
    sphere_rate = int(model.joint("sphere_free").dofadr[0])
    scale = np.array((.004, .004, .004, .003))
    force = np.zeros(6)
    loads = np.zeros(len(trial.supports))
    weights = np.full(model.nv, .05)
    weights[:3] = 1.
    weights[sphere_rate:sphere_rate+3] = 1.
    before = support_signature(trial, force)

    def place(parameters):
        delta = scale * parameters
        data.qpos[:] = original
        data.qpos[axle:axle+3] += delta[:3]
        data.qpos[ball_z] += delta[3]

    def gap_residual(parameters, depth):
        place(parameters)
        mujoco.mj_kinematics(model, data)
        gaps = [trial.gap(g) for g in trial.supports] + [data.qpos[ball_z]-original[ball_z]]
        return np.asarray(gaps) - depth * np.array((1., 1., .52, .62))

    def acceleration_residual(parameters):
        place(parameters)
        mujoco.mj_forward(model, data)
        support_signature(trial, force, normal_loads=loads)
        return np.r_[weights*data.qacc, np.maximum(0., .20-loads)*7., parameters*.04]

    # Fit the loaded geometry at rest, then restore the requested release velocity.
    data.qvel[:] = 0.
    best_error = float("inf")
    best = None
    for depth in (-.0008, -.002, -.004):
        bounds = (-2.5, 2.5)
        start = least_squares(gap_residual, np.zeros(4), args=(depth,), bounds=bounds,
                              diff_step=.0001, max_nfev=40).x
        fit = least_squares(acceleration_residual, start, bounds=bounds, jac="3-point",
                            max_nfev=90)
        error = np.linalg.norm(acceleration_residual(fit.x))
        if error < best_error and support_signature(trial, force) == 7:
            best_error = error
            best = fit.x
    parameters = np.zeros(4) if best is None else best
    place(parameters)
    data.qvel[:] = velocity
    mujoco.mj_forward(model, data)
    after = support_signature(trial, force, normal_loads=loads)
    return {
        "fit_found": best is not None,
        "as_placed_support": before,
        "release_support": after,
        "release_loads_n": loads.tolist(),
        "chassis_shift_xyz_m": (scale[:3]*parameters[:3]).tolist(),
        "ball_shift_z_m": float(scale[3]*parameters[3]),
    }


def imu_attitude(trial):
    up = trial.data.xmat[trial.chassis, 6:9]
    return np.array((np.arctan2(up[1], up[2]), np.arctan2(up[0], np.hypot(up[1], up[2]))))


def run(trial, initial, *, gains=None, pulse=None, periodic=None, trace=None):
    """Release once, then use sampled attitude, gyro and quantized wheel encoders."""
    trial.reset(roll_deg=initial[0], pitch_deg=initial[1])
    d, m, drive = trial.data, trial.model, trial.drive
    force = np.zeros(6)
    body_dof = m.jnt_dofadr[m.joint("floating_base").id]
    target = np.r_[0., imu_attitude_at_rest(trial)[1]]
    last_encoder = np.rint(np.rad2deg(d.qpos[trial.wheel_angles]))
    action = np.zeros(2)
    count = 0
    first_caster_loss = None
    loss_reason = None
    peak = 0.
    samples = round((.20 if pulse is not None else HORIZON_S) / SHIELD_DT)
    pulse = np.asarray(pulse) if pulse is not None else None
    for tick in range(samples):
        if tick % round(WRITE_DT / SHIELD_DT) == 0:
            attitude = imu_attitude(trial)
            gyro = d.qvel[body_dof+3:body_dof+6] * (1., -1., 1.)
            encoder = np.rint(np.rad2deg(d.qpos[trial.wheel_angles]))
            wheel_rate = np.deg2rad(encoder - last_encoder) / WRITE_DT
            last_encoder[:] = encoder
            if gains is not None:
                error = attitude - target
                common = gains[0] * error[1] + gains[1] * gyro[1] + gains[2] * np.mean(wheel_rate)
                differential = gains[3] * error[0] + gains[4] * gyro[0] + gains[5] * gyro[2]
                action = np.clip((common - differential, common + differential), -.23, .23)
            elif pulse is not None:
                action = pulse if .04 <= tick * SHIELD_DT < .16 else np.zeros(2)
            elif periodic is not None:
                period_s, sign = periodic
                phase = 2 * np.pi * tick * SHIELD_DT / period_s
                common = .09 * np.cos(phase)
                differential = sign * .12 * np.sin(phase)
                action = np.array((common - differential, common + differential))
            drive.command(action, d.qpos[trial.wheel_angles])
        d.ctrl[:] = drive.advance(d.qvel[trial.wheel_rates])
        mujoco.mj_step(m, d, trial.physics_per_tick)
        mujoco.mj_forward(m, d)
        support = support_signature(trial, force)
        supported = support >= 0 and support & 3 == 3
        if supported and support != 7 and first_caster_loss is None:
            first_caster_loss = (tick + 1) * SHIELD_DT
        peak = max(peak, abs(float(imu_attitude(trial)[0])))
        if trace is not None:
            row = trial.trace(action)
            row["both_tires_without_chassis_contact"] = supported
            trace.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
        if not supported:
            loss_reason = "chassis_contact" if support < 0 else "driven_tire_liftoff"
            break
        count += 1
    roll, pitch = np.rad2deg(imu_attitude(trial))
    return {"continuous_support_s": count * SHIELD_DT, "final_roll_deg": float(roll),
            "final_pitch_deg": float(pitch), "max_abs_roll_deg": float(np.rad2deg(peak)),
            "tested_window_s": samples * SHIELD_DT, "support_preserved": count == samples,
            "first_caster_loss_s": first_caster_loss, "termination": loss_reason or "window_complete"}


def imu_attitude_at_rest(trial):
    w, x, y, z = trial.stationary[trial.base_qpos+3:trial.base_qpos+7]
    up = (2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2 * (x*x + y*y))
    return np.array((np.arctan2(up[1], up[2]), np.arctan2(up[0], np.hypot(up[1], up[2]))))


def candidate_gains(seed):
    rng = np.random.default_rng(seed)
    # Explore both signs since wheel/ball tangency can reverse open-loop response.
    scale = np.array((6., .8, .03, 6., .8, .08))
    proposals = rng.uniform(-1., 1., size=(CANDIDATES, len(scale))) * scale
    proposals[::8, 3:] = 0.
    return proposals


def score(rows):
    holds = [row["continuous_support_s"] for row in rows]
    return min(holds), float(np.mean(holds)), -max(row["max_abs_roll_deg"] for row in rows)


def screen(output):
    output.mkdir(parents=True, exist_ok=False)
    results = {}
    for diameter in DIAMETERS_MM:
        trial = Trial(Ball(diameter_mm=diameter))
        if not trial.geometry()["valid"]:
            results[diameter] = {"geometry": trial.geometry(), "result": "inadmissible starting contact"}
            continue
        local = local_modes(trial)
        pulses = [{"action": action, "response": run(trial, initial, pulse=action), "initial": initial}
                  for initial in ((-5., 0.), (5., 0.)) for action in ACTIONS]
        periodic = [
            {"period_s": period, "turn_sign": sign, "initial": initial,
             "response": run(trial, initial, periodic=(period, sign))}
            for initial in ((-5., 0.), (5., 0.))
            for period in (.32, .64, .96)
            for sign in (-1, 1)
        ]
        proposals = []
        for gains in candidate_gains(seed=151):
            runs = [run(trial, initial, gains=gains) for initial in PITCH_ROLL]
            proposals.append({"gains": gains.tolist(), "training_probes": runs})
        best = max(proposals, key=lambda row: score(row["training_probes"]))
        held_out = []
        for i, initial in enumerate(HELD_OUT):
            for mode in ("motors_off", "feedback"):
                with gzip.open(output / f"{diameter}-{i}-{mode}.jsonl.gz", "wt", compresslevel=3) as trace:
                    gains = best["gains"] if mode == "feedback" else None
                    held_out.append({"mode": mode, "initial": initial,
                                     **run(trial, initial, gains=gains, trace=trace)})
        results[diameter] = {"local_modes": local, "pulses": pulses, "best": best,
                             "periodic_probes": periodic, "proposals": proposals, "held_out": held_out}
        print(json.dumps({"diameter_mm": diameter, "best": best["gains"], "held_out": held_out}),
              flush=True)
    (output / "summary.json").write_text(json.dumps({
        "mujoco": mujoco.__version__,
        "shield_dt_s": SHIELD_DT, "write_dt_s": WRITE_DT,
        "duty_cap": .23, "seed": 151, "feedback_proposals_per_diameter": CANDIDATES,
        "results": results,
        "interpretation": {
            "linearization": "Frozen contact snapshots with direct torques and nonzero acceleration residuals. "
                             "Small nonzero modal projections do not establish robust stabilizability.",
            "observation": "The feedback observes ideal sampled gravity direction, local gyro and encoder angle "
                           "increments. It has no measurement of relative sphere center, ball speed or contact mode. "
                           "Roll and pitch mode projections register in attitude. Recovery can still rely on "
                           "unobserved relative ball motion. This probe does not establish observability using a "
                           "physical IMU and encoder stream.",
        },
    }, indent=2, allow_nan=False) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    screen(parser.parse_args().out)


if __name__ == "__main__":
    main()
