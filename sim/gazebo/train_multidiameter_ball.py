"""Multi-Diameter (250-650 mm) + Low-PWM-Gain + Multi-Caster (`pom25_ball` / `stock_axle` / `legacy_ball`)
Dual-Engine MuJoCo + Gazebo Harmonic/DART Co-Training for `BallSteerFP32` (M3).

Warm-starts from the merged M2 weights (`firmware/core/ball_steer_fp32.py`, 16 -> 12 -> 2,
230 params / 920 B .rodata, 0 B internal DRAM) and runs:
  - Stage 1: Fast multi-regime MuJoCo ES across 12 physical cells crossing ball diameter
    (250, 350, 600, 650 mm), ball mass (0.35..1.40 kg), low-PWM gain (0.629..1.000),
    shield lag (0..160 ms), and all 3 caster profiles (`legacy_ball`, `stock_axle`, `pom25_ball`
    dry & PTFE-lubed).
  - Stage 2: Dual-engine MuJoCo + real local Gazebo Harmonic/DART ES polish on strictly
    disjoint training seeds (100, 101) covering:
      * 250 mm @ 0.35 kg (`legacy_ball`, g=1.0)
      * 600 mm @ 1.30 kg (`legacy_ball`, g=1.0 & g=0.629)
      * 600 mm @ 1.30 kg (`pom25_ball`, g=1.0)
      * 600 mm @ 1.30 kg (`stock_axle`, g=1.0)
  - Held-Out Qualification Gate: Disjoint Gazebo seeds (42, 200) across all 5 regimes +
    MuJoCo 12-course held-out + 4 dt=0.001 s + 3-caster elastic comparison.
  - Exports updated `firmware/core/ball_steer_fp32.{h,py}` ONLY when the held-out gate passes.

Simulation-only qualification; ZERO physical hardware actuation (`SECURITY.md`).
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, as_completed
from dataclasses import asdict, dataclass
import json
import math
import multiprocessing
from pathlib import Path
import time
from typing import Any

import numpy as np

from firmware.core.ball_steer_fp32 import (
    BALL_STEER_DUTY_CAP,
    BALL_STEER_HID,
    BALL_STEER_IN,
    BALL_STEER_RES_CAP,
    BallSteerTier1Fusion,
)
from sim.gazebo.ball_sim2sim import (
    BALL_SCENARIOS,
    _run_container_batch,
    thin_shell_inertia,
)
from sim.gazebo.cotrain_control import (
    DEFAULT_IMAGE,
    current_ball_steer_net,
    eval_mujoco_ball_heldout,
    score_gz_ball_episode,
)

TRAIN_GZ_SEEDS = (100, 101)
HELDOUT_GZ_SEEDS = (42, 200)


@dataclass(frozen=True)
class MultiRegimeCell:
    name: str
    diameter_mm: int
    ball_mass_kg: float
    inertia_factor: float
    stiff_contact: bool
    friction_mu: float
    low_pwm_gain: float
    shield_lag_s: float
    caster_profile: str
    cup_preset: str = "ptfe_lubed"
    weight: float = 1.0


def build_multiregime_train_cells() -> list[MultiRegimeCell]:
    """12 orthogonal training cells spanning 250-650 mm, 0.35-1.40 kg, gain 0.629-1.0, and 3 casters."""
    return [
        # 250 mm @ 0.35 kg (hardest Gazebo transfer cliff + realistic lag)
        MultiRegimeCell("d250_m035_leg_g100_l0", 250, 0.35, 2.0 / 3.0, True, 0.80, 1.000, 0.00, "legacy_ball", weight=1.6),
        MultiRegimeCell("d250_m035_leg_g629_l14", 250, 0.35, 2.0 / 3.0, False, 0.72, 0.629, 0.14, "legacy_ball", weight=1.4),
        # 250 mm @ 1.30 kg (legacy & stock_axle; pom25_ball excluded on 250 mm due to 0.42 mm housing lip geometry)
        MultiRegimeCell("d250_m130_leg_g100_l16", 250, 1.30, 2.0 / 3.0, True, 0.80, 1.000, 0.16, "legacy_ball", weight=1.1),
        MultiRegimeCell("d250_m130_stk_g629_l14", 250, 1.30, 2.0 / 3.0, False, 0.72, 0.629, 0.14, "stock_axle", weight=1.0),
        # Intermediate 350 mm
        MultiRegimeCell("d350_m080_leg_g800_l14", 350, 0.80, 2.0 / 3.0, False, 0.75, 0.800, 0.14, "legacy_ball", weight=0.9),
        # 600 mm @ 1.30 kg legacy_ball (must stay near 100%)
        MultiRegimeCell("d600_m130_leg_g100_l0", 600, 1.30, 2.0 / 3.0, True, 0.80, 1.000, 0.00, "legacy_ball", weight=1.3),
        MultiRegimeCell("d600_m130_leg_g629_l16", 600, 1.30, 2.0 / 3.0, False, 0.72, 0.629, 0.16, "legacy_ball", weight=1.2),
        # 600 mm @ 1.30 kg pom25_ball (PTFE + dry cup + both lag/gain extremes)
        MultiRegimeCell("d600_m130_pom_ptfe_g100_l0", 600, 1.30, 2.0 / 3.0, True, 0.80, 1.000, 0.00, "pom25_ball", "ptfe_lubed", weight=1.5),
        MultiRegimeCell("d600_m130_pom_dry_g629_l16", 600, 1.30, 2.0 / 3.0, False, 0.72, 0.629, 0.16, "pom25_ball", "dry_petg_pom", weight=1.4),
        # 600 mm @ 1.30 kg stock_axle (cylindrical 1-DOF stock roller)
        MultiRegimeCell("d600_m130_stk_g100_l0", 600, 1.30, 2.0 / 3.0, True, 0.80, 1.000, 0.00, "stock_axle", weight=1.4),
        MultiRegimeCell("d600_m130_stk_g629_l16", 600, 1.30, 2.0 / 3.0, False, 0.72, 0.629, 0.16, "stock_axle", weight=1.3),
        # 650 mm @ 1.40 kg pom25_ball (large gym ball)
        MultiRegimeCell("d650_m140_pom_ptfe_g100_l14", 650, 1.40, 2.0 / 3.0, False, 0.75, 1.000, 0.14, "pom25_ball", "ptfe_lubed", weight=1.0),
    ]


# Worker-local cache of pre-built MuJoCo Trials keyed by cell.name
_WORKER_TRIALS: dict[str, Any] = {}


def _get_worker_trial(cell: MultiRegimeCell, dt: float = 0.002):
    key = f"{cell.name}_{dt}"
    if key not in _WORKER_TRIALS:
        from sim.mujoco.ball_balance import Ball, Trial

        solref = (0.004, 1.0) if cell.stiff_contact else (0.012, 0.85)
        ball = Ball(
            diameter_mm=cell.diameter_mm,
            mass_kg=cell.ball_mass_kg,
            inertia_factor=cell.inertia_factor,
            tire_friction=cell.friction_mu,
            caster_friction=min(cell.friction_mu, 0.70),
            ground_friction=cell.friction_mu,
            contact_time_s=solref[0],
            contact_damping_ratio=solref[1],
        )
        trial = Trial(ball, dt=dt, caster_profile=cell.caster_profile, cup_preset=cell.cup_preset)
        trial.drive.low_fraction = np.array([cell.low_pwm_gain, cell.low_pwm_gain], dtype=np.float64)
        trial.drive.high_fraction = (1.0 - 0.23 * trial.drive.low_fraction) / 0.77
        _WORKER_TRIALS[key] = trial
    return _WORKER_TRIALS[key]


def _eval_multiregime_cell(args: tuple[MultiRegimeCell, list[float], float, float, int]) -> dict:
    """Evaluate one parameter vector on one MultiRegimeCell across 4 canonical courses in MuJoCo."""
    import mujoco
    from sim.mujoco.ball_balance import SHIELD_DT, WRITE_DT
    from sim.mujoco.ball_controls import support_signature
    from sim.mujoco.ball_steer_fusion import (
        GRAVITY_VEC,
        IMU_OFFSET,
        QUAD_NOM_D_M,
        WHEEL_R,
        TinyMLPFP32,
        _attitude_from_quat,
        _clamp,
        _course_reference,
        _quad_crown_sensors,
        _wrap,
        inner_balance_and_classical_steer,
    )

    cell, params, duration_s, dt, seed_base = args
    trial = _get_worker_trial(cell, dt=dt)
    model, data = trial.model, trial.data
    base_dof = int(model.joint("floating_base").dofadr[0])
    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    gid = np.array([-1], dtype=np.int32)
    force_buf = np.zeros(6, dtype=np.float64)
    net = TinyMLPFP32(BALL_STEER_IN, BALL_STEER_HID, 2, params)

    courses = (
        ("crown_hold_disturb", 0.0, 0.0, 1.0),
        ("straight_transport_stop", 0.5, -0.4, 1.0),
        ("curve_turn_90", -0.5, 0.4, 1.0),
        ("slalom_weave", 0.4, 0.4, -1.0),
    )
    ctrl_every = max(1, int(round(WRITE_DT / dt)))
    imu_every = max(1, int(round(0.005 / dt)))
    shield_substeps = max(1, int(round(dt / SHIELD_DT)))
    support_every = max(1, int(round(0.010 / dt)))
    n_steps = int(round(duration_s / dt))

    surv_fracs = []
    scores = []
    full_count = 0

    def _passive_cb(_m, d):
        if trial.cup_physics is not None:
            trial.cup_physics.add_passive_qfrc(d)

    if trial.cup_physics is not None:
        mujoco.set_mjcb_passive(_passive_cb)
    try:
        for idx, (kind, roll0, pitch0_pert, turn_sign) in enumerate(courses):
            rng = np.random.default_rng(seed_base + idx)
            trial.reset(roll_deg=roll0, pitch_deg=pitch0_pert)
            rot0 = data.xmat[trial.chassis].reshape(3, 3).copy()
            yaw0 = math.atan2(rot0[1, 0], rot0[0, 0])
            fwd0 = np.array((math.cos(yaw0), math.sin(yaw0)), dtype=np.float64)
            lat0 = np.array((-math.sin(yaw0), math.cos(yaw0)), dtype=np.float64)

            roll_s, pitch_s = _attitude_from_quat(data.qpos[trial.base_qpos + 3 : trial.base_qpos + 7])
            pitch_ref = pitch_s
            _, _, d_nom = _quad_crown_sensors(model, data, trial.chassis, geomgroup, gid, rng, QUAD_NOM_D_M)
            fusion = BallSteerTier1Fusion(pitch_ref=pitch_ref)
            last_enc_deg = np.rint(np.rad2deg(data.qpos[trial.wheel_angles]))
            pos_est = np.zeros(2, dtype=np.float64)
            yaw_est = 0.0
            gx_s = gy_s = gz_s = 0.0
            ax_ema = ay_ema = az_ema = 0.0
            az_prev = 0.0
            az_hf_ema = 0.0
            alive_steps = 0
            delay_steps = 1 if cell.shield_lag_s > 0.0 else 0
            tau_s = max(0.02, cell.shield_lag_s - 0.035 - 0.02) if cell.shield_lag_s > 0.0 else 0.0
            lag_alpha = (1.0 - math.exp(-WRITE_DT / tau_s)) if tau_s > 0.0 else 1.0
            cmd_queue = [np.zeros(2, dtype=np.float64) for _ in range(max(1, delay_steps))]
            shield_filt = np.zeros(2, dtype=np.float64)
            yaw_errs = []
            v_errs = []
            prev_true_yaw = yaw0
            unwrapped_yaw = 0.0

            for step in range(n_steps):
                t_s = step * dt
                data.xfrc_applied[:] = 0.0
                if kind == "crown_hold_disturb":
                    if 1.6 <= t_s < 1.80:
                        data.xfrc_applied[trial.sphere, 0] = 0.45 * fwd0[0] + 0.16 * lat0[0]
                        data.xfrc_applied[trial.sphere, 1] = 0.45 * fwd0[1] + 0.16 * lat0[1]
                    elif 3.0 <= t_s < 3.20:
                        data.xfrc_applied[trial.sphere, 0] = -0.45 * fwd0[0] - 0.16 * lat0[0]
                        data.xfrc_applied[trial.sphere, 1] = -0.45 * fwd0[1] - 0.16 * lat0[1]

                if step % imu_every == 0:
                    r_raw, p_raw = _attitude_from_quat(data.qpos[trial.base_qpos + 3 : trial.base_qpos + 7])
                    rot_b = data.xmat[trial.chassis].reshape(3, 3)
                    g_raw = data.qvel[base_dof + 3 : base_dof + 6]
                    lin_acc = (
                        rot_b.T @ (data.qacc[base_dof : base_dof + 3] - GRAVITY_VEC)
                        + np.cross(data.qacc[base_dof + 3 : base_dof + 6], IMU_OFFSET)
                        + np.cross(g_raw, np.cross(g_raw, IMU_OFFSET))
                    )
                    roll_s, pitch_s = r_raw, p_raw
                    gx_s, gy_s, gz_s = float(g_raw[0]), float(g_raw[1]), float(g_raw[2])
                    ax_s, ay_s = float(lin_acc[0]), float(lin_acc[1])
                    az_c = float(lin_acc[2]) - 9.80665
                    imu_dt = imu_every * dt
                    yaw_rate = (gy_s * math.sin(roll_s) + gz_s * math.cos(roll_s)) / max(0.3, math.cos(pitch_s))
                    yaw_est += yaw_rate * imu_dt
                    ax_ema = 0.65 * ax_ema + 0.35 * ax_s
                    ay_ema = 0.65 * ay_ema + 0.35 * ay_s
                    az_hf = abs(az_c - az_ema)
                    az_hf_ema = 0.75 * az_hf_ema + 0.25 * az_hf
                    az_ema = 0.60 * az_ema + 0.40 * az_c

                if step % ctrl_every == 0:
                    enc_deg = np.rint(np.rad2deg(data.qpos[trial.wheel_angles]))
                    w_rates = np.deg2rad(enc_deg - last_enc_deg) / WRITE_DT
                    last_enc_deg = enc_deg
                    wl, wr = float(w_rates[0]), float(w_rates[1])
                    wm = 0.5 * (wl + wr)
                    v_est_fwd = -wm * WHEEL_R
                    pos_est[0] += v_est_fwd * math.cos(yaw_est) * WRITE_DT
                    pos_est[1] += v_est_fwd * math.sin(yaw_est) * WRITE_DT

                    d_az = az_ema - az_prev
                    az_prev = az_ema
                    q_drop, q_asym, _ = _quad_crown_sensors(model, data, trial.chassis, geomgroup, gid, rng, d_nom)
                    v_des, w_des, yaw_ref = _course_reference(kind, t_s, pos_est, yaw_est, turn_sign)

                    _, _, _, feats = fusion.step(
                        roll_s,
                        pitch_s,
                        gx_s,
                        gy_s,
                        gz_s,
                        wl,
                        wr,
                        ax_ema,
                        ay_ema,
                        az_ema,
                        az_hf_ema,
                        q_drop,
                        q_asym,
                        v_des,
                        w_des,
                        dt=WRITE_DT,
                    )
                    c_base, d_base = inner_balance_and_classical_steer(
                        roll_s, pitch_s, pitch_ref, gx_s, gy_s, gz_s, wm, az_ema, d_az, v_des, w_des, True
                    )
                    out_nn = net.forward(feats)
                    dc = BALL_STEER_RES_CAP * math.tanh(_clamp(out_nn[0], -12.0, 12.0))
                    dd = BALL_STEER_RES_CAP * math.tanh(_clamp(out_nn[1], -12.0, 12.0))
                    c_cmd = _clamp(c_base + dc, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                    d_cmd = _clamp(d_base + dd, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                    l_duty = _clamp(c_cmd - d_cmd, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                    r_duty = _clamp(c_cmd + d_cmd, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                    fusion.prev_common = 0.5 * (l_duty + r_duty)
                    fusion.prev_diff = 0.5 * (r_duty - l_duty)

                    raw_lr = np.array((l_duty, r_duty), dtype=np.float64)
                    if cell.shield_lag_s > 0.0:
                        cmd_queue.append(raw_lr)
                        delayed_lr = cmd_queue.pop(0)
                        shield_filt = shield_filt + lag_alpha * (delayed_lr - shield_filt)
                        applied_lr = np.clip(shield_filt, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                    else:
                        applied_lr = raw_lr
                    trial.drive.command(applied_lr, data.qpos[trial.wheel_angles])

                    rot_t = data.xmat[trial.chassis].reshape(3, 3)
                    true_yaw = math.atan2(rot_t[1, 0], rot_t[0, 0])
                    unwrapped_yaw += _wrap(true_yaw - prev_true_yaw)
                    prev_true_yaw = true_yaw
                    ball_dof = int(model.joint("sphere_free").dofadr[0])
                    bv_body = rot_t.T @ data.qvel[ball_dof : ball_dof + 3]
                    v_errs.append(abs(float(bv_body[0]) - v_des))
                    yaw_errs.append(abs(math.degrees(_wrap(unwrapped_yaw - yaw_ref))))

                tq = np.zeros(2, dtype=np.float64)
                for _ in range(shield_substeps):
                    tq = trial.drive.advance(data.qvel[trial.wheel_rates])
                data.ctrl[:] = tq
                mujoco.mj_step(model, data)

                if step % support_every == 0 or step == n_steps - 1:
                    sig = support_signature(trial, force_buf)
                    r_true, p_true = _attitude_from_quat(data.qpos[trial.base_qpos + 3 : trial.base_qpos + 7])
                    if not (sig >= 0 and (sig & 3) == 3) or abs(r_true) > math.radians(34.0) or abs(p_true - pitch_ref) > math.radians(34.0):
                        break
                alive_steps += 1

            sf = alive_steps / max(1, n_steps)
            full = 1.0 if alive_steps == n_steps else 0.0
            v_mae = float(np.mean(v_errs)) if v_errs else 0.25
            y_mae = float(np.mean(yaw_errs)) if yaw_errs else 90.0
            ep_score = (
                60.0 * sf
                + 15.0 * full
                + 12.0 * max(0.0, 1.0 - v_mae / 0.16)
                + 13.0 * max(0.0, 1.0 - y_mae / 65.0)
            )
            surv_fracs.append(sf)
            scores.append(ep_score)
            if alive_steps == n_steps:
                full_count += 1
    finally:
        if trial.cup_physics is not None:
            mujoco.set_mjcb_passive(None)

    return {
        "name": cell.name,
        "weight": cell.weight,
        "surv_pct": round(100.0 * float(np.mean(surv_fracs)), 2),
        "score": round(float(np.mean(scores)), 2),
        "full": full_count,
        "n": len(courses),
    }


def eval_gazebo_multiregime(
    net_dict: dict,
    seeds: tuple[int, ...],
    work_dir: Path,
    *,
    image: str = DEFAULT_IMAGE,
    tag_prefix: str = "m3",
    max_workers: int = 5,
    scenarios: tuple[str, ...] = BALL_SCENARIOS,
) -> dict:
    """Evaluate a BallSteerFP32 candidate across all 5 key Gazebo Harmonic regimes in parallel containers."""
    work_dir.mkdir(parents=True, exist_ok=True)
    regimes = (
        ("gz_250_0p35kg_legacy", 0.125, 0.35, "legacy_ball", 1.000),
        ("gz_600_1p30kg_legacy", 0.300, 1.30, "legacy_ball", 1.000),
        ("gz_600_1p30kg_pom25", 0.300, 1.30, "pom25_ball", 1.000),
        ("gz_600_1p30kg_stock_axle", 0.300, 1.30, "stock_axle", 1.000),
        ("gz_600_1p30kg_g0629", 0.300, 1.30, "legacy_ball", 0.629),
    )
    jobs = [(rname, rad, mass, cprof, gain, sd) for (rname, rad, mass, cprof, gain) in regimes for sd in seeds]
    raw: dict[str, dict[int, dict]] = {r[0]: {} for r in regimes}

    def _run_job(job):
        rname, rad, mass, cprof, gain, sd = job
        tag = f"{tag_prefix}_{rname}_s{sd}_{int(time.time() * 1000) % 100000}"
        res = _run_container_batch(
            tag,
            "ball",
            list(scenarios),
            work_dir,
            sd,
            image=image,
            motor_mode="duty",
            gyro_zero=True,
            ball_radius=rad,
            ball_mass=mass,
            ball_mu=0.80,
            caster_profile=cprof,
            duty_gain=gain,
            controllers=["ball_steer_fp32"],
            weights=net_dict,
        )
        return rname, sd, {sc: res[sc]["ball_steer_fp32"] for sc in scenarios}

    with ThreadPoolExecutor(max_workers=min(max_workers, max(1, len(jobs)))) as pool:
        futs = [pool.submit(_run_job, j) for j in jobs]
        for fut in as_completed(futs):
            rname, sd, sc_map = fut.result()
            raw[rname][sd] = sc_map

    summary: dict[str, Any] = {"regimes": {}}
    all_survs = []
    all_scores = []
    for rname, rad, mass, cprof, gain in regimes:
        survs = []
        scores = []
        fulls = 0
        total = 0
        for sd in seeds:
            for sc in scenarios:
                ep = raw[rname][sd][sc]
                survs.append(float(ep["surv_pct"]))
                scores.append(score_gz_ball_episode(sc, ep))
                fulls += 1 if ep.get("survived_full") else 0
                total += 1
        all_survs.extend(survs)
        all_scores.extend(scores)
        summary["regimes"][rname] = {
            "diameter_mm": int(round(rad * 2000)),
            "mass_kg": mass,
            "caster_profile": cprof,
            "low_pwm_gain": gain,
            "mean_surv_pct": round(float(np.mean(survs)), 1),
            "mean_score": round(float(np.mean(scores)), 2),
            "full_survived": fulls,
            "total_episodes": total,
        }
    summary["overall_surv_pct"] = round(float(np.mean(all_survs)), 1)
    summary["overall_score"] = round(float(np.mean(all_scores)), 2)
    return summary


def score_multiregime_rows(rows: list[dict]) -> tuple[float, float, float]:
    """Weighted MuJoCo multi-regime objective + mean survival + worst-cell survival."""
    w_sum = sum(r["weight"] for r in rows)
    w_score = sum(r["weight"] * r["score"] for r in rows) / max(1e-9, w_sum)
    mean_surv = float(np.mean([r["surv_pct"] for r in rows]))
    min_surv = float(min(r["surv_pct"] for r in rows))
    obj = w_score + 0.18 * min_surv
    return float(obj), mean_surv, min_surv


def score_gazebo_multiregime(gz_res: dict) -> float:
    """Scalar Gazebo multi-regime objective emphasizing 250 mm + pom25_ball + stock_axle + preserving 600 mm."""
    regs = gz_res["regimes"]
    s250 = regs["gz_250_0p35kg_legacy"]["mean_score"]
    s600 = regs["gz_600_1p30kg_legacy"]["mean_score"]
    spom = regs["gz_600_1p30kg_pom25"]["mean_score"]
    sstk = regs["gz_600_1p30kg_stock_axle"]["mean_score"]
    sg629 = regs["gz_600_1p30kg_g0629"]["mean_score"]
    surv_600 = regs["gz_600_1p30kg_legacy"]["mean_surv_pct"]
    # Hard penalty if canonical 600 mm legacy drops below 98%
    reg_600_pen = 3.0 * max(0.0, 98.0 - surv_600)
    return float(0.28 * s250 + 0.18 * s600 + 0.24 * spom + 0.16 * sstk + 0.14 * sg629 - reg_600_pen)


def run_training(
    work_dir: Path,
    *,
    image: str = DEFAULT_IMAGE,
    workers: int = 12,
    mj_gens: int = 16,
    mj_pop: int = 24,
    gz_gens: int = 5,
    gz_pop: int = 5,
    seed: int = 907,
    warmstart_nd: dict | None = None,
) -> dict:
    """Run Stage 1 MuJoCo multi-regime ES + Stage 2 dual-engine MuJoCo/Gazebo ES + held-out gate.

    Protects the canonical 20-course ribbed-elastic 120-200 ms shield-lag training suite
    (`mj_elastic_train`) directly in BOTH stages while unlocking nonlinear hidden units 2..11
    so the compact 16->12->2 (920 B) policy can adapt across diameter, lag, gain, and caster.
    """
    from sim.mujoco.ball_steer_fusion import (
        _eval_worker as _el_eval_worker,
        _init_worker as _el_init_worker,
        _precompute_one_snap,
        aggregate_metrics,
        build_course_suites,
    )

    t0 = time.monotonic()
    m2_nd = current_ball_steer_net()
    init_nd = warmstart_nd if warmstart_nd is not None else m2_nd
    n_in = int(init_nd["n_in"])
    n_hid = int(init_nd["n_hid"])
    mu = np.asarray(init_nd["params"], dtype=np.float64)
    dim = len(mu)
    rng = np.random.default_rng(seed)

    # Unlock nonlinear hidden units h=2..11 while keeping linear pass-through units h=0..1 gentle
    step_scale = np.ones(dim, dtype=np.float64)
    step_scale[: 2 * n_in] = 0.22                # W1[0:2] linear units
    step_scale[2 * n_in : n_in * n_hid] = 0.90   # W1[2:12] nonlinear feature detectors
    b1_start = n_in * n_hid
    step_scale[b1_start : b1_start + 2] = 0.25   # B1[0:2]
    step_scale[b1_start + 2 : b1_start + n_hid] = 0.65
    w2_start = b1_start + n_hid
    for out_i in range(2):
        row = w2_start + out_i * n_hid
        step_scale[row : row + 2] = 0.20         # W2[:, 0:2] pass-through weights
        step_scale[row + 2 : row + n_hid] = 0.85 # W2[:, 2:12] unlock nonlinear residual mixing!
    step_scale[-2:] = 0.20

    cells = build_multiregime_train_cells()
    nc = len(cells)

    # Precompute 12 representative ribbed-elastic 120-200 ms lag TRAIN courses (strictly train split!)
    train_el_all, _ = build_course_suites(base_seed=151)
    el_train_c = [train_el_all[ki * 5 + i] for ki in range(4) for i in range(3)]
    n_el = len(el_train_c)
    with ProcessPoolExecutor(max_workers=workers) as pre_pool:
        el_snaps = dict(pre_pool.map(_precompute_one_snap, el_train_c))

    def _eval_el_train(el_pool, cands_p: list[np.ndarray]) -> list[tuple[float, float]]:
        tasks = [
            (c, "BS3_fp32_tier1_fused", {"n_in": n_in, "n_hid": n_hid, "params": p.tolist()})
            for p in cands_p
            for c in el_train_c
        ]
        rows = list(el_pool.map(_el_eval_worker, tasks))
        out = []
        for ci in range(len(cands_p)):
            agg = aggregate_metrics(rows[ci * n_el : (ci + 1) * n_el])
            out.append((float(agg["mean_score"]), float(agg["surv_pct"])))
        return out

    print(
        f"=== Stage 1: Multi-Regime + Elastic-Protected MuJoCo ES ({nc} multi + {n_el} elastic train, "
        f"gens={mj_gens}, pop={mj_pop}) ===",
        flush=True,
    )
    with (
        ProcessPoolExecutor(max_workers=workers) as pool,
        ProcessPoolExecutor(max_workers=workers, initializer=_el_init_worker, initargs=(el_snaps,)) as el_pool,
    ):
        m2_p = np.asarray(m2_nd["params"], dtype=np.float64)
        m2_el_sc, m2_el_sv = _eval_el_train(el_pool, [m2_p])[0]
        init_el_sc, init_el_sv = _eval_el_train(el_pool, [mu])[0]
        base_rows = list(pool.map(_eval_multiregime_cell, [(c, mu.tolist(), 3.6, 0.002, 200) for c in cells]))
        base_obj, base_surv, base_min = score_multiregime_rows(base_rows)
        el_floor = m2_el_sc - 1.0
        print(
            f"  [S1] gen 00 | multi_obj={base_obj:6.2f} multi_surv={base_surv:5.1f}% min_cell={base_min:5.1f}% "
            f"| el_tr={init_el_sc:5.2f} ({init_el_sv:5.1f}%, M2={m2_el_sc:5.2f})",
            flush=True,
        )

        best_p = mu.copy()
        best_obj = base_obj + 0.35 * init_el_sc
        best_multi_obj = base_obj
        best_el_sc = init_el_sc
        sigma = 0.09

        for gen in range(1, mj_gens + 1):
            cands = [best_p.copy()]
            for _ in range((mj_pop - 1) // 2):
                eps = rng.normal(0.0, sigma, dim) * step_scale
                cands.append(np.clip(mu + eps, -6.0, 6.0))
                cands.append(np.clip(mu - eps, -6.0, 6.0))
            while len(cands) < mj_pop:
                cands.append(np.clip(mu + rng.normal(0.0, sigma, dim) * step_scale, -6.0, 6.0))

            tasks = [(c, p.tolist(), 3.6, 0.002, 200) for p in cands for c in cells]
            all_rows = list(pool.map(_eval_multiregime_cell, tasks))
            el_scores = _eval_el_train(el_pool, cands)
            scored = []
            for ci, p in enumerate(cands):
                sub = all_rows[ci * nc : (ci + 1) * nc]
                mjo, ms, mns = score_multiregime_rows(sub)
                el_sc, el_sv = el_scores[ci]
                el_pen = 3.0 * max(0.0, el_floor - el_sc)
                obj = mjo + 0.35 * el_sc - el_pen - 0.004 * float(np.mean(p * p))
                scored.append((obj, p, mjo, ms, mns, el_sc, el_sv))
            scored.sort(key=lambda x: x[0], reverse=True)
            elites = scored[: max(5, mj_pop // 3)]
            ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
            ws /= ws.sum()
            mu = 0.65 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.35 * mu
            if elites[0][0] > best_obj:
                best_obj = elites[0][0]
                best_p = elites[0][1].copy()
                best_multi_obj = elites[0][2]
                best_el_sc = elites[0][5]
            sigma = max(0.030, sigma * 0.90)
            if gen % 2 == 0 or gen == mj_gens:
                print(
                    f"  [S1] gen {gen:02d} | obj={best_obj:6.2f} multi={elites[0][3]:5.1f}% "
                    f"el_tr={elites[0][5]:5.2f} ({elites[0][6]:5.1f}%) sigma={sigma:.3f}",
                    flush=True,
                )

        s1_nd = {
            "n_in": n_in,
            "n_hid": n_hid,
            "params": [round(float(x), 6) for x in best_p.tolist()],
            "param_count": dim,
            "fp32_bytes": dim * 4,
        }

        print(
            f"\n=== Stage 2: Dual-Engine Elastic+Multi MuJoCo + Real Gazebo ES Polish "
            f"(train seeds={TRAIN_GZ_SEEDS}, gens={gz_gens}, pop={gz_pop}) ===",
            flush=True,
        )
        gz_init_tr = eval_gazebo_multiregime(init_nd, (TRAIN_GZ_SEEDS[0],), work_dir / "s2_init", image=image, tag_prefix="s2i")
        gz_s1_tr = eval_gazebo_multiregime(s1_nd, (TRAIN_GZ_SEEDS[0],), work_dir / "s2_s1", image=image, tag_prefix="s2s1")

        def _dual_obj(mj_obj: float, el_sc: float, gz_r: dict) -> float:
            el_pen = 2.5 * max(0.0, el_floor - el_sc)
            return 0.25 * mj_obj + 0.20 * el_sc + 0.55 * score_gazebo_multiregime(gz_r) - el_pen

        d_init = _dual_obj(base_obj, init_el_sc, gz_init_tr)
        d_s1 = _dual_obj(best_multi_obj, best_el_sc, gz_s1_tr)
        print(
            f"  [S2] init   : mj={base_obj:5.2f} el={init_el_sc:5.2f} gz={gz_init_tr['overall_surv_pct']:5.1f}% dual={d_init:6.2f} | "
            f"{ {k[3:]: v['mean_surv_pct'] for k, v in gz_init_tr['regimes'].items()} }",
            flush=True,
        )
        print(
            f"  [S2] S1 cand: mj={best_multi_obj:5.2f} el={best_el_sc:5.2f} gz={gz_s1_tr['overall_surv_pct']:5.1f}% dual={d_s1:6.2f} | "
            f"{ {k[3:]: v['mean_surv_pct'] for k, v in gz_s1_tr['regimes'].items()} }",
            flush=True,
        )

        if d_s1 >= d_init:
            cur_best_p = best_p.copy()
            cur_best_dual = d_s1
        else:
            cur_best_p = mu.copy() if mj_gens == 0 else np.asarray(init_nd["params"], dtype=np.float64)
            cur_best_dual = d_init

        mu2 = cur_best_p.copy()
        sigma2 = 0.13
        for gen in range(1, gz_gens + 1):
            # Pre-screen 24 candidates on BOTH elastic-train and multi-regime MuJoCo -> promote top `gz_pop` to live Gazebo!
            pre_cands = []
            for _ in range(12):
                eps = rng.normal(0.0, sigma2, dim) * step_scale
                pre_cands.append(np.clip(mu2 + eps, -6.0, 6.0))
                pre_cands.append(np.clip(mu2 - eps, -6.0, 6.0))
            pre_tasks = [(c, p.tolist(), 3.6, 0.002, 200) for p in pre_cands for c in cells]
            pre_rows = list(pool.map(_eval_multiregime_cell, pre_tasks))
            pre_el = _eval_el_train(el_pool, pre_cands)
            pre_scored = []
            for ci, p in enumerate(pre_cands):
                sub = pre_rows[ci * nc : (ci + 1) * nc]
                mjo, ms, _ = score_multiregime_rows(sub)
                el_sc, _ = pre_el[ci]
                el_pen = 3.0 * max(0.0, el_floor - el_sc)
                # Keep diverse high-elastic + high-multi candidates (avoid rejecting nonlinear Gazebo explorers)
                pre_scored.append((mjo + 0.40 * el_sc - el_pen, mjo, el_sc, p))
            pre_scored.sort(key=lambda x: x[0], reverse=True)
            shortlist = pre_scored[:gz_pop]

            gz_scored = []
            for ci, (_, mjo, el_sc, p) in enumerate(shortlist):
                cnd = {"n_in": n_in, "n_hid": n_hid, "params": [round(float(x), 6) for x in p.tolist()]}
                gz_r = eval_gazebo_multiregime(
                    cnd,
                    (TRAIN_GZ_SEEDS[0],) if gen < gz_gens else TRAIN_GZ_SEEDS,
                    work_dir / f"s2_g{gen}_c{ci}",
                    image=image,
                    tag_prefix=f"m3g{gen}c{ci}",
                    max_workers=5,
                )
                d_val = _dual_obj(mjo, el_sc, gz_r)
                gz_scored.append((d_val, p, mjo, el_sc, gz_r))

            gz_scored.sort(key=lambda x: x[0], reverse=True)
            elites = gz_scored[: max(2, len(gz_scored) // 2)]
            ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
            ws /= ws.sum()
            mu2 = 0.65 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.35 * mu2
            if elites[0][0] > cur_best_dual:
                cur_best_dual = elites[0][0]
                cur_best_p = elites[0][1].copy()
            sigma2 = max(0.035, sigma2 * 0.86)
            top_g = elites[0][4]
            print(
                f"  [S2] gen {gen:02d} | best_dual={cur_best_dual:6.2f} top_el={elites[0][3]:5.2f} "
                f"top_gz={top_g['overall_surv_pct']:5.1f}% | { {k[3:]: v['mean_surv_pct'] for k, v in top_g['regimes'].items()} }",
                flush=True,
            )

    cand_nd = {
        "n_in": n_in,
        "n_hid": n_hid,
        "params": [round(float(x), 6) for x in cur_best_p.tolist()],
        "param_count": dim,
        "fp32_bytes": dim * 4,
    }

    print(f"\n=== Disjoint Held-Out Validation Gate (Gazebo seeds={HELDOUT_GZ_SEEDS} + MuJoCo 12-course + dt=1ms) ===", flush=True)
    gz_ho_m2 = eval_gazebo_multiregime(m2_nd, HELDOUT_GZ_SEEDS, work_dir / "ho_m2", image=image, tag_prefix="hom2", max_workers=5)
    gz_ho_m3 = eval_gazebo_multiregime(cand_nd, HELDOUT_GZ_SEEDS, work_dir / "ho_m3", image=image, tag_prefix="hom3", max_workers=5)
    mj_ho_m2 = eval_mujoco_ball_heldout(m2_nd, workers=workers)
    mj_ho_m3 = eval_mujoco_ball_heldout(cand_nd, workers=workers)

    # Also evaluate full 12-cell multi-regime suite on unseen evaluation seeds (500+)
    with ProcessPoolExecutor(max_workers=workers) as pool:
        mr_ho_m2 = list(pool.map(_eval_multiregime_cell, [(c, m2_nd["params"], 4.0, 0.002, 500) for c in cells]))
        mr_ho_m3 = list(pool.map(_eval_multiregime_cell, [(c, cand_nd["params"], 4.0, 0.002, 500) for c in cells]))

    # Strict acceptance gate:
    # 1. Canonical 600 mm legacy Gazebo survival remains >= 98.0% (preserves 8/8!)
    # 2. Gazebo overall multi-regime survival improves over M2 (with strong pom25/stock/250mm gain)
    # 3. Both MuJoCo multi-regime AND MuJoCo 12-course elastic held-out improve or stay above M2!
    gz_600_ok = gz_ho_m3["regimes"]["gz_600_1p30kg_legacy"]["mean_surv_pct"] >= 98.0
    gz_overall_gain = gz_ho_m3["overall_surv_pct"] > gz_ho_m2["overall_surv_pct"] + 2.0
    mr_mj_m2 = float(np.mean([r["surv_pct"] for r in mr_ho_m2]))
    mr_mj_m3 = float(np.mean([r["surv_pct"] for r in mr_ho_m3]))
    mj_multi_ok = mr_mj_m3 >= mr_mj_m2
    mj_elastic_ok = mj_ho_m3["held_out"]["mean_score"] >= mj_ho_m2["held_out"]["mean_score"] - 0.5
    gate_passed = bool(gz_600_ok and gz_overall_gain and mj_multi_ok and mj_elastic_ok)

    print(
        f"  [GATE] passed={gate_passed} | gz_overall: M2={gz_ho_m2['overall_surv_pct']}% -> M3={gz_ho_m3['overall_surv_pct']}% | "
        f"gz_600_legacy={gz_ho_m3['regimes']['gz_600_1p30kg_legacy']['mean_surv_pct']}% | "
        f"mj_multi: M2={mr_mj_m2:.1f}% -> M3={mr_mj_m3:.1f}% | "
        f"mj_elastic: M2={mj_ho_m2['held_out']['mean_score']:.2f} -> M3={mj_ho_m3['held_out']['mean_score']:.2f}",
        flush=True,
    )

    return {
        "gate_passed": gate_passed,
        "elapsed_s": round(time.monotonic() - t0, 1),
        "m2_policy": m2_nd,
        "m3_candidate": cand_nd,
        "stage1_candidate": s1_nd,
        "heldout_gazebo_m2": gz_ho_m2,
        "heldout_gazebo_m3": gz_ho_m3,
        "heldout_mujoco_elastic_m2": mj_ho_m2,
        "heldout_mujoco_elastic_m3": mj_ho_m3,
        "heldout_mujoco_multiregime_m2": mr_ho_m2,
        "heldout_mujoco_multiregime_m3": mr_ho_m3,
        "summary": {
            "gz_overall_surv_m2": gz_ho_m2["overall_surv_pct"],
            "gz_overall_surv_m3": gz_ho_m3["overall_surv_pct"],
            "mj_multiregime_surv_m2": round(mr_mj_m2, 2),
            "mj_multiregime_surv_m3": round(mr_mj_m3, 2),
            "mj_elastic_surv_m2": mj_ho_m2["held_out"]["surv_pct"],
            "mj_elastic_surv_m3": mj_ho_m3["held_out"]["surv_pct"],
            "mj_elastic_score_m2": mj_ho_m2["held_out"]["mean_score"],
            "mj_elastic_score_m3": mj_ho_m3["held_out"]["mean_score"],
        },
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Multi-Diameter + POM25 Ball-Control Dual-Engine Co-Training (M3)")
    ap.add_argument("--image", default=DEFAULT_IMAGE)
    ap.add_argument("--work-dir", type=Path, default=Path("/tmp/openmbot_m3_train"))
    ap.add_argument("--workers", type=int, default=min(12, multiprocessing.cpu_count()))
    ap.add_argument("--mj-gens", type=int, default=16)
    ap.add_argument("--mj-pop", type=int, default=24)
    ap.add_argument("--gz-gens", type=int, default=5)
    ap.add_argument("--gz-pop", type=int, default=5)
    ap.add_argument("--seed", type=int, default=907)
    ap.add_argument("--warmstart-json", type=Path, default=None)
    ap.add_argument("--export-on-pass", action="store_true")
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()

    warmstart_nd = None
    if args.warmstart_json is not None:
        raw_ws = json.loads(args.warmstart_json.read_text(encoding="utf-8"))
        warmstart_nd = raw_ws.get("m3_candidate", raw_ws)

    rep = run_training(
        args.work_dir,
        image=args.image,
        workers=args.workers,
        mj_gens=args.mj_gens,
        mj_pop=args.mj_pop,
        gz_gens=args.gz_gens,
        gz_pop=args.gz_pop,
        seed=args.seed,
        warmstart_nd=warmstart_nd,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")
    print(f"Saved full M3 report to {args.out}", flush=True)

    if args.export_on_pass and rep["gate_passed"]:
        from sim.mujoco.ball_steer_fusion import (
            export_ball_steer_c_header,
            export_ball_steer_py_mirror,
        )

        win = rep["m3_candidate"]
        ho = rep["heldout_mujoco_elastic_m3"]["held_out"]
        export_ball_steer_c_header(win, Path("firmware/core/ball_steer_fp32.h"), ho)
        export_ball_steer_py_mirror(win, Path("firmware/core/ball_steer_fp32.py"), ho)
        print("Exported M3 weights to firmware/core/ball_steer_fp32.{h,py}!", flush=True)


if __name__ == "__main__":
    main()
