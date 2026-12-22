"""Factorial 250 mm <-> 600 mm Ball-Control Transfer Boundary Benchmark (MuJoCo + Gazebo Harmonic).

Decomposes the 250 mm vs 600 mm sim2sim transfer cliff observed on the merged M2 `BallSteerFP32`
policy across five orthogonal physical factors at fixed 1.30 kg ball mass:
  1. diameter_mm   : 250 vs 600 mm
  2. inertia_kgm2  : 0.0025 vs 0.012 kg*m^2
  3. stiff_contact : False (soft/elastic) vs True (stiff DART-like contact)
  4. friction_mu   : 0.55 vs 0.85
  5. low_pwm_gain  : 0.629 vs 1.000 (low-PWM motor torque gain)

Plus caster-profile transfer anchors (`legacy_ball`, cylindrical `stock_axle`, `pom25_ball`) in
BOTH MuJoCo (full 2^5 = 32-cell factorial grid) and local Gazebo Harmonic/DART via Podman
(`localhost/openmbot-gazebo:motor-duty`, 4 factors since DART skips ODE kp/kd).

Simulation-only qualification; zero physical motor actuation (SECURITY.md).
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, as_completed
from dataclasses import asdict, dataclass
import itertools
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from firmware.core.ball_steer_fp32 import (
    BALL_STEER_DUTY_CAP,
    BALL_STEER_RES_CAP,
    BallSteerTier1Fusion,
)
from sim.gazebo.ball_sim2sim import (
    BALL_SCENARIOS,
    _run_container_batch,
    thin_shell_inertia,
)

DEFAULT_IMAGE = "localhost/openmbot-gazebo:motor-duty"
FIXED_BALL_MASS_KG = 1.30

FACTORS: dict[str, tuple[Any, Any]] = {
    "diameter_mm": (250, 600),
    "inertia_kgm2": (0.0025, 0.012),
    "stiff_contact": (False, True),
    "friction_mu": (0.55, 0.85),
    "low_pwm_gain": (0.629, 1.000),
}


@dataclass(frozen=True)
class TransferCell:
    diameter_mm: int
    inertia_kgm2: float
    stiff_contact: bool
    friction_mu: float
    low_pwm_gain: float
    caster_profile: str = "legacy_ball"
    cup_preset: str = "ptfe_lubed"
    ball_mass_kg: float = FIXED_BALL_MASS_KG

    @property
    def inertia_factor(self) -> float:
        r = self.diameter_mm / 2000.0
        return self.inertia_kgm2 / (self.ball_mass_kg * r * r)

    @property
    def tag(self) -> str:
        st = "stiff" if self.stiff_contact else "soft"
        return (
            f"d{self.diameter_mm}_i{int(round(self.inertia_kgm2 * 10000)):03d}"
            f"_{st}_mu{int(round(self.friction_mu * 100))}_g{int(round(self.low_pwm_gain * 1000))}"
            f"_{self.caster_profile}"
        )


def build_mujoco_factorial_grid(caster_profile: str = "legacy_ball") -> list[TransferCell]:
    """Build all 2^5 = 32 crossed factorial cells at fixed 1.30 kg ball mass."""
    cells = []
    for d_mm, i_val, stiff, mu, gain in itertools.product(
        FACTORS["diameter_mm"],
        FACTORS["inertia_kgm2"],
        FACTORS["stiff_contact"],
        FACTORS["friction_mu"],
        FACTORS["low_pwm_gain"],
    ):
        cells.append(
            TransferCell(
                diameter_mm=d_mm,
                inertia_kgm2=i_val,
                stiff_contact=stiff,
                friction_mu=mu,
                low_pwm_gain=gain,
                caster_profile=caster_profile,
            )
        )
    return cells


def _eval_mujoco_cell(args: tuple[TransferCell, str, dict | None, float, float, float]) -> dict:
    """Evaluate one TransferCell across 4 canonical maneuvers in MuJoCo (M2 FP32 or classical).

    Uses the exact production `BallSteerTier1Fusion` 16-feature pipeline, 200 Hz IMU sampling,
    1-deg quantized wheel encoders, 1 kHz `ShieldDrive` plant with explicit `low_pwm_gain`,
    optional shield bridge lag (`shield_lag_s`), and passive 4-facet bearing-cup friction when
    `caster_profile == "pom25_ball"`.
    """
    import mujoco
    from sim.mujoco.ball_balance import SHIELD_DT, WRITE_DT, Ball, Trial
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
        inner_balance_and_classical_steer,
    )

    cell, mode, weights, duration_s, dt, shield_lag_s = args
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
    model, data = trial.model, trial.data
    trial.drive.low_fraction = np.array([cell.low_pwm_gain, cell.low_pwm_gain], dtype=np.float64)
    trial.drive.high_fraction = (1.0 - 0.23 * trial.drive.low_fraction) / 0.77

    base_dof = int(model.joint("floating_base").dofadr[0])
    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    gid = np.array([-1], dtype=np.int32)
    force_buf = np.zeros(6, dtype=np.float64)

    custom_net = (
        TinyMLPFP32(16, int(weights["n_hid"]), 2, [float(v) for v in weights["params"]])
        if weights is not None and mode == "m2_fp32"
        else None
    )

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
    full_count = 0

    def _passive_cb(_m, d):
        if trial.cup_physics is not None:
            trial.cup_physics.add_passive_qfrc(d)

    if trial.cup_physics is not None:
        mujoco.set_mjcb_passive(_passive_cb)
    try:
        for idx, (kind, roll0, pitch0_pert, turn_sign) in enumerate(courses):
            rng = np.random.default_rng(100 + idx)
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
            delay_steps = 1 if shield_lag_s > 0.0 else 0
            tau_s = max(0.02, shield_lag_s - 0.035 - 0.02) if shield_lag_s > 0.0 else 0.0
            lag_alpha = (1.0 - math.exp(-WRITE_DT / tau_s)) if tau_s > 0.0 else 1.0
            cmd_queue = [np.zeros(2, dtype=np.float64) for _ in range(max(1, delay_steps))]
            shield_filt = np.zeros(2, dtype=np.float64)

            for step in range(n_steps):
                t_s = step * dt
                data.xfrc_applied[:] = 0.0
                if kind == "crown_hold_disturb":
                    if 1.8 <= t_s < 2.00:
                        data.xfrc_applied[trial.sphere, 0] = 0.50 * fwd0[0] + 0.18 * lat0[0]
                        data.xfrc_applied[trial.sphere, 1] = 0.50 * fwd0[1] + 0.18 * lat0[1]
                    elif 3.2 <= t_s < 3.40:
                        data.xfrc_applied[trial.sphere, 0] = -0.50 * fwd0[0] - 0.18 * lat0[0]
                        data.xfrc_applied[trial.sphere, 1] = -0.50 * fwd0[1] - 0.18 * lat0[1]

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
                    v_des, w_des, _ = _course_reference(kind, t_s, pos_est, yaw_est, turn_sign)

                    if mode == "m2_fp32":
                        l_duty, r_duty, ok, feats = fusion.step(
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
                        if custom_net is not None:
                            c_base, d_base = inner_balance_and_classical_steer(
                                roll_s, pitch_s, pitch_ref, gx_s, gy_s, gz_s, wm, az_ema, d_az, v_des, w_des, True
                            )
                            out_nn = custom_net.forward(feats)
                            dc = BALL_STEER_RES_CAP * math.tanh(_clamp(out_nn[0], -12.0, 12.0))
                            dd = BALL_STEER_RES_CAP * math.tanh(_clamp(out_nn[1], -12.0, 12.0))
                            c_cmd = _clamp(c_base + dc, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                            d_cmd = _clamp(d_base + dd, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                            l_duty = _clamp(c_cmd - d_cmd, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                            r_duty = _clamp(c_cmd + d_cmd, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                            fusion.prev_common = 0.5 * (l_duty + r_duty)
                            fusion.prev_diff = 0.5 * (r_duty - l_duty)
                        elif not ok:
                            l_duty = r_duty = 0.0
                    else:
                        c_base, d_base = inner_balance_and_classical_steer(
                            roll_s, pitch_s, pitch_ref, gx_s, gy_s, gz_s, wm, az_ema, d_az, v_des, w_des, True
                        )
                        l_duty = _clamp(c_base - d_base, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                        r_duty = _clamp(c_base + d_base, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)

                    raw_lr = np.clip(np.array((l_duty, r_duty), dtype=np.float64), -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                    if shield_lag_s > 0.0:
                        cmd_queue.append(raw_lr)
                        delayed_lr = cmd_queue.pop(0)
                        shield_filt = shield_filt + lag_alpha * (delayed_lr - shield_filt)
                        applied_lr = np.clip(shield_filt, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                    else:
                        applied_lr = raw_lr
                    trial.drive.command(applied_lr, data.qpos[trial.wheel_angles])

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
            surv_fracs.append(sf)
            if alive_steps == n_steps:
                full_count += 1
    finally:
        if trial.cup_physics is not None:
            mujoco.set_mjcb_passive(None)

    return {
        "cell": asdict(cell),
        "tag": cell.tag,
        "mode": mode,
        "mean_surv_pct": round(100.0 * float(np.mean(surv_fracs)), 2),
        "full_episodes": full_count,
        "n_episodes": len(courses),
        "per_course_surv_pct": [round(100.0 * s, 1) for s in surv_fracs],
    }


def compute_main_effects(rows: list[dict]) -> dict[str, float]:
    """Compute exact paired main effects (high_level - low_level in percentage points) across a 2^k factorial grid."""
    effects: dict[str, float] = {}
    for fname, (lo, hi) in FACTORS.items():
        lo_vals = [r["mean_surv_pct"] for r in rows if r["cell"][fname] == lo]
        hi_vals = [r["mean_surv_pct"] for r in rows if r["cell"][fname] == hi]
        if lo_vals and hi_vals:
            effects[fname] = round(float(np.mean(hi_vals) - np.mean(lo_vals)), 2)
    # Also compute diameter x low_pwm_gain interaction
    d600_hi = [r["mean_surv_pct"] for r in rows if r["cell"]["diameter_mm"] == 600 and r["cell"]["low_pwm_gain"] == 1.0]
    d600_lo = [r["mean_surv_pct"] for r in rows if r["cell"]["diameter_mm"] == 600 and r["cell"]["low_pwm_gain"] == 0.629]
    d250_hi = [r["mean_surv_pct"] for r in rows if r["cell"]["diameter_mm"] == 250 and r["cell"]["low_pwm_gain"] == 1.0]
    d250_lo = [r["mean_surv_pct"] for r in rows if r["cell"]["diameter_mm"] == 250 and r["cell"]["low_pwm_gain"] == 0.629]
    if d600_hi and d600_lo and d250_hi and d250_lo:
        eff_600 = float(np.mean(d600_hi) - np.mean(d600_lo))
        eff_250 = float(np.mean(d250_hi) - np.mean(d250_lo))
        effects["gain_effect_on_600mm_pp"] = round(eff_600, 2)
        effects["gain_effect_on_250mm_pp"] = round(eff_250, 2)
        effects["diameter_x_gain_interaction_pp"] = round(eff_600 - eff_250, 2)
    return effects


def run_mujoco_factorial(
    *,
    workers: int = 8,
    duration_s: float = 4.0,
    dt: float = 0.002,
    caster_profile: str = "legacy_ball",
    shield_lag_s: float = 0.16,
    weights: dict | None = None,
) -> dict:
    """Run the full 32-cell MuJoCo factorial grid (128 episodes) for M2 and classical baselines."""
    cells = build_mujoco_factorial_grid(caster_profile=caster_profile)
    # Add canonical thin-shell anchors (250 mm & 600 mm) across all 3 caster profiles
    anchors = [
        TransferCell(250, thin_shell_inertia(1.30, 0.125), True, 0.80, 1.0, prof)
        for prof in ("legacy_ball", "stock_axle", "pom25_ball")
    ] + [
        TransferCell(600, thin_shell_inertia(1.30, 0.300), True, 0.80, 1.0, prof)
        for prof in ("legacy_ball", "stock_axle", "pom25_ball")
    ]
    tasks_m2 = [(c, "m2_fp32", weights, duration_s, dt, shield_lag_s) for c in cells]
    tasks_cl = [(c, "classical", None, duration_s, dt, shield_lag_s) for c in cells]
    tasks_an = [(c, "m2_fp32", weights, duration_s, dt, shield_lag_s) for c in anchors]

    with ProcessPoolExecutor(max_workers=workers) as pool:
        m2_rows = list(pool.map(_eval_mujoco_cell, tasks_m2))
        cl_rows = list(pool.map(_eval_mujoco_cell, tasks_cl))
        an_rows = list(pool.map(_eval_mujoco_cell, tasks_an))

    return {
        "engine": "mujoco",
        "caster_profile": caster_profile,
        "shield_lag_s": shield_lag_s,
        "n_grid_cells": len(cells),
        "n_episodes_per_policy": len(cells) * 4,
        "m2_main_effects_pp": compute_main_effects(m2_rows),
        "classical_main_effects_pp": compute_main_effects(cl_rows),
        "m2_mean_surv_pct": round(float(np.mean([r["mean_surv_pct"] for r in m2_rows])), 2),
        "classical_mean_surv_pct": round(float(np.mean([r["mean_surv_pct"] for r in cl_rows])), 2),
        "anchors_3caster_m2": an_rows,
        "m2_grid_rows": m2_rows,
    }


def run_gazebo_transfer_bench(
    out_dir: Path,
    *,
    image: str = DEFAULT_IMAGE,
    workers: int = 4,
    anchors_only: bool = False,
    weights: dict | None = None,
) -> dict:
    """Run real local Gazebo Harmonic/DART transfer-boundary anchors and caster checks in parallel Podman containers."""
    out_dir.mkdir(parents=True, exist_ok=True)
    jobs = [
        # 1. Original 0.35 kg 250 mm baseline + fixed 1.30 kg 250/600 mm 3-caster anchors
        ("gz_250_orig_0p35kg", list(BALL_SCENARIOS), 0.125, 0.35, None, 0.80, "legacy_ball", 1.0),
        ("gz_250_legacy", list(BALL_SCENARIOS), 0.125, 1.30, None, 0.80, "legacy_ball", 1.0),
        ("gz_250_stock_axle", list(BALL_SCENARIOS), 0.125, 1.30, None, 0.80, "stock_axle", 1.0),
        ("gz_250_pom25", list(BALL_SCENARIOS), 0.125, 1.30, None, 0.80, "pom25_ball", 1.0),
        ("gz_600_legacy", list(BALL_SCENARIOS), 0.300, 1.30, None, 0.80, "legacy_ball", 1.0),
        ("gz_600_stock_axle", list(BALL_SCENARIOS), 0.300, 1.30, None, 0.80, "stock_axle", 1.0),
        ("gz_600_pom25", list(BALL_SCENARIOS), 0.300, 1.30, None, 0.80, "pom25_ball", 1.0),
    ]
    if not anchors_only:
        # 2. Crossed 2x2x2 Gazebo factorial (diameter x inertia x low_pwm_gain) on hold + straight
        gz_sc = ["gz_ball_hold", "gz_ball_straight_0p6m"]
        for d_mm, i_val, gain in itertools.product((250, 600), (0.0025, 0.012), (0.629, 1.0)):
            tag = f"gz_grid_d{d_mm}_i{int(round(i_val * 10000)):03d}_g{int(round(gain * 1000))}"
            jobs.append((tag, gz_sc, d_mm / 2000.0, 1.30, i_val, 0.80, "legacy_ball", gain))

    results: dict[str, dict] = {}

    def _run_one(job):
        tag, scs, rad, mass, iner, mu, cprof, gain = job
        raw = _run_container_batch(
            tag,
            "ball",
            scs,
            out_dir,
            seed=42,
            image=image,
            motor_mode="duty",
            gyro_zero=True,
            ball_radius=rad,
            ball_mass=mass,
            ball_mu=mu,
            ball_inertia=iner,
            caster_profile=cprof,
            duty_gain=gain,
            controllers=["ball_steer_fp32"],
            weights=weights,
        )
        survs = [raw[s]["ball_steer_fp32"]["surv_pct"] for s in scs]
        fulls = sum(1 for s in scs if raw[s]["ball_steer_fp32"]["survived_full"])
        return tag, {
            "diameter_mm": int(round(rad * 2000)),
            "inertia_kgm2": iner if iner is not None else round(thin_shell_inertia(mass, rad), 5),
            "caster_profile": cprof,
            "low_pwm_gain": gain,
            "mean_surv_pct": round(float(np.mean(survs)), 1),
            "full_survived": f"{fulls}/{len(scs)}",
            "per_scenario": {s: raw[s]["ball_steer_fp32"]["surv_pct"] for s in scs},
        }

    with ThreadPoolExecutor(max_workers=workers) as pool:
        futs = [pool.submit(_run_one, j) for j in jobs]
        for f in as_completed(futs):
            tag, entry = f.result()
            results[tag] = entry

    # Compute Gazebo 3-factor paired main effects if full grid was run
    gz_effects = {}
    grid_rows = [v for k, v in results.items() if k.startswith("gz_grid_")]
    if len(grid_rows) == 8:
        for fname, (lo, hi) in (
            ("diameter_mm", (250, 600)),
            ("inertia_kgm2", (0.0025, 0.012)),
            ("low_pwm_gain", (0.629, 1.0)),
        ):
            lo_v = [r["mean_surv_pct"] for r in grid_rows if math.isclose(r[fname], lo, rel_tol=1e-3)]
            hi_v = [r["mean_surv_pct"] for r in grid_rows if math.isclose(r[fname], hi, rel_tol=1e-3)]
            gz_effects[fname] = round(float(np.mean(hi_v) - np.mean(lo_v)), 2)

    return {
        "engine": "gazebo_harmonic_dart",
        "image": image,
        "anchors": {k: v for k, v in sorted(results.items()) if not k.startswith("gz_grid_")},
        "gazebo_factorial_effects_pp": gz_effects,
        "gazebo_grid": {k: v for k, v in sorted(results.items()) if k.startswith("gz_grid_")},
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Factorial 250 mm <-> 600 mm Ball Transfer Boundary Benchmark.")
    ap.add_argument("--engine", choices=("mujoco", "gazebo"), default="mujoco")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--caster-profile", default="legacy_ball")
    ap.add_argument("--shield-lag-s", type=float, default=0.16)
    ap.add_argument("--anchors-only", action="store_true")
    ap.add_argument("--image", default=DEFAULT_IMAGE)
    ap.add_argument("--weights-json", type=Path, default=None)
    ap.add_argument("--work-dir", type=Path, default=Path("/tmp/openmbot_transfer_bench"))
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()

    weights = json.loads(args.weights_json.read_text(encoding="utf-8")) if args.weights_json else None
    if args.engine == "mujoco":
        rep = run_mujoco_factorial(
            workers=args.workers,
            caster_profile=args.caster_profile,
            shield_lag_s=args.shield_lag_s,
            weights=weights,
        )
    else:
        rep = run_gazebo_transfer_bench(
            args.work_dir, image=args.image, workers=args.workers, anchors_only=args.anchors_only, weights=weights,
        )

    txt = json.dumps(rep, indent=2)
    print(txt)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(txt + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
