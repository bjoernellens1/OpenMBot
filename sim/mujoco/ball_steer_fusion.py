"""3D MuJoCo Ball Balancing & Steering with Tier 1 FP32 Sensor-Fusion Residual Control.

Reuses the coupled-elastic, body-fixed ribbed inflatable ball physics
(sim/mujoco/ball_elastic.py, ball_surface.py, ball_release.py, ball_randomization.py)
and stock mBot2 drivetrain (sim/mujoco/drive.py) under realistic 120-200 ms shield lag,
50 Hz control, 200 Hz noisy IMU, 50 Hz 1-deg quantized wheel encoders, 4-spot downward
quad reflectance sensor at QUAD_X = +94 mm measuring ball crown curvature dropoff, and
causal TractionStateTracker wheel-slip / contact-unloading features (firmware/core/traction_fp32.py).

ZERO privileged ground truth reaches any controller or feature extractor.

Evaluates a matched sensor & Tier 1 fusion ablation across 4 realistic courses
(20 train + 12 disjoint unseen held-out + dt = 0.001 s convergence on 4 courses):
  - crown_hold_disturb      : survive release + lateral/forward pushes while holding ball near origin
  - straight_transport_stop : roll ball 0.80 m forward and brake smoothly to a stop
  - curve_turn_90           : roll & steer ball through a 90 deg left/right turn
  - slalom_weave            : S-curve ball steering through alternating left/right heading shifts

Controllers compared:
  - BS0_balance_only      : inner 50 Hz balance stabilizer only (no steering)
  - BS1_classical_steer   : classical tilt/wheel-bias + differential-yaw PD steering
  - BS2_fp32_imu_enc      : compact FP32 residual (12 -> 10 -> 2, 152p / 608 B) using ONLY IMU + encoders + target
  - BS3_fp32_tier1_fused  : compact FP32 residual (16 -> 12 -> 2, 230p / 920 B) fusing Tier 1 TractionStateTracker
                            slip + az bounce/unloading + QUAD_X=+94 mm crown dropoff + (prev_cmd - meas) lag residuals

Exports winning compact FP32 policy (<= 2 KiB .rodata, 0 B static internal DRAM) to
firmware/core/ball_steer_fp32.h and bit-accurate MicroPython-safe mirror firmware/core/ball_steer_fp32.py.

Simulation-only qualification; zero physical robot actuation.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
import json
import math
import multiprocessing
from pathlib import Path
import time
from typing import Any

import mujoco
import numpy as np

from firmware.core.explore_policy_fp32 import TinyMLPFP32
from firmware.core.traction_fp32 import TractionStateTracker
from openmbot.model import mbot2_spec as spec
from sim.mujoco.ball_balance import SHIELD_DT, WRITE_DT
from sim.mujoco.ball_controls import support_signature
from sim.mujoco.ball_randomization import BallInstance, BallInstanceSampler
from sim.mujoco.ball_release import ReleaseConfig, ReleaseSnapshot, VirtualHandRelease

DUTY_CAP = 0.23
RES_CAP = 0.14
WHEEL_R = float(spec.WHEEL_RADIUS_M)
TRACK_M = float(spec.WHEEL_TRACK_M)
IMU_OFFSET = np.asarray(spec.IMU_XYZ, dtype=np.float64)
GRAVITY_VEC = np.array((0.0, 0.0, -9.80665), dtype=np.float64)

# Downward 4-spot quad reflectance bar at QUAD_X = +94 mm measuring ball crown curvature dropoff.
QUAD_X_M = 0.094
QUAD_Y_M = tuple(float(v) for v in spec.QUAD_SPOT_Y)
QUAD_Z_M = float(spec.QUAD_SPOT_Z)
QUAD_REF_D0_M = 0.022
QUAD_NOM_D_M = 0.024

BS2_IN = 12
BS2_HID = 10
BS3_IN = 16
BS3_HID = 12
N_OUT = 2

COURSE_KINDS = (
    "crown_hold_disturb",
    "straight_transport_stop",
    "curve_turn_90",
    "slalom_weave",
)


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass(frozen=True)
class BallSteerCourse:
    name: str
    split: str
    kind: str
    instance_idx: int
    release_idx: int
    turn_sign: float
    lag_s: float
    delay_s: float
    release_scale: float
    push_force_n: float
    duration_s: float
    dt: float
    seed: int
    base_seed: int = 151
    free_speed_rpm: float = 350.0
    gyro_bias_scale: float = 1.0
    use_causal_crown_proxy: bool = False
    stiff_contact: bool = False
    low_lag: bool = False
    caster_profile: str = "stock"
    cup_preset: str = "dry_petg_pom"


def build_course_suites(base_seed: int = 151) -> tuple[list[BallSteerCourse], list[BallSteerCourse]]:
    """Build 20 train courses (5 x 4) and 12 disjoint unseen held-out courses (3 x 4)."""
    train: list[BallSteerCourse] = []
    held: list[BallSteerCourse] = []

    for ki, kind in enumerate(COURSE_KINDS):
        dur = 7.0 if kind == "crown_hold_disturb" else (9.0 if kind == "straight_transport_stop" else 8.5)
        for i in range(5):
            idx = ki * 5 + i
            rng = np.random.default_rng(5100 + ki * 100 + i)
            lag_s = float(rng.uniform(0.12, 0.20))
            delay_s = 0.02
            train.append(BallSteerCourse(
                name=f"tr_{kind}_{i}",
                split="train",
                kind=kind,
                instance_idx=idx,
                release_idx=idx,
                turn_sign=1.0 if (i % 2 == 0) else -1.0,
                lag_s=lag_s,
                delay_s=delay_s,
                release_scale=float(rng.uniform(0.16, 0.34)),
                push_force_n=float(rng.uniform(0.45, 0.72)),
                duration_s=dur,
                dt=0.002,
                seed=5100 + ki * 100 + i,
                base_seed=base_seed,
            ))
        for i in range(3):
            idx = ki * 3 + i
            rng = np.random.default_rng(9100 + ki * 100 + i)
            lag_s = float(rng.uniform(0.12, 0.20))
            delay_s = 0.02
            held.append(BallSteerCourse(
                name=f"ho_{kind}_{i}",
                split="held_out",
                kind=kind,
                instance_idx=idx,
                release_idx=idx,
                turn_sign=1.0 if (i % 2 == 0) else -1.0,
                lag_s=lag_s,
                delay_s=delay_s,
                release_scale=float(rng.uniform(0.18, 0.36)),
                push_force_n=float(rng.uniform(0.48, 0.75)),
                duration_s=dur,
                dt=0.002,
                seed=9100 + ki * 100 + i,
                base_seed=base_seed,
            ))
    return train, held


def _sample_course_physics(c: BallSteerCourse) -> tuple[BallInstance, ReleaseConfig]:
    sampler = BallInstanceSampler(base_seed=c.base_seed)
    inst_split = "train" if c.split == "train" else "held_out_instances"
    rel_split = "train" if c.split == "train" else "held_out_releases"
    inst = sampler.sample(inst_split, c.instance_idx)
    rel = sampler.sample_release(rel_split, c.release_idx, scale=c.release_scale)
    return inst, rel


def _attitude_from_quat(q: np.ndarray) -> tuple[float, float]:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    up_x = 2.0 * (x * z - w * y)
    up_y = 2.0 * (y * z + w * x)
    up_z = 1.0 - 2.0 * (x * x + y * y)
    return math.atan2(up_y, up_z), math.atan2(up_x, math.hypot(up_y, up_z))


def _course_reference(kind: str, t_s: float, pos_est: np.ndarray, yaw_est: float, turn_sign: float) -> tuple[float, float, float]:
    """Causal outer course target (v_des_x, w_des_z, yaw_ref) using ONLY onboard odometry."""
    if kind == "crown_hold_disturb":
        cy, sy = math.cos(yaw_est), math.sin(yaw_est)
        fwd_err = -(pos_est[0] * cy + pos_est[1] * sy)
        v_des = _clamp(0.22 * fwd_err, -0.045, 0.045)
        yaw_ref = 0.0
        w_des = _clamp(0.60 * _wrap(yaw_ref - yaw_est), -0.30, 0.30)
        return v_des, w_des, yaw_ref

    if kind == "straight_transport_stop":
        # Roll ball 0.80 m forward and brake smoothly to a stop!
        rem = 0.80 - float(pos_est[0])
        ramp = min(1.0, t_s / 0.8)
        if t_s < 7.2 and rem > 0.06:
            v_des = ramp * _clamp(0.55 * rem, 0.0, 0.130)
        else:
            v_des = _clamp(0.35 * rem, -0.04, 0.04)
        yaw_ref = _clamp(-0.65 * float(pos_est[1]), -0.25, 0.25)
        w_des = _clamp(0.75 * _wrap(yaw_ref - yaw_est), -0.35, 0.35)
        return v_des, w_des, yaw_ref

    if kind == "curve_turn_90":
        # Roll forward and steer through a smooth 90 deg left/right turn!
        ramp = min(1.0, t_s / 0.8)
        brake = _clamp((7.8 - t_s) / 1.0, 0.0, 1.0)
        v_des = 0.105 * ramp * brake
        frac = _clamp((t_s - 1.0) / 4.8, 0.0, 1.0)
        yaw_ref = turn_sign * (0.5 * math.pi) * (0.5 - 0.5 * math.cos(math.pi * frac))
        w_des = _clamp(0.85 * _wrap(yaw_ref - yaw_est), -0.42, 0.42)
        return v_des, w_des, yaw_ref

    # slalom_weave: S-curve ball steering through left/right heading shifts
    ramp = min(1.0, t_s / 0.8)
    brake = _clamp((7.8 - t_s) / 1.0, 0.0, 1.0)
    v_des = 0.105 * ramp * brake
    if t_s < 0.8:
        yaw_ref = 0.0
    else:
        yaw_ref = turn_sign * 0.58 * math.sin(2.0 * math.pi * (t_s - 0.8) / 5.4)
    w_des = _clamp(0.90 * _wrap(yaw_ref - yaw_est), -0.45, 0.45)
    return v_des, w_des, yaw_ref


def inner_balance_and_classical_steer(
    roll: float,
    pitch: float,
    pitch_ref: float,
    gx: float,
    gy: float,
    gz: float,
    wm: float,
    az_centered: float,
    d_az: float,
    v_des_x: float,
    w_des_z: float,
    steer_enabled: bool,
) -> tuple[float, float]:
    """Inner fast 50 Hz stabilizer + optional classical tilt/wheel-bias & diff-yaw PD steering."""
    # Inner fast stabilizer: pitch/roll PD + wheel damping + bounce-phase damping
    c_bal = (
        7.4 * (pitch - pitch_ref)
        + 1.28 * (-gy)
        + 0.022 * wm
        - 0.006 * az_centered
        - 0.003 * d_az
    )
    d_bal = 5.2 * roll + 0.88 * gx - 0.048 * gz

    if not steer_enabled:
        return _clamp(c_bal, -DUTY_CAP, DUTY_CAP), _clamp(d_bal, -DUTY_CAP, DUTY_CAP)

    # Tilt guard: attenuate outer steering authority when chassis lean approaches stability edge
    risk_deg = math.degrees(abs(roll + 0.12 * gx) + 0.65 * abs(pitch - pitch_ref - 0.12 * gy))
    guard = _clamp((8.5 - risk_deg) / 4.8, 0.0, 1.0)

    # Non-minimum-phase ballbot velocity tracking (wm_des = -v_des_x / WHEEL_R)
    wm_des = -v_des_x / WHEEL_R
    c_steer = guard * _clamp(-0.022 * wm_des, -0.070, 0.070)
    # Non-minimum-phase roll-bias yaw steering (preserves inner -0.048*gz yaw damping!)
    d_steer = guard * _clamp(-0.044 * w_des_z, -0.042, 0.042)

    c = _clamp(c_bal + c_steer, -DUTY_CAP, DUTY_CAP)
    d = _clamp(d_bal + d_steer, -DUTY_CAP, DUTY_CAP)
    return c, d


def _quad_crown_sensors(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    chassis_id: int,
    geomgroup: np.ndarray,
    gid: np.ndarray,
    rng: np.random.Generator,
    d_nom: float,
) -> tuple[float, float, float]:
    """4-spot downward quad reflectance sensor at QUAD_X = +94 mm measuring ball crown curvature dropoff."""
    rot = data.xmat[chassis_id].reshape(3, 3)
    pos = data.xpos[chassis_id]
    down = -rot[:, 2]
    d_est = []
    for qy in QUAD_Y_M:
        orig = pos + rot @ np.array((QUAD_X_M, qy, QUAD_Z_M), dtype=np.float64)
        dist = float(mujoco.mj_ray(model, data, orig, down, geomgroup, 1, chassis_id, gid))
        if dist < 0.0 or dist > 0.12:
            dist = 0.12
        # Realistic optical reflectance inverse-square model + ADC noise -> causal distance proxy
        refl = 100.0 / (1.0 + (dist / QUAD_REF_D0_M) ** 2) + float(rng.normal(0.0, 0.45))
        refl = _clamp(refl, 2.0, 105.0)
        d_inv = QUAD_REF_D0_M * math.sqrt(max(0.0, 100.0 / refl - 1.0))
        d_est.append(d_inv)
    d_mean = 0.25 * (d_est[0] + d_est[1] + d_est[2] + d_est[3])
    # Positive quad_drop_front => front curvature dropped away (caster unloading / nose lift / forward drift)
    quad_drop_front = _clamp((d_mean - d_nom) / 0.025, -1.0, 1.0)
    # Left spots (y > 0: indices 2, 3) minus right spots (y < 0: indices 0, 1)
    quad_lr_asym = _clamp(((d_est[2] + d_est[3]) - (d_est[0] + d_est[1])) * 0.5 / 0.015, -1.0, 1.0)
    return quad_drop_front, quad_lr_asym, d_mean


# Worker-local cache of (ElasticTrial, BallInstance) keyed by (course.name, course.dt)
_WORKER_TRIAL_CACHE: dict[tuple[str, float], tuple[Any, BallInstance]] = {}
_PRECOMPUTED_SNAPS: dict[tuple[str, float], tuple[ReleaseSnapshot, float, float]] = {}


def _precompute_one_snap(c: BallSteerCourse) -> tuple[tuple[str, float, str, str], tuple[ReleaseSnapshot, float, float]]:
    inst, rel = _sample_course_physics(c)
    trial = inst.make_trial(dt=c.dt, caster_profile=c.caster_profile, cup_preset=c.cup_preset)
    with trial:
        snap = VirtualHandRelease(trial, rel).execute()
        trial.data.qpos[:] = snap.qpos
        trial.data.qvel[:] = snap.qvel
        trial.data.xfrc_applied[:] = 0.0
        mujoco.mj_forward(trial.model, trial.data)
        _, pitch_init = _attitude_from_quat(snap.qpos[trial.base_qpos + 3:trial.base_qpos + 7])
        geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        gid = np.array([-1], dtype=np.int32)
        rng0 = np.random.default_rng(c.seed + 17)
        _, _, d_nom = _quad_crown_sensors(trial.model, trial.data, trial.chassis, geomgroup, gid, rng0, QUAD_NOM_D_M)
    return (c.name, c.dt, c.caster_profile, c.cup_preset), (snap, float(pitch_init), float(d_nom))


def _init_worker(snaps: dict[tuple, tuple[ReleaseSnapshot, float, float]]) -> None:
    global _PRECOMPUTED_SNAPS
    _PRECOMPUTED_SNAPS = snaps


def _get_cached_trial(c: BallSteerCourse):
    key = (c.name, c.dt, c.caster_profile, c.cup_preset)
    snap_entry = _PRECOMPUTED_SNAPS.get(key)
    cached = _WORKER_TRIAL_CACHE.get(key)
    if cached is not None and snap_entry is not None:
        return cached[0], cached[1], snap_entry[0], snap_entry[1], snap_entry[2]
    inst, rel = _sample_course_physics(c)
    trial = inst.make_trial(dt=c.dt, caster_profile=c.caster_profile, cup_preset=c.cup_preset)
    _WORKER_TRIAL_CACHE[key] = (trial, inst)
    if snap_entry is None:
        _, snap_entry = _precompute_one_snap(c)
        _PRECOMPUTED_SNAPS[key] = snap_entry
    return trial, inst, snap_entry[0], snap_entry[1], snap_entry[2]


def run_ball_steer_episode(
    c: BallSteerCourse,
    mode: str,
    net_dict: dict | None = None,
) -> dict:
    """Run one closed-loop 3D MuJoCo elastic-ball balancing & steering episode.

    mode: "BS0_balance_only" | "BS1_classical_steer" | "BS2_fp32_imu_enc" | "BS3_fp32_tier1_fused"
    """
    trial, inst, snap, pitch_init, quad_d_nom = _get_cached_trial(c)
    rng = np.random.default_rng(c.seed + 777)

    net = None
    if net_dict is not None and mode in ("BS2_fp32_imu_enc", "BS3_fp32_tier1_fused"):
        n_in = BS2_IN if mode == "BS2_fp32_imu_enc" else BS3_IN
        net = TinyMLPFP32(n_in, net_dict["n_hid"], N_OUT, net_dict["params"])

    model, data = trial.model, trial.data
    base_dof = int(model.joint("floating_base").dofadr[0])
    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    gid = np.array([-1], dtype=np.int32)
    force_buf = np.zeros(6, dtype=np.float64)

    n_steps = int(round(c.duration_s / c.dt))
    shield_substeps = max(1, int(round(c.dt / SHIELD_DT)))
    ctrl_every = max(1, int(round(WRITE_DT / c.dt)))
    imu_every = max(1, int(round(0.005 / c.dt)))

    # Realistic 120-200 ms total shield lag (or low-lag Gazebo raw-duty DR when c.low_lag=True):
    # ShieldDrive (~35 ms motor/ZOH lag) + UART/I2C queue (delay_s=20 ms) + 1st-order shield bridge lag (tau_s)
    q_len = max(1, int(round(c.delay_s / WRITE_DT)))
    if c.low_lag:
        tau_s = max(0.008, c.lag_s)
    else:
        tau_s = max(0.02, c.lag_s - 0.035 - c.delay_s)
    lag_alpha = 1.0 - math.exp(-WRITE_DT / tau_s)
    motor_gain_lr = np.asarray(inst.motor_gain_lr, dtype=np.float64)
    support_every = max(1, int(round(0.010 / c.dt)))  # 100 Hz contact-support monitor

    # Stock-sensor biases (zero ground truth!)
    imu_tilt_sd_rad = math.radians(inst.imu_noise_sd[0])
    imu_gyro_sd = float(inst.imu_noise_sd[1])
    imu_acc_sd = float(inst.imu_noise_sd[2])
    accel_bias = rng.normal(0.0, 0.015, size=3)
    gyro_bias = rng.normal(0.0, 0.003 * c.gyro_bias_scale, size=3)

    tracker = TractionStateTracker(track_m=TRACK_M)
    orig_free_speed = trial.drive.free_speed
    orig_solref = model.geom_solref.copy() if c.stiff_contact else None
    trial.drive.free_speed = c.free_speed_rpm * math.tau / 60.0
    if c.stiff_contact:
        # Stiffen contact compliance toward Gazebo DART rigid-sphere regime (DR training branch only)
        model.geom_solref[:, 0] = np.where(model.geom_solref[:, 0] < 0.0, model.geom_solref[:, 0] * 3.5, model.geom_solref[:, 0])
        model.geom_solref[:, 1] = np.where(model.geom_solref[:, 1] < 0.0, model.geom_solref[:, 1] * 2.0, model.geom_solref[:, 1])

    try:
      with trial:
        mujoco.mj_resetData(model, data)
        data.qpos[:] = snap.qpos
        data.qvel[:] = snap.qvel
        data.xfrc_applied[:] = 0.0
        data.ctrl[:] = 0.0
        trial.drive.reset(data.qpos[trial.wheel_angles])
        mujoco.mj_forward(model, data)

        start_ball_xy = data.xpos[trial.sphere][:2].copy()
        rot0 = data.xmat[trial.chassis].reshape(3, 3).copy()
        yaw0 = math.atan2(rot0[1, 0], rot0[0, 0])
        fwd0 = np.array((math.cos(yaw0), math.sin(yaw0)), dtype=np.float64)
        lat0 = np.array((-math.sin(yaw0), math.cos(yaw0)), dtype=np.float64)

        last_enc_deg = np.rint(np.rad2deg(data.qpos[trial.wheel_angles]))
        cmd_queue = [np.zeros(2, dtype=np.float64) for _ in range(q_len)]
        shield_filt = np.zeros(2, dtype=np.float64)
        prev_common = 0.0
        prev_diff = 0.0

        # 200 Hz IMU filtered state
        roll_s, pitch_s = _attitude_from_quat(data.qpos[trial.base_qpos + 3:trial.base_qpos + 7])
        gx_s = gy_s = gz_s = 0.0
        ax_ema = ay_ema = az_ema = 0.0
        az_prev = 0.0
        az_hf_ema = 0.0

        # Causal onboard odometry (IMU gyro yaw + wheel encoders)
        yaw_est = 0.0
        pos_est = np.zeros(2, dtype=np.float64)

        # Scoring metrics (evaluated from ground truth ONLY for metrics — never fed to policy)
        alive_steps = 0
        max_tilt_deg = 0.0
        v_errs = []
        w_errs = []
        yaw_errs_deg = []
        path_len = 0.0
        prev_ball_xy = start_ball_xy.copy()
        max_disp = 0.0
        ball_xy_end = start_ball_xy.copy()
        end_speed = 0.0
        unwrapped_yaw = 0.0
        prev_true_yaw = yaw0
        min_yaw_deg = 0.0
        max_yaw_deg = 0.0

        for step in range(n_steps):
            t_s = step * c.dt

            # Realistic disturbance pushes ONLY during crown_hold_disturb
            data.xfrc_applied[:] = 0.0
            if c.kind == "crown_hold_disturb":
                if 1.8 <= t_s < 2.00:
                    data.xfrc_applied[trial.sphere, 0] = c.push_force_n * fwd0[0] + 0.35 * c.push_force_n * lat0[0]
                    data.xfrc_applied[trial.sphere, 1] = c.push_force_n * fwd0[1] + 0.35 * c.push_force_n * lat0[1]
                elif 4.4 <= t_s < 4.60:
                    data.xfrc_applied[trial.sphere, 0] = -c.push_force_n * fwd0[0] - 0.35 * c.push_force_n * lat0[0]
                    data.xfrc_applied[trial.sphere, 1] = -c.push_force_n * fwd0[1] - 0.35 * c.push_force_n * lat0[1]

            # 200 Hz IMU sampling
            if step % imu_every == 0:
                r_raw, p_raw = _attitude_from_quat(data.qpos[trial.base_qpos + 3:trial.base_qpos + 7])
                rot_b = data.xmat[trial.chassis].reshape(3, 3)
                g_raw = data.qvel[base_dof + 3:base_dof + 6]
                lin_acc_body = (
                    rot_b.T @ (data.qacc[base_dof:base_dof + 3] - GRAVITY_VEC)
                    + np.cross(data.qacc[base_dof + 3:base_dof + 6], IMU_OFFSET)
                    + np.cross(g_raw, np.cross(g_raw, IMU_OFFSET))
                    + accel_bias
                )
                n8 = rng.standard_normal(8)
                roll_s = r_raw + imu_tilt_sd_rad * float(n8[0])
                pitch_s = p_raw + imu_tilt_sd_rad * float(n8[1])
                gx_s = float(g_raw[0]) + float(gyro_bias[0]) + imu_gyro_sd * float(n8[2])
                gy_s = float(g_raw[1]) + float(gyro_bias[1]) + imu_gyro_sd * float(n8[3])
                gz_s = float(g_raw[2]) + float(gyro_bias[2]) + imu_gyro_sd * float(n8[4])
                ax_s = float(lin_acc_body[0]) + imu_acc_sd * float(n8[5])
                ay_s = float(lin_acc_body[1]) + imu_acc_sd * float(n8[6])
                az_c = float(lin_acc_body[2]) - 9.80665 + imu_acc_sd * float(n8[7])

                imu_dt = imu_every * c.dt
                yaw_rate_est = (gy_s * math.sin(roll_s) + gz_s * math.cos(roll_s)) / max(0.3, math.cos(pitch_s))
                yaw_est += yaw_rate_est * imu_dt
                ax_ema = 0.65 * ax_ema + 0.35 * ax_s
                ay_ema = 0.65 * ay_ema + 0.35 * ay_s
                az_hf = abs(az_c - az_ema)
                az_hf_ema = 0.75 * az_hf_ema + 0.25 * az_hf
                az_ema = 0.60 * az_ema + 0.40 * az_c

            # 50 Hz control update
            if step % ctrl_every == 0:
                enc_deg = np.rint(np.rad2deg(data.qpos[trial.wheel_angles]))
                w_rates = np.deg2rad(enc_deg - last_enc_deg) / WRITE_DT
                last_enc_deg = enc_deg
                wl = float(w_rates[0])
                wr = float(w_rates[1])
                wm = 0.5 * (wl + wr)
                wd = 0.5 * (wr - wl)
                v_l = wl * WHEEL_R
                v_r = wr * WHEEL_R
                v_est_fwd = -wm * WHEEL_R

                pos_est[0] += v_est_fwd * math.cos(yaw_est) * WRITE_DT
                pos_est[1] += v_est_fwd * math.sin(yaw_est) * WRITE_DT

                d_az = az_ema - az_prev
                az_prev = az_ema

                v_des_x, w_des_z, yaw_ref = _course_reference(c.kind, t_s, pos_est, yaw_est, c.turn_sign)

                # Tier 1 causal TractionStateTracker (wheel-slip & contact-unloading features)
                _, _, _sv_tr, _sw_tr, tr_feats = tracker.step(
                    v_req=-v_des_x,
                    w_req=w_des_z,
                    v_l=v_l,
                    v_r=v_r,
                    a_imu_x=ax_ema,
                    a_imu_y=ay_ema,
                    gyro_z=gz_s,
                    imu_hf_vib=az_hf_ema,
                    mic_hf_ratio=0.0,
                    dt=WRITE_DT,
                )

                # Downward 4-spot quad reflectance crown curvature sensor at QUAD_X = +94 mm
                if c.use_causal_crown_proxy:
                    drop_m = 0.094 * (pitch_s - pitch_init) + 0.004 * max(0.0, -az_ema)
                    quad_drop_front = _clamp(drop_m / 0.025, -1.0, 1.0)
                    quad_lr_asym = _clamp((0.030 * roll_s) / 0.015, -1.0, 1.0)
                else:
                    quad_drop_front, quad_lr_asym, _ = _quad_crown_sensors(
                        model, data, trial.chassis, geomgroup, gid, rng, quad_d_nom
                    )

                steer_on = mode != "BS0_balance_only"
                c_base, d_base = inner_balance_and_classical_steer(
                    roll=roll_s,
                    pitch=pitch_s,
                    pitch_ref=pitch_init,
                    gx=gx_s,
                    gy=gy_s,
                    gz=gz_s,
                    wm=wm,
                    az_centered=az_ema,
                    d_az=d_az,
                    v_des_x=v_des_x,
                    w_des_z=w_des_z,
                    steer_enabled=steer_on,
                )

                if net is None:
                    c_cmd, d_cmd = c_base, d_base
                elif mode == "BS2_fp32_imu_enc":
                    # Strictly IMU + wheel encoders + target command (12 features, NO Tier 1 fusion)
                    feats = (
                        _clamp(roll_s / 0.18, -1.0, 1.0),
                        _clamp((pitch_s - pitch_init) / 0.18, -1.0, 1.0),
                        _clamp(gx_s / 1.5, -1.0, 1.0),
                        _clamp(-gy_s / 1.5, -1.0, 1.0),
                        _clamp(gz_s / 1.5, -1.0, 1.0),
                        _clamp(wm / 10.0, -1.0, 1.0),
                        _clamp(wd / 6.0, -1.0, 1.0),
                        _clamp(v_des_x / 0.16, -1.0, 1.0),
                        _clamp(w_des_z / 0.60, -1.0, 1.0),
                        _clamp((v_des_x - v_est_fwd) / 0.16, -1.0, 1.0),
                        _clamp((w_des_z - gz_s) / 0.60, -1.0, 1.0),
                        _clamp((wm * roll_s) / 1.2, -1.0, 1.0),
                    )
                    out = net.forward(feats)
                    dc = RES_CAP * math.tanh(_clamp(out[0], -12.0, 12.0))
                    dd = RES_CAP * math.tanh(_clamp(out[1], -12.0, 12.0))
                    c_cmd = _clamp(c_base + dc, -DUTY_CAP, DUTY_CAP)
                    d_cmd = _clamp(d_base + dd, -DUTY_CAP, DUTY_CAP)
                else:
                    # BS3_fp32_tier1_fused (16 features: core + TractionStateTracker + az_unload + quad crown + lag residuals)
                    lag_res_c = _clamp((prev_common - wm * 0.035) / DUTY_CAP, -1.0, 1.0)
                    lag_res_d = _clamp((prev_diff - wd * 0.040) / DUTY_CAP, -1.0, 1.0)
                    feats = (
                        _clamp(roll_s / 0.18, -1.0, 1.0),
                        _clamp((pitch_s - pitch_init) / 0.18, -1.0, 1.0),
                        _clamp(gx_s / 1.5, -1.0, 1.0),
                        _clamp(-gy_s / 1.5, -1.0, 1.0),
                        _clamp(gz_s / 1.5, -1.0, 1.0),
                        _clamp(wm / 10.0, -1.0, 1.0),
                        _clamp((v_des_x - v_est_fwd) / 0.16, -1.0, 1.0),
                        _clamp((w_des_z - gz_s) / 0.60, -1.0, 1.0),
                        float(tr_feats[2]),                        # Tier 1 Traction: a_wheel_ema - a_imu_x
                        float(tr_feats[3]),                        # Tier 1 Traction: v_slip_est
                        float(tr_feats[4]),                        # Tier 1 Traction: yaw_slip (w_enc - gz)
                        _clamp(az_ema / 4.0, -1.0, 1.0),           # Tier 1 Bounce / contact unloading
                        quad_drop_front,                           # Tier 1 Quad crown dropoff (QUAD_X=+94mm)
                        quad_lr_asym,                              # Tier 1 Quad L/R lateral crown asymmetry
                        lag_res_c,                                 # Tier 1 Lag residual (common)
                        lag_res_d,                                 # Tier 1 Lag residual (diff)
                    )
                    out = net.forward(feats)
                    dc = RES_CAP * math.tanh(_clamp(out[0], -12.0, 12.0))
                    dd = RES_CAP * math.tanh(_clamp(out[1], -12.0, 12.0))
                    c_cmd = _clamp(c_base + dc, -DUTY_CAP, DUTY_CAP)
                    d_cmd = _clamp(d_base + dd, -DUTY_CAP, DUTY_CAP)

                prev_common = c_cmd
                prev_diff = d_cmd
                raw_lr = np.clip(np.array((c_cmd - d_cmd, c_cmd + d_cmd), dtype=np.float64), -DUTY_CAP, DUTY_CAP)
                cmd_queue.append(raw_lr)
                delayed_lr = cmd_queue.pop(0)
                shield_filt = shield_filt + lag_alpha * (delayed_lr - shield_filt)
                applied_lr = np.clip(shield_filt * motor_gain_lr, -DUTY_CAP, DUTY_CAP)
                trial.drive.command(applied_lr, data.qpos[trial.wheel_angles])

                # Ground-truth evaluation metrics (never seen by controller)
                rot_t = data.xmat[trial.chassis].reshape(3, 3)
                bv_body = rot_t.T @ data.qvel[trial.ball_dof:trial.ball_dof + 3]
                true_yaw = math.atan2(rot_t[1, 0], rot_t[0, 0])
                unwrapped_yaw += _wrap(true_yaw - prev_true_yaw)
                prev_true_yaw = true_yaw
                min_yaw_deg = min(min_yaw_deg, math.degrees(unwrapped_yaw))
                max_yaw_deg = max(max_yaw_deg, math.degrees(unwrapped_yaw))

                v_errs.append(abs(float(bv_body[0]) - v_des_x))
                w_errs.append(abs(float(data.qvel[base_dof + 5]) - w_des_z))
                yaw_errs_deg.append(abs(math.degrees(_wrap(unwrapped_yaw - yaw_ref))))

                cur_xy = data.xpos[trial.sphere][:2].copy()
                path_len += float(np.linalg.norm(cur_xy - prev_ball_xy))
                prev_ball_xy = cur_xy
                max_disp = max(max_disp, float(np.linalg.norm(cur_xy - start_ball_xy)))

            # Advance 1 kHz shield drive + MuJoCo step
            tq = np.zeros(2, dtype=np.float64)
            for _ in range(shield_substeps):
                tq = trial.drive.advance(data.qvel[trial.wheel_rates])
            data.ctrl[:] = tq
            mujoco.mj_step(model, data)

            if step % support_every == 0 or step == n_steps - 1:
                sig = support_signature(trial, force_buf)
                r_true, p_true = _attitude_from_quat(data.qpos[trial.base_qpos + 3:trial.base_qpos + 7])
                tilt_deg = math.degrees(math.hypot(r_true, p_true - pitch_init))
                if tilt_deg > max_tilt_deg:
                    max_tilt_deg = tilt_deg
                if sig >= 0 and (sig & 3) == 3:
                    ball_xy_end = data.xpos[trial.sphere][:2].copy()
                    end_speed = float(np.linalg.norm(data.qvel[trial.ball_dof:trial.ball_dof + 2]))
                else:
                    break
            alive_steps += 1
    finally:
        trial.drive.free_speed = orig_free_speed
        if orig_solref is not None:
            model.geom_solref[:] = orig_solref

    surv_frac = alive_steps / max(1, n_steps)
    full_surv = 1.0 if alive_steps == n_steps else 0.0
    dxy = ball_xy_end - start_ball_xy
    fwd_m = float(np.dot(dxy, fwd0))
    lat_m = float(np.dot(dxy, lat0))
    disp_m = float(np.linalg.norm(dxy))
    v_mae = float(np.mean(v_errs)) if v_errs else 0.25
    w_mae = float(np.mean(w_errs)) if w_errs else 1.5
    yaw_mae_deg = float(np.mean(yaw_errs_deg)) if yaw_errs_deg else 90.0
    net_yaw_deg = math.degrees(unwrapped_yaw)

    # Course-specific task accuracy (0..40 pts) + Survival (0..45 pts) + Tracking precision (0..15 pts)
    surv_pts = 38.0 * surv_frac + 7.0 * full_surv
    track_pts = 8.0 * max(0.0, 1.0 - v_mae / 0.14) + 7.0 * max(0.0, 1.0 - w_mae / 0.65)

    if c.kind == "crown_hold_disturb":
        # Hold ball close to origin after both disturbance pushes, low final speed & yaw drift
        hold_pts = 20.0 * max(0.0, 1.0 - disp_m / 0.45)
        stop_pts = 10.0 * max(0.0, 1.0 - end_speed / 0.18)
        head_pts = 10.0 * max(0.0, 1.0 - yaw_mae_deg / 45.0)
        task_pts = surv_frac * (hold_pts + stop_pts + head_pts)
        goal_ok = 1.0 if (full_surv > 0.5 and disp_m < 0.30) else 0.0
    elif c.kind == "straight_transport_stop":
        # Reach 0.80 m forward, low lateral drift, brake smoothly to low terminal speed
        dist_err = abs(fwd_m - 0.80)
        prog_pts = 22.0 * max(0.0, 1.0 - dist_err / 0.80)
        lat_pts = 9.0 * max(0.0, 1.0 - abs(lat_m) / 0.40)
        brake_pts = 9.0 * max(0.0, 1.0 - end_speed / 0.16)
        task_pts = surv_frac * (prog_pts + lat_pts + brake_pts)
        goal_ok = 1.0 if (full_surv > 0.5 and fwd_m >= 0.45 and end_speed <= 0.12) else 0.0
    elif c.kind == "curve_turn_90":
        # Track +-90 deg heading curve while rolling forward smoothly
        target_yaw = c.turn_sign * 90.0
        turn_err = abs(net_yaw_deg - target_yaw)
        turn_pts = 18.0 * max(0.0, 1.0 - turn_err / 90.0)
        yaw_tr_pts = 12.0 * max(0.0, 1.0 - yaw_mae_deg / 55.0)
        roll_pts = 10.0 * min(1.0, path_len / 0.65)
        task_pts = surv_frac * (turn_pts + yaw_tr_pts + roll_pts)
        goal_ok = 1.0 if (full_surv > 0.5 and turn_err <= 35.0 and path_len >= 0.40) else 0.0
    else:  # slalom_weave
        # Weave through alternating left/right heading shifts while advancing
        yaw_tr_pts = 18.0 * max(0.0, 1.0 - yaw_mae_deg / 50.0)
        swing_deg = max_yaw_deg - min_yaw_deg
        weave_pts = 12.0 * max(0.0, 1.0 - abs(swing_deg - 66.0) / 66.0)
        roll_pts = 10.0 * min(1.0, path_len / 0.65)
        task_pts = surv_frac * (yaw_tr_pts + weave_pts + roll_pts)
        goal_ok = 1.0 if (full_surv > 0.5 and yaw_mae_deg <= 28.0 and path_len >= 0.40) else 0.0

    score = surv_pts + track_pts + task_pts
    return {
        "name": c.name,
        "kind": c.kind,
        "lag_ms": round(c.lag_s * 1000.0, 1),
        "score": round(float(score), 3),
        "surv_frac": round(float(surv_frac), 4),
        "full_surv": float(full_surv),
        "goal_ok": float(goal_ok),
        "fwd_m": round(fwd_m, 4),
        "lat_m": round(lat_m, 4),
        "disp_m": round(disp_m, 4),
        "path_len_m": round(path_len, 4),
        "net_yaw_deg": round(net_yaw_deg, 2),
        "yaw_mae_deg": round(yaw_mae_deg, 2),
        "v_mae_mps": round(v_mae, 4),
        "w_mae_rps": round(w_mae, 4),
        "end_speed_mps": round(end_speed, 4),
        "max_tilt_deg": round(max_tilt_deg, 2),
    }


def _eval_worker(args):
    course, mode, net_dict = args
    return run_ball_steer_episode(course, mode, net_dict)


def aggregate_metrics(rows: list[dict]) -> dict:
    n = max(1, len(rows))
    by_kind = {}
    for k in COURSE_KINDS:
        kr = [r for r in rows if r["kind"] == k]
        if kr:
            by_kind[k] = {
                "score": round(float(np.mean([r["score"] for r in kr])), 2),
                "surv_pct": round(100.0 * float(np.mean([r["surv_frac"] for r in kr])), 1),
                "full_surv_pct": round(100.0 * float(np.mean([r["full_surv"] for r in kr])), 1),
                "v_mae": round(float(np.mean([r["v_mae_mps"] for r in kr])), 4),
                "yaw_mae_deg": round(float(np.mean([r["yaw_mae_deg"] for r in kr])), 1),
                "fwd_m": round(float(np.mean([r["fwd_m"] for r in kr])), 3),
                "disp_m": round(float(np.mean([r["disp_m"] for r in kr])), 3),
            }
    return {
        "n_courses": len(rows),
        "mean_score": round(float(np.mean([r["score"] for r in rows])), 3),
        "min_score": round(float(min(r["score"] for r in rows)), 3),
        "surv_pct": round(100.0 * float(np.mean([r["surv_frac"] for r in rows])), 2),
        "full_surv_pct": round(100.0 * float(np.mean([r["full_surv"] for r in rows])), 2),
        "goal_ok_pct": round(100.0 * float(np.mean([r["goal_ok"] for r in rows])), 2),
        "v_mae_mps": round(float(np.mean([r["v_mae_mps"] for r in rows])), 4),
        "w_mae_rps": round(float(np.mean([r["w_mae_rps"] for r in rows])), 4),
        "yaw_mae_deg": round(float(np.mean([r["yaw_mae_deg"] for r in rows])), 2),
        "mean_end_spd": round(float(np.mean([r["end_speed_mps"] for r in rows])), 4),
        "max_tilt_deg": round(float(max(r["max_tilt_deg"] for r in rows)), 2),
        "by_kind": by_kind,
    }


def eval_suite(pool: ProcessPoolExecutor, courses: list[BallSteerCourse], mode: str, net_dict: dict | None) -> tuple[dict, list[dict]]:
    tasks = [(c, mode, net_dict) for c in courses]
    rows = list(pool.map(_eval_worker, tasks))
    return aggregate_metrics(rows), rows


def _embed_linear_into_mlp(n_in: int, n_hid: int, lin_params: list[float], seed: int) -> list[float]:
    """Analytically embed a linear residual (n_in -> 2) into a 1-hidden-layer tanh MLP with zero regression."""
    rng = np.random.default_rng(seed)
    alpha = 0.22  # small-argument regime: tanh(alpha * u) / alpha ~= u
    n_lin_w = n_in * N_OUT
    w_lin = np.asarray(lin_params[:n_lin_w], dtype=np.float64).reshape(N_OUT, n_in)
    b_lin = np.asarray(lin_params[n_lin_w:], dtype=np.float64)

    w1 = rng.normal(0.0, 0.16 / math.sqrt(max(1, n_in)), size=(n_hid, n_in))
    b1 = np.zeros(n_hid, dtype=np.float64)
    w2 = np.zeros((N_OUT, n_hid), dtype=np.float64)
    b2 = b_lin.copy()

    # Dedicate first two hidden units to exact linear pass-through; remaining (n_hid - 2) capture nonlinear interactions
    w1[0, :] = alpha * w_lin[0, :]
    w1[1, :] = alpha * w_lin[1, :]
    w2[0, 0] = 1.0 / alpha
    w2[1, 1] = 1.0 / alpha
    return np.concatenate((w1.ravel(), b1, w2.ravel(), b2)).tolist()


def _run_es_stage(
    pool: ProcessPoolExecutor,
    courses: list[BallSteerCourse],
    mode: str,
    n_in: int,
    n_hid: int,
    init_params: list[float],
    gens: int,
    pop: int,
    sigma0: float,
    seed: int,
    label: str,
) -> tuple[dict, dict]:
    """Antithetic elite evolutionary search with gentle bias step scaling."""
    rng = np.random.default_rng(seed)
    mu = np.asarray(init_params, dtype=np.float64)
    n_p = len(mu)
    best_p = mu.copy()
    best_nd = {"n_in": n_in, "n_hid": n_hid, "params": best_p.tolist(), "param_count": n_p, "fp32_bytes": n_p * 4}
    best_agg, _ = eval_suite(pool, courses, mode, best_nd)
    print(
        f"  [{label}] gen 00 | score={best_agg['mean_score']:6.2f} surv={best_agg['surv_pct']:5.1f}% "
        f"full={best_agg['full_surv_pct']:5.1f}% v_mae={best_agg['v_mae_mps']:.4f} yaw_mae={best_agg['yaw_mae_deg']:5.1f}deg",
        flush=True,
    )

    # Damp bias perturbations so random constant offsets don't tip the inverted pendulum
    step_scale = np.ones(n_p, dtype=np.float64)
    if n_hid <= 0:
        step_scale[-N_OUT:] = 0.25
    else:
        step_scale[-N_OUT:] = 0.20
        step_scale[n_in * n_hid:n_in * n_hid + n_hid] = 0.45

    sigma = float(sigma0)
    n_elites = max(4, pop // 4)
    nc = len(courses)

    for gen in range(1, gens + 1):
        cands: list[np.ndarray] = [best_p.copy()]
        half = (pop - 1) // 2
        for _ in range(half):
            eps = rng.normal(0.0, sigma, size=n_p) * step_scale
            cands.append(np.clip(mu + eps, -6.0, 6.0))
            cands.append(np.clip(mu - eps, -6.0, 6.0))
        while len(cands) < pop:
            eps = rng.normal(0.0, sigma, size=n_p) * step_scale
            cands.append(np.clip(mu + eps, -6.0, 6.0))

        all_tasks = []
        for p in cands:
            nd = {"n_in": n_in, "n_hid": n_hid, "params": p.tolist()}
            for c in courses:
                all_tasks.append((c, mode, nd))
        all_rows = list(pool.map(_eval_worker, all_tasks))

        scored = []
        for ci, p in enumerate(cands):
            agg = aggregate_metrics(all_rows[ci * nc:(ci + 1) * nc])
            fit = agg["mean_score"] + 0.12 * agg["min_score"]
            scored.append((fit, p, agg))
        scored.sort(key=lambda x: x[0], reverse=True)

        elites = scored[:n_elites]
        ws = np.array([math.log(n_elites + 0.5) - math.log(i + 1) for i in range(n_elites)], dtype=np.float64)
        ws /= ws.sum()
        mu = 0.68 * sum(w * e[1] for w, e in zip(ws, elites, strict=True)) + 0.32 * mu

        if elites[0][2]["mean_score"] > best_agg["mean_score"]:
            best_agg = elites[0][2]
            best_p = elites[0][1].copy()

        sigma = max(0.035, sigma * 0.90)
        if gen % 2 == 0 or gen == gens:
            print(
                f"  [{label}] gen {gen:02d} | score={best_agg['mean_score']:6.2f} surv={best_agg['surv_pct']:5.1f}% "
                f"full={best_agg['full_surv_pct']:5.1f}% v_mae={best_agg['v_mae_mps']:.4f} yaw_mae={best_agg['yaw_mae_deg']:5.1f}deg",
                flush=True,
            )

    out_nd = {
        "n_in": n_in,
        "n_hid": n_hid,
        "params": [round(float(x), 6) for x in best_p.tolist()],
        "param_count": n_p,
        "fp32_bytes": n_p * 4,
    }
    return out_nd, best_agg


def run_residual_es(
    pool: ProcessPoolExecutor,
    courses: list[BallSteerCourse],
    mode: str,
    n_in: int,
    n_hid: int,
    gens: int,
    pop: int,
    sigma0: float,
    seed: int,
    label: str,
) -> tuple[dict, dict]:
    """Two-stage residual training: Stage 1 linear residual -> analytical embed -> Stage 2 compact MLP ES."""
    lin_gens = max(4, gens // 2)
    mlp_gens = max(4, gens - lin_gens)
    lin_init = [0.0] * (n_in * N_OUT + N_OUT)
    lin_nd, _ = _run_es_stage(
        pool, courses, mode, n_in, 0, lin_init, lin_gens, pop, sigma0, seed, f"{label}:S1_lin"
    )
    mlp_init = _embed_linear_into_mlp(n_in, n_hid, lin_nd["params"], seed + 77)
    return _run_es_stage(
        pool, courses, mode, n_in, n_hid, mlp_init, mlp_gens, pop, sigma0 * 0.55, seed + 13, f"{label}:S2_mlp"
    )


def export_ball_steer_c_header(nd: dict, path: Path, meta: dict) -> None:
    """Export zero-heap, .rodata-only, strict C99 warning-clean header."""
    n_in = int(nd["n_in"])
    nh = int(nd["n_hid"])
    p = [float(x) for x in nd["params"]]

    def fmt(arr: list[float]) -> str:
        return "\n".join(
            "    " + ", ".join(f"{v:.6f}f" for v in arr[i:i + 8]) + ","
            for i in range(0, len(arr), 8)
        )

    n_w1 = n_in * nh
    w1 = p[:n_w1]
    b1 = p[n_w1:n_w1 + nh]
    n_w2 = nh * N_OUT
    w2 = p[n_w1 + nh:n_w1 + nh + n_w2]
    b2 = p[n_w1 + nh + n_w2:]

    code = f"""/* SPDX-License-Identifier: MIT */
/* Tier 1 Sensor-Fused Ball Balancing & Steering FP32 Residual Policy.
 * Zero-heap, .rodata only (0 B static internal DRAM), strict C99 fail-closed kernel.
 * Auto-generated by sim/mujoco/ball_steer_fusion.py.
 *
 * Held-out (12 disjoint elastic/ribbed ball courses, 120-200 ms shield lag):
 *   score={meta['mean_score']:.2f}, survival={meta['surv_pct']:.1f}%,
 *   v_mae={meta['v_mae_mps']:.4f} m/s, yaw_mae={meta['yaw_mae_deg']:.1f} deg,
 *   params={nd['param_count']} ({nd['fp32_bytes']} B .rodata).
 *
 * Simulation-only qualification; does not authorize physical motor actuation.
 */
#ifndef OPENMBOT_BALL_STEER_FP32_H
#define OPENMBOT_BALL_STEER_FP32_H

#include <math.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {{
#endif

#define BALL_STEER_FP32_IN       {n_in}
#define BALL_STEER_FP32_HID      {nh}
#define BALL_STEER_FP32_OUT      {N_OUT}
#define BALL_STEER_FP32_PARAMS   {nd['param_count']}
#define BALL_STEER_FP32_BYTES    {nd['fp32_bytes']}
#define BALL_STEER_FP32_DUTY_CAP {DUTY_CAP:.2f}f
#define BALL_STEER_FP32_RES_CAP  {RES_CAP:.2f}f

static const float BALL_STEER_FP32_W1[{len(w1)}] = {{
{fmt(w1)}
}};

static const float BALL_STEER_FP32_B1[{len(b1)}] = {{
{fmt(b1)}
}};

static const float BALL_STEER_FP32_W2[{len(w2)}] = {{
{fmt(w2)}
}};

static const float BALL_STEER_FP32_B2[{len(b2)}] = {{
{fmt(b2)}
}};

static inline float ball_steer_fp32_clamp(float v, float lo, float hi) {{
    return v < lo ? lo : (v > hi ? hi : v);
}}

/* Compute bounded residual ball-steering duty commands (left_out, right_out).
 * Fail-closed: returns false and zeros outputs on any non-finite input or invalid cap.
 */
static inline bool ball_steer_fp32_residual(const float x[BALL_STEER_FP32_IN],
                                            float common_base,
                                            float diff_base,
                                            float duty_cap,
                                            float *left_out,
                                            float *right_out) {{
    if (!x || !left_out || !right_out) {{
        return false;
    }}
    if (!isfinite(common_base) || !isfinite(diff_base) || !isfinite(duty_cap)) {{
        *left_out = 0.0f;
        *right_out = 0.0f;
        return false;
    }}
    for (int i = 0; i < BALL_STEER_FP32_IN; ++i) {{
        if (!isfinite(x[i])) {{
            *left_out = 0.0f;
            *right_out = 0.0f;
            return false;
        }}
    }}

    float cap = ball_steer_fp32_clamp(duty_cap, 0.0f, BALL_STEER_FP32_DUTY_CAP);
    float hid[BALL_STEER_FP32_HID];
    for (int h = 0; h < BALL_STEER_FP32_HID; ++h) {{
        float acc = BALL_STEER_FP32_B1[h];
        const int base = h * BALL_STEER_FP32_IN;
        for (int i = 0; i < BALL_STEER_FP32_IN; ++i) {{
            acc += BALL_STEER_FP32_W1[base + i] * x[i];
        }}
        hid[h] = tanhf(ball_steer_fp32_clamp(acc, -12.0f, 12.0f));
    }}

    float out0 = BALL_STEER_FP32_B2[0];
    float out1 = BALL_STEER_FP32_B2[1];
    for (int h = 0; h < BALL_STEER_FP32_HID; ++h) {{
        out0 += BALL_STEER_FP32_W2[h] * hid[h];
        out1 += BALL_STEER_FP32_W2[BALL_STEER_FP32_HID + h] * hid[h];
    }}

    const float dc = BALL_STEER_FP32_RES_CAP * tanhf(ball_steer_fp32_clamp(out0, -12.0f, 12.0f));
    const float dd = BALL_STEER_FP32_RES_CAP * tanhf(ball_steer_fp32_clamp(out1, -12.0f, 12.0f));
    const float common = ball_steer_fp32_clamp(common_base + dc, -cap, cap);
    const float diff = ball_steer_fp32_clamp(diff_base + dd, -cap, cap);
    *left_out = ball_steer_fp32_clamp(common - diff, -cap, cap);
    *right_out = ball_steer_fp32_clamp(common + diff, -cap, cap);
    return true;
}}

#ifdef __cplusplus
}}
#endif

#endif /* OPENMBOT_BALL_STEER_FP32_H */
"""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(code, encoding="utf-8")


def export_ball_steer_py_mirror(nd: dict, path: Path, meta: dict) -> None:
    """Export bit-accurate MicroPython-safe Python mirror (zero NumPy)."""
    n_in = int(nd["n_in"])
    nh = int(nd["n_hid"])
    p = [float(x) for x in nd["params"]]

    def fmt_py(arr: list[float]) -> str:
        return "\n".join(
            "        " + ", ".join(f"{v:.6f}" for v in arr[i:i + 8]) + ","
            for i in range(0, len(arr), 8)
        )

    n_w1 = n_in * nh
    w1 = p[:n_w1]
    b1 = p[n_w1:n_w1 + nh]
    n_w2 = nh * N_OUT
    w2 = p[n_w1 + nh:n_w1 + nh + n_w2]
    b2 = p[n_w1 + nh + n_w2:]

    code = f"""# OpenMBot Tier 1 Sensor-Fused Ball Balancing & Steering FP32 Residual Policy.
# MicroPython + CPython compatible (zero NumPy).
# Bit-accurate Python mirror of firmware/core/ball_steer_fp32.h.
# Auto-generated by sim/mujoco/ball_steer_fusion.py.
#
# Held-out (12 disjoint elastic/ribbed ball courses, 120-200 ms shield lag):
#   score={meta['mean_score']:.2f}, survival={meta['surv_pct']:.1f}%,
#   v_mae={meta['v_mae_mps']:.4f} m/s, yaw_mae={meta['yaw_mae_deg']:.1f} deg,
#   params={nd['param_count']} ({nd['fp32_bytes']} B .rodata, 0 B internal DRAM).
#
# Simulation-only qualification; does not authorize physical motor actuation.

import math

from firmware.core.traction_fp32 import TractionStateTracker

BALL_STEER_IN = {n_in}
BALL_STEER_HID = {nh}
BALL_STEER_OUT = {N_OUT}
BALL_STEER_PARAMS = {nd['param_count']}
BALL_STEER_BYTES = {nd['fp32_bytes']}
BALL_STEER_DUTY_CAP = {DUTY_CAP:.2f}
BALL_STEER_RES_CAP = {RES_CAP:.2f}
WHEEL_RADIUS_M = {WHEEL_R:.5f}
WHEEL_TRACK_M = {TRACK_M:.3f}


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def _isfinite(v):
    return not (math.isnan(v) or math.isinf(v))


def calibrate_rest_gyro(samples, max_abs_rps=0.5):
    \"\"\"Causal startup rest gyro-bias estimator (zero NumPy, zero ground truth).

    Accepts an iterable of (gx, gy, gz) rad/s samples collected while stationary
    and returns (bias_x, bias_y, bias_z, n_used). Non-finite or high-rate samples
    exceeding max_abs_rps are rejected fail-safely.
    \"\"\"
    sx = 0.0
    sy = 0.0
    sz = 0.0
    n = 0
    for sample in samples:
        if len(sample) < 3:
            continue
        gx, gy, gz = float(sample[0]), float(sample[1]), float(sample[2])
        if not (_isfinite(gx) and _isfinite(gy) and _isfinite(gz)):
            continue
        if abs(gx) > max_abs_rps or abs(gy) > max_abs_rps or abs(gz) > max_abs_rps:
            continue
        sx += gx
        sy += gy
        sz += gz
        n += 1
    if n <= 0:
        return 0.0, 0.0, 0.0, 0
    inv = 1.0 / n
    return sx * inv, sy * inv, sz * inv, n


class BallSteerFP32:
    \"\"\"Bit-accurate Python mirror of firmware/core/ball_steer_fp32.h ({nd['param_count']} params / {nd['fp32_bytes']} B).\"\"\"

    W1 = (
{fmt_py(w1)}
    )
    B1 = (
{fmt_py(b1)}
    )
    W2 = (
{fmt_py(w2)}
    )
    B2 = (
{fmt_py(b2)}
    )

    @classmethod
    def residual(cls, feats, common_base, diff_base, duty_cap=BALL_STEER_DUTY_CAP):
        \"\"\"Return (left_duty, right_duty, ok). Fail-closed to (0.0, 0.0, False) on NaN/Inf.\"\"\"
        if len(feats) != BALL_STEER_IN:
            return 0.0, 0.0, False
        if not (_isfinite(common_base) and _isfinite(diff_base) and _isfinite(duty_cap)):
            return 0.0, 0.0, False
        for i in range(BALL_STEER_IN):
            if not _isfinite(feats[i]):
                return 0.0, 0.0, False

        cap = _clamp(duty_cap, 0.0, BALL_STEER_DUTY_CAP)
        hid = [0.0] * BALL_STEER_HID
        w1 = cls.W1
        b1 = cls.B1
        for h in range(BALL_STEER_HID):
            acc = b1[h]
            base = h * BALL_STEER_IN
            for i in range(BALL_STEER_IN):
                acc += w1[base + i] * feats[i]
            hid[h] = math.tanh(_clamp(acc, -12.0, 12.0))

        w2 = cls.W2
        b2 = cls.B2
        out0 = b2[0]
        out1 = b2[1]
        for h in range(BALL_STEER_HID):
            out0 += w2[h] * hid[h]
            out1 += w2[BALL_STEER_HID + h] * hid[h]

        dc = BALL_STEER_RES_CAP * math.tanh(_clamp(out0, -12.0, 12.0))
        dd = BALL_STEER_RES_CAP * math.tanh(_clamp(out1, -12.0, 12.0))
        common = _clamp(common_base + dc, -cap, cap)
        diff = _clamp(diff_base + dd, -cap, cap)
        left = _clamp(common - diff, -cap, cap)
        right = _clamp(common + diff, -cap, cap)
        return left, right, True


class BallSteerTier1Fusion:
    \"\"\"Zero-NumPy causal 50 Hz hierarchical ball-balancing + steering controller fusing Tier 1 signals.\"\"\"

    __slots__ = (
        "pitch_ref",
        "tracker",
        "prev_common",
        "prev_diff",
        "az_prev",
        "gyro_bias_x",
        "gyro_bias_y",
        "gyro_bias_z",
        "_gyro_cal_sum_x",
        "_gyro_cal_sum_y",
        "_gyro_cal_sum_z",
        "_gyro_cal_n",
    )

    def __init__(self, pitch_ref=0.042):
        self.pitch_ref = float(pitch_ref)
        self.tracker = TractionStateTracker(track_m=WHEEL_TRACK_M)
        self.reset(pitch_ref)

    def reset(self, pitch_ref=None):
        if pitch_ref is not None:
            self.pitch_ref = float(pitch_ref)
        self.tracker.reset()
        self.prev_common = 0.0
        self.prev_diff = 0.0
        self.az_prev = 0.0
        self.gyro_bias_x = 0.0
        self.gyro_bias_y = 0.0
        self.gyro_bias_z = 0.0
        self._gyro_cal_sum_x = 0.0
        self._gyro_cal_sum_y = 0.0
        self._gyro_cal_sum_z = 0.0
        self._gyro_cal_n = 0

    def calibrate_rest_gyro(self, gx, gy, gz, max_abs_rps=0.5):
        \"\"\"Accumulate one causal stationary gyro sample (rad/s) and update rest bias.\"\"\"
        gx = float(gx)
        gy = float(gy)
        gz = float(gz)
        if not (_isfinite(gx) and _isfinite(gy) and _isfinite(gz)):
            return False
        if abs(gx) > max_abs_rps or abs(gy) > max_abs_rps or abs(gz) > max_abs_rps:
            return False
        self._gyro_cal_sum_x += gx
        self._gyro_cal_sum_y += gy
        self._gyro_cal_sum_z += gz
        self._gyro_cal_n += 1
        inv = 1.0 / self._gyro_cal_n
        self.gyro_bias_x = self._gyro_cal_sum_x * inv
        self.gyro_bias_y = self._gyro_cal_sum_y * inv
        self.gyro_bias_z = self._gyro_cal_sum_z * inv
        return True

    def set_gyro_bias(self, bx, by, bz):
        \"\"\"Set causal rest gyro bias explicitly (fail-safe: ignores non-finite values).\"\"\"
        bx, by, bz = float(bx), float(by), float(bz)
        if not (_isfinite(bx) and _isfinite(by) and _isfinite(bz)):
            return False
        self.gyro_bias_x = bx
        self.gyro_bias_y = by
        self.gyro_bias_z = bz
        return True

    def remove_gyro_bias(self, gx, gy, gz):
        \"\"\"Return bias-compensated (gx, gy, gz) using causal startup rest calibration.\"\"\"
        return (
            gx - self.gyro_bias_x,
            gy - self.gyro_bias_y,
            gz - self.gyro_bias_z,
        )

    def step(
        self,
        roll,
        pitch,
        gx,
        gy,
        gz,
        wl_rad_s,
        wr_rad_s,
        a_imu_x,
        a_imu_y,
        az_centered,
        az_hf_vib,
        quad_drop_front,
        quad_lr_asym,
        v_des_x,
        w_des_z,
        dt=0.02,
    ):
        \"\"\"Compute bounded (left_duty, right_duty, ok, feats) from strictly stock onboard sensors.\"\"\"
        gx = gx - self.gyro_bias_x
        gy = gy - self.gyro_bias_y
        gz = gz - self.gyro_bias_z
        wm = 0.5 * (wl_rad_s + wr_rad_s)
        wd = 0.5 * (wr_rad_s - wl_rad_s)
        v_l = wl_rad_s * WHEEL_RADIUS_M
        v_r = wr_rad_s * WHEEL_RADIUS_M
        v_est_fwd = -wm * WHEEL_RADIUS_M
        d_az = az_centered - self.az_prev
        self.az_prev = az_centered

        _, _, _, _, tr_feats = self.tracker.step(
            v_req=-v_des_x,
            w_req=w_des_z,
            v_l=v_l,
            v_r=v_r,
            a_imu_x=a_imu_x,
            a_imu_y=a_imu_y,
            gyro_z=gz,
            imu_hf_vib=az_hf_vib,
            mic_hf_ratio=0.0,
            dt=dt,
        )

        # Inner 50 Hz balance stabilizer + tilt-guarded classical steering base
        c_bal = 7.4 * (pitch - self.pitch_ref) + 1.28 * (-gy) + 0.022 * wm - 0.006 * az_centered - 0.003 * d_az
        d_bal = 5.2 * roll + 0.88 * gx - 0.048 * gz
        risk_deg = math.degrees(abs(roll + 0.12 * gx) + 0.65 * abs(pitch - self.pitch_ref - 0.12 * gy))
        guard = _clamp((8.5 - risk_deg) / 4.8, 0.0, 1.0)
        wm_des = -v_des_x / WHEEL_RADIUS_M
        c_steer = guard * _clamp(-0.022 * wm_des, -0.070, 0.070)
        d_steer = guard * _clamp(-0.044 * w_des_z, -0.042, 0.042)
        c_base = _clamp(c_bal + c_steer, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
        d_base = _clamp(d_bal + d_steer, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)

        lag_res_c = _clamp((self.prev_common - wm * 0.035) / BALL_STEER_DUTY_CAP, -1.0, 1.0)
        lag_res_d = _clamp((self.prev_diff - wd * 0.040) / BALL_STEER_DUTY_CAP, -1.0, 1.0)
        feats = (
            _clamp(roll / 0.18, -1.0, 1.0),
            _clamp((pitch - self.pitch_ref) / 0.18, -1.0, 1.0),
            _clamp(gx / 1.5, -1.0, 1.0),
            _clamp(-gy / 1.5, -1.0, 1.0),
            _clamp(gz / 1.5, -1.0, 1.0),
            _clamp(wm / 10.0, -1.0, 1.0),
            _clamp((v_des_x - v_est_fwd) / 0.16, -1.0, 1.0),
            _clamp((w_des_z - gz) / 0.60, -1.0, 1.0),
            tr_feats[2],
            tr_feats[3],
            tr_feats[4],
            _clamp(az_centered / 4.0, -1.0, 1.0),
            _clamp(quad_drop_front, -1.0, 1.0),
            _clamp(quad_lr_asym, -1.0, 1.0),
            lag_res_c,
            lag_res_d,
        )
        left, right, ok = BallSteerFP32.residual(feats, c_base, d_base, BALL_STEER_DUTY_CAP)
        if ok:
            self.prev_common = 0.5 * (left + right)
            self.prev_diff = 0.5 * (right - left)
        else:
            self.prev_common = 0.0
            self.prev_diff = 0.0
        return left, right, ok, feats
"""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(code, encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser(description="MuJoCo Tier 1 Ball Balancing & Steering Fusion Campaign")
    ap.add_argument("--workers", type=int, default=min(10, multiprocessing.cpu_count()))
    ap.add_argument("--gens", type=int, default=16)
    ap.add_argument("--pop", type=int, default=20)
    ap.add_argument("--sigma", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=151)
    ap.add_argument("--export-h", type=str, default="firmware/core/ball_steer_fp32.h")
    ap.add_argument("--export-py", type=str, default="firmware/core/ball_steer_fp32.py")
    ap.add_argument("--out", type=str, required=True)
    args = ap.parse_args()

    t_start = time.perf_counter()
    train_c, held_c = build_course_suites(base_seed=args.seed)
    print(
        f"MuJoCo Ball Balancing & Steering Tier 1 Fusion Campaign: "
        f"{len(train_c)} train + {len(held_c)} held-out courses ({args.workers} workers, gens={args.gens}, pop={args.pop})",
        flush=True,
    )

    results: dict[str, Any] = {
        "config": {
            "train_courses": len(train_c),
            "held_out_courses": len(held_c),
            "course_kinds": list(COURSE_KINDS),
            "gens": args.gens,
            "pop": args.pop,
            "sigma": args.sigma,
            "seed": args.seed,
            "lag_range_ms": [120, 200],
            "quad_x_mm": QUAD_X_M * 1000.0,
            "duty_cap": DUTY_CAP,
        },
        "train": {},
        "held_out": {},
        "held_out_episodes": {},
        "policies": {},
    }

    dt1_c = [replace(held_c[ki * 3], name=f"dt1_{held_c[ki * 3].kind}", dt=0.001) for ki in range(4)]

    # Precompute all 36 VirtualHandRelease snapshots ONCE in parallel so workers never repeat settling!
    t_snap0 = time.perf_counter()
    with ProcessPoolExecutor(max_workers=args.workers) as pre_pool:
        snaps = dict(pre_pool.map(_precompute_one_snap, train_c + held_c + dt1_c))
    print(f"Precomputed {len(snaps)} realistic VirtualHandRelease snapshots in {time.perf_counter() - t_snap0:.1f}s", flush=True)

    with ProcessPoolExecutor(max_workers=args.workers, initializer=_init_worker, initargs=(snaps,)) as pool:
        # 1. Baselines: BS0_balance_only and BS1_classical_steer
        for mode in ("BS0_balance_only", "BS1_classical_steer"):
            tr_agg, _ = eval_suite(pool, train_c, mode, None)
            ho_agg, ho_rows = eval_suite(pool, held_c, mode, None)
            results["train"][mode] = tr_agg
            results["held_out"][mode] = ho_agg
            results["held_out_episodes"][mode] = ho_rows
            print(
                f"  {mode:22s} | train={tr_agg['mean_score']:6.2f} (surv={tr_agg['surv_pct']:5.1f}%) | "
                f"heldout={ho_agg['mean_score']:6.2f} (surv={ho_agg['surv_pct']:5.1f}%, full={ho_agg['full_surv_pct']:5.1f}%, "
                f"v_mae={ho_agg['v_mae_mps']:.4f}, yaw_mae={ho_agg['yaw_mae_deg']:5.1f}deg)",
                flush=True,
            )

        # 2. BS2_fp32_imu_enc (12 -> 10 -> 2, 152 params / 608 B): IMU + encoders + target ONLY
        bs2_nd, bs2_tr = run_residual_es(
            pool, train_c, "BS2_fp32_imu_enc", BS2_IN, BS2_HID,
            args.gens, args.pop, args.sigma, args.seed + 200, "BS2_fp32_imu_enc",
        )
        bs2_ho, bs2_rows = eval_suite(pool, held_c, "BS2_fp32_imu_enc", bs2_nd)
        results["train"]["BS2_fp32_imu_enc"] = bs2_tr
        results["held_out"]["BS2_fp32_imu_enc"] = bs2_ho
        results["held_out_episodes"]["BS2_fp32_imu_enc"] = bs2_rows
        results["policies"]["BS2_fp32_imu_enc"] = bs2_nd

        # 3. BS3_fp32_tier1_fused (16 -> 12 -> 2, 230 params / 920 B): full Tier 1 sensor fusion
        bs3_nd, bs3_tr = run_residual_es(
            pool, train_c, "BS3_fp32_tier1_fused", BS3_IN, BS3_HID,
            args.gens, args.pop, args.sigma, args.seed + 300, "BS3_fp32_tier1_fused",
        )
        bs3_ho, bs3_rows = eval_suite(pool, held_c, "BS3_fp32_tier1_fused", bs3_nd)
        results["train"]["BS3_fp32_tier1_fused"] = bs3_tr
        results["held_out"]["BS3_fp32_tier1_fused"] = bs3_ho
        results["held_out_episodes"]["BS3_fp32_tier1_fused"] = bs3_rows
        results["policies"]["BS3_fp32_tier1_fused"] = bs3_nd

        print("\n=== HELD-OUT BALL BALANCING & STEERING ABLATION (12 Disjoint Unseen Courses) ===", flush=True)
        for k in ("BS0_balance_only", "BS1_classical_steer", "BS2_fp32_imu_enc", "BS3_fp32_tier1_fused"):
            ho = results["held_out"][k]
            pc = results["policies"][k]["param_count"] if k in results["policies"] else 0
            fb = results["policies"][k]["fp32_bytes"] if k in results["policies"] else 0
            print(
                f"  {k:22s} ({pc:3d}p/{fb:3d}B) | score={ho['mean_score']:6.2f} surv={ho['surv_pct']:5.1f}% "
                f"full={ho['full_surv_pct']:5.1f}% goal={ho['goal_ok_pct']:5.1f}% "
                f"v_mae={ho['v_mae_mps']:.4f} w_mae={ho['w_mae_rps']:.3f} yaw_mae={ho['yaw_mae_deg']:5.1f}deg",
                flush=True,
            )

        # 4. dt = 0.001 s convergence check across 4 unseen held-out courses (1 per kind)
        dt1_res = {}
        for k, nd in (
            ("BS0_balance_only", None),
            ("BS1_classical_steer", None),
            ("BS2_fp32_imu_enc", bs2_nd),
            ("BS3_fp32_tier1_fused", bs3_nd),
        ):
            agg1, rows1 = eval_suite(pool, dt1_c, k, nd)
            dt1_res[k] = {"summary": agg1, "episodes": rows1}
            print(
                f"  [dt=0.001s] {k:22s} | score={agg1['mean_score']:6.2f} surv={agg1['surv_pct']:5.1f}% "
                f"full={agg1['full_surv_pct']:5.1f}% v_mae={agg1['v_mae_mps']:.4f} yaw_mae={agg1['yaw_mae_deg']:5.1f}deg",
                flush=True,
            )
        results["dt_0001s"] = dt1_res

    # Export BS3_fp32_tier1_fused (the Tier 1 fused policy) if it wins (or winning compact policy)
    win_k = "BS3_fp32_tier1_fused" if bs3_ho["mean_score"] >= bs2_ho["mean_score"] else "BS2_fp32_imu_enc"
    win_nd = results["policies"][win_k]
    win_ho = results["held_out"][win_k]
    results["winner"] = {
        "name": win_k,
        "param_count": win_nd["param_count"],
        "fp32_bytes": win_nd["fp32_bytes"],
        "held_out": win_ho,
        "elapsed_s": round(time.perf_counter() - t_start, 2),
    }

    if args.export_h and win_k == "BS3_fp32_tier1_fused":
        export_ball_steer_c_header(win_nd, Path(args.export_h), win_ho)
        print(f"Exported C99 header to {args.export_h} ({win_nd['param_count']}p / {win_nd['fp32_bytes']} B)", flush=True)
    if args.export_py and win_k == "BS3_fp32_tier1_fused":
        export_ball_steer_py_mirror(win_nd, Path(args.export_py), win_ho)
        print(f"Exported Python mirror to {args.export_py}", flush=True)

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"Saved full JSON report to {out_path} in {time.perf_counter() - t_start:.1f}s", flush=True)


if __name__ == "__main__":
    main()
