"""MuJoCo continuous-contact IMU sampling-rate sweep and M1-M5 scaling benchmark (Refs #127).

Reuses :mod:`sim.mujoco.impact_playground` (native MuJoCo continuous-contact rollouts via
``mj_contactForce``, with zero shared discrete CAD surface grid between generator and
estimator) and :mod:`openmbot.impact_sensor_model` (measurement-conditioned IMU/acoustic
pipeline grounded in ``docs/evidence/2026-12-16/``).

Provides:
  * **IMU sampling-rate, jitter, FIFO batching, and clipping sweep**
    (:func:`run_imu_rate_sweep`): sweeps ``90, 100, 200, 400, 800 Hz`` across paired
    native MuJoCo rollouts with realistic direct-register/FIFO timing jitter,
    ``±8 g`` vs ``±2 g`` saturation clipping, and ODR-matched DLPF bandwidth, reporting
    localization error, direction error, force RMSE, TPR, FPR + exact Clopper-Pearson
    95% upper confidence bound, and expected IMU samples per impact.
  * **Continuous-contact M1-M5 scaling benchmark runner** (:func:`run_scaling_study`):
    generates episode-disjoint MuJoCo datasets (self-induced impacts, impulsive external
    strikes, sustained external pushes, and clear-floor hard-braking / abrupt-turn /
    floor-bump / acoustic-distractor negatives), evaluates ``C3``, ``L1``, ``L2``, ``H0``,
    ``H0.1``, ``H0.2``, ``H0.3``, ``H0.4`` across configurable sample-size tiers
    (e.g. ``100``, ``1000``) with common-detected-subset metrics, miss-penalized
    localization, modality-dropout stress checks, and complete ESP32 footprint reports.
  * **CLI**: ``python3 -m sim.mujoco.impact_scaling_benchmark {imu-rate-sweep,scaling-study}``

Strictly simulation-only evaluation; zero physical hardware validation claims are implied.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from dataclasses import asdict, replace
import json
import math
import multiprocessing
from pathlib import Path
from typing import Mapping, Sequence

import mujoco
import numpy as np

from openmbot.impact_6d import (
    ACCEL_SCALE_2G,
    ACCEL_SCALE_8G,
    GRAVITY_M_S2,
    MATERIAL_ACOUSTICS,
    MBot2RigidBody,
    WindowConfig,
    estimate_impact_6d,
)
from openmbot.impact_estimators import (
    ClassicalBayesianEstimator,
    CompactTCNFP32Estimator,
    HybridPhysicsLearnedEstimator,
    LearnedFP32Estimator,
    _angle_deg,
)
from openmbot.impact_h0_variants import (
    H0_VARIANT_IDS,
    H0CalibratedEstimator,
    H0DualBranchEstimator,
    H0ModalityGatedEstimator,
    H0TemporalResidualEstimator,
    build_h0_variant,
    clopper_pearson_upper_bound,
    complete_esp32_footprint,
    episode_disjoint_split,
    evaluate_common_detected_subset,
)
from openmbot.impact_sensor_model import (
    ConditionedIMUParams,
    ContactTrace,
    MeasurementConditionedSensorModel,
    fit_sensor_model_from_evidence,
)
from openmbot.model import mbot2_spec as spec
from sim.mujoco.impact_playground import (
    PlaygroundScenario,
    _sample_random_playground_scenario,
    build_playground_mjcf,
    flat_floor_control_scenarios,
    run_mujoco_episode,
)


ALL_BENCHMARK_MODELS = ("C3", "L1", "L2", "H0", "H0.1", "H0.2", "H0.3", "H0.4")
DEFAULT_IMU_RATES_HZ = (90.0, 100.0, 200.0, 400.0, 800.0)


# ------------------------------------------------------------------ Deterministic Multi-Core Worker Helpers


_WORKER_BODY: MBot2RigidBody | None = None
_WORKER_SENSOR_MODEL: MeasurementConditionedSensorModel | None = None


def _validate_workers(workers: int) -> int:
    n = int(workers)
    if n < 1:
        raise ValueError(f"workers must be >= 1, got {workers}")
    return n


def _worker_mp_context() -> multiprocessing.context.BaseContext:
    methods = multiprocessing.get_all_start_methods()
    if "forkserver" in methods:
        return multiprocessing.get_context("forkserver")
    return multiprocessing.get_context("spawn")


def _init_worker(
    body: MBot2RigidBody,
    sensor_model: MeasurementConditionedSensorModel | None = None,
) -> None:
    global _WORKER_BODY, _WORKER_SENSOR_MODEL
    _WORKER_BODY = body
    _WORKER_SENSOR_MODEL = sensor_model


def _run_mujoco_task(task: tuple[PlaygroundScenario, int, bool]) -> dict[str, object]:
    """Top-level picklable worker helper executing one MuJoCo rollout."""
    sc, ep_seed, strip_trace = task
    ep = run_mujoco_episode(
        sc,
        sensor_model=_WORKER_SENSOR_MODEL,
        sensor_seed=ep_seed,
        body=_WORKER_BODY,
    )
    if strip_trace:
        ep.pop("contact_trace", None)
    return ep


def _run_negative_task(
    task: tuple[str, str, float, float, float, float, int, float | None, bool],
) -> dict[str, object]:
    """Top-level picklable worker helper executing one clear-floor negative control."""
    name, kind, v_cmd, w_cmd, rough, dt, ep_seed, burst, strip_trace = task
    ep = run_hard_braking_or_turn_negative_episode(
        name,
        kind=kind,
        v_init_cmd=v_cmd,
        w_init_cmd=w_cmd,
        surface_roughness_m=rough,
        dt=dt,
        sensor_model=_WORKER_SENSOR_MODEL,
        sensor_seed=ep_seed,
        non_contact_burst_s=burst,
        body=_WORKER_BODY,
    )
    if strip_trace:
        ep.pop("contact_trace", None)
    return ep


def _eval_sweep_episode_across_cells(
    task: tuple[
        ContactTrace,
        float | None,
        int,
        str,
        list[MeasurementConditionedSensorModel],
        MBot2RigidBody | None,
    ],
) -> list[
    tuple[
        int,
        int,
        bool,
        tuple[float, float, float] | None,
        tuple[float, ...],
        tuple[float, float, float],
        str,
        str,
    ]
]:
    """Top-level picklable worker helper evaluating one ContactTrace across all (range, rate) cells."""
    trace, burst_s, obs_seed, mode, sensor_models, body_override = task
    body = _WORKER_BODY if body_override is None else body_override
    out = []
    for sm in sensor_models:
        obs = sm.observe(trace, seed=obs_seed, non_contact_burst_s=burst_s)
        est = estimate_impact_6d(
            obs["t_s"], obs["accel_imu"], obs["gyro"],
            cmd_v_m_s=obs["cmd_v_m_s"], cmd_w_rad_s=obs["cmd_w_rad_s"],
            wheel_v_m_s=obs["wheel_v_m_s"], wheel_w_rad_s=obs["wheel_w_rad_s"],
            up=obs["up"], audio=obs["audio"], audio_rate_hz=obs["audio_rate_hz"],
            mode=mode, body=body,
        )
        pt = None if est.contact_point_map_m is None else tuple(float(v) for v in est.contact_point_map_m)
        imp = tuple(float(v) for v in est.impulse_6d)
        pk_f = tuple(float(v) for v in est.peak_force_n)
        out.append((
            int(obs["clipped_samples"]),
            int(len(obs["t_s"])),
            bool(est.is_contact),
            pt,
            imp,
            pk_f,
            str(est.impact_sector),
            str(est.impact_origin),
        ))
    return out


# ------------------------------------------------------------------ Rate / FIFO / Clipping Sensor Model Builder


def build_rate_conditioned_sensor_model(
    rate_hz: float,
    *,
    accel_range_g: float = 8.0,
    fifo_batch_size: int | None = None,
    evidence_dir: Path | str | None = None,
    body: MBot2RigidBody | None = None,
) -> tuple[MeasurementConditionedSensorModel, dict[str, object]]:
    """Construct a measurement-conditioned sensor model scaled to ``rate_hz`` with FIFO & clipping.

    * Direct-register polling (``rate_hz <= 110 Hz``, ``fifo_batch_size == 1``) preserves
      the empirical relative timing jitter & dropped-poll tail from ``docs/evidence/2026-12-16/``.
    * Higher ODRs (``>= 200 Hz``) model hardware IMU FIFO batching (lower intra-batch
      crystal jitter + batch readout latency ``(batch - 1) / rate_hz``) and ODR-matched
      DLPF cutoff ``min(0.45 * rate_hz, 180.0) Hz`` (capped by chassis structural bandwidth).
    """
    if rate_hz <= 0.0:
        raise ValueError(f"rate_hz must be positive, got {rate_hz}")
    accel_scale = ACCEL_SCALE_2G if accel_range_g <= 3.0 else ACCEL_SCALE_8G
    base_imu, base_ac = fit_sensor_model_from_evidence(evidence_dir, accel_counts_per_g=accel_scale)

    batch = int(fifo_batch_size) if fifo_batch_size is not None else (1 if rate_hz <= 110.0 else max(2, int(round(rate_hz / 100.0))))
    dt_target = 1.0 / float(rate_hz)

    if batch <= 1:
        # Direct-register I2C/SPI polling: scale empirical relative dt distribution directly
        emp_dts = np.asarray(base_imu.dt_samples_s, dtype=np.float64)
        rel_dts = emp_dts / max(base_imu.dt_median_s, 1e-6)
        scaled_dts = np.clip(rel_dts * dt_target, 0.45 * dt_target, 3.0 * dt_target)
    else:
        # Hardware FIFO internal crystal clocking (~1.5% jitter + small batch-boundary hiccup)
        rng = np.random.default_rng(int(round(rate_hz * 10)) + batch)
        scaled_dts = dt_target * np.clip(rng.normal(1.0, 0.015, size=400), 0.90, 1.15)
        # Occasional minor FIFO boundary latency variation (~2% of samples)
        scaled_dts[::max(batch * 8, 16)] *= 1.18

    dlpf_cutoff_hz = min(0.45 * float(rate_hz), 180.0)
    # Noise variance increases slightly with wider DLPF bandwidth (white MEMS noise density ~ sqrt(BW))
    bw_scale = max(0.6, dlpf_cutoff_hz / max(base_imu.structural_cutoff_hz, 1.0))
    a_cov = (np.asarray(base_imu.accel_cov_m2_s4, dtype=np.float64) * bw_scale).tolist()
    g_cov = (np.asarray(base_imu.gyro_cov_rad2_s2, dtype=np.float64) * bw_scale).tolist()

    scaled_imu = replace(
        base_imu,
        effective_rate_hz=round(float(rate_hz), 2),
        dt_median_s=dt_target,
        dt_samples_s=tuple(float(v) for v in scaled_dts),
        accel_cov_m2_s4=tuple(tuple(float(x) for x in row) for row in a_cov),
        gyro_cov_rad2_s2=tuple(tuple(float(x) for x in row) for row in g_cov),
        structural_cutoff_hz=round(dlpf_cutoff_hz, 2),
        accel_counts_per_g=accel_scale,
    )
    meta = {
        "rate_hz": float(rate_hz),
        "accel_range_g": round(32768.0 / accel_scale, 1),
        "fifo_batch_size": batch,
        "fifo_readout_latency_ms": round((batch - 1) * dt_target * 1e3, 3),
        "dlpf_cutoff_hz": round(dlpf_cutoff_hz, 2),
    }
    return MeasurementConditionedSensorModel(scaled_imu, base_ac, body=body), meta


# ------------------------------------------------------------------ Negative Controls & Sustained Push Scenarios


def run_hard_braking_or_turn_negative_episode(
    name: str,
    *,
    kind: str = "hard_braking",
    v_init_cmd: float = 0.48,
    w_init_cmd: float = 0.0,
    brake_time_s: float = 0.24,
    duration_s: float = 0.55,
    surface_roughness_m: float = 0.0,
    dt: float = 0.001,
    sensor_model: MeasurementConditionedSensorModel | None = None,
    sensor_seed: int = 0,
    non_contact_burst_s: float | None = None,
    body: MBot2RigidBody | None = None,
) -> dict[str, object]:
    """Run a native MuJoCo clear-floor negative control (hard braking, abrupt turn, or floor seam).

    Zero obstacle contact; drives/rotates cleanly then issues a hard stop/reversal at
    ``brake_time_s`` so the estimator faces authentic chassis pitch/deceleration transients.
    """
    body = MBot2RigidBody.stock() if body is None else body
    sc = PlaygroundScenario(
        name=name,
        env_kind=kind,
        inclination_deg=0.0,
        bank_deg=0.0,
        robot_yaw_deg=0.0,
        motor_mode="driving",
        drive_v_cmd=v_init_cmd,
        drive_w_cmd=w_init_cmd,
        obstacle_shape="none",
        surface_roughness_m=surface_roughness_m,
        external_object=False,
        dt=dt,
        duration_s=duration_s,
    )
    xml_str, assets = build_playground_mjcf(sc)
    model = mujoco.MjModel.from_xml_string(xml_str, assets=assets)
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    chassis_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    l_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_hinge")
    r_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_hinge")
    l_dof = int(model.jnt_dofadr[l_jid])
    r_dof = int(model.jnt_dofadr[r_jid])

    n_steps = max(2, int(round(duration_s / dt)))
    t_arr = np.zeros(n_steps, dtype=np.float64)
    v_com_world = np.zeros((n_steps, 3), dtype=np.float64)
    rot_wb_all = np.zeros((n_steps, 3, 3), dtype=np.float64)
    omega_body = np.zeros((n_steps, 3), dtype=np.float64)
    up_body = np.zeros((n_steps, 3), dtype=np.float64)
    cmd_v_arr = np.zeros(n_steps, dtype=np.float64)
    cmd_w_arr = np.zeros(n_steps, dtype=np.float64)
    wheel_v_arr = np.zeros(n_steps, dtype=np.float64)
    wheel_w_arr = np.zeros(n_steps, dtype=np.float64)

    up_world = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    stall = 0.145
    brake = 0.115

    for k in range(n_steps):
        t_cur = k * dt
        wl = float(data.qvel[l_dof])
        wr = float(data.qvel[r_dof])
        if kind == "hard_braking":
            if t_cur < brake_time_s:
                cv, cw = v_init_cmd, 0.0
                vl_ref = cv / spec.WHEEL_RADIUS_M
                vr_ref = cv / spec.WHEEL_RADIUS_M
                tl = float(np.clip(0.012 * (vl_ref - wl), -stall, stall))
                tr = float(np.clip(0.012 * (vr_ref - wr), -stall, stall))
            else:
                cv, cw = 0.0, 0.0
                tl = float(np.clip(-0.045 * wl, -brake, brake))
                tr = float(np.clip(-0.045 * wr, -brake, brake))
        elif kind == "abrupt_turn":
            cv = v_init_cmd if t_cur < brake_time_s else 0.15 * v_init_cmd
            cw = 0.0 if t_cur < brake_time_s else w_init_cmd
            vl_ref = (cv - cw * spec.HALF_TRACK_M) / spec.WHEEL_RADIUS_M
            vr_ref = (cv + cw * spec.HALF_TRACK_M) / spec.WHEEL_RADIUS_M
            tl = float(np.clip(0.012 * (vl_ref - wl), -stall, stall))
            tr = float(np.clip(0.012 * (vr_ref - wr), -stall, stall))
        elif kind == "floor_roughness":
            cv, cw = v_init_cmd, 0.0
            vl_ref = cv / spec.WHEEL_RADIUS_M
            vr_ref = cv / spec.WHEEL_RADIUS_M
            tl = float(np.clip(0.012 * (vl_ref - wl), -stall, stall))
            tr = float(np.clip(0.012 * (vr_ref - wr), -stall, stall))
        else:
            # Stationary quiet / acoustic distractor negative
            cv, cw = 0.0, 0.0
            tl, tr = 0.0, 0.0

        data.ctrl[0] = tl
        data.ctrl[1] = tr
        mujoco.mj_step(model, data)

        t_arr[k] = float(data.time)
        rot_wb = data.xmat[chassis_bid].reshape(3, 3).copy()
        rot_wb_all[k] = rot_wb
        cvel = np.zeros(6, dtype=np.float64)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, chassis_bid, cvel, 0)
        omega_body[k] = rot_wb.T @ cvel[:3]
        v_com_world[k] = cvel[3:6]
        up_body[k] = rot_wb.T @ up_world

        vl_m = float(data.qvel[l_dof]) * spec.WHEEL_RADIUS_M
        vr_m = float(data.qvel[r_dof]) * spec.WHEEL_RADIUS_M
        wheel_v_arr[k] = 0.5 * (vl_m + vr_m)
        wheel_w_arr[k] = (vr_m - vl_m) / spec.WHEEL_TRACK_M
        cmd_v_arr[k] = cv
        cmd_w_arr[k] = cw

    a_world = np.gradient(v_com_world, t_arr, axis=0, edge_order=2)
    a_com_body = np.einsum("kji,kj->ki", rot_wb_all, a_world)
    alpha_body = np.gradient(omega_body, t_arr, axis=0, edge_order=2)

    trace = ContactTrace(
        t_s=t_arr,
        a_com_body_m_s2=a_com_body,
        omega_body_rad_s=omega_body,
        alpha_body_rad_s2=alpha_body,
        up_body=up_body,
        cmd_v_m_s=cmd_v_arr,
        cmd_w_rad_s=cmd_w_arr,
        wheel_v_m_s=wheel_v_arr,
        wheel_w_rad_s=wheel_w_arr,
        contacts=(),
        source_engine="mujoco",
    )

    exp_hyp = "ground_disturbance" if kind == "floor_roughness" else (
        "internal_disturbance" if kind in ("hard_braking", "abrupt_turn") else "unknown"
    )
    ep = {
        "trial_id": name,
        "source_backend": "mujoco_scaling_negative",
        "scenario_kind": kind,
        "scenario": asdict(sc),
        "is_contact": False,
        "impact_origin": "no_contact",
        "expected_hypothesis": exp_hyp,
        "expected_slam_action": "none",
        "impact_time_s": None,
        "contact_duration_ms": 0.0,
        "max_simultaneous_contacts": 0,
        "impact_sector": "none",
        "contact_point_body_m": None,
        "contact_normal_body": None,
        "force_body_n": [0.0, 0.0, 0.0],
        "torque_body_nm": [0.0, 0.0, 0.0],
        "wrench_6d": [0.0] * 6,
        "impulse_6d": [0.0] * 6,
        "pre_speed_m_s": round(float(abs(v_init_cmd)), 4),
        "pre_yaw_rate_rad_s": round(float(abs(w_init_cmd)), 4),
        "contact_trace": trace,
        "finite_ok": bool(np.all(np.isfinite(a_com_body)) and np.all(np.isfinite(omega_body))),
    }
    if sensor_model is not None:
        obs = sensor_model.observe(trace, seed=sensor_seed, non_contact_burst_s=non_contact_burst_s)
        ep.update({
            "conditioned_on": obs["conditioned_on"],
            "ring": obs["ring"],
            "t_s": obs["t_s"],
            "accel_imu": obs["accel_imu"],
            "gyro": obs["gyro"],
            "cmd_v_m_s": obs["cmd_v_m_s"],
            "cmd_w_rad_s": obs["cmd_w_rad_s"],
            "wheel_v_m_s": obs["wheel_v_m_s"],
            "wheel_w_rad_s": obs["wheel_w_rad_s"],
            "up": obs["up"],
            "audio": obs["audio"],
            "audio_rate_hz": obs["audio_rate_hz"],
        })
    return ep


def _sample_sustained_push_scenario(rng: np.random.Generator, idx: int, *, dt: float = 0.001) -> PlaygroundScenario:
    """Create a compliant heavier low-speed external striker that pushes the chassis for >= 45 ms."""
    side = int(rng.integers(0, 4))
    if side == 0:  # left push
        pos = (float(rng.uniform(-0.01, 0.05)), 0.17, 0.055)
        vel = (0.0, -float(rng.uniform(0.55, 0.95)), 0.0)
    elif side == 1:  # right push
        pos = (float(rng.uniform(-0.01, 0.05)), -0.17, 0.055)
        vel = (0.0, float(rng.uniform(0.55, 0.95)), 0.0)
    elif side == 2:  # rear push
        pos = (-0.17, float(rng.uniform(-0.02, 0.02)), 0.055)
        vel = (float(rng.uniform(0.55, 0.95)), 0.0, 0.0)
    else:  # front push
        pos = (0.20, float(rng.uniform(-0.02, 0.02)), 0.055)
        vel = (-float(rng.uniform(0.55, 0.95)), 0.0, 0.0)
    return PlaygroundScenario(
        name=f"sc_sust_push_{idx}",
        env_kind="sustained_external_push",
        inclination_deg=0.0,
        bank_deg=0.0,
        robot_yaw_deg=0.0,
        motor_mode="released",
        obstacle_shape="none",
        solref_timeconst=float(rng.uniform(0.032, 0.060)),
        solref_dampratio=float(rng.uniform(1.1, 1.8)),
        friction=float(rng.uniform(0.5, 0.9)),
        external_object=True,
        ext_shape="box",
        ext_mass_kg=float(rng.uniform(0.65, 1.15)),
        ext_radius_m=float(rng.uniform(0.032, 0.042)),
        ext_pos_rel_m=pos,
        ext_vel_m_s=vel,
        material="foam",
        dt=dt,
        duration_s=0.55,
    )


# ------------------------------------------------------------------ IMU Sampling-Rate, Jitter, FIFO & Clipping Sweep


def run_imu_rate_sweep(
    *,
    rates_hz: Sequence[float] = DEFAULT_IMU_RATES_HZ,
    accel_ranges_g: Sequence[float] = (8.0, 2.0),
    n_positive: int = 12,
    n_negative: int = 8,
    seed: int = 127,
    dt: float = 0.001,
    mode: str = "A4",
    evidence_dir: Path | str | None = None,
    workers: int = 1,
) -> dict[str, object]:
    """Sweep IMU sampling rates (90-800 Hz) on paired native MuJoCo continuous-contact rollouts.

    Simulates each MuJoCo ground-truth ``ContactTrace`` once and replays it through every
    ``(rate_hz, accel_range_g)`` sensor configuration (with empirical jitter, FIFO batching,
    DLPF bandwidth scaling, and ±8g / ±2g ADC saturation) for zero-variance paired comparison.
    When ``workers > 1``, dispatches pre-seeded rollouts and paired evaluations across a
    ``ProcessPoolExecutor`` while reassembling results in deterministic index order so outputs
    match ``workers=1`` identically.
    """
    n_workers = _validate_workers(workers)
    body = MBot2RigidBody.stock()
    ss_pos, ss_neg = np.random.SeedSequence(seed).spawn(2)
    rng_pos = np.random.default_rng(ss_pos)
    rng_neg = np.random.default_rng(ss_neg)

    pool_cm = (
        ProcessPoolExecutor(
            max_workers=n_workers,
            mp_context=_worker_mp_context(),
            initializer=_init_worker,
            initargs=(body, None),
        )
        if n_workers > 1
        else nullcontext(None)
    )

    with pool_cm as executor:
        # 1. Generate paired native MuJoCo ground-truth rollouts (positives + negatives)
        base_episodes: list[dict[str, object]] = []
        ff_scenarios = flat_floor_control_scenarios(dt=dt)
        ff_batch = ff_scenarios[:min(len(ff_scenarios), n_positive)]
        if executor is not None:
            ff_eps = list(executor.map(_run_mujoco_task, [(sc, 0, False) for sc in ff_batch]))
        else:
            ff_eps = [run_mujoco_episode(sc, sensor_model=None, body=body) for sc in ff_batch]
        for ep in ff_eps:
            if ep["is_contact"]:
                base_episodes.append(ep)

        extra_attempts = 0
        max_extra = n_positive * 4
        while len(base_episodes) < n_positive and extra_attempts < max_extra:
            need = n_positive - len(base_episodes)
            rem = max_extra - extra_attempts
            wave_size = 1 if executor is None else min(rem, max(need, min(n_workers, need * 2)))
            wave_scenarios = []
            for _ in range(wave_size):
                extra_attempts += 1
                wave_scenarios.append(_sample_random_playground_scenario(rng_pos, extra_attempts, dt=dt))
            if executor is not None:
                wave_eps = list(executor.map(_run_mujoco_task, [(sc, 0, False) for sc in wave_scenarios]))
            else:
                wave_eps = [run_mujoco_episode(sc, sensor_model=None, body=body) for sc in wave_scenarios]
            for ep in wave_eps:
                if len(base_episodes) >= n_positive:
                    break
                if ep["is_contact"]:
                    base_episodes.append(ep)

        neg_kinds = ("hard_braking", "abrupt_turn", "floor_roughness", "quiet_acoustic_distractor")
        neg_tasks = []
        neg_bursts: list[float | None] = []
        for i in range(n_negative):
            kind = neg_kinds[i % len(neg_kinds)]
            v_cmd = float(rng_neg.choice([-1.0, 1.0]) * rng_neg.uniform(0.35, 0.50)) if kind == "hard_braking" else (
                float(rng_neg.uniform(0.28, 0.42)) if kind in ("abrupt_turn", "floor_roughness") else 0.0
            )
            w_cmd = float(rng_neg.choice([-1.0, 1.0]) * rng_neg.uniform(1.8, 3.0)) if kind == "abrupt_turn" else 0.0
            rough = float(rng_neg.uniform(0.002, 0.0035)) if kind == "floor_roughness" else 0.0
            neg_tasks.append((f"sweep_neg_{kind}_{i}", kind, v_cmd, w_cmd, rough, dt, 0, None, False))
            neg_bursts.append(0.25 if kind == "quiet_acoustic_distractor" else None)

        if executor is not None:
            neg_eps = list(executor.map(_run_negative_task, neg_tasks))
        else:
            neg_eps = [
                run_hard_braking_or_turn_negative_episode(
                    name,
                    kind=kind,
                    v_init_cmd=v_cmd,
                    w_init_cmd=w_cmd,
                    surface_roughness_m=rough,
                    dt=dt_val,
                    sensor_model=None,
                    body=body,
                )
                for (name, kind, v_cmd, w_cmd, rough, dt_val, _ep_seed, _burst, _strip) in neg_tasks
            ]
        for ep_neg, burst_s in zip(neg_eps, neg_bursts):
            ep_neg["_non_contact_burst_s"] = burst_s
            base_episodes.append(ep_neg)

        # 2. Evaluate paired observations across every (accel_range_g, rate_hz)
        cells: list[tuple[float, float, MeasurementConditionedSensorModel, dict[str, object]]] = []
        for rng_g in accel_ranges_g:
            for rate_hz in rates_hz:
                sm, meta = build_rate_conditioned_sensor_model(
                    rate_hz, accel_range_g=float(rng_g), evidence_dir=evidence_dir, body=body
                )
                cells.append((float(rng_g), float(rate_hz), sm, meta))
        cell_models = [sm for _rg, _rhz, sm, _meta in cells]

        eval_tasks = [
            (
                base_ep["contact_trace"],
                base_ep.get("_non_contact_burst_s"),
                seed + idx * 17,
                mode,
                cell_models,
                None if executor is not None else body,
            )
            for idx, base_ep in enumerate(base_episodes)
        ]
        if executor is not None:
            per_ep_cell_results = list(executor.map(_eval_sweep_episode_across_cells, eval_tasks))
        else:
            per_ep_cell_results = [_eval_sweep_episode_across_cells(task) for task in eval_tasks]

    sweep_rows = []
    for cell_idx, (_rng_g, rate_hz, _sm, meta) in enumerate(cells):
        tp = fp = tn = fn = 0
        loc_cm = []
        pen_loc_cm = []
        dir_deg = []
        force_errs = []
        imp_errs = []
        origin_ok = 0
        sec_ok = sec_n = 0
        samples_per_impact = []
        clipped_total = 0
        samples_total = 0
        trials_clipped = 0

        for idx, base_ep in enumerate(base_episodes):
            (
                clipped_samples,
                n_samples,
                est_is_contact,
                est_pt,
                est_imp,
                est_pk_f,
                est_sector,
                est_origin,
            ) = per_ep_cell_results[idx][cell_idx]

            clipped_total += clipped_samples
            samples_total += n_samples
            if clipped_samples > 0:
                trials_clipped += 1

            if est_origin == base_ep["impact_origin"]:
                origin_ok += 1

            if base_ep["is_contact"]:
                samples_per_impact.append(float(base_ep["contact_duration_ms"]) * float(rate_hz) * 1e-3)
                if est_is_contact and est_pt is not None:
                    tp += 1
                    gt_pt = np.asarray(base_ep["contact_point_body_m"], dtype=np.float64)
                    pr_pt = np.asarray(est_pt, dtype=np.float64)
                    err_cm = float(np.linalg.norm(pr_pt - gt_pt) * 100.0)
                    loc_cm.append(err_cm)
                    pen_loc_cm.append(err_cm)

                    gt_imp = np.asarray(base_ep["impulse_6d"], dtype=np.float64)
                    pr_imp = np.asarray(est_imp, dtype=np.float64)
                    dir_deg.append(_angle_deg(pr_imp[:3], gt_imp[:3]))
                    imp_errs.append(pr_imp[:3] - gt_imp[:3])

                    gt_f = np.asarray(base_ep["force_body_n"], dtype=np.float64)
                    pr_f = np.asarray(est_pk_f, dtype=np.float64)
                    force_errs.append(pr_f - gt_f)

                    sec_n += 1
                    if est_sector == base_ep["impact_sector"]:
                        sec_ok += 1
                else:
                    fn += 1
                    pen_loc_cm.append(20.0)  # 0.20 m chassis diameter miss penalty
            else:
                if est_is_contact:
                    fp += 1
                else:
                    tn += 1

        n_neg_tot = fp + tn
        n_pos_tot = tp + fn
        f_rmse = float(np.sqrt(np.mean(np.asarray(force_errs) ** 2))) if force_errs else None
        j_rmse = float(np.sqrt(np.mean(np.asarray(imp_errs) ** 2))) if imp_errs else None
        sweep_rows.append({
            **meta,
            "tp": tp,
            "fp": fp,
            "tn": tn,
            "fn": fn,
            "tpr": round(tp / max(n_pos_tot, 1), 4),
            "fpr": round(fp / max(n_neg_tot, 1), 4),
            "fpr_upper_95": round(clopper_pearson_upper_bound(fp, n_neg_tot, alpha=0.05), 4) if n_neg_tot > 0 else None,
            "localization_error_mean_cm": round(float(np.mean(loc_cm)), 3) if loc_cm else None,
            "localization_error_median_cm": round(float(np.median(loc_cm)), 3) if loc_cm else None,
            "miss_penalized_loc_mean_cm": round(float(np.mean(pen_loc_cm)), 3) if pen_loc_cm else None,
            "direction_error_mean_deg": round(float(np.mean(dir_deg)), 3) if dir_deg else None,
            "direction_error_median_deg": round(float(np.median(dir_deg)), 3) if dir_deg else None,
            "force_rmse_n": round(f_rmse, 3) if f_rmse is not None else None,
            "linear_impulse_rmse_ns": round(j_rmse, 4) if j_rmse is not None else None,
            "sector_accuracy": round(sec_ok / sec_n, 4) if sec_n else None,
            "origin_accuracy": round(origin_ok / max(len(base_episodes), 1), 4),
            "expected_samples_per_impact": round(float(np.mean(samples_per_impact)), 2) if samples_per_impact else 0.0,
            "clipped_sample_fraction": round(clipped_total / max(samples_total, 1), 5),
            "trials_with_clipping": trials_clipped,
        })

    return {
        "schema_version": "openmbot.mujoco.imu_rate_sweep.v1",
        "mode": mode,
        "dt_s": dt,
        "n_positive": sum(1 for e in base_episodes if e["is_contact"]),
        "n_negative": sum(1 for e in base_episodes if not e["is_contact"]),
        "rates_hz": [float(r) for r in rates_hz],
        "accel_ranges_g": [float(g) for g in accel_ranges_g],
        "continuous_contact_source": "mujoco_mj_contactForce",
        "results": sweep_rows,
    }


# ------------------------------------------------------------------ Continuous-Contact M1-M5 Scaling Benchmark


def generate_continuous_contact_dataset(
    n_episodes: int,
    *,
    seed: int = 127,
    dt: float = 0.001,
    imu_rate_hz: float = 200.0,
    accel_range_g: float = 8.0,
    evidence_dir: Path | str | None = None,
    body: MBot2RigidBody | None = None,
    workers: int = 1,
) -> list[dict[str, object]]:
    """Generate episode-disjoint native MuJoCo rollouts with continuous 3D contact coordinates.

    Contact truth is extracted directly from MuJoCo ``mj_contactForce`` (never sampled from
    the estimator's discretized CAD surface grid). Every episode carries explicit
    ``(episode_id, environment_id, obstacle_signature, seed)`` metadata. When ``workers > 1``,
    pre-seeded scenario waves are dispatched to a ``ProcessPoolExecutor`` and reassembled in
    deterministic index order so outputs match ``workers=1`` identically.
    """
    if n_episodes < 12:
        raise ValueError(f"n_episodes must be >= 12 for train/val/test scaling, got {n_episodes}")
    n_workers = _validate_workers(workers)
    body = MBot2RigidBody.stock() if body is None else body
    sm, _ = build_rate_conditioned_sensor_model(
        imu_rate_hz, accel_range_g=accel_range_g, evidence_dir=evidence_dir, body=body
    )
    ss_imp, ss_sust, ss_neg = np.random.SeedSequence(seed).spawn(3)
    rng_imp = np.random.default_rng(ss_imp)
    rng_sust = np.random.default_rng(ss_sust)
    rng_neg = np.random.default_rng(ss_neg)

    n_neg = max(4, int(round(0.25 * n_episodes)))
    n_sust = max(2, int(round(0.13 * n_episodes)))
    n_pos_imp = n_episodes - n_neg - n_sust

    episodes: list[dict[str, object]] = []
    ep_counter = 0

    def _attach_meta(ep: dict[str, object], env_id: str, obs_sig: str, ep_seed: int) -> dict[str, object]:
        nonlocal ep_counter
        ep_id = f"mj_ep_{seed}_{ep_counter:05d}"
        ep_counter += 1
        ep["episode_id"] = ep_id
        ep["environment_id"] = env_id
        ep["obstacle_signature"] = obs_sig
        ep["seed"] = int(ep_seed)
        ep["continuous_contact_source"] = "mujoco_mj_contactForce"
        # Strip bulky raw ContactTrace after sensor observation is already synthesized
        ep.pop("contact_trace", None)
        return ep

    pool_cm = (
        ProcessPoolExecutor(
            max_workers=n_workers,
            mp_context=_worker_mp_context(),
            initializer=_init_worker,
            initargs=(body, sm),
        )
        if n_workers > 1
        else nullcontext(None)
    )

    with pool_cm as executor:
        # 1. Impulsive contacts (self-induced obstacle hits + dynamic external strikes)
        attempts = 0
        max_imp_attempts = n_pos_imp * 5
        while len(episodes) < n_pos_imp and attempts < max_imp_attempts:
            need = n_pos_imp - len(episodes)
            rem = max_imp_attempts - attempts
            wave_size = 1 if executor is None else min(rem, max(need, min(n_workers, need * 2)))
            wave_specs = []
            for _ in range(wave_size):
                attempts += 1
                ep_seed = seed * 1000 + attempts
                sc = replace(_sample_random_playground_scenario(rng_imp, attempts, dt=dt), duration_s=0.50)
                wave_specs.append((attempts, sc, ep_seed))
            if executor is not None:
                wave_eps = list(
                    executor.map(_run_mujoco_task, [(sc, ep_seed, True) for _att, sc, ep_seed in wave_specs])
                )
            else:
                wave_eps = [
                    run_mujoco_episode(sc, sensor_model=sm, sensor_seed=ep_seed, body=body)
                    for _att, sc, ep_seed in wave_specs
                ]
            for (att, sc, ep_seed), ep in zip(wave_specs, wave_eps):
                if len(episodes) >= n_pos_imp:
                    break
                if not ep["is_contact"] or not ep["finite_ok"]:
                    continue
                env_id = f"{sc.env_kind}_{sc.obstacle_shape}_inc{int(round(sc.inclination_deg))}"
                obs_sig = (
                    f"{sc.obstacle_shape}_d{sc.obstacle_dist_m:.3f}_y{sc.obstacle_lateral_m:.3f}"
                    f"_a{sc.obstacle_angle_deg:.1f}_ext{int(sc.external_object)}_{sc.material}_{att}"
                )
                episodes.append(_attach_meta(ep, env_id, obs_sig, ep_seed))

        # 2. Sustained external pushes (half with silent/attenuated mic to stress H0.2 dual-branch!)
        sust_collected = 0
        sust_attempts = 0
        max_sust_attempts = n_sust * 5
        while sust_collected < n_sust and sust_attempts < max_sust_attempts:
            need = n_sust - sust_collected
            rem = max_sust_attempts - sust_attempts
            wave_size = 1 if executor is None else min(rem, max(need, min(n_workers, need * 2)))
            wave_specs = []
            for _ in range(wave_size):
                sust_attempts += 1
                ep_seed = seed * 2000 + sust_attempts
                sc = _sample_sustained_push_scenario(rng_sust, sust_attempts, dt=dt)
                wave_specs.append((sust_attempts, sc, ep_seed))
            if executor is not None:
                wave_eps = list(
                    executor.map(_run_mujoco_task, [(sc, ep_seed, True) for _att, sc, ep_seed in wave_specs])
                )
            else:
                wave_eps = [
                    run_mujoco_episode(sc, sensor_model=sm, sensor_seed=ep_seed, body=body)
                    for _att, sc, ep_seed in wave_specs
                ]
            for (att, sc, ep_seed), ep in zip(wave_specs, wave_eps):
                if sust_collected >= n_sust:
                    break
                if not ep["is_contact"] or not ep["finite_ok"]:
                    continue
                # Force canonical sustained_external_push label when compliant striker maintains contact
                if ep["contact_duration_ms"] >= 35.0:
                    ep["expected_hypothesis"] = "sustained_external_push"
                    ep["impact_origin"] = "externally_induced"
                    ep["expected_slam_action"] = "inflate_pose_uncertainty_only"
                # Half of sustained pushes simulate soft/silent hand contact (near-zero acoustic energy)
                if sust_collected % 2 == 1 and ep.get("audio") is not None:
                    ep["audio"] = (np.asarray(ep["audio"], dtype=np.float32) * 0.05)
                env_id = f"sustained_push_side{att % 4}"
                obs_sig = f"sust_box_m{sc.ext_mass_kg:.2f}_st{sc.solref_timeconst:.3f}_{att}"
                episodes.append(_attach_meta(ep, env_id, obs_sig, ep_seed))
                sust_collected += 1

        # 3. Clear-floor negative controls (hard braking, abrupt turns, floor seams, acoustic distractors)
        neg_kinds = ("hard_braking", "abrupt_turn", "floor_roughness", "quiet_acoustic_distractor")
        neg_meta_specs = []
        neg_tasks = []
        for i in range(n_neg):
            kind = neg_kinds[i % len(neg_kinds)]
            ep_seed = seed * 3000 + i
            v_cmd = float(rng_neg.choice([-1.0, 1.0]) * rng_neg.uniform(0.32, 0.50)) if kind == "hard_braking" else (
                float(rng_neg.uniform(0.25, 0.42)) if kind in ("abrupt_turn", "floor_roughness") else 0.0
            )
            w_cmd = float(rng_neg.choice([-1.0, 1.0]) * rng_neg.uniform(1.6, 3.0)) if kind == "abrupt_turn" else 0.0
            rough = float(rng_neg.uniform(0.0018, 0.0035)) if kind == "floor_roughness" else 0.0
            burst = float(rng_neg.uniform(0.18, 0.32)) if kind == "quiet_acoustic_distractor" else None
            neg_tasks.append((f"sc_neg_{kind}_{i}", kind, v_cmd, w_cmd, rough, dt, ep_seed, burst, True))
            neg_meta_specs.append((f"neg_{kind}_{i % 6}", f"none_{kind}_v{v_cmd:.2f}_w{w_cmd:.2f}_{i}", ep_seed))

        if executor is not None:
            neg_eps = list(executor.map(_run_negative_task, neg_tasks))
        else:
            neg_eps = [
                run_hard_braking_or_turn_negative_episode(
                    name,
                    kind=kind,
                    v_init_cmd=v_cmd,
                    w_init_cmd=w_cmd,
                    surface_roughness_m=rough,
                    dt=dt_val,
                    sensor_model=sm,
                    sensor_seed=ep_seed,
                    non_contact_burst_s=burst,
                    body=body,
                )
                for (name, kind, v_cmd, w_cmd, rough, dt_val, ep_seed, burst, _strip) in neg_tasks
            ]
        for (env_id, obs_sig, ep_seed), ep_neg in zip(neg_meta_specs, neg_eps):
            episodes.append(_attach_meta(ep_neg, env_id, obs_sig, ep_seed))

    return episodes


def _instantiate_model(model_id: str, *, windows: WindowConfig, body: MBot2RigidBody, seed: int):
    if model_id == "C3":
        return ClassicalBayesianEstimator(mode="A4", windows=windows, body=body)
    if model_id == "L1":
        return LearnedFP32Estimator(windows=windows, body=body, seed=seed)
    if model_id == "L2":
        return CompactTCNFP32Estimator(windows=windows, body=body, seed=seed + 7)
    if model_id in H0_VARIANT_IDS:
        return build_h0_variant(model_id, use_slam_prior=False, windows=windows, body=body, seed=seed)
    raise ValueError(f"Unknown model_id {model_id!r}; expected one of {ALL_BENCHMARK_MODELS}")


def run_scaling_study(
    *,
    tiers: Sequence[int] = (100, 1000),
    model_ids: Sequence[str] = ALL_BENCHMARK_MODELS,
    imu_rate_hz: float = 200.0,
    accel_range_g: float = 8.0,
    train_frac: float = 0.6,
    val_frac: float = 0.2,
    seed: int = 127,
    dt: float = 0.001,
    miss_penalty_m: float = 0.20,
    evidence_dir: Path | str | None = None,
    workers: int = 1,
) -> dict[str, object]:
    """Run continuous-contact M1-M5 scaling study across sample-size tiers on MuJoCo rollouts.

    Generates the largest requested tier once and takes episode-disjoint prefixes for smaller
    tiers so tier-to-tier scaling is clean and compute-efficient.
    """
    if not tiers:
        raise ValueError("tiers must contain at least one integer sample size")
    n_workers = _validate_workers(workers)
    sorted_tiers = sorted(int(t) for t in tiers)
    max_n = sorted_tiers[-1]

    body = MBot2RigidBody.stock()
    windows = WindowConfig()
    all_episodes = generate_continuous_contact_dataset(
        max_n, seed=seed, dt=dt, imu_rate_hz=imu_rate_hz, accel_range_g=accel_range_g,
        evidence_dir=evidence_dir, body=body, workers=n_workers,
    )

    tier_reports: dict[str, dict[str, object]] = {}
    footprints: dict[str, dict[str, object]] = {}

    for tier_n in sorted_tiers:
        # Take stratified prefix preserving positive/negative/sustained proportions
        pos_imp = [e for e in all_episodes if e["is_contact"] and e["expected_hypothesis"] != "sustained_external_push"]
        pos_sust = [e for e in all_episodes if e["is_contact"] and e["expected_hypothesis"] == "sustained_external_push"]
        negs = [e for e in all_episodes if not e["is_contact"]]

        if tier_n >= len(all_episodes):
            subset = list(all_episodes)
        else:
            n_neg_t = min(len(negs), max(4, int(round(0.25 * tier_n))))
            n_sust_t = min(len(pos_sust), max(2, int(round(0.13 * tier_n))))
            n_imp_t = min(len(pos_imp), max(4, tier_n - n_neg_t - n_sust_t))
            subset = pos_imp[:n_imp_t] + pos_sust[:n_sust_t] + negs[:n_neg_t]

        train_eps, val_eps, test_eps = episode_disjoint_split(
            subset, train_frac=train_frac, val_frac=val_frac, seed=seed
        )

        preds_by_model: dict[str, list[dict[str, object]]] = {}
        model_timing_and_size: dict[str, dict[str, object]] = {}
        fitted_models = {}

        for mid in model_ids:
            est = _instantiate_model(mid, windows=windows, body=body, seed=seed)
            if isinstance(est, H0CalibratedEstimator):
                est.fit(train_eps, val_trials=val_eps)
            else:
                est.fit(train_eps)
            fitted_models[mid] = est
            preds = [est.predict(tr) for tr in test_eps]
            preds_by_model[mid] = preds
            fp_info = complete_esp32_footprint(est, imu_rate_hz=imu_rate_hz)
            footprints[mid] = fp_info
            model_timing_and_size[mid] = {
                "learned_param_count": est.learned_param_count,
                "learned_weights_bytes": fp_info["learned_weights_bytes"],
                "total_embedded_bytes": fp_info["total_embedded_bytes"],
                "total_embedded_kib": fp_info["total_embedded_kib"],
                "inference_ms_host_mean": round(float(np.mean([p["inference_ms"] for p in preds])), 3) if preds else None,
            }

        common_eval = evaluate_common_detected_subset(
            preds_by_model, test_eps, miss_penalty_m=miss_penalty_m, alpha=0.05
        )
        for mid in model_ids:
            common_eval["models"][mid].update(model_timing_and_size[mid])

        # Modality-dropout sanity check for H0.3 / H0.4 on test set (no NaNs, bounded behavior)
        dropout_checks = {}
        for mid in ("H0.3", "H0.4"):
            if mid not in fitted_models:
                continue
            est = fitted_models[mid]
            drop_res = {}
            for tag, kw in (
                ("mic_dropped", {"mic_valid": False}),
                ("encoder_dropped", {"encoder_valid": False}),
                ("imu_dropped", {"imu_valid": False}),
            ):
                d_preds = [est.predict(tr, **kw) for tr in test_eps]
                finite_ok = all(
                    all(math.isfinite(float(v)) for v in p["hypothesis_probabilities"].values())
                    and all(math.isfinite(float(v)) for v in p["impulse_6d"])
                    for p in d_preds
                )
                d_eval = evaluate_common_detected_subset({mid: d_preds}, test_eps, miss_penalty_m=miss_penalty_m)["models"][mid]
                drop_res[tag] = {
                    "all_finite": finite_ok,
                    "tpr": d_eval["tpr"],
                    "fpr": d_eval["fpr"],
                    "fpr_upper_95": d_eval["fpr_upper_95"],
                    "miss_penalized_loc_mean_cm": d_eval["miss_penalized_loc_mean_cm"],
                }
            dropout_checks[mid] = drop_res

        tier_reports[str(tier_n)] = {
            "n_total": len(subset),
            "n_train": len(train_eps),
            "n_val": len(val_eps),
            "n_test": len(test_eps),
            "n_test_positive": common_eval["n_positive"],
            "n_test_negative": common_eval["n_negative"],
            "common_detected_count": common_eval["common_detected_count"],
            "miss_penalty_cm": common_eval["miss_penalty_cm"],
            "models": common_eval["models"],
            "modality_dropout_stress": dropout_checks,
        }

    return {
        "schema_version": "openmbot.mujoco.impact_scaling_study.v1",
        "continuous_contact_source": "mujoco_mj_contactForce",
        "shared_cad_grid_between_generator_and_estimator": False,
        "imu_rate_hz": float(imu_rate_hz),
        "accel_range_g": float(accel_range_g),
        "dt_s": float(dt),
        "seed": int(seed),
        "tiers": sorted_tiers,
        "model_ids": list(model_ids),
        "milestone_mapping": {
            "M1": "IMU rate/jitter/FIFO/clipping physics qualification (run `imu-rate-sweep`)",
            "M2": f"Continuous-contact episode-disjoint scaling tier N={sorted_tiers[0]}",
            "M3": f"Scaled estimator & H0.1-H0.4 ablation tier N={sorted_tiers[-1]}",
            "M4": "Complete ESP32 Flash+RAM footprint freeze (weights + CAD table + ring + scratch)",
            "M5": "pending_mid_january_physical_hardware (simulation-only; zero hardware claims)",
        },
        "tier_results": tier_reports,
        "esp32_footprints": footprints,
        "esp32_lx6_measured": False,
    }


# ------------------------------------------------------------------ CLI


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_sweep = sub.add_parser(
        "imu-rate-sweep",
        help="Sweep IMU sampling rates (90-800 Hz) with jitter, FIFO batching, and ±8g/±2g clipping",
    )
    p_sweep.add_argument("--rates", type=float, nargs="+", default=list(DEFAULT_IMU_RATES_HZ))
    p_sweep.add_argument("--ranges", type=float, nargs="+", default=[8.0, 2.0])
    p_sweep.add_argument("--n-pos", type=int, default=12)
    p_sweep.add_argument("--n-neg", type=int, default=8)
    p_sweep.add_argument("--mode", default="A4")
    p_sweep.add_argument("--seed", type=int, default=127)
    p_sweep.add_argument("--dt", type=float, default=0.001)
    p_sweep.add_argument("--workers", type=int, default=1)
    p_sweep.add_argument("--out", type=Path)

    p_scale = sub.add_parser(
        "scaling-study",
        help="Run continuous-contact M1-M5 MuJoCo scaling study for C3, L1, L2, H0, H0.1-H0.4",
    )
    p_scale.add_argument("--tiers", type=int, nargs="+", default=[100, 1000])
    p_scale.add_argument("--models", nargs="+", default=list(ALL_BENCHMARK_MODELS))
    p_scale.add_argument("--imu-rate-hz", type=float, default=200.0)
    p_scale.add_argument("--accel-range-g", type=float, default=8.0)
    p_scale.add_argument("--seed", type=int, default=127)
    p_scale.add_argument("--dt", type=float, default=0.001)
    p_scale.add_argument("--workers", type=int, default=1)
    p_scale.add_argument("--out", type=Path)

    args = parser.parse_args(argv)
    if args.cmd == "imu-rate-sweep":
        res = run_imu_rate_sweep(
            rates_hz=args.rates,
            accel_ranges_g=args.ranges,
            n_positive=args.n_pos,
            n_negative=args.n_neg,
            seed=args.seed,
            dt=args.dt,
            mode=args.mode,
            workers=args.workers,
        )
    elif args.cmd == "scaling-study":
        res = run_scaling_study(
            tiers=args.tiers,
            model_ids=args.models,
            imu_rate_hz=args.imu_rate_hz,
            accel_range_g=args.accel_range_g,
            seed=args.seed,
            dt=args.dt,
            workers=args.workers,
        )
    else:
        return 2

    text = json.dumps(res, indent=2)
    if getattr(args, "out", None) is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
