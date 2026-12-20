"""Sim-to-Real Uncertainty, Cross-Physics, and Sensitivity Audit Harness.

Evaluates any candidate controller (`ElasticBouncePolicy`, `CompactMlpStudent`,
or `SymbolicLawStudent`) across:
1. Cross-physics generalization tiers (`rigid`, `compliant`, `elastic`, and
   `flex_calibrated` pressurized-shell-calibrated elastic profiles),
2. Structured sim-to-real stress axes (inflation soft/firm shifts, uncalibrated
   viscoelastic damping sweeps, timestep convergence `1.0 ms` vs `0.5 ms`,
   IMU noise/bias/drift, encoder quantization, control delay, motor gain
   asymmetry, and rib geometry/friction anisotropy),
3. Disjoint held-out ball instances (`held_out_instances`) and held-out
   realistic hand releases (`held_out_releases`) with strict zero-assistance
   verification (`data.xfrc_applied == 0.0` on every autonomous step).

Computes worst-group outcomes, sensitivity rankings that automatically
prioritize the mid-January passive physical bench measurement order, and a
`sim_to_real_readiness` JSON report explicitly marking physical validation as
deferred until hardware is available. Strictly simulation-only; zero physical
actuation.
"""

from __future__ import annotations

import argparse
from contextlib import nullcontext
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from sim.mujoco.ball_balance import Ball, SHIELD_DT, Trial, WRITE_DT
from sim.mujoco.ball_controls import support_signature
from sim.mujoco.ball_distill import (
    CompactMlpStudent,
    ESP32_PENDING_STATUS,
    SymbolicLawStudent,
    TemporalFeatureBuffer,
    collect_dagger_dataset,
    load_seed_fallback_teacher,
    load_validated_teacher,
)
from sim.mujoco.ball_elastic import ElasticBallConfig, ElasticTrial, ball_from_profile
from sim.mujoco.ball_flex_reference import FlexBallConfig, calibrate_profile_from_flex
from sim.mujoco.ball_map_elites import DUTY_CAP, ElasticBouncePolicy, FEATURE_SCALE
from sim.mujoco.ball_profiles import (
    BallCalibrationProfile,
    ModalParameters,
    ProvenanceField,
    provisional_profiles,
)
from sim.mujoco.ball_randomization import BallInstance, BallInstanceSampler
from sim.mujoco.ball_release import TICKS_PER_WRITE, VirtualHandRelease
from sim.mujoco.ball_surface import BodyFixedSurface, SurfaceProfile


PHYSICAL_VALIDATION_STATUS = "deferred_until_mid_january_hardware_available"
PHYSICS_TIERS = ("rigid", "compliant", "elastic", "flex_calibrated")


@dataclass(frozen=True)
class AuditPerturbation:
    """One structured sim-to-real reality-gap or cross-physics evaluation slice."""

    name: str
    category: str
    physical_parameter: str
    bench_measurement: str
    provenance_status: str = "assumed"
    physics_tier: str = "elastic"
    profile_override: str | None = None
    stiffness_scale: float = 1.0
    damping_scale: float = 1.0
    dt: float = 0.001
    imu_noise_scale: float = 1.0
    imu_tilt_bias_deg: tuple[float, float] = (0.0, 0.0)
    imu_tilt_drift_deg_s: tuple[float, float] = (0.0, 0.0)
    encoder_quant_deg: float = 1.0
    extra_control_delay_s: float = 0.0
    motor_gain_lr: tuple[float, float] = (1.0, 1.0)
    rib_anisotropy_scale: float = 1.0

    def __post_init__(self):
        if self.physics_tier not in PHYSICS_TIERS:
            raise ValueError(f"Unknown physics_tier {self.physics_tier!r}; expected {PHYSICS_TIERS}")
        if self.stiffness_scale <= 0.0 or self.damping_scale <= 0.0:
            raise ValueError("stiffness_scale and damping_scale must be positive")
        if self.dt <= 0.0 or self.encoder_quant_deg <= 0.0:
            raise ValueError("dt and encoder_quant_deg must be positive")
        if self.extra_control_delay_s < 0.0 or self.imu_noise_scale < 0.0:
            raise ValueError("extra_control_delay_s and imu_noise_scale must be nonnegative")
        if self.rib_anisotropy_scale < 0.0:
            raise ValueError("rib_anisotropy_scale must be nonnegative")


def default_cross_physics_suite() -> tuple[AuditPerturbation, ...]:
    """Matched cross-physics generalization tiers (rigid -> compliant -> elastic -> flex)."""
    return (
        AuditPerturbation(
            name="tier_rigid",
            category="physics_tier",
            physical_parameter="deformable_contact_modeling",
            bench_measurement="P0 Exp 2-3: static loaded sag & vertical ringdown (rigid vs deformable baseline)",
            provenance_status="simulation_model_tier",
            physics_tier="rigid",
        ),
        AuditPerturbation(
            name="tier_compliant",
            category="physics_tier",
            physical_parameter="membrane_mode_coupling",
            bench_measurement="P0 Exp 4-5: unilateral wheel & caster depress coupling (contact proxy vs 5-mode)",
            provenance_status="simulation_model_tier",
            physics_tier="compliant",
        ),
        AuditPerturbation(
            name="tier_elastic",
            category="physics_tier",
            physical_parameter="coupled_elastic_nominal",
            bench_measurement="P0 Exp 1-7: full passive elastic ball characterization",
            provenance_status="assumed",
            physics_tier="elastic",
        ),
        AuditPerturbation(
            name="tier_flex_calibrated",
            category="physics_tier",
            physical_parameter="pressurized_shell_calibration",
            bench_measurement="P0 Exp 2-5: validate Flex pressurized shell indentation & cross-coupling",
            provenance_status="fitted",
            physics_tier="flex_calibrated",
        ),
    )


def default_stress_suite(*, fast: bool = False) -> tuple[AuditPerturbation, ...]:
    """Structured sim-to-real reality-gap stress suite covering physics, solver, sensors, actuators."""
    core = (
        AuditPerturbation(
            name="inflation_soft",
            category="inflation",
            physical_parameter="ball_inflation_stiffness",
            bench_measurement="P0 Exp 2-3: static loaded diameter drop & vertical ringdown at soft/nominal/firm",
            provenance_status="assumed",
            profile_override="soft",
        ),
        AuditPerturbation(
            name="inflation_firm",
            category="inflation",
            physical_parameter="ball_inflation_stiffness",
            bench_measurement="P0 Exp 2-3: static loaded diameter drop & vertical ringdown at soft/nominal/firm",
            provenance_status="assumed",
            profile_override="firm",
        ),
        AuditPerturbation(
            name="damping_low_0.5x",
            category="damping",
            physical_parameter="ball_viscoelastic_damping",
            bench_measurement="P0 Exp 3 & 6: vertical ringdown log-decrement & unloaded rolling decay",
            provenance_status="assumed",
            damping_scale=0.5,
        ),
        AuditPerturbation(
            name="damping_high_1.8x",
            category="damping",
            physical_parameter="ball_viscoelastic_damping",
            bench_measurement="P0 Exp 3 & 6: vertical ringdown log-decrement & unloaded rolling decay",
            provenance_status="assumed",
            damping_scale=1.8,
        ),
        AuditPerturbation(
            name="timestep_fine_0.5ms",
            category="timestep",
            physical_parameter="solver_timestep_convergence",
            bench_measurement="Numerical verification only (dt=1.0 ms vs dt=0.5 ms contact convergence)",
            provenance_status="simulation_numerical",
            dt=0.0005,
        ),
        AuditPerturbation(
            name="imu_noise_2.5x_bias_drift",
            category="sensor",
            physical_parameter="imu_bias_noise_drift",
            bench_measurement="Passive rest & ball-mounted IMU gravity-axis alignment + drift capture",
            provenance_status="assumed",
            imu_noise_scale=2.5,
            imu_tilt_bias_deg=(1.5, -1.5),
            imu_tilt_drift_deg_s=(0.8, -0.8),
        ),
        AuditPerturbation(
            name="encoder_quant_3deg",
            category="sensor",
            physical_parameter="encoder_quantization_backlash",
            bench_measurement="Passive hand-rolled wheel encoder deadband & gearbox backlash check",
            provenance_status="assumed",
            encoder_quant_deg=3.0,
        ),
        AuditPerturbation(
            name="control_delay_plus_40ms",
            category="actuator",
            physical_parameter="control_loop_latency",
            bench_measurement="Disarmed ESP32 LX6 acquisition-to-command latency & raised-wheel step lag",
            provenance_status="assumed",
            extra_control_delay_s=0.040,
        ),
        AuditPerturbation(
            name="motor_gain_asymmetry_15pct",
            category="actuator",
            physical_parameter="loaded_motor_asymmetry",
            bench_measurement="Passive mechanical drag check + H2 supervised loaded L/R motor symmetry check",
            provenance_status="assumed",
            motor_gain_lr=(0.85, 1.15),
        ),
    )
    if fast:
        return core
    return (
        *core,
        AuditPerturbation(
            name="rib_anisotropy_2x",
            category="surface",
            physical_parameter="rib_geometry_friction_anisotropy",
            bench_measurement="P0 Exp 1 & 6: caliper rib height/count + aligned vs cross-rib rolling/friction check",
            provenance_status="assumed",
            rib_anisotropy_scale=2.0,
        ),
    )


def _scale_profile(
    profile: BallCalibrationProfile,
    *,
    stiffness_scale: float = 1.0,
    damping_scale: float = 1.0,
    override_name: str | None = None,
) -> BallCalibrationProfile:
    """Coherently scale stiffness, damping, solref, and modal matrices while preserving SPD K / PSD C."""
    base = profile
    if override_name is not None:
        ref = provisional_profiles()[override_name]
        base = replace(
            profile,
            name=f"{profile.name}_{override_name}",
            inflation_state=ref.inflation_state,
            pressure_gauge_pa=ref.pressure_gauge_pa,
            gamma_polytropic=ref.gamma_polytropic,
            k1_floor_n_m=ref.k1_floor_n_m,
            k3_floor_n_m3=ref.k3_floor_n_m3,
            c_floor_ns_m=ref.c_floor_ns_m,
            floor_solref=ref.floor_solref,
            tire_solref=ref.tire_solref,
            caster_solref=ref.caster_solref,
            modal=ref.modal,
        )

    if math.isclose(stiffness_scale, 1.0) and math.isclose(damping_scale, 1.0):
        return base

    k_s = float(stiffness_scale)
    c_s = float(damping_scale)
    m = base.modal
    modal = ModalParameters(
        masses=m.masses,
        stiffness_diag=tuple(float(v * k_s) for v in m.stiffness_diag),
        damping_diag=tuple(float(v * c_s) for v in m.damping_diag),
        heave_roll_coupling=float(m.heave_roll_coupling * k_s),
        heave_pitch_coupling=float(m.heave_pitch_coupling * k_s),
        roll_pitch_coupling=float(m.roll_pitch_coupling * k_s),
        heave_flat_coupling=float(m.heave_flat_coupling * k_s),
        recovery_tau_s=float(np.clip(m.recovery_tau_s * (c_s / k_s), 0.008, 0.25)),
        provenance=m.provenance,
    )

    def _scale_solref(pair: tuple[float, float]) -> tuple[float, float]:
        return (float(pair[0] * k_s), float(pair[1] * c_s))

    return replace(
        base,
        k1_floor_n_m=ProvenanceField(base.k1_floor_n_m.value * k_s, base.k1_floor_n_m.provenance, "audit scaled"),
        k3_floor_n_m3=ProvenanceField(
            base.k3_floor_n_m3.value * (k_s**1.15), base.k3_floor_n_m3.provenance, "audit scaled"
        ),
        c_floor_ns_m=ProvenanceField(base.c_floor_ns_m.value * c_s, base.c_floor_ns_m.provenance, "audit scaled"),
        floor_solref=_scale_solref(base.floor_solref),
        tire_solref=_scale_solref(base.tire_solref),
        caster_solref=_scale_solref(base.caster_solref),
        modal=modal,
    )


def _scale_surface(surface: SurfaceProfile, rib_anisotropy_scale: float) -> SurfaceProfile:
    if math.isclose(rib_anisotropy_scale, 1.0):
        return surface
    mean_mu = 0.5 * (surface.mu_along_rib + surface.mu_across_rib)
    half_diff = 0.5 * (surface.mu_across_rib - surface.mu_along_rib) * float(rib_anisotropy_scale)
    mu_along = float(np.clip(mean_mu - half_diff, 0.25, 1.15))
    mu_across = float(np.clip(mean_mu + half_diff, 0.35, 1.40))
    return replace(
        surface,
        rib_amplitude_m=float(surface.rib_amplitude_m * rib_anisotropy_scale),
        mu_along_rib=mu_along,
        mu_across_rib=mu_across,
    )


def _build_flex_calibration_cache(subdivisions: int = 1) -> dict:
    """Calibrate nominal stiffness/cubic terms from the MuJoCo Flex pressurized shell reference."""
    base_nom = provisional_profiles()["nominal"]
    cfg = FlexBallConfig(
        subdivisions=int(subdivisions),
        pressure_gauge_pa=base_nom.pressure_gauge_pa.value,
        gamma_polytropic=base_nom.gamma_polytropic.value,
        dt=0.0005,
    )
    calibrated, metrics = calibrate_profile_from_flex(cfg, base_profile=base_nom)
    k_ratio = float(np.clip(calibrated.k1_floor_n_m.value / max(base_nom.k1_floor_n_m.value, 1e-6), 0.25, 4.0))
    return {
        "flex_config": asdict(cfg),
        "calibrated_k1_n_m": float(calibrated.k1_floor_n_m.value),
        "calibrated_k3_n_m3": float(calibrated.k3_floor_n_m3.value),
        "k1_ratio_vs_nominal": k_ratio,
        "flex_metrics": metrics,
    }


def _make_trial_for_perturbation(
    instance: BallInstance,
    perturbation: AuditPerturbation,
    *,
    flex_cache: dict | None = None,
) -> Trial | ElasticTrial:
    """Construct a MuJoCo Trial / ElasticTrial for the requested physics tier and stress slice."""
    profile = _scale_profile(
        instance.profile,
        stiffness_scale=perturbation.stiffness_scale,
        damping_scale=perturbation.damping_scale,
        override_name=perturbation.profile_override,
    )
    surface = _scale_surface(instance.surface, perturbation.rib_anisotropy_scale)

    if perturbation.physics_tier == "rigid":
        rigid_ball = Ball(
            diameter_mm=round(profile.diameter_mm),
            mass_kg=profile.mass_kg,
            inertia_factor=profile.inertia_factor,
            tire_friction=profile.tire_friction,
            caster_friction=profile.caster_friction,
            ground_friction=profile.ground_friction,
            contact_time_s=0.006,
            contact_damping_ratio=1.0,
        )
        return Trial(rigid_ball, dt=perturbation.dt)

    if perturbation.physics_tier == "compliant":
        compliant_ball = ball_from_profile(profile)
        return Trial(compliant_ball, dt=perturbation.dt)

    if perturbation.physics_tier == "flex_calibrated":
        cache = flex_cache if flex_cache is not None else _build_flex_calibration_cache(subdivisions=1)
        flex_profile = _scale_profile(profile, stiffness_scale=cache["k1_ratio_vs_nominal"], damping_scale=1.0)
        flex_profile = replace(
            flex_profile,
            k1_floor_n_m=ProvenanceField(
                flex_profile.k1_floor_n_m.value, "fitted", "Flex pressurized shell ratio-calibrated"
            ),
            k3_floor_n_m3=ProvenanceField(
                cache["calibrated_k3_n_m3"] * (flex_profile.k1_floor_n_m.value / max(cache["calibrated_k1_n_m"], 1.0)),
                "fitted",
                "Flex pressurized shell calibrated",
            ),
        )
        ball = ball_from_profile(flex_profile)
        elastic = ElasticBallConfig.from_profile(flex_profile, include_valve_offset=True)
        return ElasticTrial(ball, elastic, dt=perturbation.dt, surface_hook=BodyFixedSurface(surface))

    # Default: "elastic"
    ball = ball_from_profile(profile)
    elastic = ElasticBallConfig.from_profile(profile, include_valve_offset=True)
    return ElasticTrial(ball, elastic, dt=perturbation.dt, surface_hook=BodyFixedSurface(surface))


def _quantize_deg(angle_rad: np.ndarray, quant_deg: float) -> np.ndarray:
    deg = np.rad2deg(angle_rad)
    return np.rint(deg / quant_deg) * quant_deg


def _read_perturbed_onboard(
    trial: Trial | ElasticTrial,
    *,
    t_s: float,
    last_enc_deg: np.ndarray,
    last_wheel_mean: float,
    last_az: float,
    prev_common: float,
    prev_diff: float,
    rng: np.random.Generator,
    imu_noise_sd: tuple[float, float, float],
    perturbation: AuditPerturbation,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, float, float]:
    """Read strictly onboard signals with reality-gap noise, bias, drift, and quantization."""
    data = trial.data
    w, x, y, z = data.qpos[trial.base_qpos + 3 : trial.base_qpos + 7]
    up_x = 2.0 * (x * z - w * y)
    up_y = 2.0 * (y * z + w * x)
    up_z = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(up_y, up_z)
    pitch = math.atan2(up_x, math.hypot(up_y, up_z))

    base_dof = int(trial.model.joint("floating_base").dofadr[0])
    gx, gy, gz = (float(v) for v in data.qvel[base_dof + 3 : base_dof + 6])
    az = float(data.qacc[base_dof + 2])

    # Static tilt bias + linear drift (simulating gyro/accel calibration drift).
    roll += math.radians(perturbation.imu_tilt_bias_deg[0] + perturbation.imu_tilt_drift_deg_s[0] * t_s)
    pitch += math.radians(perturbation.imu_tilt_bias_deg[1] + perturbation.imu_tilt_drift_deg_s[1] * t_s)

    scaled_sd = tuple(float(v * perturbation.imu_noise_scale) for v in imu_noise_sd)
    if any(scaled_sd):
        n = rng.standard_normal(6)
        roll += math.radians(scaled_sd[0]) * n[0]
        pitch += math.radians(scaled_sd[0]) * n[1]
        gx += scaled_sd[1] * n[2]
        gy += scaled_sd[1] * n[3]
        gz += scaled_sd[1] * n[4]
        az += scaled_sd[2] * n[5]

    enc = _quantize_deg(data.qpos[trial.wheel_angles], perturbation.encoder_quant_deg)
    rates = np.deg2rad(enc - last_enc_deg) / WRITE_DT
    w_mean = 0.5 * float(rates[0] + rates[1])
    w_diff = 0.5 * float(rates[1] - rates[0])
    w_acc = (w_mean - last_wheel_mean) / WRITE_DT
    d_az = az - last_az

    obs11 = np.array(
        (roll, pitch, gx, -gy, gz, az, w_mean, w_diff, w_acc, prev_common, prev_diff),
        dtype=np.float32,
    )
    feats16 = (
        np.array(
            (
                1.0,
                roll,
                pitch,
                gx,
                -gy,
                gz,
                az,
                d_az,
                w_mean,
                w_diff,
                w_acc,
                prev_common,
                prev_diff,
                w_mean * roll,
                az * roll,
                az * pitch,
            ),
            dtype=np.float64,
        )
        * FEATURE_SCALE
    )
    return obs11, feats16, enc, w_mean, az


def evaluate_actor_on_perturbation(
    actor: ElasticBouncePolicy | CompactMlpStudent | SymbolicLawStudent,
    sampler: BallInstanceSampler,
    perturbation: AuditPerturbation,
    *,
    split_instances: str = "held_out_instances",
    split_releases: str = "held_out_releases",
    scenario_count: int = 3,
    duration_s: float = 0.8,
    release_scale: float = 0.4,
    flex_cache: dict | None = None,
) -> dict:
    """Evaluate a controller deterministically on one structured perturbation slice."""
    if not isinstance(actor, (ElasticBouncePolicy, CompactMlpStudent, SymbolicLawStudent)):
        raise TypeError(
            "actor must be ElasticBouncePolicy, CompactMlpStudent, or SymbolicLawStudent"
        )

    buf = None
    if isinstance(actor, CompactMlpStudent):
        buf = TemporalFeatureBuffer(
            actor.history_len,
            use_phase_features=actor.use_phase_features,
            ablation=actor.ablation,
        )

    holds: list[float] = []
    captured_flags: list[bool] = []
    drifts: list[float] = []
    az_rms_list: list[float] = []
    failure_reasons: list[str] = []
    hand_works: list[float] = []
    zero_assist_all = True
    force_buf = np.zeros(6)

    for idx in range(scenario_count):
        inst = sampler.sample(split_instances, idx)
        rel = sampler.sample_release(split_releases, idx, scale=release_scale)
        rng = np.random.default_rng(inst.seed + 2400 + idx)

        trial = _make_trial_for_perturbation(inst, perturbation, flex_cache=flex_cache)
        ctx = trial if hasattr(trial, "__enter__") else nullcontext(trial)
        with ctx:
            snap = VirtualHandRelease(trial, rel).execute()
            hand_works.append(float(snap.hand_work_j))

            model, data = trial.model, trial.data
            mujoco.mj_resetData(model, data)
            data.qpos[:] = snap.qpos
            data.qvel[:] = snap.qvel
            data.xfrc_applied[:] = 0.0
            data.ctrl[:] = 0.0
            trial.drive.reset(data.qpos[trial.wheel_angles])
            mujoco.mj_forward(model, data)

            enc = _quantize_deg(data.qpos[trial.wheel_angles], perturbation.encoder_quant_deg)
            if isinstance(actor, ElasticBouncePolicy):
                actor.reset(enc)
            if buf is not None:
                buf.reset()

            start_ball_xy = data.xpos[trial.sphere][:2].copy()
            base_dof = int(model.joint("floating_base").dofadr[0])
            total_delay_s = float(rel.controller_delay_s + inst.control_delay_s + perturbation.extra_control_delay_s)
            motor_scale = np.array(
                (
                    inst.motor_gain_lr[0] * perturbation.motor_gain_lr[0],
                    inst.motor_gain_lr[1] * perturbation.motor_gain_lr[1],
                ),
                dtype=np.float64,
            )

            last_wm, last_az, prev_c, prev_d = 0.0, 0.0, 0.0, 0.0
            n_ticks = max(1, round(duration_s / SHIELD_DT))
            sup_ticks = 0
            lost = False
            fail_reason = "window_complete"
            az_samples = []

            for tick in range(n_ticks):
                t_s = tick * SHIELD_DT
                if tick % TICKS_PER_WRITE == 0:
                    obs11, feats16, enc, last_wm, last_az = _read_perturbed_onboard(
                        trial,
                        t_s=t_s,
                        last_enc_deg=enc,
                        last_wheel_mean=last_wm,
                        last_az=last_az,
                        prev_common=prev_c,
                        prev_diff=prev_d,
                        rng=rng,
                        imu_noise_sd=inst.imu_noise_sd,
                        perturbation=perturbation,
                    )
                    if t_s < total_delay_s - 1e-9:
                        cmd_lr = np.zeros(2, dtype=np.float64)
                    elif isinstance(actor, ElasticBouncePolicy):
                        cmd_lr = actor.act(feats16)
                        prev_c = float(actor.prev_common)
                        prev_d = float(actor.prev_diff)
                    elif isinstance(actor, SymbolicLawStudent):
                        cmd_lr, prev_c, prev_d = actor.act_lr(obs11)
                    else:
                        assert buf is not None
                        x_vec = buf.push(obs11)
                        cmd_lr, prev_c, prev_d = actor.act_lr(x_vec)

                    applied_lr = np.clip(cmd_lr * motor_scale, -DUTY_CAP, DUTY_CAP)
                    trial.drive.command(applied_lr, data.qpos[trial.wheel_angles])
                    az_samples.append(float(data.qacc[base_dof + 2]))

                data.ctrl[:] = trial.drive.advance(data.qvel[trial.wheel_rates])
                if not np.all(data.xfrc_applied == 0.0):
                    zero_assist_all = False
                    raise AssertionError("Nonzero external assistance detected during autonomous audit window")
                mujoco.mj_step(model, data, trial.physics_per_tick)
                mujoco.mj_forward(model, data)

                sig = support_signature(trial, force_buf)
                both = sig >= 0 and (sig & 3) == 3
                if both and not lost:
                    sup_ticks += 1
                elif not both and not lost:
                    lost = True
                    fail_reason = "chassis_contact" if sig < 0 else "driven_tire_liftoff"

            holds.append(sup_ticks * SHIELD_DT)
            captured_flags.append(not lost)
            drifts.append(float(np.linalg.norm(data.xpos[trial.sphere][:2] - start_ball_xy)))
            az_arr = np.asarray(az_samples, dtype=np.float64)
            az_rms_list.append(float(np.sqrt(np.mean((az_arr - np.mean(az_arr)) ** 2))) if len(az_arr) else 0.0)
            failure_reasons.append(fail_reason)

    return {
        "name": perturbation.name,
        "category": perturbation.category,
        "physics_tier": perturbation.physics_tier,
        "physical_parameter": perturbation.physical_parameter,
        "bench_measurement": perturbation.bench_measurement,
        "provenance_status": perturbation.provenance_status,
        "dt_s": float(perturbation.dt),
        "duration_s": float(duration_s),
        "scenario_count": int(scenario_count),
        "mean_hold_s": float(np.mean(holds)),
        "min_hold_s": float(np.min(holds)),
        "capture_rate": float(np.mean(captured_flags)),
        "mean_drift_m": float(np.mean(drifts)),
        "mean_az_rms_mps2": float(np.mean(az_rms_list)),
        "mean_hand_work_j": float(np.mean(hand_works)),
        "zero_assistance_verified": bool(zero_assist_all),
        "scenario_holds_s": [float(h) for h in holds],
        "scenario_captured": [bool(c) for c in captured_flags],
        "failure_reasons": failure_reasons,
    }


def compute_sensitivity_ranking(
    baseline: dict,
    stress_results: list[dict],
    *,
    duration_s: float,
) -> list[dict]:
    """Rank unmeasured physical parameters by largest induced performance drop."""
    base_hold = float(baseline["mean_hold_s"])
    base_min = float(baseline["min_hold_s"])
    base_cap = float(baseline["capture_rate"])

    by_param: dict[str, dict] = {}
    for res in stress_results:
        hold_drop_s = base_hold - float(res["mean_hold_s"])
        rel_hold_drop = hold_drop_s / max(base_hold, 1e-6)
        cap_drop_pp = 100.0 * (base_cap - float(res["capture_rate"]))
        min_hold_drop_s = base_min - float(res["min_hold_s"])
        score = (
            max(0.0, rel_hold_drop)
            + 0.5 * max(0.0, cap_drop_pp / 100.0)
            + 0.25 * max(0.0, min_hold_drop_s / max(duration_s, 1e-6))
        )
        entry = {
            "physical_parameter": res["physical_parameter"],
            "worst_stress_group": res["name"],
            "category": res["category"],
            "provenance_status": res["provenance_status"],
            "max_sensitivity_score": float(score),
            "max_hold_drop_s": float(hold_drop_s),
            "max_relative_hold_drop": float(rel_hold_drop),
            "max_capture_drop_pp": float(cap_drop_pp),
            "worst_group_mean_hold_s": float(res["mean_hold_s"]),
            "worst_group_min_hold_s": float(res["min_hold_s"]),
            "recommended_bench_measurement": res["bench_measurement"],
        }
        param = res["physical_parameter"]
        prev = by_param.get(param)
        if prev is None or (entry["max_sensitivity_score"], entry["max_hold_drop_s"]) > (
            prev["max_sensitivity_score"],
            prev["max_hold_drop_s"],
        ):
            by_param[param] = entry

    ranked = sorted(
        by_param.values(),
        key=lambda e: (-e["max_sensitivity_score"], -e["max_hold_drop_s"], e["physical_parameter"]),
    )
    for idx, item in enumerate(ranked, start=1):
        item["rank"] = idx
    return ranked


def mid_january_readiness_checklist() -> list[dict]:
    """Structured 11-item mid-January readiness checklist matching docs/SIM-RESEARCH-4WEEK-PLAN.md."""
    return [
        {
            "id": 1,
            "item": "Physics & contact qualification (5-mode elastic, Flex shell, energy passivity, timestep convergence)",
            "stream": "#151",
            "status": "implemented_in_code",
        },
        {
            "id": 2,
            "item": "Zero-assistance virtual-hand release & paired motors-off / open-loop controls",
            "stream": "#151",
            "status": "implemented_in_code",
        },
        {
            "id": 3,
            "item": "Coherent domain randomization with disjoint held_out_instances and held_out_releases",
            "stream": "#151",
            "status": "implemented_in_code",
        },
        {
            "id": 4,
            "item": "MAP-Elites 4-family strategy discovery & fine-step held-out finalist validation",
            "stream": "#151",
            "status": "implemented_in_code",
        },
        {
            "id": 5,
            "item": "MAP-Elites -> B5 closed-loop native C99 FP32 distillation & acceptance gates (PR #199)",
            "stream": "#151",
            "status": "implemented_and_merged",
        },
        {
            "id": 6,
            "item": "Cross-physics generalization & sim-to-real sensitivity audit harness",
            "stream": "#151",
            "status": "implemented_in_code",
        },
        {
            "id": 7,
            "item": "Impact-aware balancing features using ONLY estimated stock-sensor signals",
            "stream": "#151/#127",
            "status": "partial_pending_m3_ablations",
        },
        {
            "id": 8,
            "item": "Measurement-conditioned 6D impact simulation, procedural playground & estimator ablations",
            "stream": "#127",
            "status": "in_progress_parallel_stream",
        },
        {
            "id": 9,
            "item": "Milestone 4 experiment freeze pack (finalist policies, C99 headers, impact estimators, audit JSONs)",
            "stream": "#151/#127",
            "status": "pending_m4_freeze",
        },
        {
            "id": 10,
            "item": "Passive bench calibration & synchronized recording workflow ready (ball_sysid, PHYSICAL.md, replay_impacts)",
            "stream": "#151/#127",
            "status": "implemented_in_code_pending_bench_capture",
        },
        {
            "id": 11,
            "item": "Physical metrology, sim-to-real prediction errors & disarmed ESP32 LX6 board profiling",
            "stream": "#151/#127",
            "status": PHYSICAL_VALIDATION_STATUS,
        },
    ]


def _actor_metadata(
    actor: ElasticBouncePolicy | CompactMlpStudent | SymbolicLawStudent,
    provenance: dict | None = None,
) -> dict:
    if isinstance(actor, ElasticBouncePolicy):
        meta = {
            "actor_type": "ElasticBouncePolicy",
            "param_count": int(actor.weights.size),
            "duty_cap": float(actor.duty_cap),
        }
    elif isinstance(actor, CompactMlpStudent):
        meta = {
            "actor_type": "CompactMlpStudent",
            "history_len": int(actor.history_len),
            "hidden_dim": int(actor.hidden_dim),
            "ablation": str(actor.ablation),
            "use_phase_features": bool(actor.use_phase_features),
            "param_bytes": int(actor.param_bytes),
            "working_ram_bytes": int(actor.working_ram_bytes),
        }
    else:
        meta = {
            "actor_type": "SymbolicLawStudent",
            "max_terms": int(actor.max_terms),
            "param_bytes": int(actor.param_bytes),
            "working_ram_bytes": int(actor.working_ram_bytes),
        }
    if provenance is not None:
        meta["provenance"] = provenance
    return meta


def run_sim_to_real_audit(
    actor: ElasticBouncePolicy | CompactMlpStudent | SymbolicLawStudent,
    *,
    actor_provenance: dict | None = None,
    seed: int = 151,
    split_instances: str = "held_out_instances",
    split_releases: str = "held_out_releases",
    scenario_count: int = 3,
    duration_s: float = 0.8,
    release_scale: float = 0.4,
    fast: bool = False,
    flex_subdivisions: int = 1,
    stress_suite: tuple[AuditPerturbation, ...] | None = None,
    cross_physics_suite: tuple[AuditPerturbation, ...] | None = None,
) -> dict:
    """Execute full cross-physics + reality-gap sensitivity audit and emit readiness JSON."""
    sampler = BallInstanceSampler(base_seed=seed)
    cp_suite = cross_physics_suite if cross_physics_suite is not None else default_cross_physics_suite()
    st_suite = stress_suite if stress_suite is not None else default_stress_suite(fast=fast)

    needs_flex = any(p.physics_tier == "flex_calibrated" for p in (*cp_suite, *st_suite))
    flex_cache = _build_flex_calibration_cache(subdivisions=flex_subdivisions) if needs_flex else None

    cross_physics_matrix: dict[str, dict] = {}
    for pert in cp_suite:
        res = evaluate_actor_on_perturbation(
            actor,
            sampler,
            pert,
            split_instances=split_instances,
            split_releases=split_releases,
            scenario_count=scenario_count,
            duration_s=duration_s,
            release_scale=release_scale,
            flex_cache=flex_cache,
        )
        cross_physics_matrix[pert.physics_tier] = res

    if "elastic" in cross_physics_matrix:
        baseline = cross_physics_matrix["elastic"]
    else:
        baseline = evaluate_actor_on_perturbation(
            actor,
            sampler,
            AuditPerturbation(
                name="tier_elastic",
                category="physics_tier",
                physical_parameter="coupled_elastic_nominal",
                bench_measurement="P0 Exp 1-7: full passive elastic ball characterization",
                provenance_status="assumed",
                physics_tier="elastic",
            ),
            split_instances=split_instances,
            split_releases=split_releases,
            scenario_count=scenario_count,
            duration_s=duration_s,
            release_scale=release_scale,
            flex_cache=flex_cache,
        )

    stress_results = [
        evaluate_actor_on_perturbation(
            actor,
            sampler,
            pert,
            split_instances=split_instances,
            split_releases=split_releases,
            scenario_count=scenario_count,
            duration_s=duration_s,
            release_scale=release_scale,
            flex_cache=flex_cache,
        )
        for pert in st_suite
    ]

    sensitivity_ranking = compute_sensitivity_ranking(baseline, stress_results, duration_s=duration_s)

    all_groups = [*cross_physics_matrix.values(), *stress_results]
    worst_stress = min(
        stress_results if stress_results else [baseline],
        key=lambda g: (g["mean_hold_s"], g["capture_rate"], g["min_hold_s"], g["name"]),
    )
    worst_tier = min(
        cross_physics_matrix.values() if cross_physics_matrix else [baseline],
        key=lambda g: (g["mean_hold_s"], g["capture_rate"], g["min_hold_s"], g["physics_tier"]),
    )
    worst_overall = min(
        all_groups,
        key=lambda g: (g["mean_hold_s"], g["capture_rate"], g["min_hold_s"], g["name"]),
    )

    fine_res = next((g for g in stress_results if math.isclose(g["dt_s"], 0.0005)), None)
    if fine_res is not None:
        abs_dt_diff = abs(float(baseline["mean_hold_s"]) - float(fine_res["mean_hold_s"]))
        rel_dt_diff = abs_dt_diff / max(float(baseline["mean_hold_s"]), 1e-6)
        timestep_convergence = {
            "coarse_dt_s": float(baseline["dt_s"]),
            "fine_dt_s": float(fine_res["dt_s"]),
            "coarse_mean_hold_s": float(baseline["mean_hold_s"]),
            "fine_mean_hold_s": float(fine_res["mean_hold_s"]),
            "abs_hold_diff_s": float(abs_dt_diff),
            "rel_hold_diff": float(rel_dt_diff),
            "converged_within_15pct": bool(rel_dt_diff <= 0.15 or abs_dt_diff <= 0.05),
        }
    else:
        timestep_convergence = {"evaluated": False}

    tier_holds = [float(v["mean_hold_s"]) for v in cross_physics_matrix.values()] or [float(baseline["mean_hold_s"])]
    tier_caps = [float(v["capture_rate"]) for v in cross_physics_matrix.values()] or [float(baseline["capture_rate"])]
    zero_assist_all = all(bool(g["zero_assistance_verified"]) for g in all_groups)

    # Order physical bench experiments by descending sensitivity (excluding numerical-only checks).
    priority_bench_order = [
        {
            "priority": idx,
            "physical_parameter": item["physical_parameter"],
            "max_sensitivity_score": item["max_sensitivity_score"],
            "worst_stress_group": item["worst_stress_group"],
            "recommended_bench_measurement": item["recommended_bench_measurement"],
        }
        for idx, item in enumerate(
            (r for r in sensitivity_ranking if r["provenance_status"] != "simulation_numerical"),
            start=1,
        )
    ]

    return {
        "schema_version": "sim_to_real_audit.v1",
        "actor": _actor_metadata(actor, provenance=actor_provenance),
        "evaluation_config": {
            "seed": int(seed),
            "split_instances": split_instances,
            "split_releases": split_releases,
            "scenario_count": int(scenario_count),
            "duration_s": float(duration_s),
            "release_scale": float(release_scale),
            "fast_mode": bool(fast),
            "flex_subdivisions": int(flex_subdivisions),
        },
        "flex_calibration": flex_cache,
        "baseline_nominal_held_out": baseline,
        "cross_physics_matrix": cross_physics_matrix,
        "stress_results": stress_results,
        "sensitivity_ranking": sensitivity_ranking,
        "sim_to_real_readiness": {
            "physical_validation_status": PHYSICAL_VALIDATION_STATUS,
            "esp32_lx6_status": ESP32_PENDING_STATUS,
            "simulation_only": True,
            "physical_actuation_authorized": False,
            "zero_assistance_verified_all": bool(zero_assist_all),
            "timestep_convergence": timestep_convergence,
            "cross_physics_generalization": {
                "tiers_evaluated": list(cross_physics_matrix.keys()),
                "mean_hold_across_tiers_s": float(np.mean(tier_holds)),
                "min_hold_across_tiers_s": float(np.min(tier_holds)),
                "hold_spread_s": float(np.max(tier_holds) - np.min(tier_holds)),
                "min_capture_rate_across_tiers": float(np.min(tier_caps)),
                "worst_tier": worst_tier["physics_tier"],
            },
            "worst_group": {
                "overall_name": worst_overall["name"],
                "overall_mean_hold_s": float(worst_overall["mean_hold_s"]),
                "overall_min_hold_s": float(worst_overall["min_hold_s"]),
                "overall_capture_rate": float(worst_overall["capture_rate"]),
                "worst_stress_name": worst_stress["name"],
                "worst_stress_mean_hold_s": float(worst_stress["mean_hold_s"]),
                "worst_stress_capture_rate": float(worst_stress["capture_rate"]),
                "worst_tier_name": worst_tier["physics_tier"],
                "worst_tier_mean_hold_s": float(worst_tier["mean_hold_s"]),
            },
            "priority_mid_january_bench_order": priority_bench_order,
            "mid_january_readiness": mid_january_readiness_checklist(),
        },
    }


def _fit_quick_student(
    teacher: ElasticBouncePolicy,
    *,
    kind: str,
    seed: int,
    duration_s: float,
) -> CompactMlpStudent | SymbolicLawStudent:
    sampler = BallInstanceSampler(base_seed=seed)
    xs, obs, ys = collect_dagger_dataset(
        teacher,
        sampler,
        split="train",
        scenario_count=2,
        duration_s=min(duration_s, 0.5),
        history_len=3,
        use_phase_features=True,
        ablation="full",
    )
    if kind == "symbolic":
        student = SymbolicLawStudent(max_terms=6)
        student.fit(obs, ys)
        return student
    student = CompactMlpStudent(history_len=3, hidden_dim=8, use_phase_features=True, ablation="full", seed=seed)
    student.fit(xs, ys, epochs=40, lr=0.04)
    return student


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--map-elites-report",
        type=Path,
        default=None,
        help="Path to a saved ball_map_elites JSON report with fine-step held-out finalist_validation.",
    )
    parser.add_argument(
        "--seed-index",
        type=int,
        default=None,
        help="Explicit opt-in seed fallback index (0=classical_pd, 1=active_damping, 2=phase_pump) for smoke runs.",
    )
    parser.add_argument(
        "--student-kind",
        choices=("teacher", "mlp", "symbolic"),
        default="teacher",
        help="Audit the loaded teacher directly or fit and audit a compact student.",
    )
    parser.add_argument("--seed", type=int, default=151)
    parser.add_argument("--scenarios", type=int, default=3)
    parser.add_argument("--duration-s", type=float, default=0.8)
    parser.add_argument("--release-scale", type=float, default=0.4)
    parser.add_argument("--flex-subdivisions", type=int, default=1)
    parser.add_argument("--fast", action="store_true", help="Run a compact fast stress suite.")
    parser.add_argument("--json-out", type=Path, default=None, help="Optional output path for JSON audit report.")
    args = parser.parse_args(argv)

    if args.map_elites_report is not None:
        teacher, prov = load_validated_teacher(args.map_elites_report)
    elif args.seed_index is not None:
        teacher, prov = load_seed_fallback_teacher(args.seed_index)
    else:
        parser.error("Provide --map-elites-report <path> or explicit --seed-index <0|1|2> for a smoke run.")

    actor: ElasticBouncePolicy | CompactMlpStudent | SymbolicLawStudent = teacher
    if args.student_kind != "teacher":
        actor = _fit_quick_student(teacher, kind=args.student_kind, seed=args.seed, duration_s=args.duration_s)
        prov = {**prov, "distilled_student_kind": args.student_kind}

    report = run_sim_to_real_audit(
        actor,
        actor_provenance=prov,
        seed=args.seed,
        scenario_count=args.scenarios,
        duration_s=args.duration_s,
        release_scale=args.release_scale,
        fast=args.fast,
        flex_subdivisions=args.flex_subdivisions,
    )
    payload = json.dumps(report, indent=2)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(payload + "\n")
    else:
        print(payload)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
