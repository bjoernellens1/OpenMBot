"""Physically coherent seeded domain randomization for inflatable balls (P2a).

Samples ball instances from a single latent inflation pressure and PVC wall
draw so stiffness, damping, modal frequencies, floor sag, rib prominence, and
geometry remain physically linked, with disjoint train/val/held-out splits.
"""

from dataclasses import asdict, dataclass, replace
import math

import numpy as np

from sim.mujoco.ball_balance import Ball
from sim.mujoco.ball_elastic import ElasticBallConfig, ElasticTrial, ball_from_profile
from sim.mujoco.ball_profiles import BallCalibrationProfile, ModalParameters, ProvenanceField, provisional_profiles
from sim.mujoco.ball_release import ReleaseConfig, sample_release_config
from sim.mujoco.ball_surface import BodyFixedSurface, SurfaceProfile


SPLIT_OFFSETS = {
    "train": 100_000,
    "val": 200_000,
    "held_out_instances": 300_000,
    "held_out_releases": 400_000,
}


@dataclass(frozen=True)
class BallInstance:
    instance_id: str
    split: str
    seed: int
    pressure_gauge_pa: float
    profile: BallCalibrationProfile
    ball: Ball
    elastic: ElasticBallConfig
    surface: SurfaceProfile
    floor_slope_deg: tuple[float, float]
    motor_gain_lr: tuple[float, float]
    caster_drag_scale: float
    imu_noise_sd: tuple[float, float, float]
    encoder_quant_deg: float
    control_delay_s: float

    def make_trial(
        self,
        dt: float = 0.001,
        *,
        visuals: bool = False,
        caster_profile: str = "stock",
        cup_preset: str = "dry_petg_pom",
    ) -> ElasticTrial:
        surface_hook = BodyFixedSurface(self.surface)
        return ElasticTrial(
            self.ball,
            self.elastic,
            dt=dt,
            visuals=visuals,
            surface_hook=surface_hook,
            caster_profile=caster_profile,
            cup_preset=cup_preset,
        )


class BallInstanceSampler:
    """Generates coherent, reproducible ball instances partitioned into disjoint splits."""

    def __init__(self, base_seed: int = 151, *, base_profile: str = "nominal"):
        self.base_seed = int(base_seed)
        self.base = provisional_profiles()[base_profile]

    def sample(self, split: str, index: int) -> BallInstance:
        if split not in SPLIT_OFFSETS:
            raise ValueError(f"Unknown split {split!r}; expected one of {tuple(SPLIT_OFFSETS)}")
        if index < 0:
            raise ValueError("Instance index must be nonnegative")

        seed = self.base_seed + SPLIT_OFFSETS[split] + int(index)
        rng = np.random.default_rng(seed)

        # Latent physical inflation state: gauge pressure (Pa) and PVC modulus factor.
        pressure_pa = float(rng.uniform(1600.0, 5600.0))
        p_norm = pressure_pa / 3200.0
        pvc_factor = float(rng.uniform(0.85, 1.18))

        # Coherent scaling: higher pressure increases k1, k3, modal K, diameter slightly, and reduces recovery tau.
        k_scale = (0.45 + 0.55 * p_norm) * pvc_factor
        c_scale = (0.65 + 0.35 * math.sqrt(p_norm)) * float(rng.uniform(0.85, 1.20))
        diameter_mm = float(self.base.diameter_mm * (1.0 + 0.018 * (p_norm - 1.0)) + rng.uniform(-6.0, 6.0))
        mass_kg = float(self.base.mass_kg * rng.uniform(0.92, 1.08))

        k1 = self.base.k1_floor_n_m.value * k_scale
        k3 = self.base.k3_floor_n_m3.value * (k_scale**1.15)
        c_floor = self.base.c_floor_ns_m.value * c_scale
        gamma = float(np.clip(1.12 + 0.14 * (p_norm - 0.5) + rng.uniform(-0.04, 0.04), 1.02, 1.38))

        base_m = self.base.modal
        tau_rec = float(np.clip(base_m.recovery_tau_s / math.sqrt(max(p_norm, 0.3)), 0.020, 0.090))
        modal = ModalParameters(
            masses=tuple(float(m * (mass_kg / self.base.mass_kg)) for m in base_m.masses),
            stiffness_diag=tuple(float(k * k_scale) for k in base_m.stiffness_diag),
            damping_diag=tuple(float(c * c_scale) for c in base_m.damping_diag),
            heave_roll_coupling=float(base_m.heave_roll_coupling * k_scale),
            heave_pitch_coupling=float(base_m.heave_pitch_coupling * k_scale),
            roll_pitch_coupling=float(base_m.roll_pitch_coupling * k_scale),
            heave_flat_coupling=float(base_m.heave_flat_coupling * k_scale),
            recovery_tau_s=tau_rec,
            provenance="assumed",
        )

        tire_mu = float(rng.uniform(0.58, 0.88))
        caster_mu = float(rng.uniform(0.28, 0.55))
        ground_mu = float(rng.uniform(0.55, 0.90))
        ell_mag = float(rng.uniform(0.004, 0.020) / math.sqrt(max(p_norm, 0.4)))
        rib_amp = float(rng.uniform(0.0005, 0.0020))
        rib_count = int(rng.choice((18, 20, 24, 28, 32)))
        valve_offset = float(rng.uniform(0.001, 0.0045))

        profile = replace(
            self.base,
            name=f"{split}_{index:04d}",
            inflation_state="soft" if pressure_pa < 2400.0 else ("firm" if pressure_pa > 4200.0 else "nominal"),
            diameter_mm=diameter_mm,
            mass_kg=mass_kg,
            pressure_gauge_pa=ProvenanceField(pressure_pa, "assumed", "coherent domain-randomization draw"),
            gamma_polytropic=ProvenanceField(gamma, "assumed", "coherent thermal exponent"),
            k1_floor_n_m=ProvenanceField(k1, "assumed", "pressure-linked linear floor stiffness"),
            k3_floor_n_m3=ProvenanceField(k3, "assumed", "pressure-linked cubic stiffening"),
            c_floor_ns_m=ProvenanceField(c_floor, "assumed", "pressure-linked floor damping"),
            floor_solref=(-float(k1), -float(c_floor)),
            tire_solref=(-float(0.92 * k1), -float(0.92 * c_floor)),
            caster_solref=(-float(0.75 * k1), -float(0.75 * c_floor)),
            tire_friction=tire_mu,
            caster_friction=caster_mu,
            ground_friction=ground_mu,
            ellipticity_ratio=ProvenanceField(ell_mag, "assumed", "sampled asphericity"),
            rib_amplitude_m=ProvenanceField(rib_amp, "assumed", "sampled rib prominence"),
            rib_count=rib_count,
            valve_mass_offset_m=ProvenanceField(valve_offset, "assumed", "sampled valve CoM offset"),
            modal=modal,
        )

        # Randomize rib axis orientation in ball body frame.
        axis_raw = rng.normal(size=3)
        axis_unit = tuple(float(v) for v in axis_raw / np.linalg.norm(axis_raw))
        valve_unit = tuple(float(-v) for v in axis_unit)

        surface = SurfaceProfile(
            radius_m=profile.diameter_mm / 2000.0,
            ellipticity_xyz=(ell_mag, -0.5 * ell_mag, -0.5 * ell_mag),
            rib_amplitude_m=rib_amp,
            rib_count=rib_count,
            rib_axis_b=axis_unit,
            valve_dir_b=valve_unit,
            valve_bump_m=-float(rng.uniform(0.0006, 0.0022)),
            mu_along_rib=float(np.clip(tire_mu * rng.uniform(0.84, 0.96), 0.35, 1.1)),
            mu_across_rib=float(np.clip(tire_mu * rng.uniform(1.06, 1.24), 0.45, 1.25)),
        )
        ball = ball_from_profile(profile)
        elastic = ElasticBallConfig.from_profile(profile, include_valve_offset=True)

        return BallInstance(
            instance_id=f"{split}:{index:04d}:seed{seed}",
            split=split,
            seed=seed,
            pressure_gauge_pa=pressure_pa,
            profile=profile,
            ball=ball,
            elastic=elastic,
            surface=surface,
            floor_slope_deg=(float(rng.uniform(-1.0, 1.0)), float(rng.uniform(-1.0, 1.0))),
            motor_gain_lr=(float(rng.uniform(0.92, 1.08)), float(rng.uniform(0.92, 1.08))),
            caster_drag_scale=float(rng.uniform(0.75, 1.35)),
            imu_noise_sd=(
                float(rng.uniform(0.01, 0.06)),
                float(rng.uniform(0.001, 0.006)),
                float(rng.uniform(0.006, 0.025)),
            ),
            encoder_quant_deg=1.0,
            control_delay_s=float(rng.uniform(0.0, 0.040)),
        )

    def sample_release(self, split: str, index: int, *, scale: float = 1.0) -> ReleaseConfig:
        if split not in SPLIT_OFFSETS:
            raise ValueError(f"Unknown split {split!r}")
        rng = np.random.default_rng(self.base_seed + SPLIT_OFFSETS[split] + 50_000 + int(index))
        return sample_release_config(rng, scale=scale)
