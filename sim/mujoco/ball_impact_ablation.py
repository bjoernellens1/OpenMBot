"""Matched B0-B3 observation-configuration ablation for impact-aware ball balancing (Refs #151, #127).

Compares four observation pipelines on the coupled elastic inflatable ball
(``ElasticTrial`` + ``BodyFixedSurface`` + ``VirtualHandRelease`` + disjoint
``BallInstanceSampler`` train/held-out splits) under strict ``±0.23`` stock
motor duty cap and verified zero post-release external assistance
(``xfrc_applied == 0.0``):

* **B0 (``imu_encoders_only``):** Existing 11 onboard IMU + quantized wheel
  encoder + previous-command features (identical baseline to ``ball_distill.py``).
* **B1 (``plus_raw_acoustic``):** ``B0`` + 6 compact streaming acoustic
  band-energy / transient features synthesized strictly from onboard kinematics
  via ``MeasurementConditionedSensorModel`` (zero privileged contact ground truth).
* **B2 (``plus_h0_inferred_contact``):** ``B0`` + 6 compact estimated
  virtual-tactile contact features inferred strictly from simulated stock sensors
  via the ``H0`` / classical 6D impact estimator (``contact_onset_prob``,
  ``inferred_vertical_impulse``, ``inferred_lateral_impulse``,
  ``inferred_angular_impulse_norm``, ``inferred_left_right_asymmetry``,
  ``contact_confidence``) — strictly NO privileged MuJoCo contact ground truth.
* **B3 (``privileged_contact_gt_upper_bound``):** ``B0`` + 6 privileged MuJoCo
  contact ground-truth features (``left_normal_n``, ``right_normal_n``,
  ``caster_normal_n``, ``both_wheels_loaded``, ``ball_floor_compression_m``,
  ``modal_heave_m``) — explicitly tagged ``privileged_upper_bound_only: True``,
  ``deployable_on_robot: False``.

Simulation compares observation configurations only; physical hardware claims
and ESP32 LX6 runtime profiling require separate disarmed/real-hardware evidence.
"""
from __future__ import annotations

import argparse
from collections import deque
from collections.abc import Sequence
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from openmbot.impact_6d import (
    GRAVITY_M_S2,
    MBot2RigidBody,
    WindowConfig,
    compute_motion_residuals,
    extract_acoustic_features,
)
from openmbot.impact_estimators import (
    SURFACE_REGIONS,
    HybridPhysicsLearnedEstimator,
    buffer_ram_budget_report,
)
from openmbot.impact_sensor_model import (
    ContactForceChannel,
    ContactTrace,
    MeasurementConditionedSensorModel,
)
from openmbot.model import mbot2_spec as spec
from sim.gazebo.impact_6d import generate_benchmark_dataset
from sim.mujoco.ball_balance import SHIELD_DT, WRITE_DT
from sim.mujoco.ball_controls import support_signature
from sim.mujoco.ball_distill import OBS_DIM, OBS_NAMES, extract_onboard_obs11
from sim.mujoco.ball_elastic import ElasticTrial
from sim.mujoco.ball_map_elites import (
    DEFAULT_AXES,
    DUTY_CAP,
    EliteEntry,
    MapElitesArchive,
    compute_descriptors,
)
from sim.mujoco.ball_randomization import BallInstance, BallInstanceSampler
from sim.mujoco.ball_release import (
    ReleaseConfig,
    ReleaseSnapshot,
    TICKS_PER_WRITE,
    VirtualHandRelease,
)


ABLATION_MODES = ("B0", "B1", "B2", "B3")

B0_EXTRA_NAMES: tuple[str, ...] = ()
B1_EXTRA_NAMES: tuple[str, ...] = (
    "ac_rms_impact",
    "ac_transient_snr_db_norm",
    "ac_crest_factor_norm",
    "ac_band_low_ratio",
    "ac_band_mid_ratio",
    "ac_band_high_ratio",
)
B2_EXTRA_NAMES: tuple[str, ...] = (
    "contact_onset_prob",
    "inferred_vertical_impulse",
    "inferred_lateral_impulse",
    "inferred_angular_impulse_norm",
    "inferred_left_right_asymmetry",
    "contact_confidence",
)
B3_EXTRA_NAMES: tuple[str, ...] = (
    "left_normal_n",
    "right_normal_n",
    "caster_normal_n",
    "both_wheels_loaded",
    "ball_floor_compression_m",
    "modal_heave_m",
)

# Feature scaling to bring inputs to O(1) for matched evolutionary search across B0-B3.
B0_SCALE = np.array(
    (6.0, 6.0, 1.0, 1.0, 1.0, 0.25, 0.08, 0.08, 0.01, 4.0, 4.0),
    dtype=np.float32,
)
B1_EXTRA_SCALE = np.array((1.0, 1.0, 1.0, 1.0, 1.0, 1.0), dtype=np.float32)
B2_EXTRA_SCALE = np.array((1.0, 1.0, 1.0, 1.0, 1.0, 1.0), dtype=np.float32)
B3_EXTRA_SCALE = np.array((0.25, 0.25, 0.25, 1.0, 40.0, 40.0), dtype=np.float32)

LEFT_SURFACE_SECTORS = ("left", "front_left", "rear_left")
RIGHT_SURFACE_SECTORS = ("right", "front_right", "rear_right")

# Compact rolling onboard buffer parameters (160 ms at 50 Hz control rate).
ROLLING_WINDOW_STEPS = 8
ACOUSTIC_WINDOWS = WindowConfig(pre_window_ms=100.0, impact_window_ms=40.0, post_window_ms=40.0)


@dataclass(frozen=True)
class AblationModeSpec:
    """Contract and metadata for one B0-B3 observation configuration."""

    mode: str
    label: str
    feature_names: tuple[str, ...]
    feature_scale: tuple[float, ...]
    privileged_upper_bound_only: bool
    deployable_on_robot: bool
    uses_acoustic_model: bool
    uses_h0_estimator: bool

    @property
    def obs_dim(self) -> int:
        return len(self.feature_names)


MODE_SPECS: dict[str, AblationModeSpec] = {
    "B0": AblationModeSpec(
        mode="B0",
        label="imu_encoders_only",
        feature_names=OBS_NAMES,
        feature_scale=tuple(float(v) for v in B0_SCALE),
        privileged_upper_bound_only=False,
        deployable_on_robot=True,
        uses_acoustic_model=False,
        uses_h0_estimator=False,
    ),
    "B1": AblationModeSpec(
        mode="B1",
        label="plus_raw_acoustic",
        feature_names=OBS_NAMES + B1_EXTRA_NAMES,
        feature_scale=tuple(float(v) for v in np.concatenate((B0_SCALE, B1_EXTRA_SCALE))),
        privileged_upper_bound_only=False,
        deployable_on_robot=True,
        uses_acoustic_model=True,
        uses_h0_estimator=False,
    ),
    "B2": AblationModeSpec(
        mode="B2",
        label="plus_h0_inferred_contact",
        feature_names=OBS_NAMES + B2_EXTRA_NAMES,
        feature_scale=tuple(float(v) for v in np.concatenate((B0_SCALE, B2_EXTRA_SCALE))),
        privileged_upper_bound_only=False,
        deployable_on_robot=True,
        uses_acoustic_model=True,
        uses_h0_estimator=True,
    ),
    "B3": AblationModeSpec(
        mode="B3",
        label="privileged_contact_gt_upper_bound",
        feature_names=OBS_NAMES + B3_EXTRA_NAMES,
        feature_scale=tuple(float(v) for v in np.concatenate((B0_SCALE, B3_EXTRA_SCALE))),
        privileged_upper_bound_only=True,
        deployable_on_robot=False,
        uses_acoustic_model=False,
        uses_h0_estimator=False,
    ),
}


# ------------------------------------------------------------------ Shared cached H0 + sensor model


_SHARED_CACHE: dict[str, object] = {}


def get_shared_sensor_model() -> MeasurementConditionedSensorModel:
    """Return a cached measurement-conditioned IMU + acoustic sensor model."""
    cached = _SHARED_CACHE.get("sensor_model")
    if cached is None:
        cached = MeasurementConditionedSensorModel.from_evidence()
        _SHARED_CACHE["sensor_model"] = cached
    return cached  # type: ignore[return-value]


def get_shared_h0_estimator() -> HybridPhysicsLearnedEstimator:
    """Return a cached H0 hybrid physics+learned impact estimator fitted on synthetic stock sensors."""
    cached = _SHARED_CACHE.get("h0_estimator")
    if cached is None:
        train_ds = generate_benchmark_dataset(
            trials_per_kind=2, seed=127, noise_profile="realistic_200hz"
        )
        est = HybridPhysicsLearnedEstimator(windows=ACOUSTIC_WINDOWS)
        est.fit(train_ds, epochs=140, lr=0.08)
        _SHARED_CACHE["h0_estimator"] = est
        cached = est
    return cached  # type: ignore[return-value]


# ------------------------------------------------------------------ Onboard-only snapshot & extractor


@dataclass(frozen=True)
class _OnboardSensorSnapshot:
    """Strictly onboard stock-sensor sample (IMU + quantized encoders + previous command).

    Carries ZERO reference to ``ElasticTrial``, ``MjData``, ``data.contact``,
    ``mj_contactForce``, or ``mode_qpos`` so downstream B1/B2 pipelines cannot
    leak privileged simulator ground truth.
    """

    t_s: float
    obs11: np.ndarray
    accel_imu_body_mps2: np.ndarray
    gyro_body_rad_s: np.ndarray
    up_body: np.ndarray
    cmd_v_m_s: float
    cmd_w_rad_s: float
    wheel_v_m_s: float
    wheel_w_rad_s: float


def _quat_world_to_body(w: float, x: float, y: float, z: float, vec_world: np.ndarray) -> np.ndarray:
    """Rotate a world-frame 3-vector into chassis body frame using quaternion (w, x, y, z)."""
    # R transforms body -> world; R^T transforms world -> body.
    r00 = 1.0 - 2.0 * (y * y + z * z)
    r01 = 2.0 * (x * y - w * z)
    r02 = 2.0 * (x * z + w * y)
    r10 = 2.0 * (x * y + w * z)
    r11 = 1.0 - 2.0 * (x * x + z * z)
    r12 = 2.0 * (y * z - w * x)
    r20 = 2.0 * (x * z - w * y)
    r21 = 2.0 * (y * z + w * x)
    r22 = 1.0 - 2.0 * (x * x + y * y)
    vx, vy, vz = float(vec_world[0]), float(vec_world[1]), float(vec_world[2])
    return np.array(
        (
            r00 * vx + r10 * vy + r20 * vz,
            r01 * vx + r11 * vy + r21 * vz,
            r02 * vx + r12 * vy + r22 * vz,
        ),
        dtype=np.float64,
    )


class BallImpactObsExtractor:
    """Cleanly isolated observation extractor for modes B0, B1, B2, and B3.

    Enforces a strict runtime/contract boundary:
    * ``B0``, ``B1``, ``B2`` have ``privileged_access_allowed == False`` and
      NEVER read ``data.contact``, ``mujoco.mj_contactForce``, ``mode_qpos``,
      or sphere world position.
    * ``B3`` is explicitly marked ``privileged_upper_bound_only == True`` and
      ``deployable_on_robot == False``.
    """

    def __init__(
        self,
        mode: str = "B0",
        *,
        sensor_model: MeasurementConditionedSensorModel | None = None,
        h0_estimator: HybridPhysicsLearnedEstimator | None = None,
        window_steps: int = ROLLING_WINDOW_STEPS,
    ):
        if mode not in MODE_SPECS:
            raise ValueError(f"Unknown mode {mode!r}; expected one of {ABLATION_MODES}")
        self.mode = mode
        self.spec = MODE_SPECS[mode]
        self.label = self.spec.label
        self.feature_names = self.spec.feature_names
        self.feature_scale = np.asarray(self.spec.feature_scale, dtype=np.float32)
        self.obs_dim = self.spec.obs_dim
        self.privileged_upper_bound_only = self.spec.privileged_upper_bound_only
        self.deployable_on_robot = self.spec.deployable_on_robot
        self.privileged_access_allowed = (mode == "B3")
        self.window_steps = max(4, int(window_steps))

        self.body = MBot2RigidBody.stock()
        self._sensor_model = (
            (sensor_model if sensor_model is not None else get_shared_sensor_model())
            if self.spec.uses_acoustic_model
            else None
        )
        self._conditioned_ir = (
            self._sensor_model.build_conditioned_ir((0.0, 0.0, -0.020), material="plastic")
            if self._sensor_model is not None
            else None
        )
        self._h0_estimator = (
            (h0_estimator if h0_estimator is not None else get_shared_h0_estimator())
            if self.spec.uses_h0_estimator
            else None
        )
        self._force_buf = np.zeros(6, dtype=np.float64)
        self._normal_loads = np.zeros(3, dtype=np.float64)
        self.reset()

    def reset(self, initial_encoder_deg: np.ndarray | None = None, *, seed: int = 0):
        self._last_enc_deg = (
            np.zeros(2, dtype=np.float64)
            if initial_encoder_deg is None
            else np.asarray(initial_encoder_deg, dtype=np.float64).copy()
        )
        self._last_wheel_mean = 0.0
        self._last_gyro = np.zeros(3, dtype=np.float64)
        self._step_idx = 0
        self._history: deque[_OnboardSensorSnapshot] = deque(maxlen=self.window_steps)
        self._acoustic_rng = np.random.default_rng(int(seed) + 4242)

    def _read_onboard_snapshot(
        self,
        trial: ElasticTrial,
        *,
        prev_common: float,
        prev_diff: float,
        t_s: float | None,
        rng: np.random.Generator | None,
        imu_noise_sd: tuple[float, float, float],
    ) -> _OnboardSensorSnapshot:
        """Read ONLY onboard IMU, quantized wheel encoders, and previous commands."""
        # Identical B0 11-D onboard baseline as sim/mujoco/ball_distill.py.
        obs11, enc, w_mean = extract_onboard_obs11(
            trial,
            self._last_enc_deg,
            self._last_wheel_mean,
            prev_common,
            prev_diff,
            rng=rng,
            imu_noise_sd=imu_noise_sd,
        )
        self._last_enc_deg = enc
        self._last_wheel_mean = w_mean

        step_time = float(self._step_idx * WRITE_DT) if t_s is None else float(t_s)
        self._step_idx += 1

        if not self.spec.uses_acoustic_model and not self.spec.uses_h0_estimator:
            return _OnboardSensorSnapshot(
                t_s=step_time,
                obs11=obs11,
                accel_imu_body_mps2=np.zeros(3, dtype=np.float64),
                gyro_body_rad_s=np.zeros(3, dtype=np.float64),
                up_body=np.array((0.0, 0.0, 1.0), dtype=np.float64),
                cmd_v_m_s=0.0,
                cmd_w_rad_s=0.0,
                wheel_v_m_s=0.0,
                wheel_w_rad_s=0.0,
            )

        # Construct full 3-axis onboard IMU specific force strictly from chassis freejoint
        # attitude, gyro, and linear acceleration (never touches data.contact / mode_qpos).
        data = trial.data
        w, x, y, z = (float(v) for v in data.qpos[trial.base_qpos + 3 : trial.base_qpos + 7])
        up_body = np.array(
            (2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)),
            dtype=np.float64,
        )
        up_norm = float(np.linalg.norm(up_body))
        if up_norm > 1e-9:
            up_body /= up_norm

        base_dof = int(trial.model.joint("floating_base").dofadr[0])
        a_world = np.asarray(data.qacc[base_dof : base_dof + 3], dtype=np.float64)
        a_body = _quat_world_to_body(w, x, y, z, a_world)
        gyro_body = np.array((float(obs11[2]), -float(obs11[3]), float(obs11[4])), dtype=np.float64)
        alpha_est = (gyro_body - self._last_gyro) / WRITE_DT
        self._last_gyro = gyro_body.copy()

        d_lever = self.body.imu_lever_arm_vec
        a_imu_body = (
            a_body
            + GRAVITY_M_S2 * up_body
            + np.cross(alpha_est, d_lever)
            + np.cross(gyro_body, np.cross(gyro_body, d_lever))
        )
        if any(imu_noise_sd):
            a_imu_body = a_imu_body + self._acoustic_rng.normal(0.0, imu_noise_sd[2], size=3)

        wheel_v_m_s = float(obs11[6]) * spec.WHEEL_RADIUS_M
        wheel_w_rad_s = (float(obs11[7]) * spec.WHEEL_RADIUS_M) / spec.HALF_TRACK_M
        cmd_v_m_s = float(prev_common) * 0.45
        cmd_w_rad_s = float(prev_diff) * 4.0

        return _OnboardSensorSnapshot(
            t_s=step_time,
            obs11=obs11,
            accel_imu_body_mps2=a_imu_body,
            gyro_body_rad_s=gyro_body,
            up_body=up_body,
            cmd_v_m_s=cmd_v_m_s,
            cmd_w_rad_s=cmd_w_rad_s,
            wheel_v_m_s=wheel_v_m_s,
            wheel_w_rad_s=wheel_w_rad_s,
        )

    def _window_arrays(self) -> dict[str, np.ndarray]:
        """Build strictly increasing rolling window arrays (>= 3 samples) from onboard buffer."""
        snaps = list(self._history)
        while len(snaps) < 3:
            first = snaps[0]
            snaps.insert(
                0,
                _OnboardSensorSnapshot(
                    t_s=first.t_s - WRITE_DT,
                    obs11=first.obs11,
                    accel_imu_body_mps2=first.accel_imu_body_mps2,
                    gyro_body_rad_s=first.gyro_body_rad_s,
                    up_body=first.up_body,
                    cmd_v_m_s=first.cmd_v_m_s,
                    cmd_w_rad_s=first.cmd_w_rad_s,
                    wheel_v_m_s=first.wheel_v_m_s,
                    wheel_w_rad_s=first.wheel_w_rad_s,
                ),
            )

        t_s = np.array([s.t_s for s in snaps], dtype=np.float64)
        # Guarantee strictly increasing timestamps even if caller omitted t_s.
        for i in range(1, len(t_s)):
            if t_s[i] <= t_s[i - 1]:
                t_s[i] = t_s[i - 1] + WRITE_DT
        return {
            "t_s": t_s,
            "accel_imu": np.vstack([s.accel_imu_body_mps2 for s in snaps]),
            "gyro": np.vstack([s.gyro_body_rad_s for s in snaps]),
            "up": np.vstack([s.up_body for s in snaps]),
            "cmd_v_m_s": np.array([s.cmd_v_m_s for s in snaps], dtype=np.float64),
            "cmd_w_rad_s": np.array([s.cmd_w_rad_s for s in snaps], dtype=np.float64),
            "wheel_v_m_s": np.array([s.wheel_v_m_s for s in snaps], dtype=np.float64),
            "wheel_w_rad_s": np.array([s.wheel_w_rad_s for s in snaps], dtype=np.float64),
        }

    def _synthesize_onboard_acoustic(
        self, win: dict[str, np.ndarray]
    ) -> tuple[np.ndarray, np.ndarray]:
        """Synthesize streaming acoustic waveform + 6 features strictly from onboard kinematics.

        Uses ``MeasurementConditionedSensorModel.synthesize_offline_audio`` driven
        purely by onboard Newton-Euler motion-residual force ``m * a_residual``
        (zero MuJoCo contact ground truth).
        """
        assert self._sensor_model is not None and self._conditioned_ir is not None
        res = compute_motion_residuals(
            win["t_s"],
            win["accel_imu"],
            win["gyro"],
            win["cmd_v_m_s"],
            win["cmd_w_rad_s"],
            win["wheel_v_m_s"],
            win["wheel_w_rad_s"],
            up=win["up"],
            body=self.body,
            use_lever_arm=True,
        )
        # Onboard-inferred structural shock excitation (m * a_residual), strictly NO data.contact!
        f_onboard = self.body.mass_kg * res["a_residual"]
        trace = ContactTrace(
            t_s=win["t_s"],
            a_com_body_m_s2=res["wrench"]["a_com_dyn_m_s2"],
            omega_body_rad_s=win["gyro"],
            alpha_body_rad_s2=res["wrench"]["alpha_rad_s2"],
            up_body=win["up"],
            cmd_v_m_s=win["cmd_v_m_s"],
            cmd_w_rad_s=win["cmd_w_rad_s"],
            wheel_v_m_s=win["wheel_v_m_s"],
            wheel_w_rad_s=win["wheel_w_rad_s"],
            contacts=(
                ContactForceChannel(
                    contact_point_body_m=(0.0, 0.0, -0.020),
                    contact_normal_body=(0.0, 0.0, 1.0),
                    force_body_n=f_onboard,
                    material="plastic",
                    body_name="onboard_chassis",
                ),
            ),
            source_engine="onboard_kinematic_proxy",
        )
        audio = self._sensor_model.synthesize_offline_audio(
            trace,
            rng=self._acoustic_rng,
            measured_irs={"onboard_chassis": self._conditioned_ir},
        )
        fs = float(self._sensor_model.acoustic.target_rate_hz)
        t0 = float(win["t_s"][0])
        onset_s = max(t0 + WRITE_DT, float(win["t_s"][-1]) - 0.025)
        acf = extract_acoustic_features(
            audio, fs, onset_s, t0_s=t0, windows=ACOUSTIC_WINDOWS
        )
        extra_b1 = np.array(
            (
                float(np.clip(acf.rms_impact * 10.0, 0.0, 5.0)),
                float(np.clip(acf.snr_db / 20.0, -2.0, 3.0)),
                float(np.clip((acf.crest_factor - 1.0) / 5.0, 0.0, 3.0)),
                float(np.clip(acf.band_low_ratio, 0.0, 1.0)),
                float(np.clip(acf.band_mid_ratio, 0.0, 1.0)),
                float(np.clip(acf.band_high_ratio, 0.0, 1.0)),
            ),
            dtype=np.float32,
        )
        return audio, extra_b1

    def _extract_b2_h0_features(
        self, win: dict[str, np.ndarray], audio: np.ndarray
    ) -> np.ndarray:
        """Infer 6 virtual-tactile contact features strictly from stock sensors via H0."""
        assert self._h0_estimator is not None and self._sensor_model is not None
        trial_dict = {
            "t_s": win["t_s"],
            "accel_imu": win["accel_imu"],
            "gyro": win["gyro"],
            "up": win["up"],
            "cmd_v_m_s": win["cmd_v_m_s"],
            "cmd_w_rad_s": win["cmd_w_rad_s"],
            "wheel_v_m_s": win["wheel_v_m_s"],
            "wheel_w_rad_s": win["wheel_w_rad_s"],
            "audio": audio,
            "audio_rate_hz": float(self._sensor_model.acoustic.target_rate_hz),
        }
        pred = self._h0_estimator.predict(trial_dict)
        hyp_p = pred["hypothesis_probabilities"]
        reg_p = pred["region_probabilities"]
        imp6 = np.asarray(pred["impulse_6d"], dtype=np.float64)

        contact_onset_prob = float(
            np.clip(
                hyp_p.get("stationary_obstacle", 0.0)
                + hyp_p.get("moving_external_object", 0.0)
                + hyp_p.get("sustained_external_push", 0.0),
                0.0,
                1.0,
            )
        )
        inferred_vertical_impulse = float(np.clip(imp6[2] * 5.0, -5.0, 5.0))
        inferred_lateral_impulse = float(np.clip(imp6[1] * 5.0, -5.0, 5.0))
        inferred_angular_impulse_norm = float(np.clip(np.linalg.norm(imp6[3:6]) * 50.0, 0.0, 5.0))

        p_left = sum(float(reg_p.get(s, 0.0)) for s in LEFT_SURFACE_SECTORS)
        p_right = sum(float(reg_p.get(s, 0.0)) for s in RIGHT_SURFACE_SECTORS)
        roll_imp_asym = math.tanh(float(imp6[3]) / 0.005)
        inferred_lr_asymmetry = float(np.clip(0.5 * (p_left - p_right) + 0.5 * roll_imp_asym, -1.0, 1.0))

        probs_arr = np.array([max(float(reg_p.get(r, 0.0)), 1e-12) for r in SURFACE_REGIONS], dtype=np.float64)
        probs_arr /= float(np.sum(probs_arr))
        entropy = float(-np.sum(probs_arr * np.log(probs_arr)))
        max_ent = math.log(max(len(SURFACE_REGIONS), 2))
        surf_conf = float(np.clip(1.0 - entropy / max_ent, 0.0, 1.0))
        hyp_conf = float(np.clip(max(hyp_p.values()) if hyp_p else 0.0, 0.0, 1.0))
        contact_confidence = float(np.clip(0.5 * surf_conf + 0.5 * hyp_conf, 0.0, 1.0))

        return np.array(
            (
                contact_onset_prob,
                inferred_vertical_impulse,
                inferred_lateral_impulse,
                inferred_angular_impulse_norm,
                inferred_lr_asymmetry,
                contact_confidence,
            ),
            dtype=np.float32,
        )

    def _extract_b3_privileged(self, trial: ElasticTrial) -> np.ndarray:
        """Privileged MuJoCo contact & modal ground truth (simulation upper bound ONLY)."""
        if not self.privileged_access_allowed:
            raise RuntimeError(
                f"Privileged MuJoCo contact extraction forbidden for non-privileged mode {self.mode!r}"
            )
        sig = support_signature(trial, self._force_buf, normal_loads=self._normal_loads)
        left_n = float(self._normal_loads[0])
        right_n = float(self._normal_loads[1])
        caster_n = float(self._normal_loads[2])
        both_loaded = 1.0 if (sig >= 0 and (sig & 3) == 3) else 0.0
        ball_floor_comp_m = float(max(0.0, trial.ball.radius - float(trial.data.xpos[trial.sphere][2])))
        modal_heave_m = float(trial.data.qpos[trial.mode_qpos[0]])
        return np.array(
            (left_n, right_n, caster_n, both_loaded, ball_floor_comp_m, modal_heave_m),
            dtype=np.float32,
        )

    def extract(
        self,
        trial: ElasticTrial,
        *,
        prev_common: float = 0.0,
        prev_diff: float = 0.0,
        t_s: float | None = None,
        rng: np.random.Generator | None = None,
        imu_noise_sd: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> np.ndarray:
        """Extract one observation vector for the configured B0/B1/B2/B3 mode."""
        snap = self._read_onboard_snapshot(
            trial,
            prev_common=prev_common,
            prev_diff=prev_diff,
            t_s=t_s,
            rng=rng,
            imu_noise_sd=imu_noise_sd,
        )
        if self.mode == "B0":
            out = snap.obs11.astype(np.float32, copy=True)
        elif self.mode == "B1":
            self._history.append(snap)
            win = self._window_arrays()
            _, extra_b1 = self._synthesize_onboard_acoustic(win)
            out = np.concatenate((snap.obs11, extra_b1)).astype(np.float32)
        elif self.mode == "B2":
            self._history.append(snap)
            win = self._window_arrays()
            audio, _ = self._synthesize_onboard_acoustic(win)
            extra_b2 = self._extract_b2_h0_features(win, audio)
            out = np.concatenate((snap.obs11, extra_b2)).astype(np.float32)
        elif self.mode == "B3":
            extra_b3 = self._extract_b3_privileged(trial)
            out = np.concatenate((snap.obs11, extra_b3)).astype(np.float32)
        else:  # pragma: no cover
            raise ValueError(f"Unsupported mode {self.mode!r}")

        if out.shape != (self.obs_dim,) or not np.all(np.isfinite(out)):
            raise AssertionError(
                f"Non-finite or malformed observation for mode {self.mode}: shape={out.shape}"
            )
        return out


# ------------------------------------------------------------------ Matched compact FP32 policy


class CompactResidualPolicy:
    """Compact FP32 linear-skip + tanh-MLP controller with strict ±0.23 stock duty cap."""

    def __init__(
        self,
        obs_dim: int,
        feature_scale: np.ndarray,
        *,
        hidden_dim: int = 8,
        duty_cap: float = DUTY_CAP,
        params: np.ndarray | None = None,
        seed: int = 151,
    ):
        self.obs_dim = int(obs_dim)
        self.hidden_dim = int(hidden_dim)
        self.duty_cap = float(duty_cap)
        self.feature_scale = np.asarray(feature_scale, dtype=np.float32).reshape(self.obs_dim)

        self.w_lin_size = 2 * self.obs_dim
        self.b_out_size = 2
        self.w1_size = self.hidden_dim * self.obs_dim
        self.b1_size = self.hidden_dim
        self.w2_size = 2 * self.hidden_dim
        self.n_params = (
            self.w_lin_size + self.b_out_size + self.w1_size + self.b1_size + self.w2_size
        )

        if params is not None:
            vec = np.asarray(params, dtype=np.float32).ravel()
            if vec.size != self.n_params:
                raise ValueError(f"Expected {self.n_params} params, got {vec.size}")
            self.params = vec.copy()
        else:
            rng = np.random.default_rng(seed)
            self.params = np.zeros(self.n_params, dtype=np.float32)
            if self.hidden_dim > 0:
                s1 = float(1.0 / math.sqrt(max(self.obs_dim, 1)))
                i0 = self.w_lin_size + self.b_out_size
                self.params[i0 : i0 + self.w1_size] = rng.normal(
                    0.0, s1, size=self.w1_size
                ).astype(np.float32)

    @property
    def param_bytes(self) -> int:
        return int(self.n_params * 4)

    def working_ram_bytes_est(self, mode: str) -> int:
        """Estimate compact FP32 working RAM in bytes (policy scratch + streaming buffers)."""
        # Policy scratch: scaled input + hidden activations + 2 outputs + state scalars.
        policy_scratch = (self.obs_dim + self.hidden_dim + 8) * 4
        if mode == "B0":
            return int(policy_scratch)
        if mode in ("B1", "B2"):
            stream_buf = int(buffer_ram_budget_report(window_ms=160.0)["streaming_total_bytes"])
            # H0 adds a small 13-float physics vector + 9-float region posterior scratch (~256 B).
            h0_scratch = 256 if mode == "B2" else 0
            return int(policy_scratch + stream_buf + h0_scratch)
        # B3 is not deployable on robot; report minimal scratch for uniform schema.
        return int(policy_scratch)

    def _unpack(self):
        idx = 0
        w_lin = self.params[idx : idx + self.w_lin_size].reshape(2, self.obs_dim)
        idx += self.w_lin_size
        b_out = self.params[idx : idx + self.b_out_size]
        idx += self.b_out_size
        if self.hidden_dim > 0:
            w1 = self.params[idx : idx + self.w1_size].reshape(self.hidden_dim, self.obs_dim)
            idx += self.w1_size
            b1 = self.params[idx : idx + self.b1_size]
            idx += self.b1_size
            w2 = self.params[idx : idx + self.w2_size].reshape(2, self.hidden_dim)
        else:
            w1 = b1 = w2 = None
        return w_lin, b_out, w1, b1, w2

    def act(self, obs: np.ndarray) -> tuple[np.ndarray, float, float]:
        x = np.clip(np.asarray(obs, dtype=np.float32) * self.feature_scale, -10.0, 10.0)
        w_lin, b_out, w1, b1, w2 = self._unpack()
        cd = w_lin @ x + b_out
        if self.hidden_dim > 0:
            h = np.tanh(w1 @ x + b1)
            cd = cd + w2 @ h
        common = float(np.clip(float(cd[0]), -self.duty_cap, self.duty_cap))
        diff = float(np.clip(float(cd[1]), -self.duty_cap, self.duty_cap))
        lr = np.clip(
            np.array((common - diff, common + diff), dtype=np.float64),
            -self.duty_cap,
            self.duty_cap,
        )
        return lr, common, diff


def matched_seed_policies(
    mode: str, *, hidden_dim: int = 8, seed: int = 151
) -> list[tuple[str, np.ndarray]]:
    """Build identical baseline seed policies across B0-B3 on the shared 11 B0 features.

    Extra feature columns (indices 11..16) and residual MLP output weights ``w2``
    start at zero so every mode starts from the exact same initial performance at
    generation 0 before evolutionary optimization exploits mode-specific features.
    """
    spec_m = MODE_SPECS[mode]
    obs_dim = spec_m.obs_dim
    scale = np.asarray(spec_m.feature_scale, dtype=np.float32)

    def _pack(w_b0: np.ndarray, seed_offset: int) -> np.ndarray:
        pol = CompactResidualPolicy(obs_dim, scale, hidden_dim=hidden_dim, seed=seed + seed_offset)
        w_lin = np.zeros((2, obs_dim), dtype=np.float32)
        w_lin[:, :OBS_DIM] = w_b0.astype(np.float32)
        pol.params[: pol.w_lin_size] = w_lin.ravel()
        return pol.params.copy()

    # 1. Classical stabilizing PD seed on B0 features:
    # OBS_NAMES indices: 0=roll, 1=pitch, 2=roll_rate, 3=pitch_rate, 4=yaw_rate,
    # 5=az, 6=wheel_mean, 7=wheel_diff, 8=wheel_accel, 9=prev_common, 10=prev_diff.
    w_pd = np.zeros((2, OBS_DIM), dtype=np.float32)
    w_pd[0, 1] = -0.55   # pitch -> common
    w_pd[0, 3] = -0.18   # pitch_rate -> common
    w_pd[0, 6] = -0.06   # wheel_mean -> common
    w_pd[1, 0] = 0.50    # roll -> diff
    w_pd[1, 2] = 0.15    # roll_rate -> diff
    w_pd[1, 4] = -0.05   # yaw_rate -> diff

    # 2. Active vertical-bounce damping seed.
    w_damp = w_pd.copy()
    w_damp[0, 5] = -0.12
    w_damp[0, 9] = -0.04

    # 3. Phase-synchronized traction / pumping seed.
    w_pump = w_pd.copy()
    w_pump[0, 5] = 0.14
    w_pump[0, 9] = 0.08

    return [
        ("classical_pd", _pack(w_pd, 11)),
        ("active_damping", _pack(w_damp, 23)),
        ("phase_pump", _pack(w_pump, 37)),
    ]


# ------------------------------------------------------------------ Matched closed-loop evaluator


@dataclass(frozen=True)
class CachedScenario:
    """Precomputed BallInstance + ReleaseConfig + exact post-release ReleaseSnapshot."""

    index: int
    instance: BallInstance
    release_cfg: ReleaseConfig
    snapshot: ReleaseSnapshot


def _build_cached_scenarios(
    sampler: BallInstanceSampler,
    *,
    split_instances: str,
    split_releases: str,
    count: int,
    dt: float,
    release_scale: float,
) -> list[CachedScenario]:
    scenarios: list[CachedScenario] = []
    for idx in range(count):
        inst = sampler.sample(split_instances, idx)
        rel = sampler.sample_release(split_releases, idx, scale=release_scale)
        with inst.make_trial(dt=dt) as trial:
            snap = VirtualHandRelease(trial, rel).execute()
        scenarios.append(CachedScenario(idx, inst, rel, snap))
    return scenarios


def _attitude_deg(qpos: np.ndarray, base_qpos: int) -> tuple[float, float]:
    w, x, y, z = (float(v) for v in qpos[base_qpos + 3 : base_qpos + 7])
    up_x = 2.0 * (x * z - w * y)
    up_y = 2.0 * (y * z + w * x)
    up_z = 1.0 - 2.0 * (x * x + y * y)
    roll = math.degrees(math.atan2(up_y, up_z))
    pitch = math.degrees(math.atan2(up_x, math.hypot(up_y, up_z)))
    return roll, pitch


def evaluate_mode_on_scenario(
    mode: str,
    params: np.ndarray,
    scenario: CachedScenario,
    *,
    hidden_dim: int = 8,
    duration_s: float = 1.0,
    dt: float = 0.001,
    sensor_model: MeasurementConditionedSensorModel | None = None,
    h0_estimator: HybridPhysicsLearnedEstimator | None = None,
) -> dict:
    """Evaluate one policy+mode on a cached ElasticTrial + BodyFixedSurface + ReleaseSnapshot."""
    spec_m = MODE_SPECS[mode]
    policy = CompactResidualPolicy(
        spec_m.obs_dim,
        np.asarray(spec_m.feature_scale, dtype=np.float32),
        hidden_dim=hidden_dim,
        duty_cap=DUTY_CAP,
        params=params,
    )
    extractor = BallImpactObsExtractor(
        mode=mode,
        sensor_model=sensor_model,
        h0_estimator=h0_estimator,
    )
    inst = scenario.instance
    rel = scenario.release_cfg
    snap = scenario.snapshot
    imu_rng = np.random.default_rng(inst.seed + 777 + scenario.index)

    with inst.make_trial(dt=dt) as trial:
        model, data = trial.model, trial.data
        mujoco.mj_resetData(model, data)
        data.qpos[:] = snap.qpos
        data.qvel[:] = snap.qvel
        data.xfrc_applied[:] = 0.0
        data.ctrl[:] = 0.0
        trial.drive.reset(data.qpos[trial.wheel_angles])
        mujoco.mj_forward(model, data)

        init_enc = np.rint(np.rad2deg(data.qpos[trial.wheel_angles]))
        extractor.reset(init_enc, seed=inst.seed + 1313 + scenario.index)

        start_ball_xy = data.xpos[trial.sphere][:2].copy()
        force_buf = np.zeros(6, dtype=np.float64)
        n_ticks = max(1, round(duration_s / SHIELD_DT))
        delay_s = rel.controller_delay_s + inst.control_delay_s
        base_dof = int(model.joint("floating_base").dofadr[0])

        az_log, cmd_log, wr_log, contact_log, yaw_log = [], [], [], [], []
        command = np.zeros(2, dtype=np.float64)
        prev_common, prev_diff = 0.0, 0.0
        supported_ticks = 0
        lost = False
        max_abs_roll = 0.0
        max_abs_pitch = 0.0
        max_abs_duty = 0.0
        zero_assist_verified = True

        for tick in range(n_ticks):
            t = tick * SHIELD_DT
            if tick % TICKS_PER_WRITE == 0:
                if t < delay_s - 1e-9:
                    command = np.zeros(2, dtype=np.float64)
                    prev_common, prev_diff = 0.0, 0.0
                else:
                    obs = extractor.extract(
                        trial,
                        prev_common=prev_common,
                        prev_diff=prev_diff,
                        t_s=t,
                        rng=imu_rng,
                        imu_noise_sd=inst.imu_noise_sd,
                    )
                    command, prev_common, prev_diff = policy.act(obs)

                if float(np.max(np.abs(command))) > DUTY_CAP + 1e-9:
                    raise AssertionError(f"Stock duty cap 0.23 violated: {command}")
                command = np.clip(command, -DUTY_CAP, DUTY_CAP)
                max_abs_duty = max(max_abs_duty, float(np.max(np.abs(command))))
                trial.drive.command(command, data.qpos[trial.wheel_angles])

                az_log.append(float(data.qacc[base_dof + 2]))
                cmd_log.append(command.copy())
                wr_log.append(data.qvel[trial.wheel_rates].copy())
                rot = data.xmat[trial.chassis].reshape(3, 3)
                yaw_log.append(math.atan2(rot[1, 0], rot[0, 0]))

            data.ctrl[:] = trial.drive.advance(data.qvel[trial.wheel_rates])
            if not np.all(data.xfrc_applied == 0.0):
                zero_assist_verified = False
                raise AssertionError("Nonzero post-release external assistance detected")

            mujoco.mj_step(model, data, trial.physics_per_tick)
            mujoco.mj_forward(model, data)

            sig = support_signature(trial, force_buf)
            both = sig >= 0 and (sig & 3) == 3
            if tick % TICKS_PER_WRITE == 0:
                contact_log.append(1.0 if both else 0.0)

            roll_deg, pitch_deg = _attitude_deg(data.qpos, trial.base_qpos)
            max_abs_roll = max(max_abs_roll, abs(roll_deg))
            max_abs_pitch = max(max_abs_pitch, abs(pitch_deg))

            if both and not lost:
                supported_ticks += 1
            elif not both:
                lost = True

        disp_m = float(np.linalg.norm(data.xpos[trial.sphere][:2] - start_ball_xy))
        desc = compute_descriptors(
            np.asarray(az_log),
            np.asarray(cmd_log),
            np.asarray(wr_log),
            np.asarray(contact_log),
            np.asarray(yaw_log),
            disp_m,
        )
        hold_s = float(supported_ticks * SHIELD_DT)
        captured = not lost
        fitness = float(hold_s + (1.0 if captured else 0.0) - 0.15 * min(disp_m, 2.0))
        return {
            "instance_id": inst.instance_id,
            "fitness": fitness,
            "hold_s": hold_s,
            "captured": captured,
            "max_abs_roll_deg": float(max_abs_roll),
            "max_abs_pitch_deg": float(max_abs_pitch),
            "ball_displacement_m": disp_m,
            "max_abs_duty_applied": float(max_abs_duty),
            "duty_cap_verified": bool(max_abs_duty <= DUTY_CAP + 1e-9),
            "zero_assistance_verified": zero_assist_verified,
            "descriptors": asdict(desc),
        }


# ------------------------------------------------------------------ Matched B0-B3 ablation runner


def _optimize_mode_map_elites(
    mode: str,
    train_scenarios: list[CachedScenario],
    *,
    seed: int,
    generations: int,
    batch_size: int,
    duration_s: float,
    dt: float,
    hidden_dim: int,
    mutation_sigma: float,
    sensor_model: MeasurementConditionedSensorModel | None,
    h0_estimator: HybridPhysicsLearnedEstimator | None,
) -> tuple[EliteEntry, MapElitesArchive, int]:
    """Run matched-budget MAP-Elites optimization for one observation mode."""
    archive = MapElitesArchive(axes=DEFAULT_AXES)
    rng = np.random.default_rng(seed + 1000)
    eval_count = 0

    def _eval_and_insert(candidates: list[tuple[str, np.ndarray]]):
        nonlocal eval_count
        for origin, params in candidates:
            eval_count += 1
            outcomes = [
                evaluate_mode_on_scenario(
                    mode,
                    params,
                    sc,
                    hidden_dim=hidden_dim,
                    duration_s=duration_s,
                    dt=dt,
                    sensor_model=sensor_model,
                    h0_estimator=h0_estimator,
                )
                for sc in train_scenarios
            ]
            fitness = float(
                0.6 * min(o["fitness"] for o in outcomes)
                + 0.4 * float(np.mean([o["fitness"] for o in outcomes]))
            )
            mean_hold = float(np.mean([o["hold_s"] for o in outcomes]))
            cap_rate = float(np.mean([1.0 if o["captured"] else 0.0 for o in outcomes]))
            keys = outcomes[0]["descriptors"].keys()
            mean_desc = {k: float(np.mean([o["descriptors"][k] for o in outcomes])) for k in keys}
            cell = archive.cell_for(mean_desc)
            archive.try_insert(
                EliteEntry(cell, fitness, mean_hold, cap_rate, params.copy(), mean_desc, origin)
            )

    _eval_and_insert(matched_seed_policies(mode, hidden_dim=hidden_dim, seed=seed))

    for gen in range(generations):
        elites = list(archive.cells.values())
        proposals: list[tuple[str, np.ndarray]] = []
        for b in range(batch_size):
            parent = elites[int(rng.integers(0, len(elites)))]
            child = parent.weights.copy()
            if len(elites) >= 2 and rng.random() < 0.35:
                other = elites[int(rng.integers(0, len(elites)))]
                mask = rng.random(child.shape) < 0.5
                child = np.where(mask, child, other.weights)
            child = child + rng.normal(0.0, mutation_sigma, size=child.shape).astype(np.float32)
            proposals.append((f"gen{gen}_cand{b}", child))
        _eval_and_insert(proposals)

    best = archive.best()
    assert best is not None
    return best, archive, eval_count


@dataclass(frozen=True)
class _SeedScenarioTask:
    """Picklable work item for deterministic per-seed train/held-out scenario caching."""

    seed: int
    train_scenarios: int
    held_out_scenarios: int
    dt: float
    eval_dt: float
    release_scale: float


@dataclass(frozen=True)
class _ModeRunTask:
    """Picklable work item for one independent deterministic (seed, mode) ablation run."""

    mode: str
    train_cache: tuple[CachedScenario, ...]
    held_out_cache: tuple[CachedScenario, ...]
    seed: int
    generations: int
    batch_size: int
    duration_s: float
    dt: float
    eval_dt: float
    hidden_dim: int
    mutation_sigma: float


def _build_seed_scenarios_worker(
    task: _SeedScenarioTask,
) -> tuple[int, tuple[CachedScenario, ...], tuple[CachedScenario, ...]]:
    """Deterministically build cached train and held-out scenarios for one seed."""
    sampler = BallInstanceSampler(base_seed=task.seed)
    train_cache = tuple(
        _build_cached_scenarios(
            sampler,
            split_instances="train",
            split_releases="train",
            count=task.train_scenarios,
            dt=task.dt,
            release_scale=task.release_scale,
        )
    )
    held_out_cache = tuple(
        _build_cached_scenarios(
            sampler,
            split_instances="held_out_instances",
            split_releases="held_out_releases",
            count=task.held_out_scenarios,
            dt=task.eval_dt,
            release_scale=task.release_scale,
        )
    )
    return task.seed, train_cache, held_out_cache


def _run_single_mode_worker(task: _ModeRunTask) -> tuple[int, str, dict]:
    """Run matched MAP-Elites + held-out evaluation for one independent (seed, mode) pair."""
    spec_m = MODE_SPECS[task.mode]
    sensor_model = get_shared_sensor_model() if spec_m.uses_acoustic_model else None
    h0_estimator = get_shared_h0_estimator() if spec_m.uses_h0_estimator else None

    best_elite, archive, eval_budget = _optimize_mode_map_elites(
        task.mode,
        list(task.train_cache),
        seed=task.seed,
        generations=task.generations,
        batch_size=task.batch_size,
        duration_s=task.duration_s,
        dt=task.dt,
        hidden_dim=task.hidden_dim,
        mutation_sigma=task.mutation_sigma,
        sensor_model=sensor_model,
        h0_estimator=h0_estimator,
    )

    held_out_runs = [
        evaluate_mode_on_scenario(
            task.mode,
            best_elite.weights,
            sc,
            hidden_dim=task.hidden_dim,
            duration_s=task.duration_s,
            dt=task.eval_dt,
            sensor_model=sensor_model,
            h0_estimator=h0_estimator,
        )
        for sc in task.held_out_cache
    ]

    policy_meta = CompactResidualPolicy(
        spec_m.obs_dim,
        np.asarray(spec_m.feature_scale, dtype=np.float32),
        hidden_dim=task.hidden_dim,
        duty_cap=DUTY_CAP,
    )
    est_param_bytes = (
        int(h0_estimator.learned_param_bytes)
        if (spec_m.uses_h0_estimator and h0_estimator is not None)
        else 0
    )
    total_param_bytes = int(policy_meta.param_bytes + est_param_bytes)
    ram_bytes_est = policy_meta.working_ram_bytes_est(task.mode)

    holds = [float(r["hold_s"]) for r in held_out_runs]
    caps = [1.0 if r["captured"] else 0.0 for r in held_out_runs]
    rolls = [float(r["max_abs_roll_deg"]) for r in held_out_runs]
    disps = [float(r["ball_displacement_m"]) for r in held_out_runs]
    max_duty = max(float(r["max_abs_duty_applied"]) for r in held_out_runs)

    row = {
        "mode": task.mode,
        "label": spec_m.label,
        "obs_dim": spec_m.obs_dim,
        "feature_names": list(spec_m.feature_names),
        "mean_hold_s": round(float(np.mean(holds)), 4),
        "min_hold_s": round(float(np.min(holds)), 4),
        "capture_rate": round(float(np.mean(caps)), 4),
        "max_abs_roll_deg": round(float(np.mean(rolls)), 4),
        "worst_abs_roll_deg": round(float(np.max(rolls)), 4),
        "ball_displacement_m": round(float(np.mean(disps)), 4),
        "param_bytes": total_param_bytes,
        "policy_param_bytes": int(policy_meta.param_bytes),
        "estimator_param_bytes": est_param_bytes,
        "working_ram_bytes_est": int(ram_bytes_est),
        "privileged_upper_bound_only": bool(spec_m.privileged_upper_bound_only),
        "deployable_on_robot": bool(spec_m.deployable_on_robot),
        "zero_assistance_verified": all(bool(r["zero_assistance_verified"]) for r in held_out_runs),
        "duty_cap_verified": all(bool(r["duty_cap_verified"]) for r in held_out_runs),
        "max_abs_duty_applied": round(max_duty, 6),
        "eval_budget_candidates": int(eval_budget),
        "train_best_fitness": round(float(best_elite.fitness), 4),
        "train_best_origin": str(best_elite.origin),
        "archive_num_elites": len(archive.cells),
        "held_out_runs": [
            {
                "instance_id": r["instance_id"],
                "hold_s": round(float(r["hold_s"]), 4),
                "captured": bool(r["captured"]),
                "max_abs_roll_deg": round(float(r["max_abs_roll_deg"]), 4),
                "ball_displacement_m": round(float(r["ball_displacement_m"]), 4),
                "zero_assistance_verified": bool(r["zero_assistance_verified"]),
                "max_abs_duty_applied": round(float(r["max_abs_duty_applied"]), 6),
            }
            for r in held_out_runs
        ],
    }
    return task.seed, task.mode, row


def _assemble_single_seed_report(
    *,
    seed: int,
    generations: int,
    batch_size: int,
    train_scenarios: int,
    held_out_scenarios: int,
    duration_s: float,
    dt: float,
    eval_dt: float,
    release_scale: float,
    hidden_dim: int,
    mutation_sigma: float,
    modes: tuple[str, ...],
    held_out_cache: Sequence[CachedScenario],
    mode_rows_raw: dict[str, dict],
) -> dict:
    """Assemble the canonical single-seed B0-B3 ablation report from per-mode rows."""
    mode_rows = {mode: dict(mode_rows_raw[mode]) for mode in modes}
    b0_ref = mode_rows.get("B0")
    comparison_table: list[dict] = []
    for mode in modes:
        row = mode_rows[mode]
        if b0_ref is not None:
            row["delta_vs_b0"] = {
                "mean_hold_s": round(float(row["mean_hold_s"] - b0_ref["mean_hold_s"]), 4),
                "min_hold_s": round(float(row["min_hold_s"] - b0_ref["min_hold_s"]), 4),
                "capture_rate": round(float(row["capture_rate"] - b0_ref["capture_rate"]), 4),
                "max_abs_roll_deg": round(
                    float(row["max_abs_roll_deg"] - b0_ref["max_abs_roll_deg"]), 4
                ),
                "ball_displacement_m": round(
                    float(row["ball_displacement_m"] - b0_ref["ball_displacement_m"]), 4
                ),
                "param_bytes": int(row["param_bytes"] - b0_ref["param_bytes"]),
                "working_ram_bytes_est": int(
                    row["working_ram_bytes_est"] - b0_ref["working_ram_bytes_est"]
                ),
            }
        else:
            row["delta_vs_b0"] = None
        comparison_table.append(row)

    return {
        "schema_version": "openmbot.ball_impact_b0_b3_ablation.v1",
        "config": {
            "seed": int(seed),
            "generations": int(generations),
            "batch_size": int(batch_size),
            "train_scenarios": int(train_scenarios),
            "held_out_scenarios": int(held_out_scenarios),
            "duration_s": float(duration_s),
            "dt_s": float(dt),
            "eval_dt_s": float(eval_dt),
            "release_scale": float(release_scale),
            "hidden_dim": int(hidden_dim),
            "mutation_sigma": float(mutation_sigma),
            "duty_cap": float(DUTY_CAP),
            "modes": list(modes),
        },
        "non_leakage_contract": {
            "deployable_modes": [m for m in modes if MODE_SPECS[m].deployable_on_robot],
            "privileged_upper_bound_modes": [
                m for m in modes if MODE_SPECS[m].privileged_upper_bound_only
            ],
            "rule": (
                "Modes B0, B1, and B2 strictly read only onboard IMU, quantized wheel "
                "encoders, previous commands, and MeasurementConditionedSensorModel / H0 "
                "outputs — never data.contact, mj_contactForce, or mode_qpos. Mode B3 is "
                "explicitly tagged privileged_upper_bound_only=True, deployable_on_robot=False."
            ),
        },
        "held_out_instance_ids": [sc.instance.instance_id for sc in held_out_cache],
        "comparison_table": comparison_table,
        "modes": mode_rows,
        "esp32_lx6_measured": False,
    }


def _agg_stats(values: Sequence[float]) -> dict[str, float]:
    """Compute cross-seed summary statistics (mean, population std, min, max)."""
    arr = np.asarray(values, dtype=np.float64)
    return {
        "mean": round(float(np.mean(arr)), 4),
        "std": round(float(np.std(arr, ddof=0)), 4),
        "min": round(float(np.min(arr)), 4),
        "max": round(float(np.max(arr)), 4),
    }


_AGG_METRIC_KEYS: tuple[str, ...] = (
    "mean_hold_s",
    "min_hold_s",
    "capture_rate",
    "max_abs_roll_deg",
    "ball_displacement_m",
)


def run_b0_b3_ablation(
    *,
    seed: int = 151,
    generations: int = 3,
    batch_size: int = 4,
    train_scenarios: int = 2,
    held_out_scenarios: int = 3,
    duration_s: float = 0.8,
    dt: float = 0.001,
    eval_dt: float = 0.001,
    release_scale: float = 0.40,
    hidden_dim: int = 8,
    mutation_sigma: float = 0.06,
    modes: tuple[str, ...] = ABLATION_MODES,
    workers: int = 1,
) -> dict:
    """Run the matched B0-B3 observation ablation at equal budget, seeds, and held-out scenarios.

    When ``workers > 1``, evaluates the independent observation modes in parallel via
    ``ProcessPoolExecutor`` while preserving bit-identical determinism with ``workers=1``.
    """
    for m in modes:
        if m not in MODE_SPECS:
            raise ValueError(f"Unknown mode {m!r}; expected subset of {ABLATION_MODES}")
    workers = int(workers)
    if workers < 1:
        raise ValueError(f"workers must be >= 1, got {workers}")

    _, train_cache, held_out_cache = _build_seed_scenarios_worker(
        _SeedScenarioTask(
            seed=int(seed),
            train_scenarios=int(train_scenarios),
            held_out_scenarios=int(held_out_scenarios),
            dt=float(dt),
            eval_dt=float(eval_dt),
            release_scale=float(release_scale),
        )
    )

    if any(MODE_SPECS[m].uses_acoustic_model for m in modes):
        get_shared_sensor_model()
    if any(MODE_SPECS[m].uses_h0_estimator for m in modes):
        get_shared_h0_estimator()

    tasks = [
        _ModeRunTask(
            mode=mode,
            train_cache=train_cache,
            held_out_cache=held_out_cache,
            seed=int(seed),
            generations=int(generations),
            batch_size=int(batch_size),
            duration_s=float(duration_s),
            dt=float(dt),
            eval_dt=float(eval_dt),
            hidden_dim=int(hidden_dim),
            mutation_sigma=float(mutation_sigma),
        )
        for mode in modes
    ]

    if workers > 1 and len(tasks) > 1:
        with ProcessPoolExecutor(max_workers=min(workers, len(tasks))) as pool:
            results = list(pool.map(_run_single_mode_worker, tasks))
    else:
        results = [_run_single_mode_worker(t) for t in tasks]

    mode_rows = {mode: row for _, mode, row in results}
    return _assemble_single_seed_report(
        seed=seed,
        generations=generations,
        batch_size=batch_size,
        train_scenarios=train_scenarios,
        held_out_scenarios=held_out_scenarios,
        duration_s=duration_s,
        dt=dt,
        eval_dt=eval_dt,
        release_scale=release_scale,
        hidden_dim=hidden_dim,
        mutation_sigma=mutation_sigma,
        modes=modes,
        held_out_cache=held_out_cache,
        mode_rows_raw=mode_rows,
    )


def run_b0_b3_multiseed(
    seeds: Sequence[int] = (151, 2026, 303),
    *,
    generations: int = 3,
    batch_size: int = 4,
    train_scenarios: int = 2,
    held_out_scenarios: int = 3,
    duration_s: float = 0.8,
    dt: float = 0.001,
    eval_dt: float = 0.001,
    release_scale: float = 0.40,
    hidden_dim: int = 8,
    mutation_sigma: float = 0.06,
    modes: tuple[str, ...] = ABLATION_MODES,
    workers: int = 1,
) -> dict:
    """Run matched B0-B3 ablation across multiple seeds with cross-seed summary statistics.

    Parallelizes across independent ``(seed, mode)`` jobs when ``workers > 1`` while
    preserving bit-identical per-seed reports and aggregate summaries with ``workers=1``.
    """
    seed_list = [int(s) for s in seeds]
    if not seed_list:
        raise ValueError("seeds must be non-empty")
    if len(set(seed_list)) != len(seed_list):
        raise ValueError(f"seeds must be unique, got {seed_list}")
    for m in modes:
        if m not in MODE_SPECS:
            raise ValueError(f"Unknown mode {m!r}; expected subset of {ABLATION_MODES}")
    workers = int(workers)
    if workers < 1:
        raise ValueError(f"workers must be >= 1, got {workers}")

    if any(MODE_SPECS[m].uses_acoustic_model for m in modes):
        get_shared_sensor_model()
    if any(MODE_SPECS[m].uses_h0_estimator for m in modes):
        get_shared_h0_estimator()

    seed_tasks = [
        _SeedScenarioTask(
            seed=s,
            train_scenarios=int(train_scenarios),
            held_out_scenarios=int(held_out_scenarios),
            dt=float(dt),
            eval_dt=float(eval_dt),
            release_scale=float(release_scale),
        )
        for s in seed_list
    ]

    def _make_mode_tasks(
        caches: dict[int, tuple[tuple[CachedScenario, ...], tuple[CachedScenario, ...]]],
    ) -> list[_ModeRunTask]:
        return [
            _ModeRunTask(
                mode=mode,
                train_cache=caches[s][0],
                held_out_cache=caches[s][1],
                seed=s,
                generations=int(generations),
                batch_size=int(batch_size),
                duration_s=float(duration_s),
                dt=float(dt),
                eval_dt=float(eval_dt),
                hidden_dim=int(hidden_dim),
                mutation_sigma=float(mutation_sigma),
            )
            for s in seed_list
            for mode in modes
        ]

    total_mode_jobs = len(seed_list) * len(modes)
    if workers > 1 and total_mode_jobs > 1:
        max_w = min(workers, total_mode_jobs)
        with ProcessPoolExecutor(max_workers=max_w) as pool:
            if len(seed_tasks) > 1:
                caches_list = list(pool.map(_build_seed_scenarios_worker, seed_tasks))
            else:
                caches_list = [_build_seed_scenarios_worker(seed_tasks[0])]
            caches_by_seed = {s: (tr, ho) for s, tr, ho in caches_list}
            mode_results = list(pool.map(_run_single_mode_worker, _make_mode_tasks(caches_by_seed)))
    else:
        caches_list = [_build_seed_scenarios_worker(t) for t in seed_tasks]
        caches_by_seed = {s: (tr, ho) for s, tr, ho in caches_list}
        mode_results = [_run_single_mode_worker(t) for t in _make_mode_tasks(caches_by_seed)]

    rows_by_seed: dict[int, dict[str, dict]] = {s: {} for s in seed_list}
    for s, mode, row in mode_results:
        rows_by_seed[s][mode] = row

    per_seed: dict[str, dict] = {}
    for s in seed_list:
        per_seed[str(s)] = _assemble_single_seed_report(
            seed=s,
            generations=generations,
            batch_size=batch_size,
            train_scenarios=train_scenarios,
            held_out_scenarios=held_out_scenarios,
            duration_s=duration_s,
            dt=dt,
            eval_dt=eval_dt,
            release_scale=release_scale,
            hidden_dim=hidden_dim,
            mutation_sigma=mutation_sigma,
            modes=modes,
            held_out_cache=caches_by_seed[s][1],
            mode_rows_raw=rows_by_seed[s],
        )

    summary_table: list[dict] = []
    summary_by_mode: dict[str, dict] = {}
    for mode in modes:
        spec_m = MODE_SPECS[mode]
        mode_seed_rows = [per_seed[str(s)]["modes"][mode] for s in seed_list]
        has_delta = all(r["delta_vs_b0"] is not None for r in mode_seed_rows)
        delta_agg = (
            {
                **{
                    k: _agg_stats([float(r["delta_vs_b0"][k]) for r in mode_seed_rows])
                    for k in _AGG_METRIC_KEYS
                },
                "param_bytes": int(mode_seed_rows[0]["delta_vs_b0"]["param_bytes"]),
                "working_ram_bytes_est": int(
                    mode_seed_rows[0]["delta_vs_b0"]["working_ram_bytes_est"]
                ),
            }
            if has_delta
            else None
        )
        summary_row = {
            "mode": mode,
            "label": spec_m.label,
            "obs_dim": spec_m.obs_dim,
            "num_seeds": len(seed_list),
            **{
                k: _agg_stats([float(r[k]) for r in mode_seed_rows])
                for k in _AGG_METRIC_KEYS
            },
            "delta_vs_b0": delta_agg,
            "param_bytes": int(mode_seed_rows[0]["param_bytes"]),
            "policy_param_bytes": int(mode_seed_rows[0]["policy_param_bytes"]),
            "estimator_param_bytes": int(mode_seed_rows[0]["estimator_param_bytes"]),
            "working_ram_bytes_est": int(mode_seed_rows[0]["working_ram_bytes_est"]),
            "eval_budget_candidates_per_seed": int(mode_seed_rows[0]["eval_budget_candidates"]),
            "privileged_upper_bound_only": bool(spec_m.privileged_upper_bound_only),
            "deployable_on_robot": bool(spec_m.deployable_on_robot),
            "zero_assistance_verified": all(
                bool(r["zero_assistance_verified"]) for r in mode_seed_rows
            ),
            "duty_cap_verified": all(bool(r["duty_cap_verified"]) for r in mode_seed_rows),
            "max_abs_duty_applied": round(
                max(float(r["max_abs_duty_applied"]) for r in mode_seed_rows), 6
            ),
            "esp32_lx6_measured": False,
        }
        summary_table.append(summary_row)
        summary_by_mode[mode] = summary_row

    return {
        "schema_version": "openmbot.ball_impact_b0_b3_ablation_multiseed.v1",
        "seeds": seed_list,
        "num_seeds": len(seed_list),
        "config": {
            "seeds": seed_list,
            "generations": int(generations),
            "batch_size": int(batch_size),
            "train_scenarios": int(train_scenarios),
            "held_out_scenarios": int(held_out_scenarios),
            "duration_s": float(duration_s),
            "dt_s": float(dt),
            "eval_dt_s": float(eval_dt),
            "release_scale": float(release_scale),
            "hidden_dim": int(hidden_dim),
            "mutation_sigma": float(mutation_sigma),
            "duty_cap": float(DUTY_CAP),
            "modes": list(modes),
        },
        "non_leakage_contract": {
            "deployable_modes": [m for m in modes if MODE_SPECS[m].deployable_on_robot],
            "privileged_upper_bound_modes": [
                m for m in modes if MODE_SPECS[m].privileged_upper_bound_only
            ],
            "rule": (
                "Modes B0, B1, and B2 strictly read only onboard IMU, quantized wheel "
                "encoders, previous commands, and MeasurementConditionedSensorModel / H0 "
                "outputs — never data.contact, mj_contactForce, or mode_qpos. Mode B3 is "
                "explicitly tagged privileged_upper_bound_only=True, deployable_on_robot=False."
            ),
        },
        "summary_table": summary_table,
        "summary_by_mode": summary_by_mode,
        "per_seed": per_seed,
        "esp32_lx6_measured": False,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=151)
    parser.add_argument(
        "--seeds",
        type=int,
        nargs="+",
        default=None,
        help="Optional list of seeds for multi-seed aggregation (overrides --seed).",
    )
    parser.add_argument("--generations", type=int, default=3)
    parser.add_argument("--batch-size", type=int, default=4)
    parser.add_argument("--train-scenarios", type=int, default=2)
    parser.add_argument("--held-out-scenarios", type=int, default=3)
    parser.add_argument("--duration-s", type=float, default=0.8)
    parser.add_argument("--dt", type=float, default=0.001)
    parser.add_argument("--eval-dt", type=float, default=0.001)
    parser.add_argument("--release-scale", type=float, default=0.40)
    parser.add_argument("--hidden-dim", type=int, default=8)
    parser.add_argument("--mutation-sigma", type=float, default=0.06)
    parser.add_argument(
        "--workers",
        type=int,
        default=1,
        help="Number of worker processes for deterministic parallel evaluation.",
    )
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    def _compact_rows(rows: Sequence[dict]) -> list[dict]:
        return [
            {
                "mode": r["mode"],
                "label": r["label"],
                "mean_hold_s": r["mean_hold_s"],
                "min_hold_s": r["min_hold_s"],
                "capture_rate": r["capture_rate"],
                "max_abs_roll_deg": r["max_abs_roll_deg"],
                "ball_displacement_m": r["ball_displacement_m"],
                "param_bytes": r["param_bytes"],
                "working_ram_bytes_est": r["working_ram_bytes_est"],
                "privileged_upper_bound_only": r["privileged_upper_bound_only"],
                "deployable_on_robot": r["deployable_on_robot"],
                "delta_vs_b0": r["delta_vs_b0"],
            }
            for r in rows
        ]

    if args.seeds is not None:
        report = run_b0_b3_multiseed(
            seeds=args.seeds,
            generations=args.generations,
            batch_size=args.batch_size,
            train_scenarios=args.train_scenarios,
            held_out_scenarios=args.held_out_scenarios,
            duration_s=args.duration_s,
            dt=args.dt,
            eval_dt=args.eval_dt,
            release_scale=args.release_scale,
            hidden_dim=args.hidden_dim,
            mutation_sigma=args.mutation_sigma,
            workers=args.workers,
        )
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
        print(
            json.dumps(
                {
                    "out": str(args.out),
                    "seeds": report["seeds"],
                    "summary_table": _compact_rows(report["summary_table"]),
                    "esp32_lx6_measured": False,
                },
                indent=2,
            )
        )
        return

    report = run_b0_b3_ablation(
        seed=args.seed,
        generations=args.generations,
        batch_size=args.batch_size,
        train_scenarios=args.train_scenarios,
        held_out_scenarios=args.held_out_scenarios,
        duration_s=args.duration_s,
        dt=args.dt,
        eval_dt=args.eval_dt,
        release_scale=args.release_scale,
        hidden_dim=args.hidden_dim,
        mutation_sigma=args.mutation_sigma,
        workers=args.workers,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(
        json.dumps(
            {"out": str(args.out), "comparison_table": _compact_rows(report["comparison_table"])},
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
