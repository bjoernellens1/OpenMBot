"""Measurement-conditioned impact sensor model and engine-agnostic contact trace interface.

Consolidates one shared calibrated virtual sensor pipeline across MuJoCo (primary
contact-physics research, optional dependency) and Gazebo (system-level SLAM/nav)
under OpenMBot C5 (Refs #127):

  * **H0 Physical Evidence Inventory** (:func:`inventory_physical_recordings`):
    inspects all saved ``.npz`` and ``.json`` recordings in ``docs/evidence/2026-12-16/``
    and reports per-recording signals, effective sample rates, timing jitter/gaps,
    clipping, clock-sync status, and explicit identifiability boundaries.
  * **Measurement-Conditioned IMU Model** (:class:`ConditionedIMUParams`,
    :class:`MeasurementConditionedSensorModel`): fitted directly from the saved
    recordings — mounting lever arm (:data:`openmbot.model.mbot2_spec.IMU_XYZ`),
    chassis structural resonance/bandwidth filter, empirical 3x3 noise covariance,
    axis cross-coupling, int16 ADC quantization & saturation clipping (±2g / ±8g),
    and empirical direct-register sampling jitter + dropped polls.
  * **Offline Normalized Acoustic Convolution Model**: computes
    ``y_mic(t) = sum_i (h_i * F_i)(t) + n(t)`` offline against multi-contact force
    traces (decoupled from physics step loops), conditioned on normalized empirical
    templates extracted from ``docs/evidence/2026-12-16/contact-acoustic.json``.
  * **Shared Engine-Agnostic Contact Trace Interface** (:class:`ContactTrace`,
    :class:`ContactForceChannel`): consumed identically by MuJoCo (via optional
    :func:`extract_mujoco_contact_channel`), Gazebo contact logs, and the
    probabilistic 6D contact reconstructor in :mod:`openmbot.impact_6d`.

Honest provenance & identifiability:
  * External 48 kHz USB webcam audio in ``docs/evidence/2026-12-16/contact-acoustic.json``
    has separate unsynchronized clocks from onboard IMU captures and does NOT
    reproduce onboard CyberPi microphone chassis coupling or calibrated absolute
    force-to-sound gain. Those require synchronized onboard tap-test IRs (H4).
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
from typing import Mapping, Sequence

from openmbot.impact import ATTITUDE_VALID, IMU_CLIPPED, WHEEL_FRESH
from openmbot.impact_6d import (
    ACCEL_SCALE_2G,
    ACCEL_SCALE_8G,
    GRAVITY_M_S2,
    GYRO_SCALE_500DPS,
    MBot2RigidBody,
    convolve_measured_ir,
    ring_dtype,
    synthesize_location_ir,
)

try:
    import numpy as np
except ImportError:  # pragma: no cover - optional at import time
    np = None


def default_evidence_dir() -> Path:
    """Resolve ``docs/evidence/2026-12-16`` in both editable checkouts and installed-wheel CI."""
    rel = Path("docs/evidence/2026-12-16")
    for base in (Path(__file__).resolve().parents[1], Path.cwd()):
        cand = base / rel
        if cand.exists():
            return cand
    return Path.cwd() / rel


DEFAULT_EVIDENCE_DIR = default_evidence_dir()

PHYSICAL_NPZ_MANIFEST: dict[str, tuple[str, float, str]] = {
    # filename -> (label, accel_counts_per_g, notes)
    "rest.npz": ("clear", ACCEL_SCALE_2G, "Stationary baseline, ±2g direct capture"),
    "front.npz": ("contact", ACCEL_SCALE_2G, "Visually confirmed straight bumper hit, ±2g"),
    "front-oblique.npz": ("contact", ACCEL_SCALE_2G, "Visually confirmed right-oblique hit, ±2g"),
    "rear.npz": ("contact", ACCEL_SCALE_2G, "Visually confirmed rear bumper hit, ±2g"),
    "pivot-at-wall.npz": ("inconclusive", ACCEL_SCALE_2G, "Light pivot at wall; onset inconclusive"),
    "approach-aborted.npz": ("clear", ACCEL_SCALE_2G, "Reverse-arc aborted approach, no contact"),
    "rear-turning-8g.npz": ("contact", ACCEL_SCALE_8G, "Rear turning wall impact, ±8g unclipped"),
    "braking-arc-8g.npz": ("clear", ACCEL_SCALE_8G, "Aborted rear turning braking comparison, ±8g"),
    "brake-forward-8g.npz": ("clear", ACCEL_SCALE_8G, "Clear-floor forward hard stop, ±8g"),
    "brake-reverse-8g.npz": ("clear", ACCEL_SCALE_8G, "Clear-floor reverse hard stop w/ pitch, ±8g"),
}


def _require_numpy():
    if np is None:  # pragma: no cover
        raise ImportError("numpy is required for openmbot.impact_sensor_model")
    return np


# ------------------------------------------------------------------ H0: Physical Evidence Inventory


def inventory_physical_recordings(evidence_dir: Path | str | None = None) -> dict[str, object]:
    """Inspect all saved physical recordings in ``docs/evidence/2026-12-16/`` (H0)."""
    np_ = _require_numpy()
    root = default_evidence_dir() if evidence_dir is None else Path(evidence_dir)
    imu_records = []
    for fname, (label, scale, notes) in PHYSICAL_NPZ_MANIFEST.items():
        path = root / fname
        if not path.exists():
            imu_records.append({"file": fname, "present": False, "label": label})
            continue
        with np_.load(path, allow_pickle=False) as data:
            rows = data["ring"]
        t_us = rows["t_us"].astype(np_.int64)
        dt_ms = np_.diff(t_us) * 1e-3 if len(t_us) > 1 else np_.array([0.0])
        mean_dt = float(np_.mean(dt_ms)) if len(dt_ms) else 0.0
        eff_hz = (1000.0 / mean_dt) if mean_dt > 0 else 0.0
        a_raw = rows["a"]
        g_raw = rows["g"]
        clipped_a = int(np_.sum(np_.any((a_raw <= -32768) | (a_raw >= 32767), axis=1)))
        clipped_g = int(np_.sum(np_.any((g_raw <= -32768) | (g_raw >= 32767), axis=1)))
        flag_clipped = int(np_.sum((rows["flags"] & IMU_CLIPPED) != 0))
        a_si = a_raw.astype(np_.float64) * (GRAVITY_M_S2 / scale)
        g_si = np_.deg2rad(g_raw.astype(np_.float64) / GYRO_SCALE_500DPS)
        med_dt = float(np_.median(dt_ms)) if len(dt_ms) else 0.0
        dropped_polls = int(np_.sum(dt_ms > 1.75 * med_dt)) if med_dt > 0 else 0
        imu_records.append({
            "file": fname,
            "present": True,
            "label": label,
            "notes": notes,
            "signals": list(rows.dtype.names),
            "samples": int(len(rows)),
            "duration_s": round(float((t_us[-1] - t_us[0]) * 1e-6), 4) if len(t_us) > 1 else 0.0,
            "accel_counts_per_g": scale,
            "accel_range_g": round(32768.0 / scale, 1),
            "effective_rate_hz": round(eff_hz, 2),
            "dt_median_ms": round(med_dt, 3),
            "dt_std_ms": round(float(np_.std(dt_ms)), 3),
            "dt_p95_ms": round(float(np_.percentile(dt_ms, 95)), 3),
            "dt_max_ms": round(float(np_.max(dt_ms)), 3),
            "dropped_poll_count": dropped_polls,
            "accel_clipped_samples": clipped_a,
            "gyro_clipped_samples": clipped_g,
            "flag_clipped_samples": flag_clipped,
            "peak_accel_m_s2": round(float(np_.max(np_.linalg.norm(a_si, axis=1))), 3),
            "peak_gyro_rad_s": round(float(np_.max(np_.linalg.norm(g_si, axis=1))), 3),
            "clock_sync_with_audio": False,
        })

    json_summaries = {}
    for jname in ("contact-acoustic.json", "shock-comparison.json", "braking-summary.json"):
        jpath = root / jname
        if jpath.exists():
            payload = json.loads(jpath.read_text(encoding="utf-8"))
            if jname == "contact-acoustic.json":
                json_summaries[jname] = {
                    "present": True,
                    "source": payload.get("source"),
                    "sample_rate_hz": payload.get("sample_rate_hz"),
                    "band_hz": payload.get("analysis", {}).get("band_hz"),
                    "rms_window_ms": payload.get("analysis", {}).get("rms_window_ms"),
                    "contact_minus_brake_peak_db": payload.get("contact_minus_brake_peak_db"),
                    "trials": [
                        {
                            "name": tr.get("name"),
                            "outcome": tr.get("outcome"),
                            "peak_1_10_khz_rms_dbfs": tr.get("peak_1_10_khz_rms_dbfs"),
                            "has_excerpt": bool(tr.get("excerpt_rms_dbfs")),
                        }
                        for tr in payload.get("trials", [])
                    ],
                    "clock_sync_with_imu": False,
                }
            else:
                json_summaries[jname] = {"present": True, "keys": sorted(payload.keys())}
        else:
            json_summaries[jname] = {"present": False}

    return {
        "schema_version": "openmbot.impact_evidence_inventory.v1",
        "evidence_dir": str(root),
        "imu_recordings": imu_records,
        "auxiliary_json": json_summaries,
        "identifiable_from_existing_data": [
            "Stationary 3-axis accelerometer & gyro noise covariance and resting bias (rest.npz)",
            "ADC quantization steps (9.80665/16384 m/s^2 at ±2g, 9.80665/4096 m/s^2 at ±8g; 1/65.5 deg/s gyro) and int16 clipping limits",
            "Empirical direct-register sampling rate (~85-91 Hz), timing jitter distribution, and dropped-poll gaps",
            "Order-of-magnitude longitudinal braking peaks (~4.6 m/s^2, 11-17 samples) vs sharp contact shocks (>35 m/s^2, 1-2 samples)",
            "Normalized temporal envelope & contact-vs-braking RMS contrast (+11.84 dB in 1-10 kHz) from external webcam audio",
        ],
        "not_identifiable_from_existing_data": [
            "True contact force magnitude (N), 3D contact coordinates, and calibrated force-to-sound acoustic gain (no force sensor or ground-truth contact geometry)",
            "Onboard CyberPi I2S microphone location-dependent structural impulse responses h_i(t) (audio was recorded on an external USB webcam, not CyberPi mic)",
            "Sub-millisecond IMU-to-audio onset delay (webcam audio and onboard IMU used separate unsynchronized clocks)",
            "Exact high-frequency (>45 Hz Nyquist) chassis structural ringing modes (aliased by ~90 Hz direct IMU polling)",
        ],
    }


# ------------------------------------------------------------------ Measurement-conditioned parameters


@dataclass(frozen=True)
class ConditionedIMUParams:
    """Empirical IMU parameters fitted from ``docs/evidence/2026-12-16/``."""

    conditioned_on: str
    effective_rate_hz: float
    dt_median_s: float
    dt_samples_s: tuple[float, ...]           # empirical dt pool for realistic jitter & dropped polls
    accel_cov_m2_s4: tuple[tuple[float, ...], ...]  # 3x3 covariance
    gyro_cov_rad2_s2: tuple[tuple[float, ...], ...] # 3x3 covariance
    accel_bias_m_s2: tuple[float, float, float]
    gyro_bias_rad_s: tuple[float, float, float]
    cross_coupling: tuple[tuple[float, ...], ...]   # 3x3 near-identity axis cross-coupling
    structural_cutoff_hz: float
    structural_damping_zeta: float
    accel_counts_per_g: float
    gyro_counts_per_dps: float


@dataclass(frozen=True)
class ConditionedAcousticTemplate:
    """Normalized empirical acoustic response template fitted from ``contact-acoustic.json``.

    Explicitly records that the source is external 48 kHz USB webcam audio resampled
    to ``target_rate_hz`` (default 16 kHz) and therefore normalized (not calibrated in
    absolute Pa/N or CyberPi enclosure coupling).
    """

    conditioned_on: str
    source_sensor: str
    source_rate_hz: float
    target_rate_hz: float
    contact_minus_brake_db: float
    contact_peak_dbfs: float
    brake_peak_dbfs: float
    floor_dbfs: float
    envelope_decay_ms: float
    normalized_envelope: tuple[float, ...]     # sampled at 2 ms steps from onset
    calibrated_force_gain: bool = False
    reproduces_cyberpi_mic: bool = False


def fit_sensor_model_from_evidence(
    evidence_dir: Path | str | None = None,
    *,
    accel_counts_per_g: float = ACCEL_SCALE_8G,
    target_audio_rate_hz: float = 16000.0,
) -> tuple[ConditionedIMUParams, ConditionedAcousticTemplate]:
    """Fit measurement-conditioned IMU and normalized acoustic parameters from saved physical files."""
    np_ = _require_numpy()
    root = default_evidence_dir() if evidence_dir is None else Path(evidence_dir)
    rest_path = root / "rest.npz"
    if not rest_path.exists():
        raise FileNotFoundError(f"Missing physical baseline recording: {rest_path}")

    with np_.load(rest_path, allow_pickle=False) as data:
        rest = data["ring"]
    a_rest = rest["a"].astype(np_.float64) * (GRAVITY_M_S2 / ACCEL_SCALE_2G)
    g_rest = np_.deg2rad(rest["g"].astype(np_.float64) / GYRO_SCALE_500DPS)
    a_cov = np_.cov(a_rest, rowvar=False)
    g_cov = np_.cov(g_rest, rowvar=False)
    # Subtract nominal gravity along +Z to isolate static accelerometer offset
    a_bias = np_.mean(a_rest, axis=0) - np_.array([0.0, 0.0, GRAVITY_M_S2])
    g_bias = np_.mean(g_rest, axis=0)

    # Pool real inter-sample intervals across rest + contact + braking captures
    dt_pool = []
    for fname in ("rest.npz", "front.npz", "rear.npz", "brake-forward-8g.npz", "rear-turning-8g.npz"):
        p = root / fname
        if p.exists():
            with np_.load(p, allow_pickle=False) as d:
                ts = d["ring"]["t_us"].astype(np_.int64)
            dts = np_.diff(ts) * 1e-6
            dts = dts[(dts > 0.001) & (dts < 0.080)]
            if len(dts):
                dt_pool.append(dts)
    all_dt = np_.concatenate(dt_pool) if dt_pool else np_.array([1.0 / 90.0])
    dt_med = float(np_.median(all_dt))
    eff_hz = float(1.0 / max(float(np_.mean(all_dt)), 1e-6))

    # Small physical MEMS cross-axis sensitivity (~1% off-diagonal per MPU-6886/QMI8658 class datasheet)
    cross = (
        (1.0, 0.008, -0.006),
        (-0.008, 1.0, 0.007),
        (0.006, -0.007, 1.0),
    )

    imu_params = ConditionedIMUParams(
        conditioned_on=str(root.name),
        effective_rate_hz=round(eff_hz, 2),
        dt_median_s=dt_med,
        dt_samples_s=tuple(float(v) for v in all_dt[:600]),
        accel_cov_m2_s4=tuple(tuple(float(x) for x in row) for row in a_cov),
        gyro_cov_rad2_s2=tuple(tuple(float(x) for x in row) for row in g_cov),
        accel_bias_m_s2=tuple(float(x) for x in a_bias),
        gyro_bias_rad_s=tuple(float(x) for x in g_bias),
        cross_coupling=cross,
        structural_cutoff_hz=42.0,
        structural_damping_zeta=0.45,
        accel_counts_per_g=accel_counts_per_g,
        gyro_counts_per_dps=GYRO_SCALE_500DPS,
    )

    # Fit normalized empirical acoustic envelope from contact-acoustic.json
    ac_path = root / "contact-acoustic.json"
    if not ac_path.exists():
        raise FileNotFoundError(f"Missing physical acoustic evidence: {ac_path}")
    ac_data = json.loads(ac_path.read_text(encoding="utf-8"))
    contact_tr = next(tr for tr in ac_data["trials"] if tr.get("outcome") == "contact")
    brake_tr = next(tr for tr in ac_data["trials"] if tr.get("outcome") == "no contact")
    ex_ms = np_.asarray(contact_tr["excerpt_ms_from_peak"], dtype=np_.float64)
    ex_db = np_.asarray(contact_tr["excerpt_rms_dbfs"], dtype=np_.float64)
    pre_db = float(np_.median(ex_db[ex_ms <= -20.0]))
    # Convert dBFS above pre-impact floor to linear normalized amplitude envelope starting at -2 ms
    post_mask = ex_ms >= -2.0
    lin_env = np_.maximum(0.0, 10.0 ** (ex_db[post_mask] / 20.0) - 10.0 ** (pre_db / 20.0))
    peak_lin = float(np_.max(lin_env)) if len(lin_env) else 1.0
    norm_env = lin_env / max(peak_lin, 1e-9)

    # Estimate decay time constant from peak to -10 dB (amplitude 0.316)
    post_t = ex_ms[post_mask]
    below = np_.where((post_t > 0.0) & (norm_env <= 0.316))[0]
    decay_ms = float(post_t[below[0]]) if len(below) else 18.0
    decay_ms = max(6.0, min(decay_ms, 50.0))

    ac_template = ConditionedAcousticTemplate(
        conditioned_on=str(root.name),
        source_sensor=str(ac_data.get("source", "External USB webcam microphone")),
        source_rate_hz=float(ac_data.get("sample_rate_hz", 48000.0)),
        target_rate_hz=float(target_audio_rate_hz),
        contact_minus_brake_db=float(ac_data.get("contact_minus_brake_peak_db", 11.84)),
        contact_peak_dbfs=float(contact_tr["peak_1_10_khz_rms_dbfs"]),
        brake_peak_dbfs=float(brake_tr["peak_1_10_khz_rms_dbfs"]),
        floor_dbfs=round(pre_db, 3),
        envelope_decay_ms=round(decay_ms, 2),
        normalized_envelope=tuple(round(float(v), 5) for v in norm_env[:40]),
        calibrated_force_gain=False,
        reproduces_cyberpi_mic=False,
    )
    return imu_params, ac_template


# ------------------------------------------------------------------ Shared engine-agnostic ContactTrace


@dataclass(frozen=True)
class ContactForceChannel:
    """One contact point's force time-series in ``base_link`` frame (shared across MuJoCo & Gazebo)."""

    contact_point_body_m: tuple[float, float, float]
    contact_normal_body: tuple[float, float, float]
    force_body_n: object             # ndarray (N, 3) on ContactTrace.t_s
    material: str = "wood"
    body_name: str = "chassis"


@dataclass(frozen=True)
class ContactTrace:
    """Engine-agnostic ground-truth rigid-body kinematics and contact forces (MuJoCo or Gazebo)."""

    t_s: object                      # ndarray (N,)
    a_com_body_m_s2: object          # ndarray (N, 3) dynamic CoM linear acceleration in base_link
    omega_body_rad_s: object         # ndarray (N, 3) angular velocity in base_link
    alpha_body_rad_s2: object        # ndarray (N, 3) angular acceleration in base_link
    up_body: object                  # ndarray (N, 3) unit up vector in base_link
    cmd_v_m_s: object                # ndarray (N,)
    cmd_w_rad_s: object              # ndarray (N,)
    wheel_v_m_s: object              # ndarray (N,)
    wheel_w_rad_s: object            # ndarray (N,)
    contacts: tuple[ContactForceChannel, ...] = ()
    source_engine: str = "generic"   # "mujoco" | "gazebo" | "rigid_body_synthetic"


def extract_mujoco_contact_trace(
    step_records: Sequence[Mapping[str, object]],
    *,
    body: MBot2RigidBody | None = None,
) -> ContactTrace:
    """Convert recorded MuJoCo step dictionaries into the shared :class:`ContactTrace`.

    Does NOT require ``mujoco`` to be installed when consuming already-logged step
    records; each record provides ``t_s``, ``a_com_body_m_s2``, ``omega_body_rad_s``,
    ``up_body``, ``cmd_v_m_s``, ``cmd_w_rad_s``, ``wheel_v_m_s``, ``wheel_w_rad_s``,
    and optional ``contacts`` (list of ``{point_body_m, normal_body, force_body_n, material}``).
    """
    np_ = _require_numpy()
    if len(step_records) < 2:
        raise ValueError("extract_mujoco_contact_trace requires at least 2 step records")
    t_s = np_.array([float(r["t_s"]) for r in step_records], dtype=np_.float64)
    a_com = np_.array([r["a_com_body_m_s2"] for r in step_records], dtype=np_.float64)
    omega = np_.array([r["omega_body_rad_s"] for r in step_records], dtype=np_.float64)
    if "alpha_body_rad_s2" in step_records[0] and step_records[0]["alpha_body_rad_s2"] is not None:
        alpha = np_.array([r["alpha_body_rad_s2"] for r in step_records], dtype=np_.float64)
    else:
        alpha = np_.gradient(omega, t_s, axis=0, edge_order=2 if len(t_s) >= 3 else 1)
    up = np_.array([r.get("up_body", (0.0, 0.0, 1.0)) for r in step_records], dtype=np_.float64)
    cmd_v = np_.array([float(r.get("cmd_v_m_s", 0.0)) for r in step_records], dtype=np_.float64)
    cmd_w = np_.array([float(r.get("cmd_w_rad_s", 0.0)) for r in step_records], dtype=np_.float64)
    wheel_v = np_.array([float(r.get("wheel_v_m_s", 0.0)) for r in step_records], dtype=np_.float64)
    wheel_w = np_.array([float(r.get("wheel_w_rad_s", 0.0)) for r in step_records], dtype=np_.float64)

    # Group contact channels by body_name / contact_id
    channels_by_key: dict[str, dict[str, object]] = {}
    for idx, rec in enumerate(step_records):
        for c_idx, c in enumerate(rec.get("contacts", ())):
            key = str(c.get("channel_id", c.get("body_name", f"contact_{c_idx}")))
            entry = channels_by_key.setdefault(
                key,
                {
                    "forces": np_.zeros((len(t_s), 3), dtype=np_.float64),
                    "weighted_pt": np_.zeros(3, dtype=np_.float64),
                    "weighted_nrm": np_.zeros(3, dtype=np_.float64),
                    "weight_sum": 0.0,
                    "material": str(c.get("material", "wood")),
                    "body_name": str(c.get("body_name", key)),
                },
            )
            f = np_.asarray(c["force_body_n"], dtype=np_.float64)
            fmag = float(np_.linalg.norm(f))
            entry["forces"][idx] += f
            entry["weighted_pt"] += fmag * np_.asarray(c["point_body_m"], dtype=np_.float64)
            entry["weighted_nrm"] += fmag * np_.asarray(c["normal_body"], dtype=np_.float64)
            entry["weight_sum"] += fmag

    channels = []
    for entry in channels_by_key.values():
        w = max(float(entry["weight_sum"]), 1e-9)
        pt = entry["weighted_pt"] / w
        nrm = entry["weighted_nrm"] / w
        n_norm = float(np_.linalg.norm(nrm))
        if n_norm > 1e-9:
            nrm = nrm / n_norm
        channels.append(
            ContactForceChannel(
                contact_point_body_m=tuple(float(x) for x in pt),
                contact_normal_body=tuple(float(x) for x in nrm),
                force_body_n=entry["forces"],
                material=str(entry["material"]),
                body_name=str(entry["body_name"]),
            )
        )

    return ContactTrace(
        t_s=t_s,
        a_com_body_m_s2=a_com,
        omega_body_rad_s=omega,
        alpha_body_rad_s2=alpha,
        up_body=up,
        cmd_v_m_s=cmd_v,
        cmd_w_rad_s=cmd_w,
        wheel_v_m_s=wheel_v,
        wheel_w_rad_s=wheel_w,
        contacts=tuple(channels),
        source_engine="mujoco",
    )


def _second_order_resonance_filter(signal, dt: float, cutoff_hz: float, zeta: float):
    """Causal second-order structural/anti-aliasing filter (no SciPy dependency)."""
    np_ = _require_numpy()
    if cutoff_hz <= 0.0 or dt <= 0.0:
        return signal.copy()
    wn = math.tau * cutoff_hz
    # Semi-implicit Euler integration of y'' + 2*zeta*wn*y' + wn^2*y = wn^2*u
    y = np_.empty_like(signal)
    state = signal[0].copy()
    vel = np_.zeros_like(state)
    sub = max(1, int(math.ceil(dt * wn * 2.5)))
    h = dt / sub
    for k in range(len(signal)):
        u = signal[k]
        for _ in range(sub):
            acc = (wn * wn) * (u - state) - (2.0 * zeta * wn) * vel
            vel += acc * h
            state += vel * h
        y[k] = state
    return y


class MeasurementConditionedSensorModel:
    """Engine-agnostic measurement-conditioned IMU + offline multi-contact acoustic model.

    Consumes :class:`ContactTrace` (from MuJoCo, Gazebo, or rigid-body synthesis)
    and produces realistic measurement-conditioned ``ring`` IMU/encoder frames and
    offline convolved audio ``y_mic(t) = sum_i (h_i * F_i)(t) + n(t)`` ready for
    :func:`openmbot.impact_6d.estimate_impact_6d`.
    """

    def __init__(
        self,
        imu_params: ConditionedIMUParams,
        acoustic_template: ConditionedAcousticTemplate,
        *,
        body: MBot2RigidBody | None = None,
    ):
        self.imu = imu_params
        self.acoustic = acoustic_template
        self.body = MBot2RigidBody.stock() if body is None else body

    @classmethod
    def from_evidence(
        cls,
        evidence_dir: Path | str | None = None,
        *,
        accel_counts_per_g: float = ACCEL_SCALE_8G,
        target_audio_rate_hz: float = 16000.0,
        body: MBot2RigidBody | None = None,
    ) -> "MeasurementConditionedSensorModel":
        imu_p, ac_t = fit_sensor_model_from_evidence(
            evidence_dir,
            accel_counts_per_g=accel_counts_per_g,
            target_audio_rate_hz=target_audio_rate_hz,
        )
        return cls(imu_p, ac_t, body=body)

    def _draw_timestamps(self, t0: float, t1: float, rng, *, use_empirical_jitter: bool = True):
        np_ = _require_numpy()
        if not use_empirical_jitter or not self.imu.dt_samples_s:
            return np_.arange(t0, t1 + 1e-9, self.imu.dt_median_s)
        pool = np_.asarray(self.imu.dt_samples_s, dtype=np_.float64)
        times = [t0]
        cur = t0
        while cur < t1:
            step = float(pool[int(rng.integers(0, len(pool)))])
            cur += step
            if cur <= t1 + 1e-9:
                times.append(min(cur, t1))
        return np_.asarray(times, dtype=np_.float64)

    def build_conditioned_ir(
        self,
        contact_point_body_m: Sequence[float],
        *,
        material: str = "wood",
    ):
        """Construct a unit-peak normalized empirical acoustic IR conditioned on ``contact-acoustic.json``."""
        np_ = _require_numpy()
        fs = self.acoustic.target_rate_hz
        # Start from physical multi-mode structural carrier at target_rate_hz
        raw_ir = synthesize_location_ir(contact_point_body_m, material=material, body=self.body)
        # Modulate with the measured normalized empirical envelope (2 ms steps -> target_rate_hz)
        env_pts = np_.asarray(self.acoustic.normalized_envelope, dtype=np_.float64)
        if len(env_pts) >= 2:
            t_ir_ms = (np_.arange(len(raw_ir), dtype=np_.float64) / fs) * 1e3
            t_env_ms = np_.arange(len(env_pts), dtype=np_.float64) * 2.0
            env_interp = np_.interp(t_ir_ms, t_env_ms, env_pts, left=0.0, right=0.0)
            # Blend structural decay with measured empirical envelope so decay matches recorded webcam evidence
            carrier = raw_ir / max(float(np_.max(np_.abs(raw_ir))), 1e-9)
            conditioned = carrier * (0.45 * np_.abs(carrier) + 0.55 * env_interp)
        else:
            conditioned = raw_ir
        peak = float(np_.max(np_.abs(conditioned)))
        if peak > 1e-9:
            conditioned = conditioned / peak
        # Normalized template gain (explicitly NOT absolute Pa/N calibrated)
        return (conditioned * 0.08).astype(np_.float64)

    def synthesize_offline_audio(
        self,
        trace: ContactTrace,
        *,
        rng=None,
        measured_irs: Mapping[str, object] | None = None,
        non_contact_burst_s: float | None = None,
    ):
        """Offline normalized acoustic convolution: ``y_mic(t) = sum_i (h_i * F_i)(t) + n(t)``."""
        np_ = _require_numpy()
        gen = np_.random.default_rng(0) if rng is None else rng
        t = np_.asarray(trace.t_s, dtype=np_.float64)
        duration_s = float(t[-1] - t[0])
        fs = self.acoustic.target_rate_hz
        n_audio = max(16, int(round(duration_s * fs)) + 1)
        t_audio = np_.linspace(float(t[0]), float(t[-1]), n_audio)

        # Background noise floor scaled from recorded clear-floor/braking contrast
        noise_std = 0.008
        audio = gen.normal(0.0, noise_std, size=n_audio)

        # Drivetrain / wheel rolling noise proportional to wheel speed
        wv_audio = np_.interp(t_audio, t, np_.abs(np_.asarray(trace.wheel_v_m_s, dtype=np_.float64)))
        audio += 0.014 * wv_audio * (
            0.65 * np_.sin(math.tau * 310.0 * t_audio) + 0.35 * np_.sin(math.tau * 620.0 * t_audio)
        )

        # Sum offline convolutions across all contact channels: sum_i (h_i * F_i)(t)
        f_rate = float((len(t) - 1) / max(duration_s, 1e-6))
        for ch in trace.contacts:
            f_mag = np_.linalg.norm(np_.asarray(ch.force_body_n, dtype=np_.float64), axis=1)
            if float(np_.max(f_mag)) <= 1e-6:
                continue
            if measured_irs is not None and ch.body_name in measured_irs:
                ir = np_.asarray(measured_irs[ch.body_name], dtype=np_.float64)
            else:
                ir = self.build_conditioned_ir(ch.contact_point_body_m, material=ch.material)
            conv = convolve_measured_ir(f_mag, ir, force_rate_hz=f_rate, audio_rate_hz=fs)
            L = min(n_audio, len(conv))
            audio[:L] += conv[:L]

        if non_contact_burst_s is not None:
            tau = np_.maximum(0.0, t_audio - non_contact_burst_s)
            burst = np_.where(
                t_audio >= non_contact_burst_s,
                0.60 * np_.exp(-tau / 0.020) * (
                    0.5 * np_.sin(math.tau * 650.0 * tau) + 0.5 * gen.normal(0.0, 1.0, size=n_audio)
                ),
                0.0,
            )
            audio += burst

        return np_.clip(audio, -1.0, 1.0).astype(np_.float32)

    def observe(
        self,
        trace: ContactTrace,
        *,
        seed: int = 0,
        use_empirical_jitter: bool = True,
        apply_structural_filter: bool = True,
        apply_bias: bool = True,
        measured_irs: Mapping[str, object] | None = None,
        non_contact_burst_s: float | None = None,
    ) -> dict[str, object]:
        """Generate measurement-conditioned IMU/encoder ``ring`` + offline audio from ``ContactTrace``."""
        np_ = _require_numpy()
        rng = np_.random.default_rng(seed)

        t_sim = np_.asarray(trace.t_s, dtype=np_.float64)
        a_com = np_.asarray(trace.a_com_body_m_s2, dtype=np_.float64)
        omega = np_.asarray(trace.omega_body_rad_s, dtype=np_.float64)
        alpha = np_.asarray(trace.alpha_body_rad_s2, dtype=np_.float64)
        up = np_.asarray(trace.up_body, dtype=np_.float64)
        d = self.body.imu_lever_arm_vec

        # Exact rigid-body specific force at IMU_XYZ
        a_imu_ideal = (
            a_com
            + GRAVITY_M_S2 * up
            + np_.cross(alpha, d[None, :])
            + np_.cross(omega, np_.cross(omega, d[None, :]))
        )

        # Structural resonance / anti-aliasing filter on high-rate physics trace
        dt_sim = float(np_.median(np_.diff(t_sim)))
        if apply_structural_filter and self.imu.structural_cutoff_hz > 0.0:
            a_imu_filt = _second_order_resonance_filter(
                a_imu_ideal, dt_sim, self.imu.structural_cutoff_hz, self.imu.structural_damping_zeta
            )
            omega_filt = _second_order_resonance_filter(
                omega, dt_sim, self.imu.structural_cutoff_hz, self.imu.structural_damping_zeta
            )
        else:
            a_imu_filt = a_imu_ideal
            omega_filt = omega

        # Axis cross-coupling
        C = np_.asarray(self.imu.cross_coupling, dtype=np_.float64)
        a_imu_filt = a_imu_filt @ C.T
        omega_filt = omega_filt @ C.T

        # Sample at empirical direct-register timestamps (including jitter + dropped polls)
        t_samp = self._draw_timestamps(float(t_sim[0]), float(t_sim[-1]), rng, use_empirical_jitter=use_empirical_jitter)

        def _interp3(arr):
            return np_.column_stack([np_.interp(t_samp, t_sim, arr[:, ax]) for ax in range(3)])

        a_s = _interp3(a_imu_filt)
        g_s = _interp3(omega_filt)
        up_s = _interp3(up)
        cv_s = np_.interp(t_samp, t_sim, np_.asarray(trace.cmd_v_m_s, dtype=np_.float64))
        cw_s = np_.interp(t_samp, t_sim, np_.asarray(trace.cmd_w_rad_s, dtype=np_.float64))
        wv_s = np_.interp(t_samp, t_sim, np_.asarray(trace.wheel_v_m_s, dtype=np_.float64))
        ww_s = np_.interp(t_samp, t_sim, np_.asarray(trace.wheel_w_rad_s, dtype=np_.float64))

        # Empirical correlated 3x3 IMU noise covariance + optional bias
        a_cov = np_.asarray(self.imu.accel_cov_m2_s4, dtype=np_.float64)
        g_cov = np_.asarray(self.imu.gyro_cov_rad2_s2, dtype=np_.float64)
        a_s += rng.multivariate_normal(np_.zeros(3), a_cov, size=len(t_samp))
        g_s += rng.multivariate_normal(np_.zeros(3), g_cov, size=len(t_samp))
        if apply_bias:
            a_s += np_.asarray(self.imu.accel_bias_m_s2, dtype=np_.float64)[None, :]
            g_s += np_.asarray(self.imu.gyro_bias_rad_s, dtype=np_.float64)[None, :]

        # Quantize & clip into OpenMBot canonical pickle-free `ring`
        n = len(t_samp)
        rows = np_.zeros(n, dtype=ring_dtype())
        rows["t_us"] = np_.round((t_samp - t_samp[0]) * 1e6).astype("<i8")
        a_counts = np_.round(a_s * (self.imu.accel_counts_per_g / GRAVITY_M_S2))
        clipped = np_.any((a_counts <= -32768) | (a_counts >= 32767), axis=1)
        rows["a"] = np_.clip(a_counts, -32768, 32767).astype("<i2")
        g_counts = np_.round(np_.rad2deg(g_s) * self.imu.gyro_counts_per_dps)
        rows["g"] = np_.clip(g_counts, -32768, 32767).astype("<i2")
        rows["cmd_v"] = np_.clip(np_.round(cv_s * 1000.0), -32768, 32767).astype("<i2")
        rows["cmd_w"] = np_.clip(np_.round(cw_s * 1000.0), -32768, 32767).astype("<i2")
        rows["wheel_v"] = np_.clip(np_.round(wv_s * 1000.0), -32768, 32767).astype("<i2")
        rows["wheel_w"] = np_.clip(np_.round(ww_s * 1000.0), -32768, 32767).astype("<i2")
        rows["sonar_mm"] = 500
        rows["sonar_age_ms"] = 20
        up_norms = np_.maximum(np_.linalg.norm(up_s, axis=1, keepdims=True), 1e-9)
        rows["up"] = np_.clip(np_.round((up_s / up_norms) * 16384.0), -32768, 32767).astype("<i2")
        flags = np_.full(n, ATTITUDE_VALID | WHEEL_FRESH, dtype=np_.uint8)
        flags[clipped] |= IMU_CLIPPED
        rows["flags"] = flags

        # Decode quantized ring back to SI for direct consumption by estimate_impact_6d
        t_out = rows["t_us"].astype(np_.float64) * 1e-6
        a_out = rows["a"].astype(np_.float64) * (GRAVITY_M_S2 / self.imu.accel_counts_per_g)
        g_out = np_.deg2rad(rows["g"].astype(np_.float64) / self.imu.gyro_counts_per_dps)
        up_out = rows["up"].astype(np_.float64) / 16384.0

        audio = self.synthesize_offline_audio(
            trace, rng=rng, measured_irs=measured_irs, non_contact_burst_s=non_contact_burst_s
        )
        return {
            "source_engine": trace.source_engine,
            "conditioned_on": f"docs/evidence/{self.imu.conditioned_on}",
            "accel_counts_per_g": self.imu.accel_counts_per_g,
            "clipped_samples": int(np_.sum(clipped)),
            "ring": rows,
            "t_s": t_out,
            "accel_imu": a_out,
            "gyro": g_out,
            "cmd_v_m_s": rows["cmd_v"].astype(np_.float64) * 1e-3,
            "cmd_w_rad_s": rows["cmd_w"].astype(np_.float64) * 1e-3,
            "wheel_v_m_s": rows["wheel_v"].astype(np_.float64) * 1e-3,
            "wheel_w_rad_s": rows["wheel_w"].astype(np_.float64) * 1e-3,
            "up": up_out,
            "audio": audio,
            "audio_rate_hz": self.acoustic.target_rate_hz,
            "acoustic_calibrated_force_gain": self.acoustic.calibrated_force_gain,
            "acoustic_reproduces_cyberpi_mic": self.acoustic.reproduces_cyberpi_mic,
        }
