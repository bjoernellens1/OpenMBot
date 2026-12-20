"""Systematic comparison of classical (C0-C3), learned FP32 (L1-L2), and hybrid (H0) 6D impact estimators.

Implements the matched priority model suite under OpenMBot C5 (Refs #127) using pure
NumPy FP32/FP64 (zero heavy ML dependencies, keeping Linux Host tests CI fast & green):

  * **Classical baselines:**
    - ``C0``: Threshold-based IMU detector (minimal baseline, no motion history or CAD).
    - ``C1``: Momentum observer (disturbance impulse estimation ``J_ext``, ``L_ext``).
    - ``C2``: CAD-constrained inverse dynamics (mechanical localization over CAD hull).
    - ``C3``: Bayesian multimodal estimator minimizing
      ``E_i = ||J_hat - J_i||^2_{Sigma_J} + ||L_hat - r_i x J_i||^2_{Sigma_L} + lambda_m E_motion + lambda_a E_acoustic``
      with separate stationary-obstacle vs moving-external-object hypotheses.
  * **Learned FP32 models (disjoint train/test splits; surface probability map outputs, NOT single-XYZ averages):**
    - ``L1``: Feature-based FP32 MLP predicting a normalized probability distribution over
      discretized 3D chassis surface regions + 6D impulse + 6-hypothesis class + uncertainty.
    - ``L2``: Compact 1D temporal CNN (pure NumPy FP32) over short rolling windows with
      explicit modality validity masks ``[has_imu, has_encoders, has_mic]``.
  * **Hybrid model:**
    - ``H0``: Classical ``C3`` physics residuals + learned FP32 calibration/correction weights.

Also provides:
  * :class:`EventTriggeredImpactPipeline`: lightweight continuous trigger invoking the
    full 6D localizer only on suspected impact candidates, plus :func:`buffer_ram_budget_report`
    comparing raw vs streaming RAM budgets (6.72 KiB raw vs 0.78 KiB streaming).
  * ESP32 FP32 size-tier classification (``Tiny`` <= 1 KiB, ``Small`` <= 4 KiB,
    ``Compact`` <= 16 KiB, ``Medium`` <= 64 KiB, ``Teacher`` > 64 KiB).
  * Uncertainty calibration metrics (Brier score, NLL, ECE on surface region & hypothesis
    posteriors), extrapolated false alarms per operating hour, and an explicit H1-H4
    summary block (clearly separating host CPU timing from unmeasured ESP32 LX6 profiling).
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Mapping, Sequence

from openmbot.impact_6d import (
    HYPOTHESES,
    OBSERVABILITY_LIMITS,
    SECTORS,
    ChassisSurfaceGrid,
    MBot2RigidBody,
    WindowConfig,
    build_cad_surface_grid,
    classify_sector,
    compute_motion_residuals,
    estimate_impact_6d,
    extract_acoustic_features,
    reconstruct_impact_impulse,
    reconstruct_wrench_trace,
)

try:
    import numpy as np
except ImportError:  # pragma: no cover - optional at import time
    np = None


def _require_numpy():
    if np is None:  # pragma: no cover
        raise ImportError("numpy is required for openmbot.impact_estimators")
    return np


HYPOTHESIS_TO_IDX = {h: i for i, h in enumerate(HYPOTHESES)}
# Active exterior CAD regions (excluding bottom ground patch)
SURFACE_REGIONS = tuple(s for s in SECTORS if s != "bottom")
REGION_TO_IDX = {s: i for i, s in enumerate(SURFACE_REGIONS)}
PRIORITY_MODEL_IDS = ("C0", "C1", "C2", "C3", "L1", "L2", "H0")


def esp32_size_tier(param_bytes_fp32: int) -> str:
    """Classify FP32 parameter memory against OpenMBot ESP32 size tiers."""
    if param_bytes_fp32 <= 1024:
        return "Tiny (<=1 KiB)"
    if param_bytes_fp32 <= 4096:
        return "Small (<=4 KiB)"
    if param_bytes_fp32 <= 16384:
        return "Compact (<=16 KiB)"
    if param_bytes_fp32 <= 65536:
        return "Medium (<=64 KiB)"
    return "Teacher (>64 KiB)"


def buffer_ram_budget_report(
    *,
    window_ms: float = 200.0,
    audio_rate_hz: float = 16000.0,
    imu_rate_hz: float = 200.0,
) -> dict[str, object]:
    """Compare raw vs streaming rolling-buffer RAM budgets for event-triggered ESP32 execution."""
    audio_samples = int(round(window_ms * 1e-3 * audio_rate_hz))
    imu_samples = int(round(window_ms * 1e-3 * imu_rate_hz))
    raw_audio_bytes = audio_samples * 2                  # 16-bit mono PCM
    raw_imu_bytes = imu_samples * 6 * 2                  # 6-axis int16 IMU
    raw_total_bytes = raw_audio_bytes + raw_imu_bytes    # 6,880 B = 6.72 KiB at 200 ms

    # Compact streaming acoustic band features: 4 uint16 bands at 200 Hz (5 ms hop)
    streaming_audio_bytes = imu_samples * 4 * 2          # 320 B = 0.31 KiB
    streaming_total_bytes = streaming_audio_bytes + raw_imu_bytes  # 800 B = 0.78 KiB
    return {
        "window_ms": window_ms,
        "raw_audio_bytes": raw_audio_bytes,
        "raw_audio_kib": round(raw_audio_bytes / 1024.0, 2),
        "raw_imu_bytes": raw_imu_bytes,
        "raw_imu_kib": round(raw_imu_bytes / 1024.0, 2),
        "raw_total_bytes": raw_total_bytes,
        "raw_total_kib": round(raw_total_bytes / 1024.0, 2),
        "streaming_audio_feature_bytes": streaming_audio_bytes,
        "streaming_total_bytes": streaming_total_bytes,
        "streaming_total_kib": round(streaming_total_bytes / 1024.0, 2),
        "ram_reduction_factor": round(raw_total_bytes / max(streaming_total_bytes, 1), 2),
        "esp32_lx6_measured": False,
    }


def _softmax_rows(logits):
    np_ = _require_numpy()
    shifted = logits - np_.max(logits, axis=-1, keepdims=True)
    ex = np_.exp(shifted)
    return ex / np_.sum(ex, axis=-1, keepdims=True)


def _hypothesis_to_origin_and_slam(hyp: str, is_contact: bool) -> tuple[str, str]:
    if not is_contact:
        return "no_contact", "none"
    if hyp == "stationary_obstacle":
        return "self_induced", "update_static_map_and_uncertainty"
    if hyp in ("moving_external_object", "sustained_external_push"):
        return "externally_induced", "inflate_pose_uncertainty_only"
    if hyp in ("ground_disturbance", "internal_disturbance"):
        return "no_contact", "none"
    return "externally_induced", "inflate_pose_uncertainty_only"


def _region_centroids(cad_grid: ChassisSurfaceGrid) -> dict[str, object]:
    np_ = _require_numpy()
    out = {}
    for reg in SURFACE_REGIONS:
        idx = [i for i, sec in enumerate(cad_grid.sectors) if sec == reg]
        if idx:
            out[reg] = np_.mean(cad_grid.points_m[idx], axis=0)
        else:
            out[reg] = np_.zeros(3, dtype=np_.float64)
    return out


def extract_trial_physics_bundle(
    trial: Mapping[str, object],
    *,
    windows: WindowConfig = WindowConfig(),
    body: MBot2RigidBody | None = None,
    cad_grid: ChassisSurfaceGrid | None = None,
    use_slam_prior: bool = False,
    modality_mask: tuple[float, float, float] = (1.0, 1.0, 1.0),
) -> dict[str, object]:
    """Compute rolling-window features, short temporal tensor (for L2 TCN), and physics invariants.

    ``modality_mask = (has_imu, has_encoders, has_mic)`` cleanly zeroes unavailable
    streams and passes explicit validity bits to neural models (L1/L2).
    """
    np_ = _require_numpy()
    body = MBot2RigidBody.stock() if body is None else body
    grid = build_cad_surface_grid() if cad_grid is None else cad_grid
    has_imu, has_enc, has_mic = (float(modality_mask[0]), float(modality_mask[1]), float(modality_mask[2]))

    t = np_.asarray(trial["t_s"], dtype=np_.float64)
    a_imu = np_.asarray(trial["accel_imu"], dtype=np_.float64) * has_imu
    omega = np_.asarray(trial["gyro"], dtype=np_.float64) * has_imu
    n = len(t)
    zeros = np_.zeros(n, dtype=np_.float64)
    cv = (zeros if trial.get("cmd_v_m_s") is None else np_.asarray(trial["cmd_v_m_s"], dtype=np_.float64)) * has_enc
    cw = (zeros if trial.get("cmd_w_rad_s") is None else np_.asarray(trial["cmd_w_rad_s"], dtype=np_.float64)) * has_enc
    wv = (zeros if trial.get("wheel_v_m_s") is None else np_.asarray(trial["wheel_v_m_s"], dtype=np_.float64)) * has_enc
    ww = (zeros if trial.get("wheel_w_rad_s") is None else np_.asarray(trial["wheel_w_rad_s"], dtype=np_.float64)) * has_enc
    up = trial.get("up")

    res = compute_motion_residuals(t, a_imu, omega, cv, cw, wv, ww, up=up, body=body, use_lever_arm=True)
    a_sig = res["a_residual"]
    alpha_sig = res["alpha_residual"]
    a_mag = np_.linalg.norm(a_sig, axis=1)
    alpha_mag = np_.linalg.norm(alpha_sig, axis=1)
    score = np_.maximum(a_mag / 5.5, alpha_mag / 35.0)
    peak_idx = int(np_.argmax(score))

    max_lb = max(windows.impact_window_ms * 1e-3, 0.015)
    onset_floor = max(0.25 * float(score[peak_idx]), 0.45)
    onset_idx = peak_idx
    while onset_idx > 0 and (t[peak_idx] - t[onset_idx - 1]) <= max_lb and score[onset_idx - 1] >= onset_floor:
        onset_idx -= 1
    onset_s = float(t[onset_idx])

    half_peak = 0.5 * max(float(a_mag[peak_idx]), 1e-6)
    left = peak_idx
    while left > 0 and a_mag[left - 1] >= half_peak:
        left -= 1
    right = peak_idx
    while right + 1 < n and a_mag[right + 1] >= half_peak:
        right += 1
    pulse_ms = float((t[right] - t[left]) * 1e3) if right > left else float(np_.median(np_.diff(t)) * 1e3)
    da_dt = np_.linalg.norm(np_.gradient(a_sig, t, axis=0), axis=1)
    peak_jerk = float(np_.max(da_dt[max(0, onset_idx - 1):min(n, right + 2)]))

    pre_mask = (t >= onset_s - windows.pre_window_ms * 1e-3) & (t <= onset_s)
    if not np_.any(pre_mask):
        pre_mask[max(0, onset_idx - 1)] = True
    post_start = onset_s + windows.impact_window_ms * 1e-3
    post_mask = (t >= post_start) & (t <= post_start + windows.post_window_ms * 1e-3)

    v_pre = float(np_.median(wv[pre_mask]))
    w_pre = float(np_.median(ww[pre_mask]))
    v_post = float(np_.mean(wv[post_mask])) if np_.any(post_mask) else v_pre
    cmd_span = (t >= onset_s - 0.06) & (t <= onset_s + 0.06)
    cmd_step_v = float(np_.max(cv[cmd_span]) - np_.min(cv[cmd_span])) if np_.any(cmd_span) else 0.0
    cmd_step_w = float(np_.max(cw[cmd_span]) - np_.min(cw[cmd_span])) if np_.any(cmd_span) else 0.0

    imp = reconstruct_impact_impulse(
        t, a_imu, omega, onset_s, windows.impact_window_ms,
        up=up, body=body, a_predicted=res["a_predicted"] if has_enc > 0.5 else None,
        alpha_predicted=res["alpha_predicted"] if has_enc > 0.5 else None,
        use_lever_arm=True,
    )
    J = imp["linear_impulse_ns"]
    L = imp["angular_impulse_nms"]
    j_mag = float(np_.linalg.norm(J))
    l_mag = float(np_.linalg.norm(L))

    inv_I = np_.linalg.inv(body.inertia_mat)
    v_pre_vec = np_.array([v_pre, 0.0, 0.0], dtype=np_.float64)
    w_pre_vec = np_.array([0.0, 0.0, w_pre], dtype=np_.float64)
    k_imp = 0.5 * float(np_.dot(J, J)) / body.mass_kg + 0.5 * float(L @ inv_I @ L)
    delta_k = float(np_.dot(v_pre_vec, J)) + float(np_.dot(w_pre_vec, L)) + k_imp
    rho_k = float(np_.clip(delta_k / max(k_imp, 1e-9), -4.0, 4.0))

    ac_snr = 0.0
    ac_crest = 1.0
    ac_low = 0.33
    ac_mid = 0.33
    ac_high = 0.33
    ac_h2l = 0.5
    ac_cent = 1.5
    audio_present = has_mic > 0.5 and trial.get("audio") is not None
    if audio_present:
        acf = extract_acoustic_features(
            trial["audio"], float(trial.get("audio_rate_hz", 16000.0)),
            onset_s, t0_s=float(t[0]), windows=windows,
        )
        ac_snr = float(np_.clip(acf.snr_db, -10.0, 40.0))
        ac_crest = float(np_.clip(acf.crest_factor, 0.0, 15.0))
        ac_low = float(acf.band_low_ratio)
        ac_mid = float(acf.band_mid_ratio)
        ac_high = float(acf.band_high_ratio)
        ac_h2l = float(min(acf.high_to_low_ratio, 3.0))
        ac_cent = float(acf.spectral_centroid_hz * 1e-3)

    # Surface physics feature matrix (M, 7) for H0 hybrid surface fusion
    pts = grid.points_m
    nrms = grid.normals
    j_hat = J / max(j_mag, 1e-9)
    r_rel = pts - body.com_vec[None, :]
    l_pred = np_.cross(r_rel, J[None, :])
    moment_err_m = np_.linalg.norm(l_pred - L[None, :], axis=1) / max(j_mag, 1e-6)
    min_moment_err = float(np_.min(moment_err_m))

    compression = -(nrms @ j_hat)
    v_point = v_pre_vec[None, :] + np_.cross(w_pre_vec[None, :], pts)
    v_scale = max(0.08, abs(v_pre) + 0.08 * abs(w_pre))
    v_app = np_.tanh(np_.sum(v_point * nrms, axis=1) / v_scale) * has_enc
    v_opp = np_.tanh(-(v_point @ j_hat) / v_scale) * has_enc

    pre_speed = abs(v_pre) + 0.08 * abs(w_pre)
    j_horiz = math.hypot(float(J[0]), float(J[1]))
    is_top_like = (J[2] < -0.015) and (abs(J[2]) > 0.9 * max(j_horiz, 1e-6))
    if is_top_like:
        p_ext = 0.95
    elif has_enc > 0.5 and pre_speed < 0.045:
        p_ext = 0.95
    elif has_enc > 0.5:
        x = (rho_k - 0.18) / 0.24
        p_ext = 1.0 / (1.0 + math.exp(-max(-40.0, min(40.0, x))))
    else:
        p_ext = 0.35
    w_self = 1.0 - p_ext

    d_mic = np_.linalg.norm(pts - body.mic_vec[None, :], axis=1)
    expected_h2l = 1.6 * np_.exp(-14.0 * d_mic)
    ac_surf_term = (-0.5 * (np_.log((ac_h2l + 0.08) / (expected_h2l + 0.08)) / 1.8) ** 2) if audio_present else np_.zeros(len(pts))

    slam_surf_term = np_.zeros(len(pts), dtype=np_.float64)
    obs = trial.get("slam_obstacles_body")
    if use_slam_prior and obs is not None and len(obs) > 0:
        obs_arr = np_.asarray(obs, dtype=np_.float64)
        if obs_arr.ndim == 2 and obs_arr.shape[1] >= 2:
            if obs_arr.shape[1] == 2:
                min_d = np_.min(np_.linalg.norm(pts[:, None, :2] - obs_arr[None, :, :2], axis=2), axis=1)
            else:
                min_d = np_.min(np_.linalg.norm(pts[:, None, :3] - obs_arr[None, :, :3], axis=2), axis=1)
            slam_surf_term = -w_self * 0.5 * (np_.minimum(min_d, 0.15) / 0.030) ** 2

    surface_features = np_.column_stack((
        -0.5 * (moment_err_m / 0.012) ** 2,
        -0.5 * (np_.maximum(0.0, 0.15 - compression) / 0.16) ** 2,
        compression,
        w_self * v_app,
        w_self * v_opp,
        ac_surf_term,
        slam_surf_term,
    )).astype(np_.float32)

    # Compact 29-D feature vector (with 3 modality validity bits) for L1 MLP
    a_pk = a_sig[peak_idx]
    raw_feat = np_.array([
        J[0], J[1], J[2],
        L[0] * 100.0, L[1] * 100.0, L[2] * 100.0,
        j_mag, l_mag * 100.0,
        a_pk[0], a_pk[1], a_pk[2],
        float(a_mag[peak_idx]), float(alpha_mag[peak_idx]) * 0.01,
        peak_jerk * 0.001, pulse_ms * 0.01,
        v_pre, w_pre, v_post - v_pre, cmd_step_v, cmd_step_w,
        rho_k, float(J[2]) / max(j_horiz, 0.01),
        ac_snr * 0.1, ac_crest * 0.1, ac_high - ac_low, ac_cent,
        has_imu, has_enc, 1.0 if audio_present else 0.0,
    ], dtype=np_.float32)

    # Compact 13-D analytical physics invariants for H0 hypothesis calibration head
    phys_feat = np_.array([
        j_mag, l_mag * 100.0, float(a_mag[peak_idx]), peak_jerk * 0.001,
        pulse_ms * 0.01, rho_k, pre_speed, cmd_step_v, cmd_step_w,
        float(J[2]) / max(j_horiz, 0.01), ac_snr * 0.1, min_moment_err * 100.0,
        1.0 if is_top_like else 0.0,
    ], dtype=np_.float32)

    # Short fixed-length 20-step temporal window tensor (20, 14) centered around onset for L2 1D-TCN
    t_win = np_.linspace(onset_s - 0.050, onset_s + 0.050, 20)
    a_w = np_.column_stack([np_.interp(t_win, t, a_sig[:, ax]) for ax in range(3)]) * 0.1
    g_w = np_.column_stack([np_.interp(t_win, t, omega[:, ax]) for ax in range(3)])
    wv_w = np_.interp(t_win, t, wv)[:, None]
    ww_w = np_.interp(t_win, t, ww)[:, None]
    cv_w = np_.interp(t_win, t, cv)[:, None]
    cw_w = np_.interp(t_win, t, cw)[:, None]
    if audio_present:
        aud = np_.asarray(trial["audio"], dtype=np_.float64).ravel()
        fs = float(trial.get("audio_rate_hz", 16000.0))
        t_aud = float(t[0]) + np_.arange(len(aud)) / fs
        env_w = np_.interp(t_win, t_aud, np_.abs(aud))[:, None] * 4.0
    else:
        env_w = np_.zeros((20, 1), dtype=np_.float64)
    mask_cols = np_.broadcast_to(
        np_.array([[has_imu, has_enc, 1.0 if audio_present else 0.0]], dtype=np_.float64), (20, 3)
    )
    temporal_seq = np_.hstack((a_w, g_w, wv_w, ww_w, cv_w, cw_w, env_w, mask_cols)).astype(np_.float32)

    return {
        "raw_features": raw_feat,
        "physics_features": phys_feat,
        "surface_features": surface_features,
        "temporal_seq": temporal_seq,
        "impulse_6d": imp["impulse_6d"].astype(np_.float64),
        "onset_s": onset_s,
    }


# ------------------------------------------------------------------ C0, C1, C2, C3 (Classical)


class C0ThresholdIMU:
    """C0: Minimal threshold-based IMU detector (no motion history, CAD, or mic)."""

    model_id = "C0"
    family_name = "classical_threshold_imu"

    def __init__(self, *, windows: WindowConfig = WindowConfig(), body: MBot2RigidBody | None = None):
        self.windows = windows
        self.body = MBot2RigidBody.stock() if body is None else body
        self.cad_grid = build_cad_surface_grid()
        self._centroids = _region_centroids(self.cad_grid)

    @property
    def learned_param_count(self) -> int:
        return 0

    @property
    def learned_param_bytes(self) -> int:
        return 0

    def fit(self, train_trials: Sequence[Mapping[str, object]]) -> "C0ThresholdIMU":
        return self

    def predict(self, trial: Mapping[str, object], *, modality_mask=(1.0, 1.0, 1.0)) -> dict[str, object]:
        np_ = _require_numpy()
        t0 = time.perf_counter()
        t = np_.asarray(trial["t_s"], dtype=np_.float64)
        a_imu = np_.asarray(trial["accel_imu"], dtype=np_.float64)
        up = trial.get("up")
        grav = (9.80665 * np_.asarray(up, dtype=np_.float64)) if up is not None else np_.array([0.0, 0.0, 9.80665])
        a_dyn = a_imu - grav
        mags = np_.linalg.norm(a_dyn, axis=1)
        pk = int(np_.argmax(mags))
        peak_a = float(mags[pk])
        is_contact = peak_a >= 9.0
        hyp_probs = {h: 0.04 for h in HYPOTHESES}
        if is_contact:
            top_hyp = "stationary_obstacle"
            hyp_probs[top_hyp] = 0.80
        else:
            top_hyp = "internal_disturbance" if peak_a > 2.0 else "unknown"
            hyp_probs[top_hyp] = 0.80
        origin, slam_act = _hypothesis_to_origin_and_slam(top_hyp, is_contact)

        # Crude sector from opposite of peak linear acceleration direction
        reg_probs = {r: 1e-4 for r in SURFACE_REGIONS}
        if is_contact:
            a_vec = a_dyn[pk]
            sec = classify_sector(-a_vec * 0.08, -a_vec / max(peak_a, 1e-6), center_m=(0.0, 0.0, 0.0))
            if sec not in reg_probs:
                sec = "front"
            reg_probs[sec] = 1.0
            pt_out = tuple(float(v) for v in self._centroids[sec])
        else:
            sec = "none"
            pt_out = None
        s_reg = sum(reg_probs.values())
        reg_probs = {k: v / s_reg for k, v in reg_probs.items()}
        imp_est = np_.concatenate((self.body.mass_kg * a_dyn[pk] * 0.010, np_.zeros(3)))
        return {
            "is_contact": is_contact,
            "impact_origin": origin,
            "top_hypothesis": top_hyp,
            "hypothesis_probabilities": hyp_probs,
            "slam_action": slam_act,
            "contact_point_m": pt_out,
            "impact_sector": sec,
            "region_probabilities": reg_probs,
            "impulse_6d": tuple(float(v) for v in imp_est),
            "inference_ms": (time.perf_counter() - t0) * 1e3,
        }


class C1MomentumObserver:
    """C1: Momentum observer (disturbance impulse J_ext / L_ext with coarse hull)."""

    model_id = "C1"
    family_name = "classical_momentum_observer"

    def __init__(self, *, windows: WindowConfig = WindowConfig(), body: MBot2RigidBody | None = None):
        self.windows = windows
        self.body = MBot2RigidBody.stock() if body is None else body

    @property
    def learned_param_count(self) -> int:
        return 0

    @property
    def learned_param_bytes(self) -> int:
        return 0

    def fit(self, train_trials: Sequence[Mapping[str, object]]) -> "C1MomentumObserver":
        return self

    def predict(self, trial: Mapping[str, object], *, modality_mask=(1.0, 1.0, 1.0)) -> dict[str, object]:
        t0 = time.perf_counter()
        est = estimate_impact_6d(
            trial["t_s"], trial["accel_imu"], trial["gyro"],
            cmd_v_m_s=trial.get("cmd_v_m_s"), cmd_w_rad_s=trial.get("cmd_w_rad_s"),
            wheel_v_m_s=trial.get("wheel_v_m_s"), wheel_w_rad_s=trial.get("wheel_w_rad_s"),
            up=trial.get("up"), mode="A2", windows=self.windows, body=self.body,
        )
        reg_probs = {r: est.sector_probabilities.get(r, 1e-6) for r in SURFACE_REGIONS}
        s = sum(reg_probs.values())
        reg_probs = {k: v / s for k, v in reg_probs.items()}
        return {
            "is_contact": est.is_contact,
            "impact_origin": est.impact_origin,
            "top_hypothesis": est.top_hypothesis,
            "hypothesis_probabilities": est.hypothesis_probabilities,
            "slam_action": est.slam_action,
            "contact_point_m": est.contact_point_map_m,
            "impact_sector": est.impact_sector,
            "region_probabilities": reg_probs,
            "impulse_6d": est.impulse_6d,
            "inference_ms": (time.perf_counter() - t0) * 1e3,
        }


class C2CADInverseDynamics:
    """C2: CAD-constrained mechanical inverse dynamics (L = r x J on CAD hull, no mic/motion prior)."""

    model_id = "C2"
    family_name = "classical_cad_inverse_dynamics"

    def __init__(self, *, windows: WindowConfig = WindowConfig(), body: MBot2RigidBody | None = None):
        self.windows = windows
        self.body = MBot2RigidBody.stock() if body is None else body
        self.cad_grid = build_cad_surface_grid()

    @property
    def learned_param_count(self) -> int:
        return 0

    @property
    def learned_param_bytes(self) -> int:
        return 0

    def fit(self, train_trials: Sequence[Mapping[str, object]]) -> "C2CADInverseDynamics":
        return self

    def predict(self, trial: Mapping[str, object], *, modality_mask=(1.0, 1.0, 1.0)) -> dict[str, object]:
        t0 = time.perf_counter()
        est = estimate_impact_6d(
            trial["t_s"], trial["accel_imu"], trial["gyro"],
            up=trial.get("up"), mode="A0", windows=self.windows, body=self.body, surface_grid=self.cad_grid,
        )
        reg_probs = {r: est.sector_probabilities.get(r, 1e-6) for r in SURFACE_REGIONS}
        s = sum(reg_probs.values())
        reg_probs = {k: v / s for k, v in reg_probs.items()}
        return {
            "is_contact": est.is_contact,
            "impact_origin": est.impact_origin,
            "top_hypothesis": est.top_hypothesis,
            "hypothesis_probabilities": est.hypothesis_probabilities,
            "slam_action": est.slam_action,
            "contact_point_m": est.contact_point_map_m,
            "impact_sector": est.impact_sector,
            "region_probabilities": reg_probs,
            "impulse_6d": est.impulse_6d,
            "inference_ms": (time.perf_counter() - t0) * 1e3,
        }


class ClassicalBayesianEstimator:
    """C3: Bayesian multimodal estimator over CAD surface + motion history + acoustics."""

    model_id = "C3"
    family_name = "classical_bayesian"

    def __init__(self, *, mode: str = "A4", windows: WindowConfig = WindowConfig(), body: MBot2RigidBody | None = None):
        self.mode = mode
        self.windows = windows
        self.body = MBot2RigidBody.stock() if body is None else body
        self.cad_grid = build_cad_surface_grid()

    @property
    def learned_param_count(self) -> int:
        return 0

    @property
    def learned_param_bytes(self) -> int:
        return 0

    def fit(self, train_trials: Sequence[Mapping[str, object]]) -> "ClassicalBayesianEstimator":
        return self

    def predict(self, trial: Mapping[str, object], *, modality_mask=(1.0, 1.0, 1.0)) -> dict[str, object]:
        t0 = time.perf_counter()
        est = estimate_impact_6d(
            trial["t_s"], trial["accel_imu"], trial["gyro"],
            cmd_v_m_s=trial.get("cmd_v_m_s") if modality_mask[1] > 0.5 else None,
            cmd_w_rad_s=trial.get("cmd_w_rad_s") if modality_mask[1] > 0.5 else None,
            wheel_v_m_s=trial.get("wheel_v_m_s") if modality_mask[1] > 0.5 else None,
            wheel_w_rad_s=trial.get("wheel_w_rad_s") if modality_mask[1] > 0.5 else None,
            up=trial.get("up"),
            audio=trial.get("audio") if modality_mask[2] > 0.5 else None,
            audio_rate_hz=float(trial.get("audio_rate_hz", 16000.0)),
            slam_obstacles_body=trial.get("slam_obstacles_body"),
            mode=self.mode, windows=self.windows, body=self.body, surface_grid=self.cad_grid,
        )
        reg_probs = {r: est.sector_probabilities.get(r, 1e-6) for r in SURFACE_REGIONS}
        s = sum(reg_probs.values())
        reg_probs = {k: v / s for k, v in reg_probs.items()}
        return {
            "is_contact": est.is_contact,
            "impact_origin": est.impact_origin,
            "top_hypothesis": est.top_hypothesis,
            "hypothesis_probabilities": est.hypothesis_probabilities,
            "slam_action": est.slam_action,
            "contact_point_m": est.contact_point_map_m,
            "impact_sector": est.impact_sector,
            "region_probabilities": reg_probs,
            "impulse_6d": est.impulse_6d,
            "inference_ms": (time.perf_counter() - t0) * 1e3,
        }


# ------------------------------------------------------------------ L1 (Feature FP32 MLP) & L2 (1D TCN)


class LearnedFP32Estimator:
    """L1: Feature-based FP32 MLP predicting probability map over 3D chassis regions + 6D impulse + class."""

    model_id = "L1"
    family_name = "learned_fp32"

    def __init__(
        self,
        *,
        hidden_dim: int = 24,
        seed: int = 127,
        windows: WindowConfig = WindowConfig(),
        body: MBot2RigidBody | None = None,
    ):
        self.hidden_dim = hidden_dim
        self.seed = seed
        self.windows = windows
        self.body = MBot2RigidBody.stock() if body is None else body
        self.cad_grid = build_cad_surface_grid()
        self._centroids = _region_centroids(self.cad_grid)
        self._mean = None
        self._std = None
        self._w1 = None
        self._b1 = None
        self._w_hyp = None
        self._b_hyp = None
        self._w_reg = None
        self._b_reg = None
        self._w_imp = None
        self._b_imp = None

    @property
    def learned_param_count(self) -> int:
        arrays = (self._mean, self._std, self._w1, self._b1, self._w_hyp, self._b_hyp,
                  self._w_reg, self._b_reg, self._w_imp, self._b_imp)
        return int(sum(a.size for a in arrays if a is not None))

    @property
    def learned_param_bytes(self) -> int:
        return self.learned_param_count * 4

    def fit(self, train_trials: Sequence[Mapping[str, object]], *, epochs: int = 220, lr: float = 0.04) -> "LearnedFP32Estimator":
        np_ = _require_numpy()
        rng = np_.random.default_rng(self.seed)
        bundles = [extract_trial_physics_bundle(tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid)
                   for tr in train_trials]
        X = np_.vstack([b["raw_features"] for b in bundles]).astype(np_.float32)
        y_hyp = np_.array([
            HYPOTHESIS_TO_IDX.get(str(tr.get("expected_hypothesis", "unknown")), HYPOTHESIS_TO_IDX["unknown"])
            for tr in train_trials
        ], dtype=np_.int64)
        pos_mask = np_.array([bool(tr["is_contact"]) for tr in train_trials], dtype=bool)
        y_reg = np_.array([
            REGION_TO_IDX.get(str(tr.get("impact_sector", "front")), 0) for tr in train_trials
        ], dtype=np_.int64)
        y_imp = np_.array([
            tr["impulse_6d"] if tr.get("impulse_6d") is not None else [0.0] * 6 for tr in train_trials
        ], dtype=np_.float32)

        self._mean = np_.mean(X, axis=0).astype(np_.float32)
        self._std = np_.maximum(np_.std(X, axis=0), 1e-4).astype(np_.float32)
        Xn = ((X - self._mean) / self._std).astype(np_.float32)

        n_samples, d_in = Xn.shape
        h = self.hidden_dim
        n_cls = len(HYPOTHESES)
        n_reg = len(SURFACE_REGIONS)
        self._w1 = rng.normal(0.0, 1.0 / math.sqrt(d_in), size=(d_in, h)).astype(np_.float32)
        self._b1 = np_.zeros(h, dtype=np_.float32)
        self._w_hyp = np_.zeros((h, n_cls), dtype=np_.float32)
        self._b_hyp = np_.zeros(n_cls, dtype=np_.float32)
        self._w_reg = np_.zeros((h, n_reg), dtype=np_.float32)
        self._b_reg = np_.zeros(n_reg, dtype=np_.float32)

        oh_hyp = np_.eye(n_cls, dtype=np_.float32)[y_hyp]
        oh_reg = np_.eye(n_reg, dtype=np_.float32)[y_reg]
        pos_f = pos_mask.astype(np_.float32)[:, None]
        n_pos = max(float(np_.sum(pos_mask)), 1.0)
        wd = np_.float32(3e-3)

        # Joint FP32 multi-task training: 6-hypothesis head + 3D surface region probability map head
        for _ in range(epochs):
            a1 = np_.tanh(Xn @ self._w1 + self._b1)
            p_hyp = _softmax_rows((a1 @ self._w_hyp + self._b_hyp).astype(np_.float64)).astype(np_.float32)
            p_reg = _softmax_rows((a1 @ self._w_reg + self._b_reg).astype(np_.float64)).astype(np_.float32)
            d_hyp = (p_hyp - oh_hyp) / np_.float32(n_samples)
            d_reg = ((p_reg - oh_reg) * pos_f) / np_.float32(n_pos)

            self._w_hyp -= np_.float32(lr) * (a1.T @ d_hyp + wd * self._w_hyp)
            self._b_hyp -= np_.float32(lr) * np_.sum(d_hyp, axis=0)
            self._w_reg -= np_.float32(lr) * (a1.T @ d_reg + wd * self._w_reg)
            self._b_reg -= np_.float32(lr) * np_.sum(d_reg, axis=0)

            da1 = d_hyp @ self._w_hyp.T + d_reg @ self._w_reg.T
            dz1 = da1 * (1.0 - a1 * a1)
            self._w1 -= np_.float32(lr) * (Xn.T @ dz1 + wd * self._w1)
            self._b1 -= np_.float32(lr) * np_.sum(dz1, axis=0)

        a1_f = np_.tanh(Xn @ self._w1 + self._b1)
        phi = np_.hstack((Xn, a1_f, np_.ones((n_samples, 1), dtype=np_.float32))).astype(np_.float64)
        reg = np_.eye(phi.shape[1], dtype=np_.float64) * 2.5
        reg[-1, -1] = 1e-6
        coef_imp = np_.linalg.solve(phi.T @ phi + reg, phi.T @ y_imp.astype(np_.float64))
        self._w_imp = coef_imp[:-1].astype(np_.float32)
        self._b_imp = coef_imp[-1].astype(np_.float32)
        return self

    def predict(self, trial: Mapping[str, object], *, modality_mask=(1.0, 1.0, 1.0)) -> dict[str, object]:
        np_ = _require_numpy()
        t0 = time.perf_counter()
        bundle = extract_trial_physics_bundle(
            trial, windows=self.windows, body=self.body, cad_grid=self.cad_grid, modality_mask=modality_mask
        )
        xn = ((bundle["raw_features"] - self._mean) / self._std).astype(np_.float32)
        a1 = np_.tanh(xn @ self._w1 + self._b1)
        p_hyp = _softmax_rows((a1 @ self._w_hyp + self._b_hyp).astype(np_.float64))
        p_reg = _softmax_rows((a1 @ self._w_reg + self._b_reg).astype(np_.float64))

        top_hyp = HYPOTHESES[int(np_.argmax(p_hyp))]
        is_contact = bool(float(p_hyp[0] + p_hyp[1] + p_hyp[2]) >= 0.5)
        origin, slam_act = _hypothesis_to_origin_and_slam(top_hyp, is_contact)

        reg_probs = {r: float(p) for r, p in zip(SURFACE_REGIONS, p_reg)}
        if is_contact:
            sec = SURFACE_REGIONS[int(np_.argmax(p_reg))]
            # MAP surface region centroid (stays on exterior chassis surface, never averaged inside!)
            pt_out = tuple(float(v) for v in self._centroids[sec])
        else:
            sec = "none"
            pt_out = None

        phi = np_.concatenate((xn, a1)).astype(np_.float32)
        imp_hat = (phi @ self._w_imp + self._b_imp).astype(np_.float64)
        return {
            "is_contact": is_contact,
            "impact_origin": origin,
            "top_hypothesis": top_hyp,
            "hypothesis_probabilities": {h: float(p) for h, p in zip(HYPOTHESES, p_hyp)},
            "slam_action": slam_act,
            "contact_point_m": pt_out,
            "impact_sector": sec,
            "region_probabilities": reg_probs,
            "impulse_6d": tuple(float(v) for v in imp_hat),
            "inference_ms": (time.perf_counter() - t0) * 1e3,
        }


class CompactTCNFP32Estimator:
    """L2: Compact 1D temporal CNN (pure NumPy FP32) over short rolling windows w/ modality masks."""

    model_id = "L2"
    family_name = "learned_tcn_fp32"

    def __init__(
        self,
        *,
        channels: int = 12,
        kernel_size: int = 5,
        seed: int = 211,
        windows: WindowConfig = WindowConfig(),
        body: MBot2RigidBody | None = None,
    ):
        self.channels = channels
        self.kernel_size = kernel_size
        self.seed = seed
        self.windows = windows
        self.body = MBot2RigidBody.stock() if body is None else body
        self.cad_grid = build_cad_surface_grid()
        self._centroids = _region_centroids(self.cad_grid)
        self._conv_w = None
        self._conv_b = None
        self._w_hyp = None
        self._b_hyp = None
        self._w_reg = None
        self._b_reg = None
        self._w_imp = None
        self._b_imp = None

    @property
    def learned_param_count(self) -> int:
        arrays = (self._conv_w, self._conv_b, self._w_hyp, self._b_hyp,
                  self._w_reg, self._b_reg, self._w_imp, self._b_imp)
        return int(sum(a.size for a in arrays if a is not None))

    @property
    def learned_param_bytes(self) -> int:
        return self.learned_param_count * 4

    def _conv_pool(self, seq_batch):
        """Pure-NumPy 1D temporal conv + global mean/max pooling -> (N, 2*C) FP32."""
        np_ = _require_numpy()
        # seq_batch: (N, T, Cin), conv_w: (K, Cin, Cout)
        n, t_len, c_in = seq_batch.shape
        k = self.kernel_size
        out_t = t_len - k + 1
        # Im2col view via slicing (fast and allocation-light for T=20, K=5)
        windows = np_.stack([seq_batch[:, i:i + out_t, :] for i in range(k)], axis=2)  # (N, out_t, K, Cin)
        flat = windows.reshape(n, out_t, k * c_in)
        w_mat = self._conv_w.reshape(k * c_in, self.channels)
        act = np_.tanh(flat @ w_mat + self._conv_b)  # (N, out_t, Cout)
        return np_.concatenate((np_.mean(act, axis=1), np_.max(act, axis=1)), axis=1).astype(np_.float32)

    def fit(self, train_trials: Sequence[Mapping[str, object]], *, epochs: int = 180, lr: float = 0.05) -> "CompactTCNFP32Estimator":
        np_ = _require_numpy()
        rng = np_.random.default_rng(self.seed)
        bundles = [extract_trial_physics_bundle(tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid)
                   for tr in train_trials]
        seqs = np_.stack([b["temporal_seq"] for b in bundles], axis=0).astype(np_.float32)  # (N, 20, 14)
        n_samples, _, c_in = seqs.shape

        # Fixed random-projection 1D temporal filterbank (compact FP32) + trained linear/softmax readout heads
        self._conv_w = rng.normal(0.0, 1.0 / math.sqrt(self.kernel_size * c_in),
                                  size=(self.kernel_size, c_in, self.channels)).astype(np_.float32)
        self._conv_b = np_.zeros(self.channels, dtype=np_.float32)
        feat = self._conv_pool(seqs)  # (N, 2*C)
        d_f = feat.shape[1]

        y_hyp = np_.array([
            HYPOTHESIS_TO_IDX.get(str(tr.get("expected_hypothesis", "unknown")), HYPOTHESIS_TO_IDX["unknown"])
            for tr in train_trials
        ], dtype=np_.int64)
        pos_mask = np_.array([bool(tr["is_contact"]) for tr in train_trials], dtype=bool)
        y_reg = np_.array([
            REGION_TO_IDX.get(str(tr.get("impact_sector", "front")), 0) for tr in train_trials
        ], dtype=np_.int64)
        y_imp = np_.array([
            tr["impulse_6d"] if tr.get("impulse_6d") is not None else [0.0] * 6 for tr in train_trials
        ], dtype=np_.float32)

        n_cls, n_reg = len(HYPOTHESES), len(SURFACE_REGIONS)
        self._w_hyp = np_.zeros((d_f, n_cls), dtype=np_.float32)
        self._b_hyp = np_.zeros(n_cls, dtype=np_.float32)
        self._w_reg = np_.zeros((d_f, n_reg), dtype=np_.float32)
        self._b_reg = np_.zeros(n_reg, dtype=np_.float32)
        oh_hyp = np_.eye(n_cls, dtype=np_.float32)[y_hyp]
        oh_reg = np_.eye(n_reg, dtype=np_.float32)[y_reg]
        pos_f = pos_mask.astype(np_.float32)[:, None]
        n_pos = max(float(np_.sum(pos_mask)), 1.0)
        wd = np_.float32(5e-3)

        for _ in range(epochs):
            p_hyp = _softmax_rows((feat @ self._w_hyp + self._b_hyp).astype(np_.float64)).astype(np_.float32)
            p_reg = _softmax_rows((feat @ self._w_reg + self._b_reg).astype(np_.float64)).astype(np_.float32)
            d_hyp = (p_hyp - oh_hyp) / np_.float32(n_samples)
            d_reg = ((p_reg - oh_reg) * pos_f) / np_.float32(n_pos)
            self._w_hyp -= np_.float32(lr) * (feat.T @ d_hyp + wd * self._w_hyp)
            self._b_hyp -= np_.float32(lr) * np_.sum(d_hyp, axis=0)
            self._w_reg -= np_.float32(lr) * (feat.T @ d_reg + wd * self._w_reg)
            self._b_reg -= np_.float32(lr) * np_.sum(d_reg, axis=0)

        phi = np_.hstack((feat, np_.ones((n_samples, 1), dtype=np_.float32))).astype(np_.float64)
        reg = np_.eye(phi.shape[1], dtype=np_.float64) * 2.0
        reg[-1, -1] = 1e-6
        coef = np_.linalg.solve(phi.T @ phi + reg, phi.T @ y_imp.astype(np_.float64))
        self._w_imp = coef[:-1].astype(np_.float32)
        self._b_imp = coef[-1].astype(np_.float32)
        return self

    def predict(self, trial: Mapping[str, object], *, modality_mask=(1.0, 1.0, 1.0)) -> dict[str, object]:
        np_ = _require_numpy()
        t0 = time.perf_counter()
        bundle = extract_trial_physics_bundle(
            trial, windows=self.windows, body=self.body, cad_grid=self.cad_grid, modality_mask=modality_mask
        )
        feat = self._conv_pool(bundle["temporal_seq"][None, :, :])[0]
        p_hyp = _softmax_rows((feat @ self._w_hyp + self._b_hyp).astype(np_.float64))
        p_reg = _softmax_rows((feat @ self._w_reg + self._b_reg).astype(np_.float64))
        top_hyp = HYPOTHESES[int(np_.argmax(p_hyp))]
        is_contact = bool(float(p_hyp[0] + p_hyp[1] + p_hyp[2]) >= 0.5)
        origin, slam_act = _hypothesis_to_origin_and_slam(top_hyp, is_contact)
        reg_probs = {r: float(p) for r, p in zip(SURFACE_REGIONS, p_reg)}
        if is_contact:
            sec = SURFACE_REGIONS[int(np_.argmax(p_reg))]
            pt_out = tuple(float(v) for v in self._centroids[sec])
        else:
            sec = "none"
            pt_out = None
        imp_hat = (feat @ self._w_imp + self._b_imp).astype(np_.float64)
        return {
            "is_contact": is_contact,
            "impact_origin": origin,
            "top_hypothesis": top_hyp,
            "hypothesis_probabilities": {h: float(p) for h, p in zip(HYPOTHESES, p_hyp)},
            "slam_action": slam_act,
            "contact_point_m": pt_out,
            "impact_sector": sec,
            "region_probabilities": reg_probs,
            "impulse_6d": tuple(float(v) for v in imp_hat),
            "inference_ms": (time.perf_counter() - t0) * 1e3,
        }


# ------------------------------------------------------------------ H0 (Hybrid Physics + Learned)


class HybridPhysicsLearnedEstimator:
    """H0: Classical C3 analytical physics residuals + learned FP32 calibration weights."""

    model_id = "H0"
    family_name = "hybrid_physics_learned"

    def __init__(
        self,
        *,
        use_slam_prior: bool = False,
        windows: WindowConfig = WindowConfig(),
        body: MBot2RigidBody | None = None,
    ):
        self.use_slam_prior = use_slam_prior
        self.windows = windows
        self.body = MBot2RigidBody.stock() if body is None else body
        self.cad_grid = build_cad_surface_grid()
        self._p_mean = None
        self._p_std = None
        self._w_hyp = None
        self._b_hyp = None
        self._w_surface = None

    @property
    def learned_param_count(self) -> int:
        arrays = (self._p_mean, self._p_std, self._w_hyp, self._b_hyp, self._w_surface)
        return int(sum(a.size for a in arrays if a is not None))

    @property
    def learned_param_bytes(self) -> int:
        return self.learned_param_count * 4

    def fit(self, train_trials: Sequence[Mapping[str, object]], *, epochs: int = 240, lr: float = 0.08) -> "HybridPhysicsLearnedEstimator":
        np_ = _require_numpy()
        bundles = [
            extract_trial_physics_bundle(
                tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid, use_slam_prior=self.use_slam_prior
            )
            for tr in train_trials
        ]
        Xp = np_.vstack([b["physics_features"] for b in bundles]).astype(np_.float32)
        y_hyp = np_.array([
            HYPOTHESIS_TO_IDX.get(str(tr.get("expected_hypothesis", "unknown")), HYPOTHESIS_TO_IDX["unknown"])
            for tr in train_trials
        ], dtype=np_.int64)
        self._p_mean = np_.mean(Xp, axis=0).astype(np_.float32)
        self._p_std = np_.maximum(np_.std(Xp, axis=0), 1e-4).astype(np_.float32)
        Xpn = ((Xp - self._p_mean) / self._p_std).astype(np_.float32)

        n_samples, d_p = Xpn.shape
        n_cls = len(HYPOTHESES)
        self._w_hyp = np_.zeros((d_p, n_cls), dtype=np_.float32)
        self._b_hyp = np_.zeros(n_cls, dtype=np_.float32)
        one_hot = np_.eye(n_cls, dtype=np_.float32)[y_hyp]
        for _ in range(epochs):
            probs = _softmax_rows((Xpn @ self._w_hyp + self._b_hyp).astype(np_.float64)).astype(np_.float32)
            diff = (probs - one_hot) / np_.float32(n_samples)
            self._w_hyp -= np_.float32(lr) * (Xpn.T @ diff + np_.float32(5e-3) * self._w_hyp)
            self._b_hyp -= np_.float32(lr) * np_.sum(diff, axis=0)

        w_surf = np_.array([1.0, 1.0, 1.8, 2.4, 1.2, 1.0, 1.0 if self.use_slam_prior else 0.0], dtype=np_.float64)
        pts = self.cad_grid.points_m
        pos_items = []
        for b, tr in zip(bundles, train_trials):
            if tr["is_contact"] and tr.get("contact_point_body_m") is not None:
                gt_pt = np_.asarray(tr["contact_point_body_m"], dtype=np_.float64)
                d2 = np_.sum((pts - gt_pt[None, :]) ** 2, axis=1)
                target_p = _softmax_rows((-d2 / (2.0 * 0.015 ** 2))[None, :])[0]
                pos_items.append((b["surface_features"].astype(np_.float64), target_p))

        if pos_items:
            prior_w = w_surf.copy()
            for _ in range(60):
                grad = np_.zeros_like(w_surf)
                for sf, target_p in pos_items:
                    pred_p = _softmax_rows((sf @ w_surf)[None, :])[0]
                    grad += sf.T @ (pred_p - target_p)
                grad = grad / len(pos_items) + 0.25 * (w_surf - prior_w)
                grad = np_.clip(grad, -5.0, 5.0)
                w_surf = np_.clip(w_surf - 0.01 * grad, 0.2, 6.0)
                w_surf[0] = max(w_surf[0], 0.85)  # preserve mechanical L = r x J constraint dominance
                if not self.use_slam_prior:
                    w_surf[-1] = 0.0
        self._w_surface = w_surf.astype(np_.float32)
        return self

    def predict(self, trial: Mapping[str, object], *, modality_mask=(1.0, 1.0, 1.0)) -> dict[str, object]:
        np_ = _require_numpy()
        t0 = time.perf_counter()
        bundle = extract_trial_physics_bundle(
            trial, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
            use_slam_prior=self.use_slam_prior, modality_mask=modality_mask,
        )
        xpn = ((bundle["physics_features"] - self._p_mean) / self._p_std).astype(np_.float32)
        p_hyp = _softmax_rows((xpn @ self._w_hyp + self._b_hyp).astype(np_.float64))
        top_hyp = HYPOTHESES[int(np_.argmax(p_hyp))]
        j_mag = float(np_.linalg.norm(bundle["impulse_6d"][:3]))
        is_contact = bool(float(p_hyp[0] + p_hyp[1] + p_hyp[2]) >= 0.5 and j_mag >= 0.022)
        origin, slam_act = _hypothesis_to_origin_and_slam(top_hyp, is_contact)

        logits_s = bundle["surface_features"].astype(np_.float64) @ self._w_surface.astype(np_.float64)
        p_surf = _softmax_rows(logits_s[None, :])[0]
        reg_probs = {r: 0.0 for r in SURFACE_REGIONS}
        for sec_name, pr in zip(self.cad_grid.sectors, p_surf):
            if sec_name in reg_probs:
                reg_probs[sec_name] += float(pr)
        s = max(sum(reg_probs.values()), 1e-9)
        reg_probs = {k: v / s for k, v in reg_probs.items()}

        if is_contact:
            best_i = int(np_.argmax(p_surf))
            pt_out = tuple(float(v) for v in self.cad_grid.points_m[best_i])
            sec = max(reg_probs.items(), key=lambda kv: kv[1])[0]
        else:
            pt_out = None
            sec = "none"

        return {
            "is_contact": is_contact,
            "impact_origin": origin,
            "top_hypothesis": top_hyp,
            "hypothesis_probabilities": {h: float(p) for h, p in zip(HYPOTHESES, p_hyp)},
            "slam_action": slam_act,
            "contact_point_m": pt_out,
            "impact_sector": sec,
            "region_probabilities": reg_probs,
            "impulse_6d": tuple(float(v) for v in bundle["impulse_6d"]),
            "inference_ms": (time.perf_counter() - t0) * 1e3,
        }


# ------------------------------------------------------------------ Event-triggered pipeline wrapper


class EventTriggeredImpactPipeline:
    """Lightweight continuous trigger that invokes the full 6D localizer only on shock candidates."""

    def __init__(
        self,
        estimator,
        *,
        accel_trigger_m_s2: float = 3.2,
        gyro_trigger_rad_s: float = 1.5,
    ):
        self.estimator = estimator
        self.accel_trigger_m_s2 = accel_trigger_m_s2
        self.gyro_trigger_rad_s = gyro_trigger_rad_s
        self.total_checked = 0
        self.total_triggered = 0

    def trigger_check(self, trial: Mapping[str, object]) -> bool:
        """O(N) lightweight screening check using raw IMU deviation from gravity."""
        np_ = _require_numpy()
        a_imu = np_.asarray(trial["accel_imu"], dtype=np_.float64)
        gyro = np_.asarray(trial["gyro"], dtype=np_.float64)
        up = trial.get("up")
        grav = (9.80665 * np_.asarray(up, dtype=np_.float64)) if up is not None else np_.array([0.0, 0.0, 9.80665])
        a_peak = float(np_.max(np_.linalg.norm(a_imu - grav, axis=1)))
        g_peak = float(np_.max(np_.linalg.norm(gyro, axis=1)))
        return (a_peak >= self.accel_trigger_m_s2) or (g_peak >= self.gyro_trigger_rad_s)

    def process(self, trial: Mapping[str, object], *, modality_mask=(1.0, 1.0, 1.0)) -> dict[str, object]:
        t0 = time.perf_counter()
        self.total_checked += 1
        if not self.trigger_check(trial):
            return {
                "triggered": False,
                "is_contact": False,
                "impact_origin": "no_contact",
                "top_hypothesis": "unknown",
                "slam_action": "none",
                "contact_point_m": None,
                "impact_sector": "none",
                "inference_ms": (time.perf_counter() - t0) * 1e3,
            }
        self.total_triggered += 1
        out = dict(self.estimator.predict(trial, modality_mask=modality_mask))
        out["triggered"] = True
        return out


# ------------------------------------------------------------------ Calibration metrics & Benchmark


def _angle_deg(v1, v2) -> float:
    np_ = _require_numpy()
    a = np_.asarray(v1, dtype=np_.float64)
    b = np_.asarray(v2, dtype=np_.float64)
    na, nb = float(np_.linalg.norm(a)), float(np_.linalg.norm(b))
    if na < 1e-9 or nb < 1e-9:
        return 180.0
    return float(math.degrees(math.acos(max(-1.0, min(1.0, float(np_.dot(a, b) / (na * nb)))))))


def _calibration_metrics(prob_rows: Sequence[Sequence[float]], labels: Sequence[int], n_bins: int = 5) -> dict[str, float | None]:
    """Compute multiclass Brier score, negative log-likelihood (NLL), and top-1 ECE."""
    np_ = _require_numpy()
    if not prob_rows:
        return {"brier_score": None, "nll": None, "ece": None}
    P = np_.asarray(prob_rows, dtype=np_.float64)
    y = np_.asarray(labels, dtype=np_.int64)
    n, k = P.shape
    oh = np_.eye(k, dtype=np_.float64)[y]
    brier = float(np_.mean(np_.sum((P - oh) ** 2, axis=1)))
    p_true = np_.clip(P[np_.arange(n), y], 1e-9, 1.0)
    nll = float(-np_.mean(np_.log(p_true)))

    conf = np_.max(P, axis=1)
    pred = np_.argmax(P, axis=1)
    acc = (pred == y).astype(np_.float64)
    ece = 0.0
    edges = np_.linspace(0.0, 1.0, n_bins + 1)
    for lo, hi in zip(edges[:-1], edges[1:]):
        mask = (conf >= lo) & (conf <= hi if hi == 1.0 else conf < hi)
        if np_.any(mask):
            ece += (float(np_.sum(mask)) / n) * abs(float(np_.mean(acc[mask])) - float(np_.mean(conf[mask])))
    return {"brier_score": round(brier, 4), "nll": round(nll, 4), "ece": round(ece, 4)}


def compare_three_estimator_families(
    train_trials: Sequence[Mapping[str, object]],
    test_trials: Sequence[Mapping[str, object]],
    *,
    windows: WindowConfig = WindowConfig(),
    use_slam_prior: bool = False,
    model_ids: Sequence[str] = PRIORITY_MODEL_IDS,
) -> dict[str, object]:
    """Compare C0-C3 (classical), L1-L2 (learned FP32), and H0 (hybrid) on identical splits."""
    np_ = _require_numpy()
    body = MBot2RigidBody.stock()
    registry = {
        "C0": C0ThresholdIMU(windows=windows, body=body),
        "C1": C1MomentumObserver(windows=windows, body=body),
        "C2": C2CADInverseDynamics(windows=windows, body=body),
        "C3": ClassicalBayesianEstimator(mode="A5" if use_slam_prior else "A4", windows=windows, body=body),
        "L1": LearnedFP32Estimator(windows=windows, body=body),
        "L2": CompactTCNFP32Estimator(windows=windows, body=body),
        "H0": HybridPhysicsLearnedEstimator(use_slam_prior=use_slam_prior, windows=windows, body=body),
    }

    neg_duration_s = sum(
        float(tr["t_s"][-1] - tr["t_s"][0]) for tr in test_trials if not tr["is_contact"] and len(tr["t_s"]) > 1
    )
    neg_hours = max(neg_duration_s / 3600.0, 1e-9)

    models_report: dict[str, dict[str, object]] = {}
    for mid in model_ids:
        est = registry[mid]
        t_fit0 = time.perf_counter()
        est.fit(train_trials)
        fit_ms = (time.perf_counter() - t_fit0) * 1e3

        tp = fp = tn = fn = 0
        hyp_ok = origin_ok = slam_ok = sec_ok = sec_n = 0
        loc_cm = []
        dir_deg = []
        lin_errs = []
        ang_errs = []
        lat_ms = []
        neg_by_kind: dict[str, list[int]] = {}
        hyp_prob_rows = []
        hyp_labels = []
        reg_prob_rows = []
        reg_labels = []

        for tr in test_trials:
            pred = est.predict(tr)
            lat_ms.append(float(pred["inference_ms"]))
            gt_contact = bool(tr["is_contact"])
            gt_hyp = str(tr.get("expected_hypothesis", "unknown"))
            if gt_hyp in HYPOTHESIS_TO_IDX:
                hyp_prob_rows.append([float(pred["hypothesis_probabilities"].get(h, 0.0)) for h in HYPOTHESES])
                hyp_labels.append(HYPOTHESIS_TO_IDX[gt_hyp])
            if pred["top_hypothesis"] == gt_hyp:
                hyp_ok += 1
            if pred["impact_origin"] == tr.get("impact_origin"):
                origin_ok += 1
            if pred["slam_action"] == tr.get("expected_slam_action"):
                slam_ok += 1
            if gt_contact:
                if pred["is_contact"]:
                    tp += 1
                    gt_pt = np_.asarray(tr["contact_point_body_m"], dtype=np_.float64)
                    pr_pt = np_.asarray(pred["contact_point_m"], dtype=np_.float64)
                    loc_cm.append(float(np_.linalg.norm(pr_pt - gt_pt) * 100.0))
                    gt_imp = np_.asarray(tr["impulse_6d"], dtype=np_.float64)
                    pr_imp = np_.asarray(pred["impulse_6d"], dtype=np_.float64)
                    dir_deg.append(_angle_deg(pr_imp[:3], gt_imp[:3]))
                    lin_errs.append(pr_imp[:3] - gt_imp[:3])
                    ang_errs.append(pr_imp[3:] - gt_imp[3:])
                    sec_n += 1
                    gt_sec = str(tr.get("impact_sector", "front"))
                    if pred["impact_sector"] == gt_sec:
                        sec_ok += 1
                    if gt_sec in REGION_TO_IDX:
                        reg_prob_rows.append([float(pred["region_probabilities"].get(r, 0.0)) for r in SURFACE_REGIONS])
                        reg_labels.append(REGION_TO_IDX[gt_sec])
                else:
                    fn += 1
            else:
                kind = str(tr.get("scenario_kind", "unknown"))
                neg_by_kind.setdefault(kind, []).append(int(pred["is_contact"]))
                if pred["is_contact"]:
                    fp += 1
                else:
                    tn += 1

        def _rmse(arr_list):
            if not arr_list:
                return None
            a = np_.asarray(arr_list, dtype=np_.float64)
            return round(float(np_.sqrt(np_.mean(a * a))), 5)

        models_report[mid] = {
            "model_id": mid,
            "family_name": est.family_name,
            "tp": tp,
            "fp": fp,
            "tn": tn,
            "fn": fn,
            "tpr": round(tp / max(tp + fn, 1), 4),
            "fpr": round(fp / max(fp + tn, 1), 4),
            "false_alarms_per_sim_hour": round(fp / neg_hours, 1),
            "fpr_by_negative_scenario": {k: round(sum(v) / len(v), 4) for k, v in sorted(neg_by_kind.items())},
            "contact_loc_mean_cm": round(float(np_.mean(loc_cm)), 3) if loc_cm else None,
            "contact_loc_median_cm": round(float(np_.median(loc_cm)), 3) if loc_cm else None,
            "direction_error_mean_deg": round(float(np_.mean(dir_deg)), 3) if dir_deg else None,
            "linear_impulse_rmse_ns": _rmse(lin_errs),
            "angular_impulse_rmse_nms": _rmse(ang_errs),
            "sector_accuracy": round(sec_ok / sec_n, 4) if sec_n else None,
            "hypothesis_accuracy": round(hyp_ok / max(len(test_trials), 1), 4),
            "origin_accuracy": round(origin_ok / max(len(test_trials), 1), 4),
            "slam_action_accuracy": round(slam_ok / max(len(test_trials), 1), 4),
            "hypothesis_calibration": _calibration_metrics(hyp_prob_rows, hyp_labels),
            "surface_region_calibration": _calibration_metrics(reg_prob_rows, reg_labels),
            "learned_param_count": est.learned_param_count,
            "learned_param_bytes_fp32": est.learned_param_bytes,
            "esp32_size_tier": esp32_size_tier(est.learned_param_bytes),
            "fit_time_ms_host": round(fit_ms, 2),
            "inference_latency_mean_ms_host": round(float(np_.mean(lat_ms)), 3) if lat_ms else None,
        }

    # Preserve convenience aliases for the 3 core families
    families_alias = {
        "classical_bayesian": models_report.get("C3"),
        "learned_fp32": models_report.get("L1"),
        "hybrid_physics_learned": models_report.get("H0"),
    }

    # Explicit H1-H4 research summary block
    c0 = models_report.get("C0", {})
    c2 = models_report.get("C2", {})
    c3 = models_report.get("C3", {})
    l1 = models_report.get("L1", {})
    l2 = models_report.get("L2", {})
    h0 = models_report.get("H0", {})
    ram_budget = buffer_ram_budget_report(window_ms=windows.pre_window_ms)
    h1_to_h4 = {
        "H1_multimodal_vs_single": {
            "C0_imu_threshold_fpr": c0.get("fpr"),
            "C3_multimodal_fpr": c3.get("fpr"),
            "C0_loc_cm": c0.get("contact_loc_mean_cm"),
            "C3_loc_cm": c3.get("contact_loc_mean_cm"),
        },
        "H2_movement_history_impact": {
            "C2_no_motion_origin_acc": c2.get("origin_accuracy"),
            "C3_with_motion_origin_acc": c3.get("origin_accuracy"),
            "C2_loc_cm": c2.get("contact_loc_mean_cm"),
            "C3_loc_cm": c3.get("contact_loc_mean_cm"),
        },
        "H3_hybrid_vs_learned": {
            "H0_hybrid_loc_cm": h0.get("contact_loc_mean_cm"),
            "L1_mlp_loc_cm": l1.get("contact_loc_mean_cm"),
            "L2_tcn_loc_cm": l2.get("contact_loc_mean_cm"),
            "H0_hyp_acc": h0.get("hypothesis_accuracy"),
            "L1_hyp_acc": l1.get("hypothesis_accuracy"),
            "L2_hyp_acc": l2.get("hypothesis_accuracy"),
        },
        "H4_esp32_budget_readiness": {
            "H0_tier": h0.get("esp32_size_tier"),
            "H0_param_bytes_fp32": h0.get("learned_param_bytes_fp32"),
            "L1_tier": l1.get("esp32_size_tier"),
            "L1_param_bytes_fp32": l1.get("learned_param_bytes_fp32"),
            "L2_tier": l2.get("esp32_size_tier"),
            "L2_param_bytes_fp32": l2.get("learned_param_bytes_fp32"),
            "buffer_ram_budget": ram_budget,
            "esp32_lx6_measured": False,
        },
    }

    return {
        "schema_version": "openmbot.impact_6d.family_comparison.v2",
        "train_count": len(train_trials),
        "test_count": len(test_trials),
        "simulated_negative_duration_s": round(neg_duration_s, 3),
        "use_slam_prior": use_slam_prior,
        "compute_platform": "host_python_numpy_fp32_fp64",
        "esp32_lx6_measured": False,
        "observability_limits": list(OBSERVABILITY_LIMITS),
        "models": models_report,
        "families": families_alias,
        "h1_to_h4_summary": h1_to_h4,
    }
