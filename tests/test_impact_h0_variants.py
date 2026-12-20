"""Host CI tests for H0.1-H0.4 hybrid variants and statistical/footprint utilities (Refs #127).

Pure NumPy + standard library (zero MuJoCo/SciPy dependencies) — runs live in Linux
``CI/Host tests``.
"""
from __future__ import annotations

import math

import numpy as np
import pytest

from openmbot.impact_6d import GRAVITY_M_S2, HYPOTHESES, MBot2RigidBody
from openmbot.impact_estimators import HYPOTHESIS_TO_IDX, HybridPhysicsLearnedEstimator, _calibration_metrics
from openmbot.impact_h0_variants import (
    H0_4_MAX_LEARNED_BYTES,
    H0_VARIANT_IDS,
    H0CalibratedEstimator,
    H0DualBranchEstimator,
    H0ModalityGatedEstimator,
    H0TemporalResidualEstimator,
    _select_contact_threshold,
    build_h0_variant,
    clopper_pearson_upper_bound,
    complete_esp32_footprint,
    episode_disjoint_split,
    episode_split_key,
    evaluate_common_detected_subset,
    fit_scalar_temperature,
)
from sim.gazebo.impact_6d import generate_benchmark_dataset, generate_synthetic_trial


def _make_labeled_synthetic_dataset(n_per_kind: int = 3, seed: int = 127) -> list[dict[str, object]]:
    """Build a pure-NumPy synthetic dataset tagged with disjoint episode split metadata."""
    trials = generate_benchmark_dataset(
        trials_per_kind=n_per_kind, seed=seed, noise_profile="realistic_200hz"
    )
    out = []
    for idx, tr in enumerate(trials):
        item = dict(tr)
        item["episode_id"] = f"syn_ep_{seed}_{idx:04d}"
        item["environment_id"] = f"env_{item.get('scenario_kind', 'unk')}_{idx % 5}"
        item["obstacle_signature"] = f"obs_{item.get('impact_sector', 'none')}_{idx}"
        item["seed"] = seed + idx
        out.append(item)
    return out


def _make_silent_sustained_push_trial(*, seed: int = 99) -> dict[str, object]:
    """Synthesize a soft uncommanded 110 ms lateral push with completely silent/zero microphone."""
    body = MBot2RigidBody.stock()
    rng = np.random.default_rng(seed)
    dt = 0.005  # 200 Hz
    t = np.arange(0.0, 0.70, dt, dtype=np.float64)
    n = len(t)

    # Smooth 110 ms sustained external lateral push on left chassis side (+Y face -> force along -Y)
    onset_s = 0.28
    dur_s = 0.110
    pt = np.array([0.020, 0.068, 0.025], dtype=np.float64)
    nrm = np.array([0.0, 1.0, 0.0], dtype=np.float64)

    phase = (t - onset_s) / dur_s
    env = np.where((phase >= 0.0) & (phase <= 1.0), np.sin(math.pi * np.clip(phase, 0.0, 1.0)) ** 1.2, 0.0)
    f_trace = np.outer(env, np.array([0.0, -3.2, 0.0], dtype=np.float64))  # ~3.2 N peak (~0.22 N*s impulse)
    tau_trace = np.cross((pt - body.com_vec)[None, :], f_trace)

    a_com = f_trace / body.mass_kg
    inv_I = np.linalg.inv(body.inertia_mat)
    omega = np.zeros((n, 3), dtype=np.float64)
    alpha = np.zeros((n, 3), dtype=np.float64)
    for k in range(n):
        alpha[k] = inv_I @ (tau_trace[k] - np.cross(omega[k], body.inertia_mat @ omega[k]))
        if k + 1 < n:
            omega[k + 1] = omega[k] + alpha[k] * dt

    d = body.imu_lever_arm_vec
    up = np.tile(np.array([0.0, 0.0, 1.0], dtype=np.float64), (n, 1))
    accel_imu = (
        a_com
        + GRAVITY_M_S2 * up
        + np.cross(alpha, d[None, :])
        + np.cross(omega, np.cross(omega, d[None, :]))
        + rng.normal(0.0, 0.06, size=(n, 3))
    )
    gyro = omega + rng.normal(0.0, 0.005, size=(n, 3))

    trapz = np.trapezoid if hasattr(np, "trapezoid") else np.trapz
    lin_imp = trapz(f_trace, t, axis=0)
    ang_imp = trapz(tau_trace, t, axis=0)

    # Completely silent (all-zero) 16 kHz microphone stream!
    audio = np.zeros(int(round(t[-1] * 16000.0)) + 1, dtype=np.float32)

    return {
        "trial_id": "silent_sustained_push",
        "episode_id": "silent_sustained_push",
        "environment_id": "stationary_push",
        "obstacle_signature": "hand_push_left_silent",
        "seed": seed,
        "source_backend": "rigid_body_synthetic",
        "scenario_kind": "sustained_external_push",
        "is_contact": True,
        "impact_origin": "externally_induced",
        "expected_hypothesis": "sustained_external_push",
        "expected_slam_action": "inflate_pose_uncertainty_only",
        "impact_time_s": onset_s,
        "contact_duration_ms": dur_s * 1e3,
        "impact_sector": "left",
        "contact_point_body_m": pt.tolist(),
        "contact_normal_body": nrm.tolist(),
        "force_body_n": [0.0, -3.2, 0.0],
        "torque_body_nm": np.cross(pt - body.com_vec, np.array([0.0, -3.2, 0.0])).tolist(),
        "impulse_6d": np.concatenate((lin_imp, ang_imp)).tolist(),
        "t_s": t,
        "accel_imu": accel_imu,
        "gyro": gyro,
        "cmd_v_m_s": np.zeros(n, dtype=np.float64),
        "cmd_w_rad_s": np.zeros(n, dtype=np.float64),
        "wheel_v_m_s": np.zeros(n, dtype=np.float64),
        "wheel_w_rad_s": np.zeros(n, dtype=np.float64),
        "up": up,
        "audio": audio,
        "audio_rate_hz": 16000.0,
    }


def test_clopper_pearson_upper_bound_exact_values_and_properties():
    # Exact closed-form benchmark: 0/20 -> 0.1391
    assert clopper_pearson_upper_bound(0, 20, alpha=0.05) == pytest.approx(0.1391, abs=1e-3)
    assert clopper_pearson_upper_bound(0, 20, alpha=0.05) == pytest.approx(1.0 - 0.05 ** (1.0 / 20.0), abs=1e-12)

    # Known exact beta quantile references for k > 0 (verified against Beta(k+1, n-k))
    assert clopper_pearson_upper_bound(1, 20, alpha=0.05) == pytest.approx(0.216106, abs=1e-5)
    assert clopper_pearson_upper_bound(2, 20, alpha=0.05) == pytest.approx(0.282619, abs=1e-5)
    assert clopper_pearson_upper_bound(0, 100, alpha=0.05) == pytest.approx(0.029513, abs=1e-5)
    assert clopper_pearson_upper_bound(3, 100, alpha=0.05) == pytest.approx(0.075711, abs=1e-5)
    assert clopper_pearson_upper_bound(20, 20, alpha=0.05) == 1.0

    # Strictly monotone in k_fp for fixed n_neg, and decreasing in n_neg for k=0
    vals = [clopper_pearson_upper_bound(k, 20, alpha=0.05) for k in range(21)]
    assert all(vals[i] < vals[i + 1] for i in range(20))
    assert clopper_pearson_upper_bound(0, 100) < clopper_pearson_upper_bound(0, 20)

    with pytest.raises(ValueError):
        clopper_pearson_upper_bound(0, 0)
    with pytest.raises(ValueError):
        clopper_pearson_upper_bound(-1, 10)
    with pytest.raises(ValueError):
        clopper_pearson_upper_bound(11, 10)
    with pytest.raises(ValueError):
        clopper_pearson_upper_bound(0, 10, alpha=1.5)


def test_episode_disjoint_split_zero_leakage_and_duplicate_colocation():
    episodes = []
    for i in range(30):
        episodes.append({
            "episode_id": f"ep_{i:02d}",
            "environment_id": f"env_{i % 6}",
            "obstacle_signature": f"wall_{i:02d}",
            "seed": 100 + i,
            "is_contact": (i % 4 != 0),
        })
    # Add duplicate observation sharing the exact same episode_id & 4-tuple to verify co-location
    episodes.append(dict(episodes[5]))
    # Add second view sharing episode_id="ep_07" with different seed (must still stay in same split!)
    dup_ep7 = dict(episodes[7])
    dup_ep7["seed"] = 9999
    episodes.append(dup_ep7)

    tr, va, te = episode_disjoint_split(episodes, train_frac=0.6, val_frac=0.2, seed=42)
    assert len(tr) + len(va) + len(te) == len(episodes)
    assert len(tr) > 0 and len(va) > 0 and len(te) > 0

    # Assert zero overlap across train/val/test on full 4-tuple AND episode_id
    sets_4 = [{episode_split_key(e) for e in split} for split in (tr, va, te)]
    sets_id = [{e["episode_id"] for e in split} for split in (tr, va, te)]
    for i in range(3):
        for j in range(i + 1, 3):
            assert sets_4[i].isdisjoint(sets_4[j])
            assert sets_id[i].isdisjoint(sets_id[j])

    # Both copies of ep_05 and ep_07 must land in exactly one split
    for target_id in ("ep_05", "ep_07"):
        counts = [sum(1 for e in split if e["episode_id"] == target_id) for split in (tr, va, te)]
        assert sorted(counts) == [0, 0, 2]


def test_evaluate_common_detected_subset_and_miss_penalty_prevents_gaming():
    # Construct 3 positive trials (1 easy, 2 hard) + 20 negative trials
    trials = [
        {"is_contact": True, "contact_point_body_m": [0.10, 0.0, 0.02], "impulse_6d": [-0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
         "impact_sector": "front", "impact_origin": "self_induced", "expected_hypothesis": "stationary_obstacle",
         "expected_slam_action": "update_static_map_and_uncertainty"},
        {"is_contact": True, "contact_point_body_m": [0.0, 0.07, 0.02], "impulse_6d": [0.0, -0.2, 0.0, 0.0, 0.0, 0.0],
         "impact_sector": "left", "impact_origin": "externally_induced", "expected_hypothesis": "moving_external_object",
         "expected_slam_action": "inflate_pose_uncertainty_only"},
        {"is_contact": True, "contact_point_body_m": [-0.09, 0.0, 0.02], "impulse_6d": [0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
         "impact_sector": "rear", "impact_origin": "self_induced", "expected_hypothesis": "stationary_obstacle",
         "expected_slam_action": "update_static_map_and_uncertainty"},
    ] + [
        {"is_contact": False, "contact_point_body_m": None, "impulse_6d": [0.0] * 6,
         "impact_sector": "none", "impact_origin": "no_contact", "expected_hypothesis": "internal_disturbance",
         "expected_slam_action": "none"}
        for _ in range(20)
    ]

    # Model A detects ALL 3 positives (1 cm error on easy, 4 cm on the two harder events)
    preds_all = [
        {"is_contact": True, "contact_point_m": [0.11, 0.0, 0.02], "impulse_6d": [-0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
         "impact_sector": "front", "impact_origin": "self_induced", "top_hypothesis": "stationary_obstacle",
         "slam_action": "update_static_map_and_uncertainty"},
        {"is_contact": True, "contact_point_m": [0.0, 0.03, 0.02], "impulse_6d": [0.0, -0.2, 0.0, 0.0, 0.0, 0.0],
         "impact_sector": "left", "impact_origin": "externally_induced", "top_hypothesis": "moving_external_object",
         "slam_action": "inflate_pose_uncertainty_only"},
        {"is_contact": True, "contact_point_m": [-0.05, 0.0, 0.02], "impulse_6d": [0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
         "impact_sector": "rear", "impact_origin": "self_induced", "top_hypothesis": "stationary_obstacle",
         "slam_action": "update_static_map_and_uncertainty"},
    ] + [
        {"is_contact": False, "contact_point_m": None, "impulse_6d": [0.0] * 6,
         "impact_sector": "none", "impact_origin": "no_contact", "top_hypothesis": "internal_disturbance",
         "slam_action": "none"}
        for _ in range(20)
    ]

    # Model B "games" raw localization by dropping the 2 hard events (only detects easy with 1.5 cm error!)
    preds_gamer = [
        {"is_contact": True, "contact_point_m": [0.115, 0.0, 0.02], "impulse_6d": [-0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
         "impact_sector": "front", "impact_origin": "self_induced", "top_hypothesis": "stationary_obstacle",
         "slam_action": "update_static_map_and_uncertainty"},
        {"is_contact": False, "contact_point_m": None, "impulse_6d": [0.0] * 6,
         "impact_sector": "none", "impact_origin": "no_contact", "top_hypothesis": "unknown", "slam_action": "none"},
        {"is_contact": False, "contact_point_m": None, "impulse_6d": [0.0] * 6,
         "impact_sector": "none", "impact_origin": "no_contact", "top_hypothesis": "unknown", "slam_action": "none"},
    ] + preds_all[3:]

    ev = evaluate_common_detected_subset({"all_detect": preds_all, "gamer": preds_gamer}, trials, miss_penalty_m=0.20)
    assert ev["common_detected_count"] == 1
    assert ev["common_detected_indices"] == [0]

    m_all = ev["models"]["all_detect"]
    m_gam = ev["models"]["gamer"]
    # Raw localization looks misleadingly better for gamer (1.5 cm vs 3.0 cm)...
    assert m_gam["raw_detected_loc_mean_cm"] < m_all["raw_detected_loc_mean_cm"]
    # ...but BOTH common-detected-subset AND miss-penalized localization expose all_detect as superior!
    assert m_all["common_loc_mean_cm"] == pytest.approx(1.0, abs=1e-2)
    assert m_gam["common_loc_mean_cm"] == pytest.approx(1.5, abs=1e-2)
    assert m_all["miss_penalized_loc_mean_cm"] == pytest.approx(3.0, abs=1e-2)
    assert m_gam["miss_penalized_loc_mean_cm"] == pytest.approx((1.5 + 20.0 + 20.0) / 3.0, abs=1e-2)
    assert m_all["fpr_upper_95"] == pytest.approx(0.1391, abs=1e-3)


def test_h0_1_temperature_scaling_improves_or_preserves_nll_and_exact_param_bytes():
    # Direct unit test of scalar temperature scaling on uniformly overconfident logits
    rng = np.random.default_rng(7)
    labels = np.array([0, 1, 2, 0, 1, 2, 3, 4, 5, 0, 1, 2] * 4, dtype=np.int64)
    logits = rng.normal(0.0, 1.8, size=(len(labels), 6))
    for i, y in enumerate(labels):
        logits[i, y] += 3.5
    logits *= 3.0  # artificially overconfident by 3x temperature

    t_opt = fit_scalar_temperature(logits, labels)
    assert t_opt > 1.2

    def _cal(z):
        sh = z - np.max(z, axis=1, keepdims=True)
        p = np.exp(sh) / np.sum(np.exp(sh), axis=1, keepdims=True)
        return _calibration_metrics(p.tolist(), labels.tolist())

    c_raw = _cal(logits)
    c_cal = _cal(logits / t_opt)
    assert c_cal["nll"] < c_raw["nll"]
    assert c_cal["ece"] <= c_raw["ece"] + 1e-6

    # End-to-end H0 vs H0.1 on episode-disjoint synthetic trials
    ds = _make_labeled_synthetic_dataset(n_per_kind=3, seed=127)
    tr, va, te = episode_disjoint_split(ds, train_frac=0.55, val_frac=0.25, seed=127)

    h0 = HybridPhysicsLearnedEstimator().fit(tr)
    h01 = H0CalibratedEstimator().fit(tr, val_trials=va)

    assert h0.learned_param_bytes == 468
    assert h01.learned_param_bytes == 472  # exactly +4 B (1 FP32 scalar temperature)

    def _eval_nll_ece(est, split):
        probs, ys = [], []
        for s in split:
            pr = est.predict(s)
            probs.append([pr["hypothesis_probabilities"][h] for h in HYPOTHESES])
            ys.append(HYPOTHESIS_TO_IDX[s["expected_hypothesis"]])
        return _calibration_metrics(probs, ys)

    val_h0 = _eval_nll_ece(h0, va)
    val_h01 = _eval_nll_ece(h01, va)
    assert val_h01["nll"] <= val_h0["nll"] + 1e-4


def test_h0_2_dual_branch_detects_silent_mic_sustained_push_and_rejects_braking():
    ds = _make_labeled_synthetic_dataset(n_per_kind=2, seed=21)
    tr, va, _ = episode_disjoint_split(ds, train_frac=0.7, val_frac=0.3, seed=21)

    h02 = H0DualBranchEstimator().fit(tr, val_trials=va)
    assert h02.learned_param_bytes == 500  # 472 + 28 B sustained head

    silent_push = _make_silent_sustained_push_trial(seed=99)
    assert float(np.max(np.abs(silent_push["audio"]))) == 0.0

    pred_push = h02.predict(silent_push)
    assert pred_push["is_contact"] is True
    assert pred_push["detector_branch"] == "sustained"
    assert pred_push["top_hypothesis"] == "sustained_external_push"
    assert pred_push["impact_origin"] == "externally_induced"
    assert pred_push["contact_point_m"] is not None
    # Localization should land on the left side of the chassis
    assert pred_push["impact_sector"] in ("left", "front_left", "rear_left")

    # Must still reject clear-floor hard braking negative control
    brake_neg = generate_synthetic_trial("hard_brake", seed=5, noise_profile="realistic_200hz")
    pred_brake = h02.predict(brake_neg)
    assert pred_brake["is_contact"] is False


def test_h0_3_missing_modality_gating_graceful_and_nan_safe():
    ds = _make_labeled_synthetic_dataset(n_per_kind=2, seed=33)
    tr, va, te = episode_disjoint_split(ds, train_frac=0.6, val_frac=0.2, seed=33)

    h03 = H0ModalityGatedEstimator().fit(tr, val_trials=va)
    assert h03.learned_param_bytes == 520

    pos_trial = next(t for t in te if t["is_contact"])
    neg_trial = next(t for t in te if not t["is_contact"])

    # 1. Missing microphone (explicit flag + all-zero/NaN audio)
    nan_mic_trial = dict(pos_trial)
    bad_aud = np.full(1600, np.nan, dtype=np.float32)
    nan_mic_trial["audio"] = bad_aud
    p_no_mic = h03.predict(nan_mic_trial, mic_valid=False)
    assert p_no_mic["modality_reliability"]["mic"] == 0.0
    assert p_no_mic["is_contact"] is True
    assert all(math.isfinite(v) for v in p_no_mic["hypothesis_probabilities"].values())
    assert all(math.isfinite(v) for v in p_no_mic["impulse_6d"])

    # 2. Missing encoders
    p_no_enc = h03.predict(pos_trial, encoder_valid=False)
    assert p_no_enc["modality_reliability"]["encoder"] == 0.0
    assert all(math.isfinite(v) for v in p_no_enc["hypothesis_probabilities"].values())
    assert all(math.isfinite(v) for v in p_no_enc["impulse_6d"])
    # Missing modality must increase effective temperature (conservative uncertainty)
    p_full = h03.predict(pos_trial)
    assert p_no_enc["temperature"] >= p_full["temperature"]

    # 3. Missing encoders on negative control must not cause silent false positives
    p_neg_no_enc = h03.predict(neg_trial, encoder_valid=False, mic_valid=False)
    assert all(math.isfinite(v) for v in p_neg_no_enc["hypothesis_probabilities"].values())
    assert p_neg_no_enc["is_contact"] is False

    # 4. Missing / NaN IMU must return safe no-contact uncertain output with zero NaNs
    nan_imu_trial = dict(pos_trial)
    nan_imu_trial["accel_imu"] = np.full_like(pos_trial["accel_imu"], np.nan)
    p_no_imu = h03.predict(nan_imu_trial, imu_valid=False)
    assert p_no_imu["modality_reliability"]["imu"] == 0.0
    assert p_no_imu["is_contact"] is False
    assert p_no_imu["top_hypothesis"] == "unknown"
    assert all(math.isfinite(v) for v in p_no_imu["hypothesis_probabilities"].values())


def test_h0_4_temporal_residual_under_2kib_and_complete_esp32_footprint():
    ds = _make_labeled_synthetic_dataset(n_per_kind=2, seed=55)
    tr, va, te = episode_disjoint_split(ds, train_frac=0.6, val_frac=0.2, seed=55)

    h04 = H0TemporalResidualEstimator(seed=55).fit(tr, val_trials=va)
    # Strictly < 2 KiB learned parameters
    assert 520 < h04.learned_param_bytes < H0_4_MAX_LEARNED_BYTES
    assert h04.learned_param_bytes == 1804

    preds = [h04.predict(s) for s in te]
    assert len(preds) == len(te)
    for pr in preds:
        assert all(math.isfinite(v) for v in pr["hypothesis_probabilities"].values())
        assert sum(pr["hypothesis_probabilities"].values()) == pytest.approx(1.0, abs=1e-5)

    # Complete ESP32 footprint breakdown for every H0 variant (never quoting weights alone!)
    for vid in H0_VARIANT_IDS:
        est = h04 if vid == "H0.4" else build_h0_variant(vid)
        fp = complete_esp32_footprint(est, imu_rate_hz=200.0)
        assert fp["model_id"] == vid
        assert fp["learned_weights_bytes"] > 0
        assert fp["cad_surface_table_bytes"] > fp["learned_weights_bytes"]
        assert fp["ring_buffer_ram_bytes"] == 800
        assert fp["working_scratch_ram_bytes"] > 0
        assert fp["flash_rodata_total_bytes"] == fp["learned_weights_bytes"] + fp["cad_surface_table_bytes"]
        assert fp["ram_total_bytes"] == fp["ring_buffer_ram_bytes"] + fp["working_scratch_ram_bytes"]
        assert fp["total_embedded_bytes"] == fp["flash_rodata_total_bytes"] + fp["ram_total_bytes"]
        assert fp["total_embedded_bytes"] > 5 * fp["learned_weights_bytes"]
        assert fp["esp32_lx6_measured"] is False


def _make_driving_roughness_negative_trial(*, seed: int = 77) -> dict[str, object]:
    """Synthesize a steady-driving floor-roughness negative (uncommanded_ind == 0.15)."""
    rng = np.random.default_rng(seed)
    dt = 0.005  # 200 Hz
    t = np.arange(0.0, 0.70, dt, dtype=np.float64)
    n = len(t)
    onset_s = 0.28
    dur_s = 0.090
    phase = (t - onset_s) / dur_s
    # Moderate horizontal chassis shudder during steady 0.35 m/s driving (no step command)
    env = np.where((phase >= 0.0) & (phase <= 1.0), np.sin(math.pi * np.clip(phase, 0.0, 1.0)), 0.0)
    up = np.tile(np.array([0.0, 0.0, 1.0], dtype=np.float64), (n, 1))
    accel_imu = (
        GRAVITY_M_S2 * up
        + np.outer(env, np.array([2.4, 0.4, 0.3], dtype=np.float64))
        + rng.normal(0.0, 0.05, size=(n, 3))
    )
    gyro = rng.normal(0.0, 0.005, size=(n, 3))
    v_drive = np.full(n, 0.35, dtype=np.float64)
    w_drive = np.zeros(n, dtype=np.float64)
    audio = np.zeros(int(round(t[-1] * 16000.0)) + 1, dtype=np.float32)

    return {
        "trial_id": "driving_roughness_neg",
        "episode_id": "driving_roughness_neg",
        "environment_id": "neg_floor_roughness_0",
        "obstacle_signature": "none_floor_roughness",
        "seed": seed,
        "source_backend": "rigid_body_synthetic",
        "scenario_kind": "floor_roughness",
        "is_contact": False,
        "impact_origin": "no_contact",
        "expected_hypothesis": "ground_disturbance",
        "expected_slam_action": "none",
        "impact_time_s": None,
        "contact_duration_ms": 0.0,
        "impact_sector": "none",
        "contact_point_body_m": None,
        "contact_normal_body": None,
        "force_body_n": [0.0, 0.0, 0.0],
        "torque_body_nm": [0.0, 0.0, 0.0],
        "impulse_6d": [0.0] * 6,
        "t_s": t,
        "accel_imu": accel_imu,
        "gyro": gyro,
        "cmd_v_m_s": v_drive,
        "cmd_w_rad_s": w_drive,
        "wheel_v_m_s": v_drive,
        "wheel_w_rad_s": w_drive,
        "up": up,
        "audio": audio,
        "audio_rate_hz": 16000.0,
    }


def test_val_calibrated_threshold_and_h0_2_driving_negative_rejection():
    # 1. Direct unit tests for _select_contact_threshold
    # Missing negatives or missing positives -> exact 0.5 fallback
    assert _select_contact_threshold([0.8, 0.9], [0.1, 0.1], [True, True]) == pytest.approx(0.5)
    assert _select_contact_threshold([0.2, 0.6], [0.1, 0.1], [False, False]) == pytest.approx(0.5)

    # Shifted negatives around 0.55 vs positives around 0.85 -> raises threshold above 0.5
    p_vals = [0.85] * 10 + [0.55] * 10
    j_vals = [0.08] * 20
    y_vals = [True] * 10 + [False] * 10
    tau = _select_contact_threshold(p_vals, j_vals, y_vals)
    assert 0.60 <= tau <= 0.80

    # Fallback objective (TPR - 1.5 * FPR) when no threshold meets FPR <= 0.15 & TPR >= 0.65
    p_hard = [0.55, 0.60, 0.85, 0.90] + [0.58, 0.62, 0.80, 0.20]
    j_hard = [0.08] * 8
    y_hard = [True] * 4 + [False] * 4
    tau_fb = _select_contact_threshold(p_hard, j_hard, y_hard)
    assert 0.35 <= tau_fb <= 0.90

    # 2. H0.1 fallback when val_trials is omitted vs validation calibration when val_trials provided
    ds = _make_labeled_synthetic_dataset(n_per_kind=3, seed=41)
    tr, va, _ = episode_disjoint_split(ds, train_frac=0.6, val_frac=0.25, seed=41)

    h01_no_val = H0CalibratedEstimator().fit(tr, val_trials=None)
    assert float(h01_no_val._contact_threshold) == pytest.approx(0.5)

    h01_val = H0CalibratedEstimator().fit(tr, val_trials=va)
    assert 0.35 <= float(h01_val._contact_threshold) <= 0.90
    sample_pred = h01_val.predict(va[0])
    assert sample_pred["contact_threshold"] == pytest.approx(round(float(h01_val._contact_threshold), 4))

    # 3. H0.2 sustained mechanical guard rejects driving/floor-roughness negatives (uncommanded_ind == 0.15)
    #    while preserving silent sustained push detection and graceful encoder-dropout fallback.
    assert H0DualBranchEstimator._sust_mech_ok(
        {"is_floor_bump": False, "j_sust_mag": 0.10, "sust_mean_a": 2.5, "uncommanded_ind": 0.15},
        rel={"encoder": 1.0},
    ) is False
    assert H0DualBranchEstimator._sust_mech_ok(
        {"is_floor_bump": False, "j_sust_mag": 0.10, "sust_mean_a": 1.8, "uncommanded_ind": 1.0},
        rel={"encoder": 1.0},
    ) is True
    assert H0DualBranchEstimator._sust_mech_ok(
        {"is_floor_bump": False, "j_sust_mag": 0.10, "sust_mean_a": 1.8, "uncommanded_ind": 0.25},
        rel={"encoder": 0.0},
    ) is False
    assert H0DualBranchEstimator._sust_mech_ok(
        {"is_floor_bump": False, "j_sust_mag": 0.10, "sust_mean_a": 2.2, "uncommanded_ind": 0.25},
        rel={"encoder": 0.0},
    ) is True

    h02 = H0DualBranchEstimator().fit(tr, val_trials=va)
    assert float(h02._sust_threshold) in (0.5, 0.6, 0.7, 0.8)

    driving_neg = _make_driving_roughness_negative_trial(seed=77)
    pred_drive = h02.predict(driving_neg)
    assert pred_drive["p_sustained_contact"] == 0.0
    assert pred_drive["detector_branch"] != "sustained"

    silent_push = _make_silent_sustained_push_trial(seed=99)
    pred_push = h02.predict(silent_push)
    assert pred_push["is_contact"] is True
    assert pred_push["detector_branch"] == "sustained"
    assert pred_push["top_hypothesis"] == "sustained_external_push"

    # Graceful encoder-dropout detection on genuine silent sustained push via H0.3
    h03 = H0ModalityGatedEstimator().fit(tr, val_trials=va)
    pred_push_no_enc = h03.predict(silent_push, encoder_valid=False)
    assert pred_push_no_enc["is_contact"] is True
    assert pred_push_no_enc["p_sustained_contact"] >= float(h03._sust_threshold)


def test_vb2_and_vb3_virtual_bumper_models_fit_predict_and_footprint():
    """VB2 (hybrid+learned gate) and VB3 (pure learned, 0 B CAD) fit cleanly and emit bumper fields."""
    from openmbot.impact_h0_variants import VB2_MAX_LEARNED_BYTES, VB3_MAX_LEARNED_BYTES

    ds = _make_labeled_synthetic_dataset(n_per_kind=3, seed=127)
    train, val, _ = episode_disjoint_split(ds, seed=127)

    vb2 = build_h0_variant("VB2", seed=127).fit(train, val_trials=val, epochs=60)
    vb3 = build_h0_variant("VB3", seed=127).fit(train, val_trials=val, epochs=60)
    assert vb2.learned_param_bytes <= VB2_MAX_LEARNED_BYTES
    assert vb3.learned_param_bytes <= VB3_MAX_LEARNED_BYTES

    fp2 = complete_esp32_footprint(vb2)
    fp3 = complete_esp32_footprint(vb3)
    assert fp2["cad_surface_table_bytes"] > 0
    assert fp3["cad_surface_table_bytes"] == 0

    for est in (vb2, vb3):
        out = est.predict(val[0])
        assert out["bumper_zone"] in {
            "none", "front", "front_left", "left", "rear_left",
            "rear", "rear_right", "right", "front_right", "top",
        }
        assert out["height_band"] in {"none", "low", "mid", "top"}
        assert len(out["contact_normal_xy"]) == 2
        no_imu = est.predict(val[0], imu_valid=False)
        assert no_imu["is_contact"] is False
        assert no_imu["bumper_zone"] == "none"
