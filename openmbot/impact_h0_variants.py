"""Incremental H0 hybrid 6D impact variants (H0.1-H0.4) and rigorous evaluation utilities.

Pure-NumPy module (zero MuJoCo/SciPy dependencies) designed to run live in Linux
``Host tests`` CI under OpenMBot C5 (Refs #127).

Builds incrementally on the 468 B FP32 ``H0`` baseline
(:class:`openmbot.impact_estimators.HybridPhysicsLearnedEstimator`):

  * **``H0`` (468 B learned):** Reference hybrid physics + learned FP32 baseline.
  * **``H0.1`` (472 B learned, +4 B):** Post-hoc scalar temperature scaling fitted on a
    validation fold (exact golden-section search on NLL, zero SciPy dependency) for
    calibrated posterior probabilities, plus a validation-calibrated FP32 operating-point
    contact threshold replacing the hardcoded ``0.5f`` literal.
  * **``H0.2`` (500 B learned):** Dual-branch **impulsive** vs. **sustained-contact**
    detector with an uncommanded-motion mechanical guard and validation-calibrated
    sustained threshold so driving/roughness negatives never falsely trigger while weak
    or silent acoustics never veto strong sustained mechanical impulse/momentum evidence
    of an uncommanded external push.
  * **``H0.3`` (520 B learned):** Explicit **sensor-reliability & missing-modality
    gating** accepting ``imu_valid``, ``mic_valid``, ``encoder_valid``, ``map_valid``
    (plus automatic NaN/saturation/silence health checks) to reweight log-likelihoods
    and inflate predictive uncertainty cleanly without NaNs or silent false positives.
  * **``H0.4`` (1,804 B learned, strictly < 2 KiB):** Compact learned FP32 temporal
    residual MLP over 14 pre/impact/post summary window features refining hypothesis
    logits and surface fusion weights while preserving physical constraints.

Also provides statistically rigorous evaluation and deployment-accounting utilities:
  * :func:`clopper_pearson_upper_bound`: exact one-sided binomial upper confidence
    bound (pure math / regularized incomplete beta, zero SciPy dependency).
  * :func:`evaluate_common_detected_subset`: paired localization/direction scoring on
    the common detected-event intersection plus miss-penalized localization (assigning
    chassis diameter ``0.20 m`` on missed impacts so detectors cannot game localization
    by dropping hard events).
  * :func:`episode_disjoint_split`: strict ``(episode_id, environment_id,
    obstacle_signature, seed)`` train/val/test partitioning with zero-overlap assertion.
  * :func:`complete_esp32_footprint`: full embedded flash + RAM estimate (learned FP32
    weights + CAD exterior surface table + streaming ring buffer + working scratch RAM).
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Mapping, Sequence

from openmbot.impact import IMU_CLIPPED
from openmbot.impact_6d import (
    GRAVITY_M_S2,
    HYPOTHESES,
    ChassisSurfaceGrid,
    MBot2RigidBody,
    WindowConfig,
    build_cad_surface_grid,
    compute_motion_residuals,
    reconstruct_impact_impulse,
)
from openmbot.impact_estimators import (
    HYPOTHESIS_TO_IDX,
    REGION_TO_IDX,
    SURFACE_REGIONS,
    HybridPhysicsLearnedEstimator,
    _angle_deg,
    _calibration_metrics,
    _hypothesis_to_origin_and_slam,
    _softmax_rows,
    buffer_ram_budget_report,
    esp32_size_tier,
    extract_trial_physics_bundle,
)

try:
    import numpy as np
except ImportError:  # pragma: no cover - optional at import time
    np = None


H0_VARIANT_IDS = ("H0", "H0.1", "H0.2", "H0.3", "H0.4")
VIRTUAL_BUMPER_VARIANT_IDS = ("H0.1", "H0.4", "VB2", "VB3")
H0_4_MAX_LEARNED_BYTES = 2048  # Strictly < 2 KiB learned parameter budget
VB2_MAX_LEARNED_BYTES = 4096   # Strictly < 4 KiB learned parameter budget for hybrid+gate
VB3_MAX_LEARNED_BYTES = 6144   # Strictly < 6 KiB learned parameter budget for pure learned (0 B CAD)


def enrich_virtual_bumper_fields(pred: dict[str, object]) -> dict[str, object]:
    """Attach canonical virtual-bumper fields (`bumper_zone`, `height_band`, `contact_normal_xy`)."""
    is_c = bool(pred.get("is_contact", False))
    sec = str(pred.get("impact_sector", "none")) if is_c else "none"
    pt = pred.get("contact_point_m")
    imp = pred.get("impulse_6d") or (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    if not is_c or pt is None:
        pred["bumper_zone"] = "none"
        pred["height_band"] = "none"
        pred["contact_normal_xy"] = (0.0, 0.0)
        return pred
    z = float(pt[2])
    if z < 0.035:
        hband = "low"
    elif z > 0.068:
        hband = "top"
    else:
        hband = "mid"
    # Outward surface normal points opposite to inward impact impulse (robot pushed -n by obstacle)
    jx, jy = float(imp[0]), float(imp[1])
    jn = math.hypot(jx, jy)
    if jn > 1e-6:
        nxy = (-jx / jn, -jy / jn)
    else:
        pn = math.hypot(float(pt[0]), float(pt[1]))
        nxy = (float(pt[0]) / pn, float(pt[1]) / pn) if pn > 1e-6 else (1.0, 0.0)
    pred["bumper_zone"] = sec
    pred["height_band"] = hband
    pred["contact_normal_xy"] = (round(nxy[0], 4), round(nxy[1], 4))
    return pred


def _require_numpy():
    if np is None:  # pragma: no cover
        raise ImportError("numpy is required for openmbot.impact_h0_variants")
    return np


def _sigmoid(x: float) -> float:
    if x >= 0.0:
        return 1.0 / (1.0 + math.exp(-min(x, 60.0)))
    z = math.exp(max(x, -60.0))
    return z / (1.0 + z)


# ------------------------------------------------------------------ Exact Clopper-Pearson UCB (SciPy-free)


def _betacf(a: float, b: float, x: float) -> float:
    """Modified Lentz's continued fraction for the incomplete beta function."""
    max_iter = 200
    eps = 3.0e-14
    fpmin = 1.0e-300

    qab = a + b
    qap = a + 1.0
    qam = a - 1.0
    c = 1.0
    d = 1.0 - qab * x / qap
    if abs(d) < fpmin:
        d = fpmin
    d = 1.0 / d
    h = d
    for m in range(1, max_iter + 1):
        m2 = 2 * m
        aa = m * (b - m) * x / ((qam + m2) * (a + m2))
        d = 1.0 + aa * d
        if abs(d) < fpmin:
            d = fpmin
        c = 1.0 + aa / c
        if abs(c) < fpmin:
            c = fpmin
        d = 1.0 / d
        h *= d * c
        aa = -(a + m) * (qab + m) * x / ((a + m2) * (qap + m2))
        d = 1.0 + aa * d
        if abs(d) < fpmin:
            d = fpmin
        c = 1.0 + aa / c
        if abs(c) < fpmin:
            c = fpmin
        d = 1.0 / d
        delta = d * c
        h *= delta
        if abs(delta - 1.0) < eps:
            break
    return h


def _regularized_incomplete_beta(a: float, b: float, x: float) -> float:
    """Exact regularized incomplete beta function I_x(a, b) using pure math."""
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    log_bt = (
        math.lgamma(a + b)
        - math.lgamma(a)
        - math.lgamma(b)
        + a * math.log(x)
        + b * math.log(1.0 - x)
    )
    bt = math.exp(log_bt)
    if x < (a + 1.0) / (a + b + 2.0):
        return bt * _betacf(a, b, x) / a
    return 1.0 - bt * _betacf(b, a, 1.0 - x) / b


def clopper_pearson_upper_bound(k_fp: int, n_neg: int, alpha: float = 0.05) -> float:
    """Exact one-sided ``(1 - alpha)`` Clopper-Pearson upper confidence bound on FPR.

    Solves ``P(Binomial(n_neg, p_u) <= k_fp) = alpha`` using exact closed form
    ``1 - alpha ** (1 / n_neg)`` for ``k_fp == 0`` and regularized incomplete beta
    bisection ``I_{1 - p_u}(n_neg - k_fp, k_fp + 1) = alpha`` for ``0 < k_fp < n_neg``.
    Requires zero SciPy dependency.

    Example: ``clopper_pearson_upper_bound(0, 20, alpha=0.05) == 0.139108...``.
    """
    if not isinstance(k_fp, (int, bool)) or not isinstance(n_neg, (int, bool)):
        k_fp = int(k_fp)
        n_neg = int(n_neg)
    if n_neg <= 0:
        raise ValueError(f"n_neg must be positive, got {n_neg}")
    if k_fp < 0 or k_fp > n_neg:
        raise ValueError(f"k_fp must satisfy 0 <= k_fp <= n_neg ({n_neg}), got {k_fp}")
    if not (0.0 < alpha < 1.0):
        raise ValueError(f"alpha must lie in (0, 1), got {alpha}")
    if k_fp == n_neg:
        return 1.0
    if k_fp == 0:
        return float(1.0 - alpha ** (1.0 / n_neg))

    # P(X <= k_fp | n_neg, p) = I_{1 - p}(n_neg - k_fp, k_fp + 1), strictly decreasing in p.
    a = float(n_neg - k_fp)
    b = float(k_fp + 1)
    lo = 0.0
    hi = 1.0
    for _ in range(72):
        mid = 0.5 * (lo + hi)
        cdf = _regularized_incomplete_beta(a, b, 1.0 - mid)
        if cdf > alpha:
            lo = mid
        else:
            hi = mid
    return float(0.5 * (lo + hi))


# ------------------------------------------------------------------ Episode-disjoint splitting


def episode_split_key(episode: Mapping[str, object], fallback_index: int = 0) -> tuple[str, str, str, str]:
    """Extract canonical ``(episode_id, environment_id, obstacle_signature, seed)`` key."""
    ep_id = str(episode.get("episode_id", episode.get("trial_id", f"ep_{fallback_index}")))
    env_id = str(episode.get("environment_id", episode.get("scenario_kind", "default_env")))

    obs_sig = episode.get("obstacle_signature")
    if obs_sig is None:
        sc = episode.get("scenario")
        if isinstance(sc, Mapping):
            obs_sig = (
                f"{sc.get('obstacle_shape', 'none')}"
                f"_d{round(float(sc.get('obstacle_dist_m', 0.0)), 3)}"
                f"_y{round(float(sc.get('obstacle_lateral_m', 0.0)), 3)}"
                f"_a{round(float(sc.get('obstacle_angle_deg', 0.0)), 1)}"
                f"_ext{int(bool(sc.get('external_object', False)))}"
                f"_{sc.get('material', 'wood')}"
            )
        else:
            obs_sig = f"{episode.get('scenario_kind', 'unk')}_{episode.get('impact_sector', 'none')}"
    else:
        obs_sig = str(obs_sig)

    ep_seed = str(episode.get("seed", episode.get("sensor_seed", fallback_index)))
    return (ep_id, env_id, obs_sig, ep_seed)


def episode_disjoint_split(
    episodes: Sequence[Mapping[str, object]],
    train_frac: float = 0.6,
    val_frac: float = 0.2,
    seed: int = 127,
) -> tuple[list[dict[str, object]], list[dict[str, object]], list[dict[str, object]]]:
    """Split episodes strictly by ``(episode_id, environment_id, obstacle_signature, seed)``.

    Any records sharing the same canonical 4-tuple OR the same ``episode_id`` are kept
    in the same split, and zero overlap across ``(train, val, test)`` is asserted on
    both the 4-tuple and ``episode_id``.
    """
    np_ = _require_numpy()
    if not (0.0 < train_frac < 1.0):
        raise ValueError(f"train_frac must lie in (0, 1), got {train_frac}")
    if not (0.0 <= val_frac < 1.0):
        raise ValueError(f"val_frac must lie in [0, 1), got {val_frac}")
    if train_frac + val_frac > 1.0 + 1e-12:
        raise ValueError(f"train_frac + val_frac must be <= 1.0, got {train_frac + val_frac}")

    n = len(episodes)
    if n == 0:
        return [], [], []

    # Union-find grouping so matching full 4-tuple OR matching episode_id stay together.
    parent = list(range(n))

    def _find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    def _union(i: int, j: int) -> None:
        ri, rj = _find(i), _find(j)
        if ri != rj:
            parent[rj] = ri

    keys = [episode_split_key(ep, idx) for idx, ep in enumerate(episodes)]
    seen_key: dict[tuple[str, str, str, str], int] = {}
    seen_ep_id: dict[str, int] = {}
    for idx, k in enumerate(keys):
        if k in seen_key:
            _union(idx, seen_key[k])
        else:
            seen_key[k] = idx
        if k[0] in seen_ep_id:
            _union(idx, seen_ep_id[k[0]])
        else:
            seen_ep_id[k[0]] = idx

    groups_map: dict[int, list[int]] = {}
    for idx in range(n):
        groups_map.setdefault(_find(idx), []).append(idx)

    # Sort deterministically by representative key before seeded shuffle
    groups = sorted(groups_map.values(), key=lambda g: keys[g[0]])
    rng = np_.random.default_rng(seed)
    order = rng.permutation(len(groups))
    shuffled_groups = [groups[int(i)] for i in order]

    n_groups = len(shuffled_groups)
    test_frac = max(0.0, 1.0 - train_frac - val_frac)
    n_train_g = int(round(n_groups * train_frac))
    n_val_g = int(round(n_groups * val_frac)) if val_frac > 0.0 else 0
    if n_groups >= 3:
        n_train_g = max(1, min(n_train_g, n_groups - (1 if val_frac > 0 else 0) - (1 if test_frac > 0 else 0)))
        if val_frac > 0.0:
            n_val_g = max(1, min(n_val_g, n_groups - n_train_g - (1 if test_frac > 0 else 0)))
    elif n_groups == 2:
        n_train_g = 1
        n_val_g = 1 if (val_frac > 0.0 and test_frac <= 1e-9) else 0
    else:
        n_train_g = 1
        n_val_g = 0

    train_idx = [i for g in shuffled_groups[:n_train_g] for i in g]
    val_idx = [i for g in shuffled_groups[n_train_g:n_train_g + n_val_g] for i in g]
    test_idx = [i for g in shuffled_groups[n_train_g + n_val_g:] for i in g]

    train = [dict(episodes[i]) for i in train_idx]
    val = [dict(episodes[i]) for i in val_idx]
    test = [dict(episodes[i]) for i in test_idx]

    # Strict zero-overlap assertion on both canonical 4-tuple and episode_id
    k_tr = {keys[i] for i in train_idx}
    k_va = {keys[i] for i in val_idx}
    k_te = {keys[i] for i in test_idx}
    assert k_tr.isdisjoint(k_va) and k_tr.isdisjoint(k_te) and k_va.isdisjoint(k_te), (
        "Data leakage detected: overlapping (episode_id, environment_id, obstacle_signature, seed) across splits"
    )
    e_tr = {keys[i][0] for i in train_idx}
    e_va = {keys[i][0] for i in val_idx}
    e_te = {keys[i][0] for i in test_idx}
    assert e_tr.isdisjoint(e_va) and e_tr.isdisjoint(e_te) and e_va.isdisjoint(e_te), (
        "Data leakage detected: overlapping episode_id across splits"
    )
    assert len(train) + len(val) + len(test) == n
    return train, val, test


# ------------------------------------------------------------------ Common-detected-subset & miss-penalized eval


def evaluate_common_detected_subset(
    results_by_model: Mapping[str, Sequence[Mapping[str, object]]],
    trials: Sequence[Mapping[str, object]],
    *,
    miss_penalty_m: float = 0.20,
    miss_direction_penalty_deg: float = 180.0,
    alpha: float = 0.05,
) -> dict[str, object]:
    """Evaluate localization/direction on the common detected intersection + miss-penalized scores.

    Prevents detectors from gaming localization metrics by dropping hard contact events:
      1. ``common_*`` metrics compare all models on the exact same intersection of
         positive events detected by every model in ``results_by_model``.
      2. ``miss_penalized_*`` metrics evaluate across ALL positive contact events,
         assigning ``miss_penalty_m`` (default ``0.20 m`` = chassis diameter) and
         ``miss_direction_penalty_deg`` (default ``180 deg``) to every missed detection.
      3. ``fpr_upper_95`` reports the exact one-sided Clopper-Pearson upper bound on FPR.
    """
    np_ = _require_numpy()
    if not results_by_model:
        raise ValueError("results_by_model must contain at least one model")
    n_trials = len(trials)
    for mid, preds in results_by_model.items():
        if len(preds) != n_trials:
            raise ValueError(f"Model {mid!r} has {len(preds)} predictions, expected {n_trials}")

    pos_indices = [i for i, tr in enumerate(trials) if bool(tr.get("is_contact"))]
    neg_indices = [i for i, tr in enumerate(trials) if not bool(tr.get("is_contact"))]
    common_indices = [
        i
        for i in pos_indices
        if all(
            bool(preds[i].get("is_contact")) and preds[i].get("contact_point_m") is not None
            for preds in results_by_model.values()
        )
    ]

    penalty_cm = float(miss_penalty_m * 100.0)
    models_out: dict[str, dict[str, object]] = {}

    for mid, preds in results_by_model.items():
        tp = fp = tn = fn = 0
        hyp_ok = origin_ok = slam_ok = 0
        raw_loc_cm = []
        raw_dir_deg = []
        common_loc_cm = []
        common_dir_deg = []
        common_sec_ok = 0
        pen_loc_cm = []
        pen_dir_deg = []
        hyp_prob_rows = []
        hyp_labels = []
        reg_prob_rows = []
        reg_labels = []
        common_set = set(common_indices)

        for i, (tr, pred) in enumerate(zip(trials, preds)):
            gt_contact = bool(tr.get("is_contact"))
            pr_contact = bool(pred.get("is_contact"))
            gt_hyp = str(tr.get("expected_hypothesis", "unknown"))

            if gt_hyp in HYPOTHESIS_TO_IDX and "hypothesis_probabilities" in pred:
                hp = pred["hypothesis_probabilities"]
                hyp_prob_rows.append([float(hp.get(h, 0.0)) for h in HYPOTHESES])
                hyp_labels.append(HYPOTHESIS_TO_IDX[gt_hyp])
            if pred.get("top_hypothesis") == gt_hyp:
                hyp_ok += 1
            if pred.get("impact_origin") == tr.get("impact_origin"):
                origin_ok += 1
            if pred.get("slam_action") == tr.get("expected_slam_action"):
                slam_ok += 1

            if gt_contact:
                gt_pt = np_.asarray(tr["contact_point_body_m"], dtype=np_.float64)
                gt_imp = np_.asarray(tr["impulse_6d"], dtype=np_.float64)
                if pr_contact and pred.get("contact_point_m") is not None:
                    tp += 1
                    pr_pt = np_.asarray(pred["contact_point_m"], dtype=np_.float64)
                    pr_imp = np_.asarray(pred["impulse_6d"], dtype=np_.float64)
                    loc_err = float(np_.linalg.norm(pr_pt - gt_pt) * 100.0)
                    dir_err = _angle_deg(pr_imp[:3], gt_imp[:3])
                    raw_loc_cm.append(loc_err)
                    raw_dir_deg.append(dir_err)
                    pen_loc_cm.append(loc_err)
                    pen_dir_deg.append(dir_err)
                    if i in common_set:
                        common_loc_cm.append(loc_err)
                        common_dir_deg.append(dir_err)
                        if pred.get("impact_sector") == tr.get("impact_sector"):
                            common_sec_ok += 1
                    gt_sec = str(tr.get("impact_sector", "front"))
                    if gt_sec in REGION_TO_IDX and "region_probabilities" in pred:
                        rp = pred["region_probabilities"]
                        reg_prob_rows.append([float(rp.get(r, 0.0)) for r in SURFACE_REGIONS])
                        reg_labels.append(REGION_TO_IDX[gt_sec])
                else:
                    fn += 1
                    pen_loc_cm.append(penalty_cm)
                    pen_dir_deg.append(float(miss_direction_penalty_deg))
            else:
                if pr_contact:
                    fp += 1
                else:
                    tn += 1

        n_neg = fp + tn
        n_pos = tp + fn
        fpr = fp / n_neg if n_neg > 0 else 0.0
        fpr_ucb = clopper_pearson_upper_bound(fp, n_neg, alpha=alpha) if n_neg > 0 else None

        models_out[mid] = {
            "tp": tp,
            "fp": fp,
            "tn": tn,
            "fn": fn,
            "tpr": round(tp / max(n_pos, 1), 4),
            "fpr": round(fpr, 4),
            "fpr_upper_95": round(fpr_ucb, 4) if fpr_ucb is not None else None,
            "common_detected_count": len(common_indices),
            "common_loc_mean_cm": round(float(np_.mean(common_loc_cm)), 3) if common_loc_cm else None,
            "common_loc_median_cm": round(float(np_.median(common_loc_cm)), 3) if common_loc_cm else None,
            "common_dir_mean_deg": round(float(np_.mean(common_dir_deg)), 3) if common_dir_deg else None,
            "common_dir_median_deg": round(float(np_.median(common_dir_deg)), 3) if common_dir_deg else None,
            "common_sector_accuracy": round(common_sec_ok / len(common_indices), 4) if common_indices else None,
            "miss_penalized_loc_mean_cm": round(float(np_.mean(pen_loc_cm)), 3) if pen_loc_cm else None,
            "miss_penalized_loc_median_cm": round(float(np_.median(pen_loc_cm)), 3) if pen_loc_cm else None,
            "miss_penalized_dir_mean_deg": round(float(np_.mean(pen_dir_deg)), 3) if pen_dir_deg else None,
            "raw_detected_loc_mean_cm": round(float(np_.mean(raw_loc_cm)), 3) if raw_loc_cm else None,
            "raw_detected_dir_mean_deg": round(float(np_.mean(raw_dir_deg)), 3) if raw_dir_deg else None,
            "hypothesis_accuracy": round(hyp_ok / max(n_trials, 1), 4),
            "origin_accuracy": round(origin_ok / max(n_trials, 1), 4),
            "slam_action_accuracy": round(slam_ok / max(n_trials, 1), 4),
            "hypothesis_calibration": _calibration_metrics(hyp_prob_rows, hyp_labels),
            "surface_region_calibration": _calibration_metrics(reg_prob_rows, reg_labels),
        }

    return {
        "schema_version": "openmbot.impact_h0_variants.common_subset_eval.v1",
        "n_trials": n_trials,
        "n_positive": len(pos_indices),
        "n_negative": len(neg_indices),
        "common_detected_count": len(common_indices),
        "common_detected_indices": common_indices,
        "miss_penalty_m": float(miss_penalty_m),
        "miss_penalty_cm": round(penalty_cm, 2),
        "miss_direction_penalty_deg": float(miss_direction_penalty_deg),
        "alpha": float(alpha),
        "models": models_out,
    }


# ------------------------------------------------------------------ Complete ESP32 footprint accounting


def complete_esp32_footprint(
    variant,
    *,
    cad_grid: ChassisSurfaceGrid | None = None,
    window_ms: float = 200.0,
    imu_rate_hz: float = 200.0,
    audio_rate_hz: float = 16000.0,
    use_streaming_audio: bool = True,
) -> dict[str, object]:
    """Estimate complete ESP32 embedded footprint (Flash/RODATA + RAM, never weights alone).

    Accounts for:
      1. Learned FP32 weights (Flash/RODATA).
      2. Discretized CAD exterior surface table ``(px, py, pz, nx, ny, nz, sector_u32)``
         in FP32 Flash/RODATA (28 B per exterior point; also notes compact int16 option).
      3. Streaming (or raw) rolling ring buffer RAM (:func:`buffer_ram_budget_report`).
      4. Working scratch RAM during event evaluation (window motion residuals, per-point
         surface posterior buffer, feature & activation scratch).
    """
    if isinstance(variant, str):
        est = build_h0_variant(variant)
        model_id = variant
        # Report theoretical fitted parameter counts for unfitted string requests
        default_counts = {"H0": 117, "H0.1": 118, "H0.2": 125, "H0.3": 130, "H0.4": 451, "VB2": 684, "VB3": 1201}
        learned_count = default_counts.get(variant, getattr(est, "learned_param_count", 0))
        learned_bytes = learned_count * 4
    else:
        est = variant
        model_id = str(getattr(est, "model_id", type(est).__name__))
        learned_count = int(getattr(est, "learned_param_count", 0))
        learned_bytes = int(getattr(est, "learned_param_bytes", learned_count * 4))
        if learned_count == 0 and model_id in ("H0", "H0.1", "H0.2", "H0.3", "H0.4", "VB2", "VB3"):
            default_counts = {"H0": 117, "H0.1": 118, "H0.2": 125, "H0.3": 130, "H0.4": 451, "VB2": 684, "VB3": 1201}
            learned_count = default_counts[model_id]
            learned_bytes = learned_count * 4

    uses_cad_table = bool(getattr(est, "uses_cad_table", model_id != "VB3"))
    grid = getattr(est, "cad_grid", None) if cad_grid is None else cad_grid
    if grid is None and uses_cad_table:
        grid = build_cad_surface_grid()
    m_pts = int(len(grid.points_m)) if (uses_cad_table and grid is not None) else 0

    # Exterior CAD surface table in Flash/RODATA:
    # 6 FP32 values (px, py, pz, nx, ny, nz) = 24 B + 4 B aligned sector/component ID = 28 B/point
    cad_table_fp32_bytes = m_pts * 28
    cad_table_int16_option_bytes = m_pts * 12  # Optional compact int16 mm + int8 normals + uint8 sector

    # Rolling ring buffer RAM (pre-window)
    ring_report = buffer_ram_budget_report(
        window_ms=window_ms, audio_rate_hz=audio_rate_hz, imu_rate_hz=imu_rate_hz
    )
    ring_ram_bytes = int(
        ring_report["streaming_total_bytes"] if use_streaming_audio else ring_report["raw_total_bytes"]
    )

    # Working scratch RAM during event evaluation:
    # - Window residual scratch over (pre + impact + post ~= window_ms + 120 ms): 6 FP32 cols (a_res, alpha_res)
    n_eval_samples = max(8, int(round((window_ms + 120.0) * 1e-3 * imu_rate_hz)))
    residual_scratch_bytes = n_eval_samples * 6 * 4
    # - Surface posterior scratch buffer: M FP32 log-likelihood/prob floats
    surface_scratch_bytes = m_pts * 4
    # - Feature extraction & model activation scratch
    extra_scratch_by_model = {
        "C3": 384,
        "L1": 768,
        "L2": 2432,  # (20 x 14) FP32 temporal seq + (16 x 12) conv activation
        "H0": 384,
        "H0.1": 384,
        "H0.2": 512,   # + sustained impulse scratch
        "H0.3": 576,   # + modality reliability diagnostics
        "H0.4": 768,   # + 14-D temporal summary + 10-D hidden layer + residual buffers
        "VB2": 896,    # + 27-D -> 8-D learned binary contact gate scratch
        "VB3": 640,    # 27-D -> 24-D pure learned virtual bumper (0 surface posterior buffer)
    }
    activation_scratch_bytes = int(extra_scratch_by_model.get(model_id, 512))
    working_scratch_ram_bytes = residual_scratch_bytes + surface_scratch_bytes + activation_scratch_bytes

    flash_rodata_bytes = learned_bytes + cad_table_fp32_bytes
    ram_total_bytes = ring_ram_bytes + working_scratch_ram_bytes
    total_embedded_bytes = flash_rodata_bytes + ram_total_bytes

    return {
        "model_id": model_id,
        "learned_param_count": learned_count,
        "learned_weights_bytes": learned_bytes,
        "learned_weights_kib": round(learned_bytes / 1024.0, 3),
        "learned_weights_tier": esp32_size_tier(learned_bytes),
        "cad_surface_points": m_pts,
        "cad_surface_table_bytes": cad_table_fp32_bytes,
        "cad_surface_table_kib": round(cad_table_fp32_bytes / 1024.0, 2),
        "cad_surface_table_int16_option_bytes": cad_table_int16_option_bytes,
        "ring_buffer_mode": "streaming" if use_streaming_audio else "raw_pcm",
        "ring_buffer_ram_bytes": ring_ram_bytes,
        "ring_buffer_ram_kib": round(ring_ram_bytes / 1024.0, 2),
        "working_scratch_ram_bytes": working_scratch_ram_bytes,
        "working_scratch_ram_kib": round(working_scratch_ram_bytes / 1024.0, 2),
        "working_scratch_breakdown": {
            "residual_window_bytes": residual_scratch_bytes,
            "surface_posterior_bytes": surface_scratch_bytes,
            "feature_and_activation_bytes": activation_scratch_bytes,
        },
        "flash_rodata_total_bytes": flash_rodata_bytes,
        "flash_rodata_total_kib": round(flash_rodata_bytes / 1024.0, 2),
        "ram_total_bytes": ram_total_bytes,
        "ram_total_kib": round(ram_total_bytes / 1024.0, 2),
        "total_embedded_bytes": total_embedded_bytes,
        "total_embedded_kib": round(total_embedded_bytes / 1024.0, 2),
        "learned_weights_share_pct": round(100.0 * learned_bytes / max(total_embedded_bytes, 1), 2),
        "window_ms": float(window_ms),
        "imu_rate_hz": float(imu_rate_hz),
        "esp32_lx6_measured": False,
        "note": (
            "Total footprint sums learned FP32 weights + CAD exterior surface table (Flash/RODATA) "
            "+ ring buffer + working scratch (RAM); learned weights alone understate deployment footprint."
        ),
    }


# ------------------------------------------------------------------ Post-hoc scalar temperature scaling


def fit_scalar_temperature(
    logits,
    labels: Sequence[int],
    *,
    t_min: float = 0.15,
    t_max: float = 10.0,
) -> float:
    """Fit post-hoc scalar temperature ``T > 0`` minimizing multiclass NLL (zero SciPy)."""
    np_ = _require_numpy()
    Z = np_.asarray(logits, dtype=np_.float64)
    y = np_.asarray(labels, dtype=np_.int64)
    if Z.ndim != 2 or len(Z) == 0 or len(Z) != len(y):
        return 1.0

    idx = np_.arange(len(y))

    def _nll(temp: float) -> float:
        scaled = Z / temp
        shifted = scaled - np_.max(scaled, axis=1, keepdims=True)
        lse = np_.log(np_.sum(np_.exp(shifted), axis=1))
        return float(-np_.mean(shifted[idx, y] - lse))

    log_grid = np_.linspace(math.log(t_min), math.log(t_max), 61)
    vals = [_nll(math.exp(float(lt))) for lt in log_grid]
    best_i = int(np_.argmin(vals))
    lo = float(log_grid[max(0, best_i - 1)])
    hi = float(log_grid[min(len(log_grid) - 1, best_i + 1)])

    # Golden-section refinement on log(T)
    phi = (math.sqrt(5.0) - 1.0) * 0.5
    c = hi - phi * (hi - lo)
    d = lo + phi * (hi - lo)
    fc = _nll(math.exp(c))
    fd = _nll(math.exp(d))
    for _ in range(36):
        if fc < fd:
            hi = d
            d = c
            fd = fc
            c = hi - phi * (hi - lo)
            fc = _nll(math.exp(c))
        else:
            lo = c
            c = d
            fc = fd
            d = lo + phi * (hi - lo)
            fd = _nll(math.exp(d))

    t_opt = math.exp(0.5 * (lo + hi))
    if _nll(1.0) <= _nll(t_opt) + 1e-12:
        return 1.0
    return float(t_opt)


def _select_contact_threshold(
    p_contact,
    j_imp_mag,
    y_contact,
    *,
    grid=None,
    max_fpr: float = 0.15,
    min_tpr: float = 0.65,
    smooth_bw: float = 0.05,
    default: float = 0.5,
) -> float:
    """Calibrate scalar impulsive contact threshold ``tau`` strictly on validation trials.

    Evaluates ``(p_contact >= tau) & (j_imp_mag >= 0.022)`` over ``grid`` (default
    ``np.linspace(0.35, 0.90, 23)``) using a kernel-smoothed prevalence-invariant
    weighted Youden score ``TPR_smooth - 1.5 * FPR_smooth`` (bandwidth ``smooth_bw``,
    centering ``tau`` in the maximum-margin valley rather than hugging individual
    validation samples):
      * If any candidate satisfies hard ``FPR <= max_fpr`` and ``TPR >= min_tpr``,
        maximizes the smoothed Youden score over the feasible set (tie-breaking by
        lower smoothed FPR, then closeness to ``0.5``).
      * Otherwise maximizes the smoothed Youden score over the full grid.
    Returns ``default`` when either positive or negative trials are absent.
    """
    np_ = _require_numpy()
    p = np_.asarray(p_contact, dtype=np_.float64)
    j = np_.asarray(j_imp_mag, dtype=np_.float64)
    y = np_.asarray(y_contact, dtype=bool)
    n_pos = int(np_.sum(y))
    n_neg = int(np_.sum(~y))
    if n_pos == 0 or n_neg == 0:
        return float(default)

    taus = np_.linspace(0.35, 0.90, 23) if grid is None else np_.asarray(grid, dtype=np_.float64)
    j_ok = (j >= 0.022).astype(np_.float64)
    bw = max(float(smooth_bw), 1e-3)
    feasible = []
    fallback = []
    for tau_val in taus:
        tau = float(tau_val)
        pred = (p >= tau) & (j >= 0.022)
        tp = int(np_.sum(pred & y))
        fp = int(np_.sum(pred & (~y)))
        tpr = tp / n_pos
        fpr = fp / n_neg
        soft = j_ok / (1.0 + np_.exp(-np_.clip((p - tau) / bw, -40.0, 40.0)))
        tpr_s = float(np_.sum(soft[y])) / n_pos
        fpr_s = float(np_.sum(soft[~y])) / n_neg
        youden_s = tpr_s - 1.5 * fpr_s
        cand = (round(youden_s, 12), round(-fpr_s, 12), -abs(tau - 0.5), tau)
        if fpr <= max_fpr + 1e-12 and tpr >= min_tpr - 1e-12:
            feasible.append(cand)
        fallback.append(cand)

    if feasible:
        feasible.sort(reverse=True)
        return float(feasible[0][-1])
    fallback.sort(reverse=True)
    return float(fallback[0][-1])


def _select_sustained_threshold(
    imp_triggered,
    p_sust,
    sust_mech_ok,
    y_contact,
    y_sust_pos,
    *,
    grid=(0.50, 0.60, 0.70, 0.80),
    max_fpr: float = 0.15,
    default: float = 0.50,
) -> float:
    """Calibrate scalar sustained-branch threshold on validation trials with negatives.

    Ensures ``sust_triggered`` does not inflate validation FPR above ``max_fpr`` while
    preserving genuine silent sustained pushes (tie-breaking toward lower threshold so
    soft sustained pushes are not unnecessarily suppressed).
    """
    np_ = _require_numpy()
    imp_t = np_.asarray(imp_triggered, dtype=bool)
    ps = np_.asarray(p_sust, dtype=np_.float64)
    mech = np_.asarray(sust_mech_ok, dtype=bool)
    y = np_.asarray(y_contact, dtype=bool)
    y_s = np_.asarray(y_sust_pos, dtype=bool)
    n_neg = int(np_.sum(~y))
    n_pos = int(np_.sum(y))
    n_sust = int(np_.sum(y_s))
    if n_neg == 0:
        return float(default)

    feasible = []
    fallback = []
    for tau_val in grid:
        tau = float(tau_val)
        sust_t = mech & (ps >= tau)
        pred = imp_t | sust_t
        tp = int(np_.sum(pred & y))
        fp = int(np_.sum(pred & (~y)))
        sust_fp = int(np_.sum(sust_t & (~y)))
        fpr = fp / n_neg
        tpr = (tp / n_pos) if n_pos > 0 else 0.0
        youden = tpr - 1.5 * fpr
        sust_rec = (int(np_.sum(sust_t & y_s)) / n_sust) if n_sust > 0 else 0.0
        if fpr <= max_fpr + 1e-12:
            feasible.append((round(youden, 12), round(sust_rec, 12), round(-fpr, 12), -sust_fp, -tau, tau))
        fallback.append((round(youden, 12), -sust_fp, round(sust_rec, 12), -tau, tau))

    if feasible:
        feasible.sort(reverse=True)
        return float(feasible[0][-1])
    fallback.sort(reverse=True)
    return float(fallback[0][-1])


# ------------------------------------------------------------------ Modality sanitization & sustained features


def sanitize_and_assess_modalities(
    trial: Mapping[str, object],
    *,
    modality_mask: tuple[float, float, float] | None = None,
    imu_valid: bool | None = None,
    mic_valid: bool | None = None,
    encoder_valid: bool | None = None,
    map_valid: bool | None = None,
) -> tuple[dict[str, object], dict[str, float]]:
    """Sanitize sensor arrays against NaN/Inf/missing streams and estimate modality reliability.

    Reconciles explicit boolean validity flags (``imu_valid``, ``mic_valid``,
    ``encoder_valid``, ``map_valid``), optional ``trial["modality_flags"]``, and the
    legacy ``modality_mask=(has_imu, has_enc, has_mic)`` tuple.
    """
    np_ = _require_numpy()
    flags_in = trial.get("modality_flags")
    flags_map = flags_in if isinstance(flags_in, Mapping) else {}

    def _resolve_flag(explicit, key: str, mask_idx: int | None, default: bool = True) -> bool:
        if explicit is not None:
            return bool(explicit)
        if key in flags_map and flags_map[key] is not None:
            return bool(flags_map[key])
        if modality_mask is not None and mask_idx is not None:
            return float(modality_mask[mask_idx]) > 0.5
        return default

    f_imu = _resolve_flag(imu_valid, "imu_valid", 0, True)
    f_enc = _resolve_flag(encoder_valid, "encoder_valid", 1, True)
    f_mic = _resolve_flag(mic_valid, "mic_valid", 2, True)
    f_map = _resolve_flag(map_valid, "map_valid", None, True)

    clean = dict(trial)
    t = np_.asarray(trial["t_s"], dtype=np_.float64)
    n = len(t)

    # IMU assessment & sanitization
    r_imu = 0.0
    if f_imu and trial.get("accel_imu") is not None and trial.get("gyro") is not None:
        a_raw = np_.asarray(trial["accel_imu"], dtype=np_.float64).copy()
        g_raw = np_.asarray(trial["gyro"], dtype=np_.float64).copy()
        finite_a = np_.all(np_.isfinite(a_raw), axis=1)
        finite_g = np_.all(np_.isfinite(g_raw), axis=1)
        finite_both = finite_a & finite_g
        valid_frac = float(np_.mean(finite_both)) if n > 0 else 0.0
        if valid_frac >= 0.5:
            # Replace isolated NaN/Inf samples cleanly with nominal gravity / zero rate
            a_raw[~finite_a] = np_.array([0.0, 0.0, GRAVITY_M_S2], dtype=np_.float64)
            g_raw[~finite_g] = 0.0
            clip_frac = 0.0
            if trial.get("ring") is not None:
                try:
                    ring = trial["ring"]
                    clip_frac = float(np_.mean((ring["flags"] & IMU_CLIPPED) != 0))
                except Exception:
                    clip_frac = 0.0
            else:
                # Approximate ±8g rail saturation heuristic
                clip_frac = float(np_.mean(np_.any(np_.abs(a_raw) >= 77.0, axis=1)))
            r_imu = float(np_.clip(valid_frac * (1.0 - 0.45 * min(clip_frac * 5.0, 1.0)), 0.35, 1.0))
            clean["accel_imu"] = a_raw
            clean["gyro"] = g_raw
        else:
            r_imu = 0.0
            clean["accel_imu"] = np_.tile(np_.array([0.0, 0.0, GRAVITY_M_S2]), (n, 1))
            clean["gyro"] = np_.zeros((n, 3), dtype=np_.float64)
    else:
        clean["accel_imu"] = np_.tile(np_.array([0.0, 0.0, GRAVITY_M_S2]), (n, 1))
        clean["gyro"] = np_.zeros((n, 3), dtype=np_.float64)

    if trial.get("up") is not None:
        up_raw = np_.asarray(trial["up"], dtype=np_.float64).copy()
        if up_raw.ndim == 2:
            bad = ~np_.all(np_.isfinite(up_raw), axis=1)
            up_raw[bad] = np_.array([0.0, 0.0, 1.0], dtype=np_.float64)
        elif not np_.all(np_.isfinite(up_raw)):
            up_raw = np_.array([0.0, 0.0, 1.0], dtype=np_.float64)
        clean["up"] = up_raw

    # Encoder / command history assessment
    r_enc = 0.0
    enc_keys = ("wheel_v_m_s", "wheel_w_rad_s", "cmd_v_m_s", "cmd_w_rad_s")
    if f_enc and trial.get("wheel_v_m_s") is not None and trial.get("wheel_w_rad_s") is not None:
        enc_valid_fracs = []
        for k in enc_keys:
            if trial.get(k) is None:
                clean[k] = np_.zeros(n, dtype=np_.float64)
            else:
                arr = np_.asarray(trial[k], dtype=np_.float64).copy()
                fin = np_.isfinite(arr)
                enc_valid_fracs.append(float(np_.mean(fin)) if n > 0 else 0.0)
                arr[~fin] = 0.0
                clean[k] = arr
        min_frac = min(enc_valid_fracs) if enc_valid_fracs else 0.0
        r_enc = float(min_frac) if min_frac >= 0.5 else 0.0
    if r_enc <= 0.0:
        for k in enc_keys:
            clean[k] = np_.zeros(n, dtype=np_.float64)

    # Microphone assessment (detects dropped/missing, NaN, dead/silent, or pinned-rail audio)
    r_mic = 0.0
    if f_mic and trial.get("audio") is not None:
        aud = np_.asarray(trial["audio"], dtype=np_.float64).ravel().copy()
        if len(aud) >= 16:
            fin = np_.isfinite(aud)
            fin_frac = float(np_.mean(fin))
            if fin_frac >= 0.8:
                aud[~fin] = 0.0
                rms = float(np_.sqrt(np_.mean(aud * aud)))
                sat_frac = float(np_.mean(np_.abs(aud) >= 0.995))
                if rms > 1e-6 and sat_frac < 0.35:
                    r_mic = float(np_.clip(fin_frac * (1.0 - 1.5 * sat_frac), 0.2, 1.0))
                    clean["audio"] = aud.astype(np_.float32)
                else:
                    r_mic = 0.0
                    clean["audio"] = None
            else:
                clean["audio"] = None
        else:
            clean["audio"] = None
    else:
        clean["audio"] = None

    # SLAM map prior assessment
    obs = trial.get("slam_obstacles_body")
    r_map = 0.0
    if f_map and obs is not None and len(obs) > 0:
        obs_arr = np_.asarray(obs, dtype=np_.float64)
        if obs_arr.ndim == 2 and obs_arr.shape[1] >= 2 and np_.all(np_.isfinite(obs_arr)):
            r_map = 1.0
        else:
            clean["slam_obstacles_body"] = None
    else:
        clean["slam_obstacles_body"] = None

    rel = {"imu": round(r_imu, 4), "encoder": round(r_enc, 4), "mic": round(r_mic, 4), "map": round(r_map, 4)}
    return clean, rel


def _extract_sustained_and_temporal_context(
    trial: Mapping[str, object],
    bundle: Mapping[str, object],
    *,
    windows: WindowConfig,
    body: MBot2RigidBody,
    cad_grid: ChassisSurfaceGrid,
    rel: Mapping[str, float],
) -> dict[str, object]:
    """Compute acoustic-free sustained-contact branch features + 14-D temporal summary features."""
    np_ = _require_numpy()
    t = np_.asarray(trial["t_s"], dtype=np_.float64)
    n = len(t)
    a_imu = np_.asarray(trial["accel_imu"], dtype=np_.float64)
    omega = np_.asarray(trial["gyro"], dtype=np_.float64)
    zeros = np_.zeros(n, dtype=np_.float64)
    has_enc = rel["encoder"] > 0.5
    cv = (zeros if trial.get("cmd_v_m_s") is None else np_.asarray(trial["cmd_v_m_s"], dtype=np_.float64)) * float(has_enc)
    cw = (zeros if trial.get("cmd_w_rad_s") is None else np_.asarray(trial["cmd_w_rad_s"], dtype=np_.float64)) * float(has_enc)
    wv = (zeros if trial.get("wheel_v_m_s") is None else np_.asarray(trial["wheel_v_m_s"], dtype=np_.float64)) * float(has_enc)
    ww = (zeros if trial.get("wheel_w_rad_s") is None else np_.asarray(trial["wheel_w_rad_s"], dtype=np_.float64)) * float(has_enc)
    up = trial.get("up")

    res = compute_motion_residuals(t, a_imu, omega, cv, cw, wv, ww, up=up, body=body, use_lever_arm=True)
    a_res = res["a_residual"]
    a_res_mag = np_.linalg.norm(a_res, axis=1)
    g_mag = np_.linalg.norm(omega, axis=1)

    onset_s = float(bundle["onset_s"])
    sust_window_ms = max(100.0, 5.0 * windows.impact_window_ms)

    imp_sust = reconstruct_impact_impulse(
        t, a_imu, omega, onset_s, sust_window_ms,
        up=up, body=body,
        a_predicted=res["a_predicted"] if has_enc else None,
        alpha_predicted=res["alpha_predicted"] if has_enc else None,
        use_lever_arm=True,
    )
    j_sust = imp_sust["linear_impulse_ns"]
    l_sust = imp_sust["angular_impulse_nms"]
    j_sust_mag = float(np_.linalg.norm(j_sust))
    j_imp = np_.asarray(bundle["impulse_6d"][:3], dtype=np_.float64)
    j_imp_mag = float(np_.linalg.norm(j_imp))

    # Window masks (pre / impact / post / sustained)
    pre_mask = (t >= onset_s - windows.pre_window_ms * 1e-3) & (t <= onset_s)
    if not np_.any(pre_mask):
        pre_mask[0] = True
    imp_end_s = onset_s + windows.impact_window_ms * 1e-3
    imp_mask = (t >= onset_s) & (t <= imp_end_s)
    if not np_.any(imp_mask):
        imp_mask[int(np_.argmin(np_.abs(t - onset_s)))] = True
    post_mask = (t >= imp_end_s) & (t <= imp_end_s + windows.post_window_ms * 1e-3)
    if not np_.any(post_mask):
        post_mask[-1] = True
    sust_mask = (t >= onset_s) & (t <= onset_s + sust_window_ms * 1e-3)
    if not np_.any(sust_mask):
        sust_mask = imp_mask

    sust_mean_a = float(np_.mean(a_res_mag[sust_mask]))
    pre_a_mean = float(np_.mean(a_res_mag[pre_mask]))
    pre_a_std = float(np_.std(a_res_mag[pre_mask]))
    pre_g_mean = float(np_.mean(g_mag[pre_mask]))
    imp_a_mean = float(np_.mean(a_res_mag[imp_mask]))
    imp_a_peak = float(np_.max(a_res_mag[imp_mask]))
    post_a_mean = float(np_.mean(a_res_mag[post_mask]))

    # Half-peak pulse width on acceleration residual
    pk_i = int(np_.argmax(a_res_mag))
    half_pk = 0.5 * max(float(a_res_mag[pk_i]), 1e-6)
    l_i = pk_i
    while l_i > 0 and a_res_mag[l_i - 1] >= half_pk:
        l_i -= 1
    r_i = pk_i
    while r_i + 1 < n and a_res_mag[r_i + 1] >= half_pk:
        r_i += 1
    pulse_ms = float((t[r_i] - t[l_i]) * 1e3) if r_i > l_i else float(np_.median(np_.diff(t)) * 1e3)

    # Uncommanded mechanical indicator (purely encoder/command, zero audio)
    v_pre = float(np_.median(wv[pre_mask]))
    w_pre = float(np_.median(ww[pre_mask]))
    v_post = float(np_.mean(wv[post_mask]))
    cmd_v_pre = float(np_.median(cv[pre_mask]))
    cmd_w_pre = float(np_.median(cw[pre_mask]))
    cmd_span = (t >= onset_s - 0.08) & (t <= onset_s + sust_window_ms * 1e-3)
    cmd_step_v = float(np_.max(cv[cmd_span]) - np_.min(cv[cmd_span])) if np_.any(cmd_span) else 0.0
    cmd_step_w = float(np_.max(cw[cmd_span]) - np_.min(cw[cmd_span])) if np_.any(cmd_span) else 0.0
    cmd_v_post = float(np_.mean(cv[imp_mask | post_mask])) if np_.any(imp_mask | post_mask) else cmd_v_pre
    cmd_v_delta = float(cmd_v_post - cmd_v_pre)

    if has_enc:
        quiet_cmd = (abs(cmd_v_pre) < 0.08) and (abs(cmd_w_pre) < 0.25) and (cmd_step_v < 0.10) and (cmd_step_w < 0.35)
        strong_cmd = (cmd_step_v >= 0.15) or (cmd_step_w >= 0.60)
        uncommanded_ind = 1.0 if quiet_cmd else (-1.2 if strong_cmd else 0.15)
    else:
        # Without encoders, neither strongly boost nor strongly suppress sustained branch
        uncommanded_ind = 0.25

    j_sust_horiz = math.hypot(float(j_sust[0]), float(j_sust[1]))
    is_floor_bump = (j_sust[2] > 0.0) and (abs(float(j_sust[2])) > 1.25 * max(j_sust_horiz, 1e-6))
    not_floor_bump = -2.5 if is_floor_bump else 1.0

    # Sustained work-energy invariant
    inv_I = np_.linalg.inv(body.inertia_mat)
    v_pre_vec = np_.array([v_pre, 0.0, 0.0], dtype=np_.float64)
    w_pre_vec = np_.array([0.0, 0.0, w_pre], dtype=np_.float64)
    k_sust = 0.5 * float(np_.dot(j_sust, j_sust)) / body.mass_kg + 0.5 * float(l_sust @ inv_I @ l_sust)
    dk_sust = float(np_.dot(v_pre_vec, j_sust)) + float(np_.dot(w_pre_vec, l_sust)) + k_sust
    rho_sust = float(np_.clip(dk_sust / max(k_sust, 1e-9), -2.0, 2.5))

    # 6-D acoustic-free sustained-contact branch feature vector
    sust_features = np_.array([
        min(j_sust_mag / 0.10, 4.0),
        min(sust_mean_a / 2.8, 4.0),
        min(pulse_ms / 45.0, 3.0),
        uncommanded_ind,
        not_floor_bump,
        rho_sust,
    ], dtype=np_.float32)

    # Sustained-window surface feature matrix (used for localization when sustained branch wins)
    pts = cad_grid.points_m
    nrms = cad_grid.normals
    j_hat_s = j_sust / max(j_sust_mag, 1e-9)
    r_rel = pts - body.com_vec[None, :]
    l_pred_s = np_.cross(r_rel, j_sust[None, :])
    mom_err_s = np_.linalg.norm(l_pred_s - l_sust[None, :], axis=1) / max(j_sust_mag, 1e-6)
    comp_s = -(nrms @ j_hat_s)
    sf_sust = np_.asarray(bundle["surface_features"], dtype=np_.float64).copy()
    sf_sust[:, 0] = -0.5 * (mom_err_s / 0.014) ** 2
    sf_sust[:, 1] = -0.5 * (np_.maximum(0.0, 0.15 - comp_s) / 0.16) ** 2
    sf_sust[:, 2] = comp_s
    sf_sust[:, 3] = 0.0  # external sustained push: do not bias to leading velocity face
    sf_sust[:, 4] = 0.0

    # Acoustic pre/post contrast (zeroed cleanly when mic unavailable)
    ac_ratio = 0.0
    if rel["mic"] > 0.5 and trial.get("audio") is not None:
        aud = np_.asarray(trial["audio"], dtype=np_.float64).ravel()
        fs = float(trial.get("audio_rate_hz", 16000.0))
        idx0 = int(round((onset_s - float(t[0])) * fs))
        pre_n = max(16, int(round(windows.pre_window_ms * 1e-3 * fs)))
        imp_n = max(32, int(round(max(windows.impact_window_ms, 25.0) * 1e-3 * fs)))
        pre_seg = aud[max(0, idx0 - pre_n):max(1, min(len(aud), idx0))]
        imp_seg = aud[max(0, min(len(aud) - 1, idx0)):min(len(aud), max(0, idx0) + imp_n)]
        r_pre = float(np_.sqrt(np_.mean(pre_seg * pre_seg))) if len(pre_seg) else 1e-6
        r_imp_a = float(np_.sqrt(np_.mean(imp_seg * imp_seg))) if len(imp_seg) else 1e-6
        ac_ratio = float(np_.clip(math.log((r_imp_a + 1e-5) / (r_pre + 1e-5)), -2.0, 4.0))

    # 14-D compact pre/impact/post summary temporal features for H0.4
    imp_gyro_delta = float(np_.linalg.norm(omega[imp_mask][-1] - omega[imp_mask][0])) if np_.sum(imp_mask) >= 2 else 0.0
    j_z_ratio = float(np_.clip(j_sust[2] / max(j_sust_horiz, 0.015), -3.0, 3.0))
    sust_ratio = float(np_.clip(j_sust_mag / max(j_imp_mag, 0.015), 0.0, 6.0))
    temporal_summary = np_.array([
        pre_a_mean * 0.2,
        pre_a_std * 0.5,
        pre_g_mean * 0.5,
        v_pre * float(rel["encoder"]),
        imp_a_mean * 0.1,
        imp_a_peak * 0.05,
        imp_gyro_delta * 0.5,
        j_z_ratio,
        post_a_mean * 0.2,
        float(np_.clip(post_a_mean / max(imp_a_peak, 0.5), 0.0, 2.0)),
        (v_post - v_pre) * float(rel["encoder"]),
        sust_ratio * 0.25,
        ac_ratio * float(rel["mic"]),
        float(rel["encoder"]) - 0.5,
    ], dtype=np_.float32)

    # Pre-impact tilt check (flat floor vs steep ramp) for non-holonomic passivity guard
    if up is not None:
        up_arr = np_.asarray(up, dtype=np_.float64)
        up_pre = np_.mean(up_arr[pre_mask], axis=0) if up_arr.ndim == 2 else up_arr
        flat_ground = bool(math.hypot(float(up_pre[0]), float(up_pre[1])) < 0.20)
    else:
        flat_ground = True

    return {
        "sust_features": sust_features,
        "sust_impulse_6d": imp_sust["impulse_6d"].astype(np_.float64),
        "sust_surface_features": sf_sust.astype(np_.float32),
        "j_sust_mag": j_sust_mag,
        "sust_mean_a": sust_mean_a,
        "pulse_ms": pulse_ms,
        "is_floor_bump": is_floor_bump,
        "uncommanded_ind": uncommanded_ind,
        "has_encoder": bool(has_enc),
        "v_pre": float(v_pre),
        "w_pre": float(w_pre),
        "cmd_step_v": float(cmd_step_v),
        "cmd_v_delta": float(cmd_v_delta),
        "flat_ground": flat_ground,
        "temporal_summary": temporal_summary,
    }


# ------------------------------------------------------------------ H0.1: Post-hoc Temperature Scaling


class H0CalibratedEstimator(HybridPhysicsLearnedEstimator):
    """H0.1: H0 baseline + post-hoc scalar temperature scaling (+4 B -> 472 B FP32)."""

    model_id = "H0.1"
    family_name = "hybrid_h0_1_calibrated"

    def __init__(
        self,
        *,
        use_slam_prior: bool = False,
        windows: WindowConfig = WindowConfig(),
        body: MBot2RigidBody | None = None,
    ):
        super().__init__(use_slam_prior=use_slam_prior, windows=windows, body=body)
        self._temperature = None       # scalar FP32 (+4 B -> 472 B learned weights)
        # Scalar FP32 operating-point contact threshold (replaces hardcoded 0.5f literal;
        # calibrated strictly on val_trials when both positives & negatives are present).
        self._contact_threshold = 0.5

    @property
    def learned_param_count(self) -> int:
        base = super().learned_param_count
        return base + (1 if self._temperature is not None else 0)

    def _raw_hypothesis_logits(self, physics_features, *, reliability: Mapping[str, float] | None = None):
        np_ = _require_numpy()
        xpn = ((physics_features - self._p_mean) / self._p_std).astype(np_.float32)
        if reliability is not None:
            # Neutral-impute missing modality feature slots (set z-score to 0.0)
            r_enc = float(reliability.get("encoder", 1.0))
            r_mic = float(reliability.get("mic", 1.0))
            xpn = xpn.copy()
            xpn[5] *= r_enc   # rho_k
            xpn[6] *= r_enc   # pre_speed
            xpn[7] *= r_enc   # cmd_step_v
            xpn[8] *= r_enc   # cmd_step_w
            xpn[10] *= r_mic  # ac_snr
        return (xpn.astype(np_.float64) @ self._w_hyp.astype(np_.float64) + self._b_hyp.astype(np_.float64))

    def _fit_temperature_on_trials(self, val_trials: Sequence[Mapping[str, object]]) -> float:
        t_opt, _ = self._fit_temperature_and_threshold_on_trials(val_trials)
        return t_opt

    def _fit_temperature_and_threshold_on_trials(
        self, val_trials: Sequence[Mapping[str, object]]
    ) -> tuple[float, float]:
        np_ = _require_numpy()
        temp_logits = []
        temp_labels = []
        all_logits = []
        all_j_mag = []
        all_y_contact = []
        for tr in val_trials:
            b = extract_trial_physics_bundle(
                tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
                use_slam_prior=self.use_slam_prior,
            )
            raw_z = self._raw_hypothesis_logits(b["physics_features"])
            all_logits.append(raw_z)
            all_j_mag.append(float(np_.linalg.norm(b["impulse_6d"][:3])))
            all_y_contact.append(bool(tr.get("is_contact")))
            gt_hyp = str(tr.get("expected_hypothesis", "unknown"))
            if gt_hyp in HYPOTHESIS_TO_IDX:
                temp_logits.append(raw_z)
                temp_labels.append(HYPOTHESIS_TO_IDX[gt_hyp])

        t_opt = fit_scalar_temperature(np_.vstack(temp_logits), temp_labels) if temp_logits else 1.0
        if not all_logits:
            return t_opt, 0.5
        t_eff = max(float(t_opt), 1e-3)
        probs = _softmax_rows(np_.vstack(all_logits) / t_eff)
        p_imp_contact = probs[:, 0] + probs[:, 1] + probs[:, 2]
        tau_opt = _select_contact_threshold(p_imp_contact, all_j_mag, all_y_contact)
        return t_opt, tau_opt

    def fit(
        self,
        train_trials: Sequence[Mapping[str, object]],
        *,
        val_trials: Sequence[Mapping[str, object]] | None = None,
        epochs: int = 240,
        lr: float = 0.08,
    ) -> "H0CalibratedEstimator":
        np_ = _require_numpy()
        if val_trials is not None and len(val_trials) > 0:
            super().fit(train_trials, epochs=epochs, lr=lr)
            t_opt, tau_opt = self._fit_temperature_and_threshold_on_trials(val_trials)
            self._temperature = np_.float32(t_opt)
            self._contact_threshold = np_.float32(tau_opt)
            return self

        # No explicit validation fold: fit 2-fold OOF logits for honest temperature estimation,
        # then fit base weights on full train_trials. Keep contact threshold at fallback 0.5.
        if len(train_trials) >= 12:
            tr_a, tr_b, _ = episode_disjoint_split(train_trials, train_frac=0.5, val_frac=0.5, seed=127)
            oof_logits = []
            oof_labels = []
            for fold_tr, fold_va in ((tr_a, tr_b), (tr_b, tr_a)):
                if not fold_tr or not fold_va:
                    continue
                tmp = HybridPhysicsLearnedEstimator(
                    use_slam_prior=self.use_slam_prior, windows=self.windows, body=self.body
                )
                tmp.fit(fold_tr, epochs=epochs, lr=lr)
                for tr in fold_va:
                    gt_hyp = str(tr.get("expected_hypothesis", "unknown"))
                    if gt_hyp not in HYPOTHESIS_TO_IDX:
                        continue
                    b = extract_trial_physics_bundle(
                        tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
                        use_slam_prior=self.use_slam_prior,
                    )
                    xpn = ((b["physics_features"] - tmp._p_mean) / tmp._p_std).astype(np_.float64)
                    oof_logits.append(xpn @ tmp._w_hyp.astype(np_.float64) + tmp._b_hyp.astype(np_.float64))
                    oof_labels.append(HYPOTHESIS_TO_IDX[gt_hyp])
            super().fit(train_trials, epochs=epochs, lr=lr)
            t_opt = fit_scalar_temperature(np_.vstack(oof_logits), oof_labels) if oof_logits else 1.0
            self._temperature = np_.float32(t_opt)
        else:
            super().fit(train_trials, epochs=epochs, lr=lr)
            t_opt = self._fit_temperature_on_trials(train_trials)
            self._temperature = np_.float32(t_opt)
        self._contact_threshold = np_.float32(0.5)
        return self

    def predict(self, trial: Mapping[str, object], *, modality_mask=(1.0, 1.0, 1.0)) -> dict[str, object]:
        np_ = _require_numpy()
        t0 = time.perf_counter()
        bundle = extract_trial_physics_bundle(
            trial, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
            use_slam_prior=self.use_slam_prior, modality_mask=modality_mask,
        )
        temp = max(float(self._temperature) if self._temperature is not None else 1.0, 1e-3)
        tau_contact = float(self._contact_threshold) if self._contact_threshold is not None else 0.5
        logits = self._raw_hypothesis_logits(bundle["physics_features"]) / temp
        p_hyp = _softmax_rows(logits[None, :])[0]
        top_hyp = HYPOTHESES[int(np_.argmax(p_hyp))]
        j_mag = float(np_.linalg.norm(bundle["impulse_6d"][:3]))
        is_contact = bool(float(p_hyp[0] + p_hyp[1] + p_hyp[2]) >= tau_contact and j_mag >= 0.022)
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
            "temperature": temp,
            "contact_threshold": round(tau_contact, 4),
            "inference_ms": (time.perf_counter() - t0) * 1e3,
        }


# ------------------------------------------------------------------ H0.2: Dual-Branch Impulsive vs Sustained


class H0DualBranchEstimator(H0CalibratedEstimator):
    """H0.2: H0.1 + separate impulsive vs sustained-contact detector branches (500 B FP32).

    The sustained branch operates strictly on extended-window mechanical momentum &
    command-residual invariants so weak or silent acoustics never veto a strong
    sustained external push.
    """

    model_id = "H0.2"
    family_name = "hybrid_h0_2_dual_branch"

    # Physics-grounded prior weights for 6-D acoustic-free sustained-contact logistic head:
    # [j_sust/0.10, sust_mean_a/2.8, pulse_ms/45, uncommanded_ind, not_floor_bump, rho_sust]
    _PRIOR_W_SUST = (1.65, 1.35, 0.95, 1.85, 1.40, 0.45)
    _PRIOR_B_SUST = -4.60

    def __init__(
        self,
        *,
        use_slam_prior: bool = False,
        windows: WindowConfig = WindowConfig(),
        body: MBot2RigidBody | None = None,
    ):
        super().__init__(use_slam_prior=use_slam_prior, windows=windows, body=body)
        self._w_sust = None  # (6,) FP32
        self._b_sust = None  # (1,) FP32
        # Scalar FP32 operating-point sustained-branch threshold (replaces hardcoded 0.5f literal)
        self._sust_threshold = 0.5

    @property
    def learned_param_count(self) -> int:
        base = super().learned_param_count
        extra = sum(a.size for a in (self._w_sust, self._b_sust) if a is not None)
        return base + int(extra)

    @staticmethod
    def _sust_mech_ok(ctx: Mapping[str, object], rel: Mapping[str, float] | None = None) -> bool:
        """Mechanical guard for the acoustic-free sustained-contact branch.

        When encoders are valid, requires ``quiet_cmd`` (``uncommanded_ind >= 0.5``) so
        gentle driving / floor-roughness negatives (``uncommanded_ind == 0.15``) never
        spuriously trigger sustained contact. When encoders are dropped, relaxes to
        ``uncommanded_ind >= 0.20`` paired with stricter ``sust_mean_a >= 2.0`` so
        encoder-dropout stress stays graceful.
        """
        if ctx["is_floor_bump"]:
            return False
        if float(ctx["j_sust_mag"]) < 0.045:
            return False
        has_enc = (
            (float(rel["encoder"]) > 0.5)
            if (rel is not None and "encoder" in rel)
            else bool(ctx.get("has_encoder", True))
        )
        if has_enc:
            return float(ctx["sust_mean_a"]) >= 1.6 and float(ctx["uncommanded_ind"]) >= 0.5
        return float(ctx["sust_mean_a"]) >= 2.0 and float(ctx["uncommanded_ind"]) >= 0.20

    def _fit_sustained_branch(self, train_trials: Sequence[Mapping[str, object]]) -> None:
        np_ = _require_numpy()
        w_prior = np_.asarray(self._PRIOR_W_SUST, dtype=np_.float64)
        b_prior = float(self._PRIOR_B_SUST)
        w = w_prior.copy()
        b = b_prior

        X_s = []
        y_s = []
        for tr in train_trials:
            clean_tr, rel = sanitize_and_assess_modalities(tr)
            if rel["imu"] <= 0.0:
                continue
            bundle = extract_trial_physics_bundle(
                clean_tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
                use_slam_prior=self.use_slam_prior,
                modality_mask=(rel["imu"], rel["encoder"], rel["mic"]),
            )
            ctx = _extract_sustained_and_temporal_context(
                clean_tr, bundle, windows=self.windows, body=self.body, cad_grid=self.cad_grid, rel=rel
            )
            X_s.append(ctx["sust_features"].astype(np_.float64))
            is_sust_pos = (
                bool(tr.get("is_contact"))
                and (
                    str(tr.get("expected_hypothesis")) == "sustained_external_push"
                    or float(tr.get("contact_duration_ms", 0.0)) >= 45.0
                )
            )
            y_s.append(1.0 if is_sust_pos else 0.0)

        # Fine-tune gently around physics prior only when sustained positive examples exist
        if X_s and sum(y_s) >= 1.0:
            Xs = np_.vstack(X_s)
            ys = np_.asarray(y_s, dtype=np_.float64)
            # Class-balanced weights so rare sustained pushes still inform the branch
            pos_w = len(ys) / max(2.0 * float(np_.sum(ys)), 1.0)
            neg_w = len(ys) / max(2.0 * float(np_.sum(1.0 - ys)), 1.0)
            sw = np_.where(ys > 0.5, pos_w, neg_w)
            for _ in range(90):
                z = np_.clip(Xs @ w + b, -40.0, 40.0)
                p = 1.0 / (1.0 + np_.exp(-z))
                diff = (p - ys) * sw / len(ys)
                gw = Xs.T @ diff + 0.35 * (w - w_prior)
                gb = float(np_.sum(diff)) + 0.35 * (b - b_prior)
                w = np_.clip(w - 0.08 * gw, -1.0, 4.5)
                # Preserve positive monotonic response to sustained impulse & uncommanded push
                w[0] = max(w[0], 0.85)
                w[1] = max(w[1], 0.65)
                w[3] = max(w[3], 0.90)
                w[4] = max(w[4], 0.80)
                b = float(np_.clip(b - 0.08 * gb, -7.5, -1.5))

        self._w_sust = w.astype(np_.float32)
        self._b_sust = np_.array([b], dtype=np_.float32)

    def _calibrate_sustained_threshold_on_trials(
        self,
        val_trials: Sequence[Mapping[str, object]],
    ) -> float:
        np_ = _require_numpy()
        temp = max(float(self._temperature) if self._temperature is not None else 1.0, 1e-3)
        tau_contact = float(self._contact_threshold) if self._contact_threshold is not None else 0.5
        imp_trigs = []
        p_susts = []
        mech_oks = []
        y_contacts = []
        y_susts = []
        for tr in val_trials:
            rel = {"imu": 1.0, "encoder": 1.0, "mic": 1.0, "map": 1.0 if self.use_slam_prior else 0.0}
            bundle = extract_trial_physics_bundle(
                tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
                use_slam_prior=self.use_slam_prior, modality_mask=(1.0, 1.0, 1.0),
            )
            ctx = _extract_sustained_and_temporal_context(
                tr, bundle, windows=self.windows, body=self.body, cad_grid=self.cad_grid, rel=rel
            )
            logits = self._raw_hypothesis_logits(bundle["physics_features"]) / temp
            p_hyp = _softmax_rows(logits[None, :])[0]
            j_imp_mag = float(np_.linalg.norm(bundle["impulse_6d"][:3]))
            p_imp_contact = float(p_hyp[0] + p_hyp[1] + p_hyp[2])
            imp_trigs.append(bool(p_imp_contact >= tau_contact and j_imp_mag >= 0.022))
            sust_z = float(
                ctx["sust_features"].astype(np_.float64) @ self._w_sust.astype(np_.float64)
                + float(self._b_sust[0])
            )
            p_susts.append(_sigmoid(sust_z))
            mech_oks.append(self._sust_mech_ok(ctx, rel=rel))
            is_c = bool(tr.get("is_contact"))
            y_contacts.append(is_c)
            y_susts.append(
                is_c
                and (
                    str(tr.get("expected_hypothesis")) == "sustained_external_push"
                    or float(tr.get("contact_duration_ms", 0.0)) >= 45.0
                )
            )
        return _select_sustained_threshold(imp_trigs, p_susts, mech_oks, y_contacts, y_susts)

    def fit(
        self,
        train_trials: Sequence[Mapping[str, object]],
        *,
        val_trials: Sequence[Mapping[str, object]] | None = None,
        epochs: int = 240,
        lr: float = 0.08,
    ) -> "H0DualBranchEstimator":
        np_ = _require_numpy()
        super().fit(train_trials, val_trials=val_trials, epochs=epochs, lr=lr)
        self._fit_sustained_branch(train_trials)
        if val_trials is not None and len(val_trials) > 0:
            tau_s = self._calibrate_sustained_threshold_on_trials(val_trials)
            self._sust_threshold = np_.float32(tau_s)
        else:
            self._sust_threshold = np_.float32(0.5)
        return self

    def _dual_branch_fuse(
        self,
        p_hyp,
        bundle: Mapping[str, object],
        ctx: Mapping[str, object],
        w_surf_eff,
        *,
        rel: Mapping[str, float] | None = None,
    ) -> dict[str, object]:
        np_ = _require_numpy()
        j_imp_mag = float(np_.linalg.norm(bundle["impulse_6d"][:3]))
        p_imp_contact = float(p_hyp[0] + p_hyp[1] + p_hyp[2])
        tau_contact = float(self._contact_threshold) if self._contact_threshold is not None else 0.5
        imp_triggered = bool(p_imp_contact >= tau_contact and j_imp_mag >= 0.022)

        # Acoustic-free sustained-contact branch
        sust_z = float(ctx["sust_features"].astype(np_.float64) @ self._w_sust.astype(np_.float64) + float(self._b_sust[0]))
        p_sust = _sigmoid(sust_z)
        sust_mech_ok = self._sust_mech_ok(ctx, rel=rel)
        tau_sust = float(self._sust_threshold) if self._sust_threshold is not None else 0.5
        sust_triggered = bool(p_sust >= tau_sust and sust_mech_ok)
        is_contact = bool(imp_triggered or sust_triggered)

        p_hyp_adj = p_hyp.copy()
        use_sust_branch = False
        if sust_triggered and (
            (not imp_triggered)
            or (float(ctx["pulse_ms"]) >= 42.0 and float(ctx["uncommanded_ind"]) > 0.5 and p_sust >= max(0.55, tau_sust))
        ):
            use_sust_branch = True
            # Blend calibrated posterior toward sustained_external_push without collapsing calibration
            sust_idx = HYPOTHESIS_TO_IDX["sustained_external_push"]
            target = np_.full(len(HYPOTHESES), (1.0 - p_sust) / max(len(HYPOTHESES) - 1, 1), dtype=np_.float64)
            target[sust_idx] = p_sust
            alpha_blend = max(0.65, p_sust) if not imp_triggered else 0.72
            p_hyp_adj = (1.0 - alpha_blend) * p_hyp_adj + alpha_blend * target
            p_hyp_adj = p_hyp_adj / max(float(np_.sum(p_hyp_adj)), 1e-12)

        top_hyp = HYPOTHESES[int(np_.argmax(p_hyp_adj))]

        # Commanded-braking / acceleration residual guard (mirrors firmware/core/impact_h0_fp32.c):
        # An abrupt commanded velocity change (|cmd_step_v| >= 0.15 m/s) produces a small
        # longitudinal torque-tracking residual aligned with cmd_v_delta; if ||J|| is well
        # below the commanded momentum step (0.70 * m * cmd_step_v) with negligible lateral
        # impulse, reject as internal motor transient instead of stamping a phantom wall.
        if is_contact and bool(ctx.get("has_encoder", False)):
            j_chk = np_.asarray(ctx["sust_impulse_6d"][:3] if use_sust_branch else bundle["impulse_6d"][:3], dtype=np_.float64)
            j_chk_mag = float(np_.linalg.norm(j_chk))
            c_step_v = float(ctx.get("cmd_step_v", 0.0))
            c_dv = float(ctx.get("cmd_v_delta", 0.0))
            if (
                c_step_v >= 0.15
                and (c_dv * float(j_chk[0]) > 0.0)
                and j_chk_mag < 0.70 * float(self.body.mass_kg) * c_step_v
                and abs(float(j_chk[1])) < 0.04
            ):
                is_contact = False
                top_hyp = "internal_disturbance"

        # Non-holonomic Newtonian passivity guard on flat ground:
        # A stationary obstacle cannot inject net linear kinetic energy via a
        # lateral shove exceeding rotational-swing + friction bounds, nor push the
        # chassis faster along its own travel direction.
        if is_contact and top_hyp == "stationary_obstacle" and bool(ctx.get("has_encoder", False)) and bool(ctx.get("flat_ground", True)):
            j_chk = np_.asarray(ctx["sust_impulse_6d"][:3] if use_sust_branch else bundle["impulse_6d"][:3], dtype=np_.float64)
            v_pre_c = float(ctx.get("v_pre", 0.0))
            w_pre_c = float(ctx.get("w_pre", 0.0))
            dke_lin = float(j_chk[0] * v_pre_c + 0.5 * float(np_.dot(j_chk, j_chk)) / max(float(self.body.mass_kg), 1e-6))
            jy_passive_cap = 0.12 * abs(w_pre_c) + 0.65 * abs(float(j_chk[0])) + 0.045
            lat_viol = (abs(float(j_chk[1])) > jy_passive_cap) and (dke_lin > 0.012)
            along_viol = (
                ((v_pre_c >= 0.06 and float(j_chk[0]) > 0.065) or (v_pre_c <= -0.06 and float(j_chk[0]) < -0.065))
                and (dke_lin > 0.012)
            )
            if lat_viol or along_viol:
                top_hyp = "sustained_external_push" if (use_sust_branch or float(ctx.get("pulse_ms", 0.0)) >= 35.0) else "moving_external_object"

        origin, slam_act = _hypothesis_to_origin_and_slam(top_hyp, is_contact)

        sf = ctx["sust_surface_features"] if use_sust_branch else bundle["surface_features"]
        imp_out = ctx["sust_impulse_6d"] if use_sust_branch else bundle["impulse_6d"]
        logits_s = sf.astype(np_.float64) @ np_.asarray(w_surf_eff, dtype=np_.float64)
        p_surf = _softmax_rows(logits_s[None, :])[0]

        reg_probs = {r: 0.0 for r in SURFACE_REGIONS}
        for sec_name, pr in zip(self.cad_grid.sectors, p_surf):
            if sec_name in reg_probs:
                reg_probs[sec_name] += float(pr)
        s_reg = max(sum(reg_probs.values()), 1e-9)
        reg_probs = {k: v / s_reg for k, v in reg_probs.items()}

        if is_contact:
            best_i = int(np_.argmax(p_surf))
            pt_out = tuple(float(v) for v in self.cad_grid.points_m[best_i])
            sec = max(reg_probs.items(), key=lambda kv: kv[1])[0]
            branch = "sustained" if use_sust_branch else "impulsive"
        else:
            pt_out = None
            sec = "none"
            branch = "none"

        return {
            "is_contact": is_contact,
            "impact_origin": origin,
            "top_hypothesis": top_hyp,
            "hypothesis_probabilities": {h: float(p) for h, p in zip(HYPOTHESES, p_hyp_adj)},
            "slam_action": slam_act,
            "contact_point_m": pt_out,
            "impact_sector": sec,
            "region_probabilities": reg_probs,
            "impulse_6d": tuple(float(v) for v in imp_out),
            "detector_branch": branch,
            "p_impulsive_contact": round(p_imp_contact, 4),
            "p_sustained_contact": round(p_sust if sust_mech_ok else 0.0, 4),
            "contact_threshold": round(tau_contact, 4),
            "sustained_threshold": round(tau_sust, 4),
        }

    def predict(self, trial: Mapping[str, object], *, modality_mask=(1.0, 1.0, 1.0)) -> dict[str, object]:
        np_ = _require_numpy()
        t0 = time.perf_counter()
        rel = {"imu": float(modality_mask[0]), "encoder": float(modality_mask[1]), "mic": float(modality_mask[2]), "map": 1.0 if self.use_slam_prior else 0.0}
        bundle = extract_trial_physics_bundle(
            trial, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
            use_slam_prior=self.use_slam_prior, modality_mask=modality_mask,
        )
        ctx = _extract_sustained_and_temporal_context(
            trial, bundle, windows=self.windows, body=self.body, cad_grid=self.cad_grid, rel=rel
        )
        temp = max(float(self._temperature) if self._temperature is not None else 1.0, 1e-3)
        logits = self._raw_hypothesis_logits(bundle["physics_features"]) / temp
        p_hyp = _softmax_rows(logits[None, :])[0]
        out = self._dual_branch_fuse(p_hyp, bundle, ctx, self._w_surface, rel=rel)
        out["temperature"] = temp
        out["inference_ms"] = (time.perf_counter() - t0) * 1e3
        return out


# ------------------------------------------------------------------ H0.3: Modality Reliability & Missing-Sensor Gating


class H0ModalityGatedEstimator(H0DualBranchEstimator):
    """H0.3: H0.2 + explicit sensor-reliability & missing-modality gating (520 B FP32).

    Accepts explicit ``imu_valid``, ``mic_valid``, ``encoder_valid``, ``map_valid``
    flags (or ``modality_mask``) and degrades gracefully without NaNs or silent false
    positives when sensors drop out or saturate.
    """

    model_id = "H0.3"
    family_name = "hybrid_h0_3_modality_gated"

    def __init__(
        self,
        *,
        use_slam_prior: bool = False,
        windows: WindowConfig = WindowConfig(),
        body: MBot2RigidBody | None = None,
    ):
        super().__init__(use_slam_prior=use_slam_prior, windows=windows, body=body)
        self._w_rel = None       # (4,) FP32 modality reliability scaling [imu, enc, mic, map]
        self._alpha_unc = None   # (1,) FP32 missing-modality temperature inflation factor

    @property
    def learned_param_count(self) -> int:
        base = super().learned_param_count
        extra = sum(a.size for a in (self._w_rel, self._alpha_unc) if a is not None)
        return base + int(extra)

    def fit(
        self,
        train_trials: Sequence[Mapping[str, object]],
        *,
        val_trials: Sequence[Mapping[str, object]] | None = None,
        epochs: int = 240,
        lr: float = 0.08,
    ) -> "H0ModalityGatedEstimator":
        np_ = _require_numpy()
        super().fit(train_trials, val_trials=val_trials, epochs=epochs, lr=lr)
        # Calibrate modality reliability multipliers and dropout uncertainty inflation
        self._w_rel = np_.array([1.0, 1.0, 1.0, 1.0 if self.use_slam_prior else 0.0], dtype=np_.float32)

        # Tune uncertainty inflation alpha on simulated mic/encoder dropout on validation/train fold
        cal_trials = val_trials if (val_trials is not None and len(val_trials) >= 4) else train_trials[:min(len(train_trials), 40)]
        drop_logits = []
        drop_labels = []
        drop_avails = []
        for idx, tr in enumerate(cal_trials):
            gt_hyp = str(tr.get("expected_hypothesis", "unknown"))
            if gt_hyp not in HYPOTHESIS_TO_IDX:
                continue
            # Alternate mic-drop and encoder-drop probes
            mic_v = False if (idx % 2 == 0) else True
            enc_v = False if (idx % 2 == 1) else True
            clean_tr, rel = sanitize_and_assess_modalities(tr, mic_valid=mic_v, encoder_valid=enc_v)
            if rel["imu"] <= 0.0:
                continue
            b = extract_trial_physics_bundle(
                clean_tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
                use_slam_prior=self.use_slam_prior,
                modality_mask=(rel["imu"], rel["encoder"], rel["mic"]),
            )
            drop_logits.append(self._raw_hypothesis_logits(b["physics_features"], reliability=rel))
            drop_labels.append(HYPOTHESIS_TO_IDX[gt_hyp])
            avail = 0.55 * rel["imu"] + 0.25 * rel["encoder"] + 0.15 * rel["mic"] + 0.05 * rel["map"]
            drop_avails.append(avail)

        best_alpha = 0.45
        if drop_logits:
            Z = np_.vstack(drop_logits)
            y = np_.asarray(drop_labels, dtype=np_.int64)
            av = np_.asarray(drop_avails, dtype=np_.float64)
            t_base = max(float(self._temperature), 0.15)
            rows = np_.arange(len(y))
            best_nll = float("inf")
            for alpha_cand in np_.linspace(0.0, 1.6, 17):
                t_eff = t_base * (1.0 + float(alpha_cand) * (1.0 - av))[:, None]
                sc = Z / t_eff
                sh = sc - np_.max(sc, axis=1, keepdims=True)
                nll = float(-np_.mean(sh[rows, y] - np_.log(np_.sum(np_.exp(sh), axis=1))))
                if nll < best_nll:
                    best_nll = nll
                    best_alpha = float(alpha_cand)

        self._alpha_unc = np_.array([best_alpha], dtype=np_.float32)

        # Re-calibrate impulsive & sustained thresholds using sanitized modality-gated inference on val_trials
        if val_trials is not None and len(val_trials) > 0:
            p_imp_list = []
            j_imp_list = []
            p_sust_list = []
            mech_ok_list = []
            y_contact_list = []
            y_sust_list = []
            for tr in val_trials:
                clean_tr, rel = sanitize_and_assess_modalities(tr)
                if rel["imu"] <= 1e-6:
                    continue
                b = extract_trial_physics_bundle(
                    clean_tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
                    use_slam_prior=bool(self.use_slam_prior and rel["map"] > 0.5),
                    modality_mask=(rel["imu"], rel["encoder"], rel["mic"]),
                )
                ctx = _extract_sustained_and_temporal_context(
                    clean_tr, b, windows=self.windows, body=self.body, cad_grid=self.cad_grid, rel=rel
                )
                t_eff = self._effective_temperature(rel)
                logits = self._raw_hypothesis_logits(b["physics_features"], reliability=rel) / t_eff
                p_hyp = _softmax_rows(logits[None, :])[0]
                p_imp_list.append(float(p_hyp[0] + p_hyp[1] + p_hyp[2]))
                j_imp_list.append(float(np_.linalg.norm(b["impulse_6d"][:3])))
                sust_z = float(
                    ctx["sust_features"].astype(np_.float64) @ self._w_sust.astype(np_.float64)
                    + float(self._b_sust[0])
                )
                p_sust_list.append(_sigmoid(sust_z))
                mech_ok_list.append(self._sust_mech_ok(ctx, rel=rel))
                is_c = bool(tr.get("is_contact"))
                y_contact_list.append(is_c)
                y_sust_list.append(
                    is_c
                    and (
                        str(tr.get("expected_hypothesis")) == "sustained_external_push"
                        or float(tr.get("contact_duration_ms", 0.0)) >= 45.0
                    )
                )
            if p_imp_list:
                tau_c = _select_contact_threshold(p_imp_list, j_imp_list, y_contact_list)
                self._contact_threshold = np_.float32(tau_c)
                imp_trigs = [bool(p >= tau_c and j >= 0.022) for p, j in zip(p_imp_list, j_imp_list)]
                tau_s = _select_sustained_threshold(imp_trigs, p_sust_list, mech_ok_list, y_contact_list, y_sust_list)
                self._sust_threshold = np_.float32(tau_s)

        return self

    def _gated_surface_weights(self, rel: Mapping[str, float]):
        np_ = _require_numpy()
        wr = self._w_rel.astype(np_.float64)
        g_imu = rel["imu"] * wr[0]
        g_enc = rel["encoder"] * wr[1]
        g_mic = rel["mic"] * wr[2]
        g_map = rel["map"] * wr[3]
        gates = np_.array([g_imu, g_imu, g_imu, g_enc, g_enc, g_mic, g_map], dtype=np_.float64)
        return self._w_surface.astype(np_.float64) * gates

    def _effective_temperature(self, rel: Mapping[str, float]) -> float:
        t_base = max(float(self._temperature) if self._temperature is not None else 1.0, 0.15)
        avail = 0.55 * rel["imu"] + 0.25 * rel["encoder"] + 0.15 * rel["mic"] + 0.05 * rel["map"]
        alpha = float(self._alpha_unc[0]) if self._alpha_unc is not None else 0.45
        return max(0.15, t_base * (1.0 + alpha * max(0.0, 1.0 - avail)))

    def _safe_no_imu_prediction(self, rel: Mapping[str, float], t0: float) -> dict[str, object]:
        # Safe conservative fallback when IMU is invalid/missing: zero NaNs, no false positives
        n_h = len(HYPOTHESES)
        hyp_probs = {h: 0.08 for h in HYPOTHESES}
        hyp_probs["unknown"] = 1.0 - 0.08 * (n_h - 1)
        reg_probs = {r: 1.0 / len(SURFACE_REGIONS) for r in SURFACE_REGIONS}
        return {
            "is_contact": False,
            "impact_origin": "no_contact",
            "top_hypothesis": "unknown",
            "hypothesis_probabilities": hyp_probs,
            "slam_action": "none",
            "contact_point_m": None,
            "impact_sector": "none",
            "region_probabilities": reg_probs,
            "impulse_6d": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            "detector_branch": "none",
            "p_impulsive_contact": 0.0,
            "p_sustained_contact": 0.0,
            "modality_reliability": dict(rel),
            "temperature": self._effective_temperature(rel),
            "inference_ms": (time.perf_counter() - t0) * 1e3,
        }

    def predict(
        self,
        trial: Mapping[str, object],
        *,
        modality_mask: tuple[float, float, float] | None = None,
        imu_valid: bool | None = None,
        mic_valid: bool | None = None,
        encoder_valid: bool | None = None,
        map_valid: bool | None = None,
    ) -> dict[str, object]:
        np_ = _require_numpy()
        t0 = time.perf_counter()
        clean_tr, rel = sanitize_and_assess_modalities(
            trial,
            modality_mask=modality_mask,
            imu_valid=imu_valid,
            mic_valid=mic_valid,
            encoder_valid=encoder_valid,
            map_valid=map_valid,
        )
        if rel["imu"] <= 1e-6:
            return self._safe_no_imu_prediction(rel, t0)

        bundle = extract_trial_physics_bundle(
            clean_tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
            use_slam_prior=bool(self.use_slam_prior and rel["map"] > 0.5),
            modality_mask=(rel["imu"], rel["encoder"], rel["mic"]),
        )
        ctx = _extract_sustained_and_temporal_context(
            clean_tr, bundle, windows=self.windows, body=self.body, cad_grid=self.cad_grid, rel=rel
        )
        t_eff = self._effective_temperature(rel)
        logits = self._raw_hypothesis_logits(bundle["physics_features"], reliability=rel) / t_eff
        p_hyp = _softmax_rows(logits[None, :])[0]

        w_surf_eff = self._gated_surface_weights(rel)
        out = self._dual_branch_fuse(p_hyp, bundle, ctx, w_surf_eff, rel=rel)
        out["modality_reliability"] = dict(rel)
        out["temperature"] = round(t_eff, 4)
        out["inference_ms"] = (time.perf_counter() - t0) * 1e3
        return out


# ------------------------------------------------------------------ H0.4: Compact Temporal Residual MLP (< 2 KiB)


class H0TemporalResidualEstimator(H0ModalityGatedEstimator):
    """H0.4: H0.3 + compact FP32 temporal residual MLP over pre/impact/post window features.

    Strictly < 2 KiB total learned FP32 parameters (451 params = 1,804 B):
      * Base H0.3: 130 FP32 params (520 B)
      * Temporal summary standardization (14 mean + 14 std): 28 params (112 B)
      * Residual MLP hidden layer (14x10 + 10): 150 params (600 B)
      * Hypothesis logit residual head (10x6 + 6): 66 params (264 B)
      * Surface fusion weight residual head (10x7 + 7): 77 params (308 B)
    """

    model_id = "H0.4"
    family_name = "hybrid_h0_4_temporal_residual"

    def __init__(
        self,
        *,
        hidden_dim: int = 10,
        seed: int = 127,
        use_slam_prior: bool = False,
        windows: WindowConfig = WindowConfig(),
        body: MBot2RigidBody | None = None,
    ):
        super().__init__(use_slam_prior=use_slam_prior, windows=windows, body=body)
        self.hidden_dim = int(hidden_dim)
        self.seed = int(seed)
        self._t_mean = None
        self._t_std = None
        self._t_w1 = None
        self._t_b1 = None
        self._t_w2_hyp = None
        self._t_b2_hyp = None
        self._t_w2_surf = None
        self._t_b2_surf = None

    @property
    def learned_param_count(self) -> int:
        base = super().learned_param_count
        extra_arrays = (
            self._t_mean, self._t_std, self._t_w1, self._t_b1,
            self._t_w2_hyp, self._t_b2_hyp, self._t_w2_surf, self._t_b2_surf,
        )
        return base + int(sum(a.size for a in extra_arrays if a is not None))

    def _temporal_residuals(self, temporal_summary):
        np_ = _require_numpy()
        tn = ((temporal_summary - self._t_mean) / self._t_std).astype(np_.float32)
        h = np_.tanh(tn @ self._t_w1 + self._t_b1).astype(np_.float64)
        d_hyp = 0.85 * np_.tanh(h @ self._t_w2_hyp.astype(np_.float64) + self._t_b2_hyp.astype(np_.float64))
        d_surf = 0.35 * np_.tanh(h @ self._t_w2_surf.astype(np_.float64) + self._t_b2_surf.astype(np_.float64))
        return d_hyp, d_surf

    def fit(
        self,
        train_trials: Sequence[Mapping[str, object]],
        *,
        val_trials: Sequence[Mapping[str, object]] | None = None,
        epochs: int = 200,
        lr: float = 0.04,
    ) -> "H0TemporalResidualEstimator":
        np_ = _require_numpy()
        super().fit(train_trials, val_trials=val_trials, epochs=240, lr=0.08)

        rng = np_.random.default_rng(self.seed)
        base_logits_list = []
        xt_list = []
        y_hyp_list = []
        pos_surf_items = []
        pts = self.cad_grid.points_m

        for tr in train_trials:
            clean_tr, rel = sanitize_and_assess_modalities(tr)
            if rel["imu"] <= 0.0:
                continue
            b = extract_trial_physics_bundle(
                clean_tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
                use_slam_prior=bool(self.use_slam_prior and rel["map"] > 0.5),
                modality_mask=(rel["imu"], rel["encoder"], rel["mic"]),
            )
            ctx = _extract_sustained_and_temporal_context(
                clean_tr, b, windows=self.windows, body=self.body, cad_grid=self.cad_grid, rel=rel
            )
            base_logits_list.append(self._raw_hypothesis_logits(b["physics_features"], reliability=rel))
            xt_list.append(ctx["temporal_summary"])
            y_hyp_list.append(
                HYPOTHESIS_TO_IDX.get(str(tr.get("expected_hypothesis", "unknown")), HYPOTHESIS_TO_IDX["unknown"])
            )
            if tr.get("is_contact") and tr.get("contact_point_body_m") is not None:
                gt_pt = np_.asarray(tr["contact_point_body_m"], dtype=np_.float64)
                d2 = np_.sum((pts - gt_pt[None, :]) ** 2, axis=1)
                target_p = _softmax_rows((-d2 / (2.0 * 0.015 ** 2))[None, :])[0]
                pos_surf_items.append((len(xt_list) - 1, b["surface_features"].astype(np_.float64), self._gated_surface_weights(rel), target_p))

        Xt = np_.vstack(xt_list).astype(np_.float32)
        base_Z = np_.vstack(base_logits_list).astype(np_.float64)
        y_hyp = np_.asarray(y_hyp_list, dtype=np_.int64)
        n_samples, d_in = Xt.shape
        h_dim = self.hidden_dim
        n_cls = len(HYPOTHESES)

        self._t_mean = np_.mean(Xt, axis=0).astype(np_.float32)
        self._t_std = np_.maximum(np_.std(Xt, axis=0), 1e-4).astype(np_.float32)
        Xtn = ((Xt - self._t_mean) / self._t_std).astype(np_.float64)

        w1 = rng.normal(0.0, 0.5 / math.sqrt(d_in), size=(d_in, h_dim)).astype(np_.float64)
        b1 = np_.zeros(h_dim, dtype=np_.float64)
        w2_hyp = np_.zeros((h_dim, n_cls), dtype=np_.float64)
        b2_hyp = np_.zeros(n_cls, dtype=np_.float64)
        w2_surf = np_.zeros((h_dim, 7), dtype=np_.float64)
        b2_surf = np_.zeros(7, dtype=np_.float64)

        oh = np_.eye(n_cls, dtype=np_.float64)[y_hyp]
        wd = 2.0e-2
        for _ in range(epochs):
            h = np_.tanh(Xtn @ w1 + b1)
            raw_r = h @ w2_hyp + b2_hyp
            th_r = np_.tanh(raw_r)
            logits = base_Z + 0.85 * th_r
            probs = _softmax_rows(logits)
            d_logits = (probs - oh) / max(n_samples, 1)
            d_raw = d_logits * 0.85 * (1.0 - th_r * th_r)
            gw2 = h.T @ d_raw + wd * w2_hyp
            gb2 = np_.sum(d_raw, axis=0)
            dh = d_raw @ w2_hyp.T
            dz1 = dh * (1.0 - h * h)
            gw1 = Xtn.T @ dz1 + wd * w1
            gb1 = np_.sum(dz1, axis=0)

            w2_hyp -= lr * gw2
            b2_hyp -= lr * gb2
            w1 -= lr * gw1
            b1 -= lr * gb1

        # Fit surface fusion residual head with hidden activations frozen (fast & stable)
        if pos_surf_items:
            H_fixed = np_.tanh(Xtn @ w1 + b1)
            for _ in range(45):
                gw_s = np_.zeros_like(w2_surf)
                gb_s = np_.zeros_like(b2_surf)
                for row_i, sf, w_base, target_p in pos_surf_items:
                    h_i = H_fixed[row_i]
                    raw_s = h_i @ w2_surf + b2_surf
                    th_s = np_.tanh(raw_s)
                    w_eff = np_.clip(w_base + 0.35 * th_s, 0.15, 6.0)
                    pred_p = _softmax_rows((sf @ w_eff)[None, :])[0]
                    g_w = sf.T @ (pred_p - target_p)
                    g_raw = np_.clip(g_w, -5.0, 5.0) * 0.35 * (1.0 - th_s * th_s)
                    gw_s += np_.outer(h_i, g_raw)
                    gb_s += g_raw
                scale = 1.0 / len(pos_surf_items)
                w2_surf -= 0.02 * (scale * gw_s + 0.08 * w2_surf)
                b2_surf -= 0.02 * (scale * gb_s + 0.08 * b2_surf)

        self._t_w1 = w1.astype(np_.float32)
        self._t_b1 = b1.astype(np_.float32)
        self._t_w2_hyp = w2_hyp.astype(np_.float32)
        self._t_b2_hyp = b2_hyp.astype(np_.float32)
        self._t_w2_surf = w2_surf.astype(np_.float32)
        self._t_b2_surf = b2_surf.astype(np_.float32)

        assert self.learned_param_bytes < H0_4_MAX_LEARNED_BYTES, (
            f"H0.4 learned params {self.learned_param_bytes} B exceed <2 KiB budget ({H0_4_MAX_LEARNED_BYTES} B)"
        )

        # Re-calibrate post-hoc scalar temperature & decision thresholds on validation fold with residual logits included
        if val_trials is not None and len(val_trials) > 0:
            val_z = []
            val_y = []
            val_eval_rows = []
            for tr in val_trials:
                clean_tr, rel = sanitize_and_assess_modalities(tr)
                if rel["imu"] <= 1e-6:
                    continue
                b = extract_trial_physics_bundle(
                    clean_tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
                    use_slam_prior=bool(self.use_slam_prior and rel["map"] > 0.5),
                    modality_mask=(rel["imu"], rel["encoder"], rel["mic"]),
                )
                ctx = _extract_sustained_and_temporal_context(
                    clean_tr, b, windows=self.windows, body=self.body, cad_grid=self.cad_grid, rel=rel
                )
                d_hyp, _ = self._temporal_residuals(ctx["temporal_summary"])
                raw_z = self._raw_hypothesis_logits(b["physics_features"], reliability=rel) + d_hyp
                gt_hyp = str(tr.get("expected_hypothesis", "unknown"))
                if gt_hyp in HYPOTHESIS_TO_IDX:
                    val_z.append(raw_z)
                    val_y.append(HYPOTHESIS_TO_IDX[gt_hyp])
                sust_z = float(
                    ctx["sust_features"].astype(np_.float64) @ self._w_sust.astype(np_.float64)
                    + float(self._b_sust[0])
                )
                is_c = bool(tr.get("is_contact"))
                is_s = is_c and (
                    gt_hyp == "sustained_external_push" or float(tr.get("contact_duration_ms", 0.0)) >= 45.0
                )
                val_eval_rows.append((
                    raw_z,
                    rel,
                    float(np_.linalg.norm(b["impulse_6d"][:3])),
                    _sigmoid(sust_z),
                    self._sust_mech_ok(ctx, rel=rel),
                    is_c,
                    is_s,
                ))
            if val_z:
                self._temperature = np_.float32(fit_scalar_temperature(np_.vstack(val_z), val_y))
            if val_eval_rows:
                p_imp_list = []
                j_imp_list = []
                p_sust_list = []
                mech_ok_list = []
                y_contact_list = []
                y_sust_list = []
                for raw_z, rel, j_mag, p_s, m_ok, is_c, is_s in val_eval_rows:
                    t_eff = self._effective_temperature(rel)
                    p_hyp = _softmax_rows((raw_z / t_eff)[None, :])[0]
                    p_imp_list.append(float(p_hyp[0] + p_hyp[1] + p_hyp[2]))
                    j_imp_list.append(j_mag)
                    p_sust_list.append(p_s)
                    mech_ok_list.append(m_ok)
                    y_contact_list.append(is_c)
                    y_sust_list.append(is_s)
                tau_c = _select_contact_threshold(p_imp_list, j_imp_list, y_contact_list)
                self._contact_threshold = np_.float32(tau_c)
                imp_trigs = [bool(p >= tau_c and j >= 0.022) for p, j in zip(p_imp_list, j_imp_list)]
                tau_s = _select_sustained_threshold(imp_trigs, p_sust_list, mech_ok_list, y_contact_list, y_sust_list)
                self._sust_threshold = np_.float32(tau_s)

        return self

    def predict(
        self,
        trial: Mapping[str, object],
        *,
        modality_mask: tuple[float, float, float] | None = None,
        imu_valid: bool | None = None,
        mic_valid: bool | None = None,
        encoder_valid: bool | None = None,
        map_valid: bool | None = None,
    ) -> dict[str, object]:
        np_ = _require_numpy()
        t0 = time.perf_counter()
        clean_tr, rel = sanitize_and_assess_modalities(
            trial,
            modality_mask=modality_mask,
            imu_valid=imu_valid,
            mic_valid=mic_valid,
            encoder_valid=encoder_valid,
            map_valid=map_valid,
        )
        if rel["imu"] <= 1e-6:
            return self._safe_no_imu_prediction(rel, t0)

        bundle = extract_trial_physics_bundle(
            clean_tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
            use_slam_prior=bool(self.use_slam_prior and rel["map"] > 0.5),
            modality_mask=(rel["imu"], rel["encoder"], rel["mic"]),
        )
        ctx = _extract_sustained_and_temporal_context(
            clean_tr, bundle, windows=self.windows, body=self.body, cad_grid=self.cad_grid, rel=rel
        )
        d_hyp, d_surf = self._temporal_residuals(ctx["temporal_summary"])
        t_eff = self._effective_temperature(rel)
        logits = (self._raw_hypothesis_logits(bundle["physics_features"], reliability=rel) + d_hyp) / t_eff
        p_hyp = _softmax_rows(logits[None, :])[0]

        w_base = self._gated_surface_weights(rel)
        # Preserve modality zero-gating even after temporal residual modulation
        active_mask = (w_base > 1e-9).astype(np_.float64)
        w_surf_eff = np_.clip(w_base + d_surf * active_mask, 0.0, 6.0)
        w_surf_eff[0] = max(w_surf_eff[0], 0.85 * rel["imu"])

        out = self._dual_branch_fuse(p_hyp, bundle, ctx, w_surf_eff, rel=rel)
        out["modality_reliability"] = dict(rel)
        out["temperature"] = round(t_eff, 4)
        out["inference_ms"] = (time.perf_counter() - t0) * 1e3
        return enrich_virtual_bumper_fields(out)


# ------------------------------------------------------------------ VB2: Hybrid H0.4 + Learned Binary Contact Gate


class H0VirtualBumperHybrid(H0TemporalResidualEstimator):
    """VB2: H0.4 + dedicated compact learned binary contact gate (27 -> 8 -> 1, +932 B).

    Tests whether combining L1-class learned negative rejection (binary contact gate over
    standardized 13-D physics + 14-D temporal summary) with H0.4's physics-guided 3D
    localization and CAD geometry achieves lower FPR while preserving 3D direction & ECE.
    Total learned FP32 parameters: 451 (H0.4) + 233 (gate) = 684 params = 2,736 B (< 4 KiB).
    """

    model_id = "VB2"
    family_name = "hybrid_vb2_learned_gate"
    uses_cad_table = True

    def __init__(
        self,
        *,
        hidden_dim: int = 10,
        gate_hidden: int = 8,
        seed: int = 127,
        use_slam_prior: bool = False,
        windows: WindowConfig = WindowConfig(),
        body: MBot2RigidBody | None = None,
    ):
        super().__init__(
            hidden_dim=hidden_dim, seed=seed, use_slam_prior=use_slam_prior, windows=windows, body=body
        )
        self.gate_hidden = int(gate_hidden)
        self._g_w1 = None
        self._g_b1 = None
        self._g_w2 = None
        self._g_b2 = None
        self._gate_threshold = None

    @property
    def learned_param_count(self) -> int:
        base = super().learned_param_count
        extra = sum(a.size for a in (self._g_w1, self._g_b1, self._g_w2, self._g_b2) if a is not None)
        return base + int(extra)

    def _gate_input(self, phys_features, temporal_summary, reliability):
        np_ = _require_numpy()
        p_norm = ((np_.asarray(phys_features, dtype=np_.float64) - self._p_mean.astype(np_.float64)) / self._p_std.astype(np_.float64))
        p_norm = p_norm.copy()
        if reliability is not None:
            p_norm[8:11] *= float(reliability.get("encoder", 1.0))
            p_norm[11] *= float(reliability.get("mic", 1.0))
            p_norm[12] *= float(reliability.get("map", 0.0))
        t_norm = (np_.asarray(temporal_summary, dtype=np_.float64) - self._t_mean.astype(np_.float64)) / self._t_std.astype(np_.float64)
        return np_.concatenate([p_norm, t_norm])

    def _gate_prob(self, x_27) -> float:
        np_ = _require_numpy()
        if self._g_w1 is None:
            return 0.5
        h = np_.tanh(x_27 @ self._g_w1.astype(np_.float64) + self._g_b1.astype(np_.float64))
        z = float(h @ self._g_w2.astype(np_.float64) + float(self._g_b2[0]))
        return _sigmoid(z)

    def fit(
        self,
        train_trials: Sequence[Mapping[str, object]],
        *,
        val_trials: Sequence[Mapping[str, object]] | None = None,
        epochs: int = 200,
        lr: float = 0.04,
    ) -> "H0VirtualBumperHybrid":
        np_ = _require_numpy()
        super().fit(train_trials, val_trials=val_trials, epochs=epochs, lr=lr)

        rng = np_.random.default_rng(self.seed + 31)
        X_list = []
        y_list = []
        for tr in train_trials:
            clean_tr, rel = sanitize_and_assess_modalities(tr)
            if rel["imu"] <= 0.0:
                continue
            b = extract_trial_physics_bundle(
                clean_tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
                use_slam_prior=bool(self.use_slam_prior and rel["map"] > 0.5),
                modality_mask=(rel["imu"], rel["encoder"], rel["mic"]),
            )
            ctx = _extract_sustained_and_temporal_context(
                clean_tr, b, windows=self.windows, body=self.body, cad_grid=self.cad_grid, rel=rel
            )
            X_list.append(self._gate_input(b["physics_features"], ctx["temporal_summary"], rel))
            y_list.append(1.0 if bool(tr.get("is_contact")) else 0.0)

        X = np_.vstack(X_list).astype(np_.float64)
        y = np_.asarray(y_list, dtype=np_.float64)
        n_s, d_in = X.shape
        gh = self.gate_hidden

        w1 = rng.normal(0.0, 0.5 / math.sqrt(d_in), size=(d_in, gh))
        b1 = np_.zeros(gh, dtype=np_.float64)
        w2 = np_.zeros(gh, dtype=np_.float64)
        b2 = 0.0

        # Class-balanced BCE so negatives (hard brakes / floor bumps) strongly shape the gate
        pos_n = max(float(np_.sum(y > 0.5)), 1.0)
        neg_n = max(float(np_.sum(y <= 0.5)), 1.0)
        sw = np_.where(y > 0.5, 0.5 * n_s / pos_n, 0.5 * n_s / neg_n)

        wd = 3.0e-2
        for _ in range(260):
            h = np_.tanh(X @ w1 + b1)
            z = np_.clip(h @ w2 + b2, -35.0, 35.0)
            p = 1.0 / (1.0 + np_.exp(-z))
            diff = (p - y) * sw / max(n_s, 1)
            gw2 = h.T @ diff + wd * w2
            gb2 = float(np_.sum(diff))
            dh = np_.outer(diff, w2)
            dz1 = dh * (1.0 - h * h)
            gw1 = X.T @ dz1 + wd * w1
            gb1 = np_.sum(dz1, axis=0)
            w2 -= 0.06 * gw2
            b2 -= 0.06 * gb2
            w1 -= 0.06 * gw1
            b1 -= 0.06 * gb1

        self._g_w1 = w1.astype(np_.float32)
        self._g_b1 = b1.astype(np_.float32)
        self._g_w2 = w2.astype(np_.float32)
        self._g_b2 = np_.array([b2], dtype=np_.float32)

        assert self.learned_param_bytes <= VB2_MAX_LEARNED_BYTES, (
            f"VB2 learned params {self.learned_param_bytes} B exceed {VB2_MAX_LEARNED_BYTES} B"
        )

        # Calibrate binary gate threshold strictly on val_trials (never held-out test!)
        tau_g = 0.50
        if val_trials is not None and len(val_trials) > 0:
            vg_probs = []
            vg_j = []
            vg_y = []
            for tr in val_trials:
                clean_tr, rel = sanitize_and_assess_modalities(tr)
                if rel["imu"] <= 1e-6:
                    continue
                b = extract_trial_physics_bundle(
                    clean_tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
                    use_slam_prior=bool(self.use_slam_prior and rel["map"] > 0.5),
                    modality_mask=(rel["imu"], rel["encoder"], rel["mic"]),
                )
                ctx = _extract_sustained_and_temporal_context(
                    clean_tr, b, windows=self.windows, body=self.body, cad_grid=self.cad_grid, rel=rel
                )
                vg_probs.append(self._gate_prob(self._gate_input(b["physics_features"], ctx["temporal_summary"], rel)))
                vg_j.append(float(np_.linalg.norm(b["impulse_6d"][:3])))
                vg_y.append(bool(tr.get("is_contact")))
            if vg_probs:
                tau_g = _select_contact_threshold(vg_probs, vg_j, vg_y, max_fpr=0.12, min_tpr=0.72)
        self._gate_threshold = np_.float32(tau_g)
        return self

    def predict(
        self,
        trial: Mapping[str, object],
        *,
        modality_mask: tuple[float, float, float] | None = None,
        imu_valid: bool | None = None,
        mic_valid: bool | None = None,
        encoder_valid: bool | None = None,
        map_valid: bool | None = None,
    ) -> dict[str, object]:
        np_ = _require_numpy()
        t0 = time.perf_counter()
        clean_tr, rel = sanitize_and_assess_modalities(
            trial,
            modality_mask=modality_mask,
            imu_valid=imu_valid,
            mic_valid=mic_valid,
            encoder_valid=encoder_valid,
            map_valid=map_valid,
        )
        if rel["imu"] <= 1e-6:
            return enrich_virtual_bumper_fields(self._safe_no_imu_prediction(rel, t0))

        bundle = extract_trial_physics_bundle(
            clean_tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
            use_slam_prior=bool(self.use_slam_prior and rel["map"] > 0.5),
            modality_mask=(rel["imu"], rel["encoder"], rel["mic"]),
        )
        ctx = _extract_sustained_and_temporal_context(
            clean_tr, bundle, windows=self.windows, body=self.body, cad_grid=self.cad_grid, rel=rel
        )
        d_hyp, d_surf = self._temporal_residuals(ctx["temporal_summary"])
        t_eff = self._effective_temperature(rel)
        logits = (self._raw_hypothesis_logits(bundle["physics_features"], reliability=rel) + d_hyp) / t_eff
        p_hyp = _softmax_rows(logits[None, :])[0]

        w_base = self._gated_surface_weights(rel)
        active_mask = (w_base > 1e-9).astype(np_.float64)
        w_surf_eff = np_.clip(w_base + d_surf * active_mask, 0.0, 6.0)
        w_surf_eff[0] = max(w_surf_eff[0], 0.85 * rel["imu"])

        out = self._dual_branch_fuse(p_hyp, bundle, ctx, w_surf_eff, rel=rel)
        # Override impulsive contact decision using dedicated learned binary contact gate (preserving silent sustained branch!)
        p_gate = self._gate_prob(self._gate_input(bundle["physics_features"], ctx["temporal_summary"], rel))
        tau_g = float(self._gate_threshold) if self._gate_threshold is not None else 0.50
        j_imp_mag = float(np_.linalg.norm(bundle["impulse_6d"][:3]))
        gate_imp_hit = bool(p_gate >= tau_g and j_imp_mag >= 0.022)
        sust_hit = bool(out.get("detector_branch") == "sustained")
        is_c = bool(gate_imp_hit or sust_hit)

        if is_c != bool(out["is_contact"]):
            p_adj = np_.array([out["hypothesis_probabilities"][h] for h in HYPOTHESES], dtype=np_.float64)
            if is_c:
                # Choose most likely contact hypothesis if gate fired
                c_idx = int(np_.argmax(p_adj[:3]))
                top_h = HYPOTHESES[c_idx]
            else:
                top_h = HYPOTHESES[int(np_.argmax(p_adj))]
            origin, slam_act = _hypothesis_to_origin_and_slam(top_h, is_c)
            out["is_contact"] = is_c
            out["top_hypothesis"] = top_h
            out["impact_origin"] = origin
            out["slam_action"] = slam_act
            if not is_c:
                out["contact_point_m"] = None
                out["impact_sector"] = "none"
                out["detector_branch"] = "none"
            elif out["contact_point_m"] is None:
                logits_s = bundle["surface_features"].astype(np_.float64) @ w_surf_eff
                p_surf = _softmax_rows(logits_s[None, :])[0]
                best_i = int(np_.argmax(p_surf))
                out["contact_point_m"] = tuple(float(v) for v in self.cad_grid.points_m[best_i])
                out["impact_sector"] = max(out["region_probabilities"].items(), key=lambda kv: kv[1])[0]
                out["detector_branch"] = "impulsive"

        out["p_contact_gate"] = round(p_gate, 4)
        out["modality_reliability"] = dict(rel)
        out["temperature"] = round(t_eff, 4)
        out["inference_ms"] = (time.perf_counter() - t0) * 1e3
        return enrich_virtual_bumper_fields(out)


# ------------------------------------------------------------------ VB3: Pure End-to-End Learned Virtual Bumper (No CAD Table)


_SECTOR_NOMINAL_XYZ: dict[str, tuple[float, float, float]] = {
    "front": (0.095, 0.0, 0.042),
    "front_left": (0.068, 0.052, 0.042),
    "left": (0.012, 0.064, 0.042),
    "rear_left": (-0.055, 0.046, 0.042),
    "rear": (-0.072, 0.0, 0.042),
    "rear_right": (-0.055, -0.046, 0.042),
    "right": (0.012, -0.064, 0.042),
    "front_right": (0.068, -0.052, 0.042),
    "top": (0.005, 0.0, 0.082),
}


class PureLearnedVirtualBumper:
    """VB3: Pure learned compact FP32 virtual bumper (27 -> 24 -> [hit, 6 hyp, 9 sectors, 3 dir]).

    Uses ZERO CAD surface table at inference (`0 B` CAD `.rodata`), directly testing whether
    a pure neural virtual bumper generalizes as well as physics+CAD hybrids (`H0.4` / `VB2`)
    on continuous-contact `N=1,000` impacts and unseen closed-loop navigation rooms.
    Total learned FP32 params: 1,201 params = 4,804 B (< 6 KiB).
    """

    model_id = "VB3"
    family_name = "pure_learned_vb3"
    uses_cad_table = False

    def __init__(
        self,
        *,
        hidden_dim: int = 24,
        seed: int = 127,
        use_slam_prior: bool = False,
        windows: WindowConfig = WindowConfig(),
        body: MBot2RigidBody | None = None,
    ):
        self.hidden_dim = int(hidden_dim)
        self.seed = int(seed)
        self.use_slam_prior = bool(use_slam_prior)
        self.windows = windows
        self.body = MBot2RigidBody.stock() if body is None else body
        self.cad_grid = build_cad_surface_grid()  # only used to reuse shared feature extractor during training/eval
        self._x_mean = None
        self._x_std = None
        self._w1 = None
        self._b1 = None
        self._w_hit = None
        self._b_hit = None
        self._w_hyp = None
        self._b_hyp = None
        self._w_sec = None
        self._b_sec = None
        self._w_dir = None
        self._b_dir = None
        self._temperature = None
        self._hit_threshold = None

    @property
    def learned_param_count(self) -> int:
        arrs = (
            self._x_mean, self._x_std, self._w1, self._b1,
            self._w_hit, self._b_hit, self._w_hyp, self._b_hyp,
            self._w_sec, self._b_sec, self._w_dir, self._b_dir,
        )
        return int(sum(a.size for a in arrs if a is not None))

    @property
    def learned_param_bytes(self) -> int:
        return self.learned_param_count * 4

    def _extract_x27(self, trial: Mapping[str, object]):
        np_ = _require_numpy()
        clean_tr, rel = sanitize_and_assess_modalities(trial)
        if rel["imu"] <= 1e-6:
            return None, rel, None
        b = extract_trial_physics_bundle(
            clean_tr, windows=self.windows, body=self.body, cad_grid=self.cad_grid,
            use_slam_prior=False,
            modality_mask=(rel["imu"], rel["encoder"], rel["mic"]),
        )
        ctx = _extract_sustained_and_temporal_context(
            clean_tr, b, windows=self.windows, body=self.body, cad_grid=self.cad_grid, rel=rel
        )
        x = np_.concatenate([
            np_.asarray(b["physics_features"], dtype=np_.float64),
            np_.asarray(ctx["temporal_summary"], dtype=np_.float64),
        ])
        return x, rel, b

    def fit(
        self,
        train_trials: Sequence[Mapping[str, object]],
        *,
        val_trials: Sequence[Mapping[str, object]] | None = None,
        epochs: int = 240,
        lr: float = 0.05,
    ) -> "PureLearnedVirtualBumper":
        np_ = _require_numpy()
        rng = np_.random.default_rng(self.seed + 77)
        X_list, y_hit, y_hyp, y_sec, y_dir, y_pos_mask = [], [], [], [], [], []
        for tr in train_trials:
            x, rel, _ = self._extract_x27(tr)
            if x is None:
                continue
            X_list.append(x)
            is_c = bool(tr.get("is_contact"))
            y_hit.append(1.0 if is_c else 0.0)
            y_hyp.append(HYPOTHESIS_TO_IDX.get(str(tr.get("expected_hypothesis", "unknown")), HYPOTHESIS_TO_IDX["unknown"]))
            sec = str(tr.get("impact_sector", "front"))
            y_sec.append(REGION_TO_IDX.get(sec, 0))
            imp = np_.asarray(tr.get("impulse_6d", (0.0,) * 6)[:3], dtype=np_.float64)
            inrm = float(np_.linalg.norm(imp))
            y_dir.append(imp / inrm if inrm > 1e-6 else np_.array([1.0, 0.0, 0.0]))
            y_pos_mask.append(1.0 if (is_c and inrm > 1e-6) else 0.0)

        X = np_.vstack(X_list).astype(np_.float64)
        self._x_mean = np_.mean(X, axis=0).astype(np_.float32)
        self._x_std = np_.maximum(np_.std(X, axis=0), 1e-4).astype(np_.float32)
        Xn = ((X - self._x_mean) / self._x_std).astype(np_.float64)

        n_s, d_in = Xn.shape
        h_dim = self.hidden_dim
        n_hyp = len(HYPOTHESES)
        n_sec = len(SURFACE_REGIONS)

        w1 = rng.normal(0.0, 0.6 / math.sqrt(d_in), size=(d_in, h_dim))
        b1 = np_.zeros(h_dim)
        w_hit = np_.zeros(h_dim); b_hit = 0.0
        w_hyp = np_.zeros((h_dim, n_hyp)); b_hyp = np_.zeros(n_hyp)
        w_sec = np_.zeros((h_dim, n_sec)); b_sec = np_.zeros(n_sec)
        w_dir = np_.zeros((h_dim, 3)); b_dir = np_.zeros(3)

        yh = np_.asarray(y_hit, dtype=np_.float64)
        oh_hyp = np_.eye(n_hyp)[np_.asarray(y_hyp, dtype=np_.int64)]
        oh_sec = np_.eye(n_sec)[np_.asarray(y_sec, dtype=np_.int64)]
        ydir = np_.vstack(y_dir)
        pmask = np_.asarray(y_pos_mask, dtype=np_.float64)
        pos_cnt = max(float(np_.sum(pmask)), 1.0)
        pos_n = max(float(np_.sum(yh > 0.5)), 1.0)
        neg_n = max(float(np_.sum(yh <= 0.5)), 1.0)
        sw = np_.where(yh > 0.5, 0.5 * n_s / pos_n, 0.5 * n_s / neg_n)

        wd = 2.0e-2
        for _ in range(epochs):
            h = np_.tanh(Xn @ w1 + b1)
            # Hit BCE
            zh = np_.clip(h @ w_hit + b_hit, -35.0, 35.0)
            ph = 1.0 / (1.0 + np_.exp(-zh))
            d_hit = (ph - yh) * sw / max(n_s, 1)
            # Hypothesis CE
            p_hyp = _softmax_rows(h @ w_hyp + b_hyp)
            d_hyp = (p_hyp - oh_hyp) / max(n_s, 1)
            # Sector CE (positives only)
            p_sec = _softmax_rows(h @ w_sec + b_sec)
            d_sec = ((p_sec - oh_sec) * pmask[:, None]) / pos_cnt
            # Direction MSE (positives only)
            pred_dir = h @ w_dir + b_dir
            d_dir = (2.0 * (pred_dir - ydir) * pmask[:, None]) / (3.0 * pos_cnt)

            dh = np_.outer(d_hit, w_hit) + d_hyp @ w_hyp.T + 0.8 * (d_sec @ w_sec.T) + 0.5 * (d_dir @ w_dir.T)
            dz1 = dh * (1.0 - h * h)

            w_hit -= lr * (h.T @ d_hit + wd * w_hit); b_hit -= lr * float(np_.sum(d_hit))
            w_hyp -= lr * (h.T @ d_hyp + wd * w_hyp); b_hyp -= lr * np_.sum(d_hyp, axis=0)
            w_sec -= lr * (h.T @ d_sec + wd * w_sec); b_sec -= lr * np_.sum(d_sec, axis=0)
            w_dir -= lr * (h.T @ d_dir + wd * w_dir); b_dir -= lr * np_.sum(d_dir, axis=0)
            w1 -= lr * (Xn.T @ dz1 + wd * w1); b1 -= lr * np_.sum(dz1, axis=0)

        self._w1 = w1.astype(np_.float32); self._b1 = b1.astype(np_.float32)
        self._w_hit = w_hit.astype(np_.float32); self._b_hit = np_.array([b_hit], dtype=np_.float32)
        self._w_hyp = w_hyp.astype(np_.float32); self._b_hyp = b_hyp.astype(np_.float32)
        self._w_sec = w_sec.astype(np_.float32); self._b_sec = b_sec.astype(np_.float32)
        self._w_dir = w_dir.astype(np_.float32); self._b_dir = b_dir.astype(np_.float32)

        assert self.learned_param_bytes <= VB3_MAX_LEARNED_BYTES, (
            f"VB3 learned params {self.learned_param_bytes} B exceed {VB3_MAX_LEARNED_BYTES} B"
        )

        # Calibrate temperature & hit threshold strictly on val_trials
        temp = 1.0
        tau = 0.50
        if val_trials is not None and len(val_trials) > 0:
            vz, vy, vp, vj, vc = [], [], [], [], []
            for tr in val_trials:
                x, rel, b = self._extract_x27(tr)
                if x is None:
                    continue
                xn = (x - self._x_mean.astype(np_.float64)) / self._x_std.astype(np_.float64)
                hv = np_.tanh(xn @ self._w1.astype(np_.float64) + self._b1.astype(np_.float64))
                vz.append(hv @ self._w_hyp.astype(np_.float64) + self._b_hyp.astype(np_.float64))
                gt_h = str(tr.get("expected_hypothesis", "unknown"))
                vy.append(HYPOTHESIS_TO_IDX.get(gt_h, HYPOTHESIS_TO_IDX["unknown"]))
                vp.append(_sigmoid(float(hv @ self._w_hit.astype(np_.float64) + float(self._b_hit[0]))))
                vj.append(float(np_.linalg.norm(b["impulse_6d"][:3])))
                vc.append(bool(tr.get("is_contact")))
            if vz:
                temp = fit_scalar_temperature(np_.vstack(vz), vy)
            if vp:
                tau = _select_contact_threshold(vp, vj, vc, max_fpr=0.10, min_tpr=0.70)
        self._temperature = np_.float32(temp)
        self._hit_threshold = np_.float32(tau)
        return self

    def predict(
        self,
        trial: Mapping[str, object],
        *,
        modality_mask: tuple[float, float, float] | None = None,
        imu_valid: bool | None = None,
        mic_valid: bool | None = None,
        encoder_valid: bool | None = None,
        map_valid: bool | None = None,
    ) -> dict[str, object]:
        np_ = _require_numpy()
        t0 = time.perf_counter()
        clean_tr, rel = sanitize_and_assess_modalities(
            trial, modality_mask=modality_mask, imu_valid=imu_valid, mic_valid=mic_valid,
            encoder_valid=encoder_valid, map_valid=map_valid,
        )
        if rel["imu"] <= 1e-6:
            return enrich_virtual_bumper_fields({
                "is_contact": False, "impact_origin": "no_contact", "top_hypothesis": "unknown",
                "hypothesis_probabilities": {h: (0.6 if h == "unknown" else 0.08) for h in HYPOTHESES},
                "slam_action": "none", "contact_point_m": None, "impact_sector": "none",
                "region_probabilities": {r: 1.0 / len(SURFACE_REGIONS) for r in SURFACE_REGIONS},
                "impulse_6d": (0.0,) * 6, "modality_reliability": dict(rel),
                "inference_ms": (time.perf_counter() - t0) * 1e3,
            })
        x, _, b = self._extract_x27(clean_tr)
        xn = (x - self._x_mean.astype(np_.float64)) / self._x_std.astype(np_.float64)
        h = np_.tanh(xn @ self._w1.astype(np_.float64) + self._b1.astype(np_.float64))
        p_hit = _sigmoid(float(h @ self._w_hit.astype(np_.float64) + float(self._b_hit[0])))
        tau = float(self._hit_threshold) if self._hit_threshold is not None else 0.50
        temp = max(float(self._temperature) if self._temperature is not None else 1.0, 0.15)
        p_hyp = _softmax_rows(((h @ self._w_hyp.astype(np_.float64) + self._b_hyp.astype(np_.float64)) / temp)[None, :])[0]
        p_sec = _softmax_rows((h @ self._w_sec.astype(np_.float64) + self._b_sec.astype(np_.float64))[None, :])[0]
        pred_dir = h @ self._w_dir.astype(np_.float64) + self._b_dir.astype(np_.float64)
        dn = max(float(np_.linalg.norm(pred_dir)), 1e-6)
        j_mag = float(np_.linalg.norm(b["impulse_6d"][:3]))
        imp_vec = (pred_dir / dn) * j_mag

        is_c = bool(p_hit >= tau and j_mag >= 0.022)
        top_h = HYPOTHESES[int(np_.argmax(p_hyp[:3]))] if is_c else HYPOTHESES[int(np_.argmax(p_hyp))]
        origin, slam_act = _hypothesis_to_origin_and_slam(top_h, is_c)
        reg_probs = {r: float(p) for r, p in zip(SURFACE_REGIONS, p_sec)}
        if is_c:
            sec = max(reg_probs.items(), key=lambda kv: kv[1])[0]
            pt = _SECTOR_NOMINAL_XYZ.get(sec, (0.095, 0.0, 0.042))
        else:
            sec = "none"
            pt = None

        out = {
            "is_contact": is_c,
            "impact_origin": origin,
            "top_hypothesis": top_h,
            "hypothesis_probabilities": {hh: float(pp) for hh, pp in zip(HYPOTHESES, p_hyp)},
            "slam_action": slam_act,
            "contact_point_m": pt,
            "impact_sector": sec,
            "region_probabilities": reg_probs,
            "impulse_6d": (float(imp_vec[0]), float(imp_vec[1]), float(imp_vec[2]), float(b["impulse_6d"][3]), float(b["impulse_6d"][4]), float(b["impulse_6d"][5])),
            "p_contact_gate": round(p_hit, 4),
            "modality_reliability": dict(rel),
            "temperature": round(temp, 4),
            "inference_ms": (time.perf_counter() - t0) * 1e3,
        }
        return enrich_virtual_bumper_fields(out)


def build_h0_variant(
    variant_id: str,
    *,
    use_slam_prior: bool = False,
    windows: WindowConfig = WindowConfig(),
    body: MBot2RigidBody | None = None,
    seed: int = 127,
) -> HybridPhysicsLearnedEstimator:
    """Instantiate ``H0``, incremental variants ``H0.1``..``H0.4``, or virtual-bumper models ``VB2``/``VB3``."""
    if variant_id == "H0":
        return HybridPhysicsLearnedEstimator(use_slam_prior=use_slam_prior, windows=windows, body=body)
    if variant_id == "H0.1":
        return H0CalibratedEstimator(use_slam_prior=use_slam_prior, windows=windows, body=body)
    if variant_id == "H0.2":
        return H0DualBranchEstimator(use_slam_prior=use_slam_prior, windows=windows, body=body)
    if variant_id == "H0.3":
        return H0ModalityGatedEstimator(use_slam_prior=use_slam_prior, windows=windows, body=body)
    if variant_id == "H0.4":
        return H0TemporalResidualEstimator(use_slam_prior=use_slam_prior, windows=windows, body=body, seed=seed)
    if variant_id == "VB2":
        return H0VirtualBumperHybrid(use_slam_prior=use_slam_prior, windows=windows, body=body, seed=seed)
    if variant_id == "VB3":
        return PureLearnedVirtualBumper(use_slam_prior=use_slam_prior, windows=windows, body=body, seed=seed)
    raise ValueError(f"Unknown H0/VB variant {variant_id!r}; expected one of {H0_VARIANT_IDS + ('VB2', 'VB3')}")
