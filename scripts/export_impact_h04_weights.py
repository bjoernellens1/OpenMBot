#!/usr/bin/env python3
"""Reproducible exporter from fitted Python H0TemporalResidualEstimator (H0.4) to C99 header.

Fits ``openmbot.impact_h0_variants.H0TemporalResidualEstimator`` on either:
  * Native MuJoCo continuous-contact rollouts (default, via
    ``sim.mujoco.impact_scaling_benchmark.generate_continuous_contact_dataset``), or
  * A lightweight synthetic rigid-body fallback (``--synthetic``) for fast unit tests
    without MuJoCo.

Emits a strictly C99 ``const`` `.rodata` header defining ``IMPACT_H04_DEFAULT_WEIGHTS``
(1,812 B) and ``IMPACT_H04_DEFAULT_MODEL`` pointing to the shared 121-node CAD surface table.

Strictly simulation-trained weights; zero physical hardware calibration claims are implied.
"""
from __future__ import annotations

import argparse
import math
import pathlib
import sys
from typing import Any, Mapping, Sequence

ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _fmt_f32(val: float) -> str:
    v = float(val)
    if not math.isfinite(v):
        raise ValueError(f"Non-finite weight value: {val!r}")
    if abs(v) < 1e-12:
        v = 0.0
    s = f"{v:.8g}"
    if "." not in s and "e" not in s and "E" not in s:
        s += ".0"
    return f"{s}f"


def _fmt_1d(vals: Sequence[float], indent: str = "        ", per_line: int = 6) -> str:
    items = [_fmt_f32(v) for v in vals]
    lines = []
    for i in range(0, len(items), per_line):
        lines.append(indent + ", ".join(items[i : i + per_line]))
    return ",\n".join(lines)


def _fmt_2d(rows: Sequence[Sequence[float]], indent: str = "        ") -> str:
    parts = []
    for row in rows:
        items = ", ".join(_fmt_f32(v) for v in row)
        parts.append(f"{indent}{{{items}}}")
    return ",\n".join(parts)


def extract_h04_weight_dict(est: Any) -> dict[str, Any]:
    """Extract strictly validated FP32 weight arrays matching C impact_h04_weights_t layout."""
    import numpy as np

    p_mean = np.asarray(est._p_mean, dtype=np.float32)
    p_std = np.asarray(est._p_std, dtype=np.float32)
    # Python _w_hyp has shape (13, 6); C w_hyp[6][13] is transposed!
    w_hyp_py = np.asarray(est._w_hyp, dtype=np.float32)
    if w_hyp_py.shape != (13, 6):
        raise ValueError(f"Expected _w_hyp shape (13, 6), got {w_hyp_py.shape}")
    w_hyp_c = w_hyp_py.T.copy()

    b_hyp = np.asarray(est._b_hyp, dtype=np.float32)
    w_surface = np.asarray(est._w_surface, dtype=np.float32)
    temperature = float(est._temperature)

    w_sust = np.asarray(est._w_sust, dtype=np.float32)
    b_sust = float(np.asarray(est._b_sust, dtype=np.float32).ravel()[0])
    w_rel = np.asarray(est._w_rel, dtype=np.float32)
    alpha_unc = max(0.0, float(np.asarray(est._alpha_unc, dtype=np.float32).ravel()[0]))

    t_mean = np.asarray(est._t_mean, dtype=np.float32)
    t_std = np.asarray(est._t_std, dtype=np.float32)
    t_w1 = np.asarray(est._t_w1, dtype=np.float32)
    t_b1 = np.asarray(est._t_b1, dtype=np.float32)
    t_w2_hyp = np.asarray(est._t_w2_hyp, dtype=np.float32)
    t_b2_hyp = np.asarray(est._t_b2_hyp, dtype=np.float32)
    t_w2_surf = np.asarray(est._t_w2_surf, dtype=np.float32)
    t_b2_surf = np.asarray(est._t_b2_surf, dtype=np.float32)

    contact_threshold = float(np.clip(float(est._contact_threshold), 0.05, 0.95))
    sust_threshold = float(np.clip(float(est._sust_threshold), 0.05, 0.95))

    expected_shapes = {
        "p_mean": (p_mean, (13,)),
        "p_std": (p_std, (13,)),
        "w_hyp": (w_hyp_c, (6, 13)),
        "b_hyp": (b_hyp, (6,)),
        "w_surface": (w_surface, (7,)),
        "w_sust": (w_sust, (6,)),
        "w_rel": (w_rel, (4,)),
        "t_mean": (t_mean, (14,)),
        "t_std": (t_std, (14,)),
        "t_w1": (t_w1, (14, 10)),
        "t_b1": (t_b1, (10,)),
        "t_w2_hyp": (t_w2_hyp, (10, 6)),
        "t_b2_hyp": (t_b2_hyp, (6,)),
        "t_w2_surf": (t_w2_surf, (10, 7)),
        "t_b2_surf": (t_b2_surf, (7,)),
    }
    for name, (arr, shp) in expected_shapes.items():
        if arr.shape != shp:
            raise ValueError(f"Weight {name} shape mismatch: expected {shp}, got {arr.shape}")
        if not np.all(np.isfinite(arr)):
            raise ValueError(f"Weight {name} contains non-finite values")
    if not (math.isfinite(temperature) and temperature > 0.0):
        raise ValueError(f"Invalid temperature: {temperature}")
    if np.any(p_std <= 0.0) or np.any(t_std <= 0.0):
        raise ValueError("Standardization stds must be strictly positive")

    return {
        "p_mean": p_mean.tolist(),
        "p_std": p_std.tolist(),
        "w_hyp": w_hyp_c.tolist(),
        "b_hyp": b_hyp.tolist(),
        "w_surface": w_surface.tolist(),
        "temperature": temperature,
        "w_sust": w_sust.tolist(),
        "b_sust": b_sust,
        "w_rel": w_rel.tolist(),
        "alpha_unc": alpha_unc,
        "t_mean": t_mean.tolist(),
        "t_std": t_std.tolist(),
        "t_w1": t_w1.tolist(),
        "t_b1": t_b1.tolist(),
        "t_w2_hyp": t_w2_hyp.tolist(),
        "t_b2_hyp": t_b2_hyp.tolist(),
        "t_w2_surf": t_w2_surf.tolist(),
        "t_b2_surf": t_b2_surf.tolist(),
        "contact_threshold": contact_threshold,
        "sust_threshold": sust_threshold,
    }


def render_c_header(
    weights: Mapping[str, Any],
    *,
    source_desc: str,
    n_episodes: int,
    seed: int,
    val_summary: Mapping[str, Any] | None = None,
) -> str:
    """Render a strictly C99 const .rodata header for IMPACT_H04_DEFAULT_WEIGHTS & MODEL."""
    val_lines = []
    if val_summary:
        for k, v in val_summary.items():
            val_lines.append(f" *   {k}: {v}")
    val_comment = ("\n" + "\n".join(val_lines)) if val_lines else ""

    return f"""/* Auto-generated frozen FP32 H0.4 temporal-residual weights for ESP32 LX6 .rodata.
 *
 * Generated by scripts/export_impact_h04_weights.py
 *   source: {source_desc}
 *   n_episodes: {n_episodes}
 *   seed: {seed}
 *   sizeof(impact_h04_weights_t): 1812 B (1804 B learned + 8 B thresholds){val_comment}
 *
 * Simulation-trained weights only; zero physical hardware calibration claims implied.
 */
#ifndef OPENMBOT_IMPACT_H0_WEIGHTS_DEFAULT_H
#define OPENMBOT_IMPACT_H0_WEIGHTS_DEFAULT_H

#include "impact_h0_fp32.h"

static const impact_h04_weights_t IMPACT_H04_DEFAULT_WEIGHTS = {{
    /* base (H0.1 calibrated physics weights, 472 B) */
    {{
        /* p_mean[13] */
        {{
{_fmt_1d(weights["p_mean"], indent="            ", per_line=5)}
        }},
        /* p_std[13] */
        {{
{_fmt_1d(weights["p_std"], indent="            ", per_line=5)}
        }},
        /* w_hyp[6][13] (transposed from Python (13, 6)) */
        {{
{_fmt_2d(weights["w_hyp"], indent="            ")}
        }},
        /* b_hyp[6] */
        {{
{_fmt_1d(weights["b_hyp"], indent="            ", per_line=6)}
        }},
        /* w_surface[7] */
        {{
{_fmt_1d(weights["w_surface"], indent="            ", per_line=7)}
        }},
        /* temperature */
        {_fmt_f32(weights["temperature"])}
    }},
    /* w_sust[6] */
    {{
{_fmt_1d(weights["w_sust"], indent="        ", per_line=6)}
    }},
    /* b_sust */
    {_fmt_f32(weights["b_sust"])},
    /* w_rel[4] = [imu, enc, mic, map] */
    {{
{_fmt_1d(weights["w_rel"], indent="        ", per_line=4)}
    }},
    /* alpha_unc */
    {_fmt_f32(weights["alpha_unc"])},
    /* t_mean[14] */
    {{
{_fmt_1d(weights["t_mean"], indent="        ", per_line=7)}
    }},
    /* t_std[14] */
    {{
{_fmt_1d(weights["t_std"], indent="        ", per_line=7)}
    }},
    /* t_w1[14][10] */
    {{
{_fmt_2d(weights["t_w1"], indent="        ")}
    }},
    /* t_b1[10] */
    {{
{_fmt_1d(weights["t_b1"], indent="        ", per_line=5)}
    }},
    /* t_w2_hyp[10][6] */
    {{
{_fmt_2d(weights["t_w2_hyp"], indent="        ")}
    }},
    /* t_b2_hyp[6] */
    {{
{_fmt_1d(weights["t_b2_hyp"], indent="        ", per_line=6)}
    }},
    /* t_w2_surf[10][7] */
    {{
{_fmt_2d(weights["t_w2_surf"], indent="        ")}
    }},
    /* t_b2_surf[7] */
    {{
{_fmt_1d(weights["t_b2_surf"], indent="        ", per_line=7)}
    }},
    /* contact_threshold */
    {_fmt_f32(weights["contact_threshold"])},
    /* sust_threshold */
    {_fmt_f32(weights["sust_threshold"])}
}};

static const impact_h04_model_t IMPACT_H04_DEFAULT_MODEL = {{
    &IMPACT_H04_DEFAULT_WEIGHTS,
    IMPACT_H0_DEFAULT_SURFACE_NODES,
    IMPACT_H0_DEFAULT_SURFACE_COUNT,
    0u
}};

#endif /* OPENMBOT_IMPACT_H0_WEIGHTS_DEFAULT_H */
"""


def _generate_synthetic_trials(n_episodes: int, seed: int) -> list[dict[str, Any]]:
    """Lightweight synthetic rigid-body fallback (no MuJoCo required) for unit tests."""
    import numpy as np
    from openmbot.impact_6d import GRAVITY_M_S2, MBot2RigidBody

    rng = np.random.default_rng(seed)
    body = MBot2RigidBody.stock()
    inv_I = np.linalg.inv(body.inertia_mat)
    dt = 0.005
    n = 40
    t_s = np.arange(n, dtype=np.float64) * dt
    trials: list[dict[str, Any]] = []

    for idx in range(max(24, n_episodes)):
        kind_i = idx % 5
        a_com = np.zeros((n, 3), dtype=np.float64)
        alpha = np.zeros((n, 3), dtype=np.float64)
        v_pre = 0.0
        cv = np.zeros(n, dtype=np.float64)
        cw = np.zeros(n, dtype=np.float64)
        wv = np.zeros(n, dtype=np.float64)
        ww = np.zeros(n, dtype=np.float64)
        is_contact = True
        pt = None
        dur_ms = 20.0

        if kind_i in (0, 1):  # stationary obstacle (front / corner)
            exp_hyp = "stationary_obstacle"
            v_pre = float(rng.uniform(0.25, 0.48))
            pt = np.array([0.108, float(rng.uniform(-0.035, 0.035)), float(rng.uniform(0.0, 0.035))])
            f_peak = np.array([-float(rng.uniform(14.0, 26.0)), float(rng.uniform(-4.0, 4.0)), 0.0])
            start, plen = 18, 4
            for k in range(start, start + plen):
                e = math.sin(math.pi * (k - start + 0.5) / plen)
                a_com[k] = (f_peak / body.mass_kg) * e
                alpha[k] = inv_I @ np.cross(pt - body.com_vec, f_peak * e)
            cv[:] = v_pre
            wv[:start] = v_pre
            wv[start:] = np.linspace(v_pre, 0.02, n - start)
        elif kind_i == 2:  # moving external striker while stationary
            exp_hyp = "moving_external_object"
            side = 1.0 if (idx % 2 == 0) else -1.0
            pt = np.array([float(rng.uniform(-0.02, 0.06)), side * 0.046, float(rng.uniform(0.01, 0.05))])
            f_peak = np.array([float(rng.uniform(-4.0, 4.0)), -side * float(rng.uniform(12.0, 24.0)), 0.0])
            start, plen = 18, 4
            for k in range(start, start + plen):
                e = math.sin(math.pi * (k - start + 0.5) / plen)
                a_com[k] = (f_peak / body.mass_kg) * e
                alpha[k] = inv_I @ np.cross(pt - body.com_vec, f_peak * e)
        elif kind_i == 3:  # sustained external push (silent)
            exp_hyp = "sustained_external_push"
            dur_ms = 90.0
            pt = np.array([-0.068, float(rng.uniform(-0.03, 0.03)), 0.016])
            f_peak = np.array([float(rng.uniform(2.5, 4.5)), float(rng.uniform(-0.8, 0.8)), 0.0])
            for k in range(12, 32):
                a_com[k] = f_peak / body.mass_kg
                alpha[k] = inv_I @ np.cross(pt - body.com_vec, f_peak)
        else:  # negative: hard braking / internal disturbance
            exp_hyp = "internal_disturbance"
            is_contact = False
            dur_ms = 0.0
            v_pre = float(rng.uniform(0.30, 0.45))
            cv[:16] = v_pre
            cv[16:] = 0.0
            wv[:16] = v_pre
            wv[16:] = np.maximum(0.0, v_pre - 3.0 * (t_s[16:] - t_s[16]))
            a_com[16:26, 0] = -2.8

        omega = np.cumsum(alpha * dt, axis=0)
        d = body.imu_lever_arm_vec
        a_imu = np.zeros((n, 3), dtype=np.float64)
        for k in range(n):
            a_imu[k] = (
                a_com[k]
                + np.array([0.0, 0.0, GRAVITY_M_S2])
                + np.cross(alpha[k], d)
                + np.cross(omega[k], np.cross(omega[k], d))
                + rng.normal(0.0, 0.05, size=3)
            )
        omega += rng.normal(0.0, 0.005, size=(n, 3))
        trials.append({
            "episode_id": f"synth_{seed}_{idx:04d}",
            "t_s": t_s,
            "accel_imu": a_imu,
            "gyro": omega,
            "up": np.tile(np.array([0.0, 0.0, 1.0]), (n, 1)),
            "cmd_v_m_s": cv,
            "cmd_w_rad_s": cw,
            "wheel_v_m_s": wv,
            "wheel_w_rad_s": ww,
            "audio": None,
            "is_contact": is_contact,
            "expected_hypothesis": exp_hyp,
            "contact_point_body_m": pt,
            "contact_duration_ms": dur_ms,
        })
    return trials


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Fit H0TemporalResidualEstimator (H0.4) and export frozen C99 header."
    )
    p.add_argument("--n-episodes", type=int, default=240, help="Total training+validation episodes")
    p.add_argument("--seed", type=int, default=2026, help="Deterministic RNG seed")
    p.add_argument("--workers", type=int, default=4, help="Parallel MuJoCo rollout workers")
    p.add_argument("--synthetic", action="store_true", help="Use fast synthetic fallback (no MuJoCo)")
    p.add_argument(
        "--out",
        type=pathlib.Path,
        default=ROOT / "firmware" / "core" / "impact_h0_weights_default.h",
        help="Output C99 header path",
    )
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    from openmbot.impact_h0_variants import H0TemporalResidualEstimator, episode_disjoint_split

    if args.synthetic:
        episodes = _generate_synthetic_trials(args.n_episodes, args.seed)
        source_desc = "synthetic_rigid_body_fallback"
    else:
        from sim.mujoco.impact_scaling_benchmark import generate_continuous_contact_dataset

        episodes = generate_continuous_contact_dataset(
            args.n_episodes,
            seed=args.seed,
            imu_rate_hz=200.0,
            accel_range_g=8.0,
            workers=args.workers,
        )
        source_desc = "mujoco_continuous_contact_mj_contactForce_200hz_8g"

    train_eps, val_eps, _ = episode_disjoint_split(
        episodes, train_frac=0.75, val_frac=0.25, seed=args.seed
    )
    est = H0TemporalResidualEstimator(use_slam_prior=False, seed=args.seed)
    est.fit(train_eps, val_trials=val_eps)

    # Evaluate quick validation metrics (with mic_valid=False matching current ESP32 bring-up)
    tp = fp = tn = fn = 0
    for tr in val_eps:
        pred = est.predict(tr, mic_valid=False)
        gt = bool(tr.get("is_contact"))
        pr = bool(pred["is_contact"])
        if gt and pr:
            tp += 1
        elif not gt and pr:
            fp += 1
        elif not gt and not pr:
            tn += 1
        else:
            fn += 1

    val_summary = {
        "train_episodes": len(train_eps),
        "val_episodes": len(val_eps),
        "val_no_mic_tpr": round(tp / max(tp + fn, 1), 4),
        "val_no_mic_fpr": round(fp / max(fp + tn, 1), 4),
        "temperature": round(float(est._temperature), 4),
        "contact_threshold": round(float(est._contact_threshold), 4),
        "sust_threshold": round(float(est._sust_threshold), 4),
    }

    w_dict = extract_h04_weight_dict(est)
    header_text = render_c_header(
        w_dict,
        source_desc=source_desc,
        n_episodes=len(episodes),
        seed=args.seed,
        val_summary=val_summary,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(header_text, encoding="utf-8")
    print(f"Exported H0.4 weights to {args.out} ({val_summary})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
