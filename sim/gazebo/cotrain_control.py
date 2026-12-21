"""Dual-Engine MuJoCo + Gazebo Harmonic/DART Control Co-Training & Evaluation.

Co-trains and evaluates OpenMBot's compact FP32 firmware controllers across TWO independent
3D physics engines (MuJoCo + Gazebo Harmonic/DART with C++ `motor.cc`):

  Target A -- `wheelie_fp32` (WHEELIE_MODE_STOCK: 54p / 216 B, total <= 512 B .rodata, 0 B DRAM)
    - Stage 1: MuJoCo ES with Gazebo-identified actuator DR (265..350 RPM ceiling + raw/velocity-PID
               lag/overshoot branches) warm-started from `main` weights.
    - Stage 2: Dual-engine MuJoCo + Gazebo ES polish (strictly on training seeds 100, 101; BOTH
               `cmd_rad_s` PID and `cmd_duty` raw modes).
    - Held-out Gate: Disjoint held-out MuJoCo (12 unseen episodes + 4 dt=0.001 s) AND held-out
               Gazebo (seeds 42, 200, 201 in both PID and raw duty modes).

  Target B -- `ball_steer_fp32` (16 -> 12 -> 2 residual: 230p / 920 B .rodata, 0 B DRAM)
    - Stage 1: MuJoCo ES with Gazebo-identified DR (elastic + stiff-contact/low-lag/265..350 RPM +
               random gyro-bias + causal IMU crown proxy) warm-started from `main` weights.
    - Stage 2: Dual-engine MuJoCo + Gazebo ES polish (strictly on training seeds 100, 101; both
               600 mm and 250 mm spheres in `cmd_duty` + causal rest gyro-zero mode).
    - Held-out Gate & 3-Way Ablation:
        * M0_baseline_pid       : frozen `main` weights in Gazebo `cmd_rad_s` PID (no gyro-zero)
        * M1_raw_duty_gyro_zero : frozen `main` weights in Gazebo `cmd_duty` + causal gyro-zero
        * M2_sim2sim_cotrained  : co-trained weights in Gazebo `cmd_duty` + causal gyro-zero
                                  (plus matched Gazebo `cmd_rad_s` PID check)
      evaluated on held-out MuJoCo (12 unseen courses + 4 dt=0.001 s) AND held-out Gazebo
      (seeds 42, 200 across both 250 mm and 600 mm spheres).

Simulation-only qualification; ZERO physical hardware actuation (SECURITY.md).
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from dataclasses import replace
import json
import math
import multiprocessing
import os
from pathlib import Path
import time
from typing import Any

import numpy as np

from firmware.core.ball_steer_fp32 import (
    BALL_STEER_HID,
    BALL_STEER_IN,
    BallSteerFP32,
)
from firmware.core.wheelie_fp32 import (
    WHEELIE_BAL_HID,
    WHEELIE_STOCK_HID,
    WheeliePolicyFP32,
)
from sim.gazebo.ball_sim2sim import (
    BALL_MASS_KG,
    BALL_RADIUS_M,
    BALL_SCENARIOS,
    WHEELIE_SCENARIOS,
    _run_container_batch,
)

DEFAULT_IMAGE = "localhost/openmbot-gazebo:motor-duty"
DEFAULT_SCRATCH_OUT = Path(
    "/home/bjoern/.gemini/antigravity-cli/brain/"
    "c7c67d47-9c3f-48c5-a03a-c799d105dc76/scratch/sim2sim_control_cotrain.json"
)

WHEELIE_TRAIN_SEEDS = (100, 101)
WHEELIE_HELDOUT_SEEDS = (42, 200, 201)

BALL_TRAIN_SEEDS = (100, 101)
BALL_HELDOUT_SEEDS = (42, 200)
BALL_SIZES = (
    ("250mm", BALL_RADIUS_M, BALL_MASS_KG),
    ("600mm", 0.30, 1.30),
)


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def current_wheelie_nets() -> tuple[dict, dict]:
    """Extract current stock + ballasted weight dicts from firmware/core/wheelie_fp32.py."""
    s_p = (
        list(WheeliePolicyFP32.STOCK_W1)
        + list(WheeliePolicyFP32.STOCK_B1)
        + list(WheeliePolicyFP32.STOCK_W2)
        + list(WheeliePolicyFP32.STOCK_B2)
    )
    b_p = (
        list(WheeliePolicyFP32.BAL_W1)
        + list(WheeliePolicyFP32.BAL_B1)
        + list(WheeliePolicyFP32.BAL_W2)
        + list(WheeliePolicyFP32.BAL_B2)
    )
    stock_nd = {
        "n_hid": int(WHEELIE_STOCK_HID),
        "params": [float(x) for x in s_p],
        "param_count": len(s_p),
        "fp32_bytes": len(s_p) * 4,
    }
    bal_nd = {
        "n_hid": int(WHEELIE_BAL_HID),
        "params": [float(x) for x in b_p],
        "param_count": len(b_p),
        "fp32_bytes": len(b_p) * 4,
    }
    return stock_nd, bal_nd


def current_ball_steer_net() -> dict:
    """Extract current 16->12->2 residual weight dict from firmware/core/ball_steer_fp32.py."""
    p = (
        list(BallSteerFP32.W1)
        + list(BallSteerFP32.B1)
        + list(BallSteerFP32.W2)
        + list(BallSteerFP32.B2)
    )
    return {
        "n_in": int(BALL_STEER_IN),
        "n_hid": int(BALL_STEER_HID),
        "params": [float(x) for x in p],
        "param_count": len(p),
        "fp32_bytes": len(p) * 4,
    }


# ---------------------------------------------------------------------------
# Gazebo scoring & parallel evaluation helpers
# ---------------------------------------------------------------------------

def score_gz_wheelie_episode(sc: str, res: dict) -> float:
    """Scalar Gazebo wheelie/curb-hop score aligned with MuJoCo composite metrics."""
    if sc == "gz_stock_dynamic_wheelie":
        return float(
            115.0 * res["band_hover_s"]
            + 42.0 * res["hover_s"]
            - 28.0 * res["rear_slams"]
            - 180.0 * (res["rear_contact_ms"] / 1000.0)
            - 2.2 * max(0.0, res["max_pitch_deg"] - 21.5)
            - 1.2 * abs(res["yaw_net_deg"])
            - 18.0 * res["peak_slip_m_s"]
            - 22.0 * res["slip_p95_m_s"]
        )
    cleared = 1.0 if res.get("cleared_15mm_bar") else 0.0
    prog = _clamp((res["max_x_m"] - 0.24) / 0.56, 0.0, 1.2)
    return float(
        85.0 * cleared
        + 28.0 * prog
        + 25.0 * res["band_hover_s"]
        - 32.0 * res["rear_slams"]
        - 180.0 * (res["rear_contact_ms"] / 1000.0)
        - 1.2 * max(0.0, res["max_pitch_deg"] - 26.0)
        - 1.0 * abs(res["yaw_net_deg"])
        - 14.0 * res["peak_slip_m_s"]
        - 18.0 * res["slip_p95_m_s"]
    )


def score_gz_ball_episode(sc: str, res: dict) -> float:
    """Scalar Gazebo ball balance & steering score rewarding survival + tracking + progress."""
    surv_frac = float(res["surv_s"]) / max(0.1, float(res["duration_s"]))
    full = 1.0 if res.get("survived_full") else 0.0
    surv_pts = 45.0 * surv_frac + 12.0 * full
    track_pts = (
        8.0 * max(0.0, 1.0 - float(res["v_mae_m_s"]) / 0.14)
        + 6.0 * max(0.0, 1.0 - float(res["yaw_mae_deg"]) / 60.0)
    )
    if sc == "gz_ball_hold":
        task_pts = surv_frac * (14.0 * max(0.0, 1.0 - float(res["ball_disp_m"]) / 0.45))
    elif sc == "gz_ball_straight_steer":
        # Reward genuine forward (+X) motion and penalize backward (-X) drift
        task_pts = surv_frac * (18.0 * _clamp(float(res["ball_dx_m"]) / 0.50, -0.5, 1.2))
    elif sc == "gz_ball_curved_steer":
        path_pts = 8.0 * min(1.0, float(res["ball_path_m"]) / 0.50)
        yaw_pts = 10.0 * max(0.0, 1.0 - float(res["yaw_mae_deg"]) / 55.0)
        task_pts = surv_frac * (path_pts + yaw_pts)
    else:  # gz_ball_terrain_5deg_bar
        task_pts = surv_frac * (
            16.0 * _clamp(float(res["ball_dx_m"]) / 0.45, -0.4, 1.2)
            + (8.0 if res.get("reached_14mm_bar") else 0.0)
            + (10.0 if res.get("cleared_14mm_bar") else 0.0)
        )
    sat_pen = 0.08 * float(res.get("cmd_sat_pct", 0.0))
    return float(surv_pts + track_pts + task_pts - sat_pen)


def eval_gazebo_wheelie(
    stock_nd: dict | None,
    seeds: tuple[int, ...],
    motor_modes: tuple[str, ...],
    work_dir: Path,
    *,
    image: str = DEFAULT_IMAGE,
    tag_prefix: str = "wh",
    max_workers: int = 6,
) -> dict:
    """Evaluate wheelie_fp32 across (motor_mode, seed) pairs in parallel isolated Gazebo containers."""
    jobs = []
    for mode in motor_modes:
        gz_zero = mode == "duty"
        for sd in seeds:
            jobs.append((mode, gz_zero, sd))

    raw_by_mode: dict[str, dict[int, dict]] = {m: {} for m in motor_modes}
    with ThreadPoolExecutor(max_workers=min(max_workers, max(1, len(jobs)))) as ex:
        futs = {}
        for mode, gz_zero, sd in jobs:
            tag = f"{tag_prefix}_{mode}_s{sd}_{int(time.time() * 1000) % 100000}"
            futs[ex.submit(
                _run_container_batch,
                tag,
                "wheelie",
                list(WHEELIE_SCENARIOS),
                work_dir,
                sd,
                image=image,
                motor_mode=mode,
                gyro_zero=gz_zero,
                controllers=["wheelie_fp32"],
                weights=stock_nd,
            )] = (mode, sd)
        for fut, (mode, sd) in futs.items():
            res = fut.result()
            raw_by_mode[mode][sd] = {sc: res[sc]["wheelie_fp32"] for sc in WHEELIE_SCENARIOS}

    summary: dict[str, Any] = {"modes": {}, "overall_score": 0.0}
    all_scores: list[float] = []
    for mode in motor_modes:
        per_seed = raw_by_mode[mode]
        by_sc: dict[str, dict] = {}
        mode_scores: list[float] = []
        for sc in WHEELIE_SCENARIOS:
            rows = [per_seed[sd][sc] for sd in seeds]
            sc_scores = [score_gz_wheelie_episode(sc, r) for r in rows]
            mode_scores.extend(sc_scores)
            entry: dict[str, Any] = {
                "n_seeds": len(rows),
                "score": round(float(np.mean(sc_scores)), 2),
                "hover_s": round(float(np.mean([r["hover_s"] for r in rows])), 3),
                "band_hover_s": round(float(np.mean([r["band_hover_s"] for r in rows])), 3),
                "max_caster_clear_mm": round(float(np.mean([r["max_caster_clear_mm"] for r in rows])), 2),
                "max_pitch_deg": round(float(np.mean([r["max_pitch_deg"] for r in rows])), 2),
                "peak_slip_m_s": round(float(np.mean([r["peak_slip_m_s"] for r in rows])), 3),
                "slip_p95_m_s": round(float(np.mean([r["slip_p95_m_s"] for r in rows])), 3),
                "rear_slams_total": int(sum(int(r["rear_slams"]) for r in rows)),
                "rear_slams_mean": round(float(np.mean([r["rear_slams"] for r in rows])), 2),
                "rear_contact_ms": round(float(np.mean([r["rear_contact_ms"] for r in rows])), 1),
                "max_x_m": round(float(np.mean([r["max_x_m"] for r in rows])), 3),
                "abs_yaw_net_deg": round(float(np.mean([abs(r["yaw_net_deg"]) for r in rows])), 2),
            }
            if sc == "gz_stock_curb_hop_15mm":
                entry["cleared_count"] = int(sum(1 for r in rows if r.get("cleared_15mm_bar")))
                entry["clear_pct"] = round(100.0 * entry["cleared_count"] / len(rows), 1)
                entry["caster_clear_near_bar_mm"] = round(
                    float(np.mean([r["caster_clear_near_bar_mm"] for r in rows])), 2
                )
            by_sc[sc] = entry
        all_scores.extend(mode_scores)
        summary["modes"][mode] = {
            "mean_score": round(float(np.mean(mode_scores)), 2),
            "by_scenario": by_sc,
            "per_seed": {str(sd): per_seed[sd] for sd in seeds},
        }
    summary["overall_score"] = round(float(np.mean(all_scores)), 2) if all_scores else 0.0
    return summary


def eval_gazebo_ball(
    ball_nd: dict | None,
    seeds: tuple[int, ...],
    *,
    motor_mode: str,
    gyro_zero: bool,
    sizes: tuple[tuple[str, float, float], ...] = BALL_SIZES,
    scenarios: tuple[str, ...] = BALL_SCENARIOS,
    work_dir: Path,
    image: str = DEFAULT_IMAGE,
    tag_prefix: str = "ball",
    max_workers: int = 6,
) -> dict:
    """Evaluate ball_steer_fp32 across (size, seed) pairs in parallel isolated Gazebo containers."""
    sc_list = list(scenarios)
    split_a = sc_list[:2]
    split_b = sc_list[2:]
    jobs = []
    for sz_name, rad, mass in sizes:
        for sd in seeds:
            if split_a:
                jobs.append((sz_name, rad, mass, sd, "a", split_a))
            if split_b:
                jobs.append((sz_name, rad, mass, sd, "b", split_b))

    raw: dict[str, dict[int, dict]] = {sz_name: {sd: {} for sd in seeds} for sz_name, _, _ in sizes}
    with ThreadPoolExecutor(max_workers=min(max_workers, max(1, len(jobs)))) as ex:
        futs = {}
        for sz_name, rad, mass, sd, part_k, sc_sub in jobs:
            tag = f"{tag_prefix}_{sz_name}_{motor_mode}_s{sd}_{part_k}_{int(time.time() * 1000) % 100000}"
            futs[ex.submit(
                _run_container_batch,
                tag,
                "ball",
                sc_sub,
                work_dir,
                sd,
                image=image,
                motor_mode=motor_mode,
                gyro_zero=gyro_zero,
                ball_radius=rad,
                ball_mass=mass,
                controllers=["ball_steer_fp32"],
                weights=ball_nd,
            )] = (sz_name, sd)
        for fut, (sz_name, sd) in futs.items():
            res = fut.result()
            for sc, val in res.items():
                raw[sz_name][sd][sc] = val["ball_steer_fp32"]

    out: dict[str, Any] = {
        "motor_mode": motor_mode,
        "gyro_zero": gyro_zero,
        "sizes": {},
        "overall_score": 0.0,
        "overall_surv_pct": 0.0,
    }
    all_scores: list[float] = []
    all_survs: list[float] = []
    for sz_name, _rad, _mass in sizes:
        per_seed = raw[sz_name]
        by_sc: dict[str, dict] = {}
        sz_scores: list[float] = []
        sz_survs: list[float] = []
        for sc in scenarios:
            rows = [per_seed[sd][sc] for sd in seeds]
            sc_scores = [score_gz_ball_episode(sc, r) for r in rows]
            sc_survs = [float(r["surv_pct"]) for r in rows]
            sz_scores.extend(sc_scores)
            sz_survs.extend(sc_survs)
            by_sc[sc] = {
                "n_seeds": len(rows),
                "score": round(float(np.mean(sc_scores)), 2),
                "surv_s": round(float(np.mean([r["surv_s"] for r in rows])), 3),
                "surv_pct": round(float(np.mean(sc_survs)), 1),
                "full_surv_count": int(sum(1 for r in rows if r.get("survived_full"))),
                "max_tilt_deg": round(float(np.mean([r["max_tilt_deg"] for r in rows])), 2),
                "ball_dx_m": round(float(np.mean([r["ball_dx_m"] for r in rows])), 4),
                "ball_disp_m": round(float(np.mean([r["ball_disp_m"] for r in rows])), 4),
                "ball_path_m": round(float(np.mean([r["ball_path_m"] for r in rows])), 4),
                "yaw_span_deg": round(float(np.mean([r["yaw_span_deg"] for r in rows])), 1),
                "yaw_mae_deg": round(float(np.mean([r["yaw_mae_deg"] for r in rows])), 1),
                "v_mae_m_s": round(float(np.mean([r["v_mae_m_s"] for r in rows])), 4),
                "cmd_sat_pct": round(float(np.mean([r["cmd_sat_pct"] for r in rows])), 1),
                "gyro_bias_x_rps": round(float(np.mean([r.get("gyro_bias_x_rps", 0.0) for r in rows])), 5),
            }
        all_scores.extend(sz_scores)
        all_survs.extend(sz_survs)
        out["sizes"][sz_name] = {
            "mean_score": round(float(np.mean(sz_scores)), 2),
            "mean_surv_pct": round(float(np.mean(sz_survs)), 1),
            "full_surv_total": int(sum(by_sc[sc]["full_surv_count"] for sc in scenarios)),
            "total_episodes": len(scenarios) * len(seeds),
            "by_scenario": by_sc,
            "per_seed": {str(sd): per_seed[sd] for sd in seeds},
        }
    out["overall_score"] = round(float(np.mean(all_scores)), 2) if all_scores else 0.0
    out["overall_surv_pct"] = round(float(np.mean(all_survs)), 1) if all_survs else 0.0
    return out


# ---------------------------------------------------------------------------
# MuJoCo held-out & DR builders
# ---------------------------------------------------------------------------

def eval_mujoco_wheelie_heldout(stock_nd: dict, bal_nd: dict, workers: int = 8) -> dict:
    """Exact held-out MuJoCo evaluation: all 12 unseen episodes + 4 unseen dt=0.001 s checks."""
    from sim.mujoco.wheelie_acrobatics_train import build_wheelie_suites, eval_suite

    _, held_eps = build_wheelie_suites()
    stock_ho = [e for e in held_eps if not e.ballasted]
    bal_ho = [e for e in held_eps if e.ballasted]
    dt1_stock = [
        replace(stock_ho[1], name="dt1_stock_dynamic_wheelie", split="dt1ms", dt=0.001, seed=9901),
        replace(stock_ho[4], name="dt1_stock_curb_hop_15mm", split="dt1ms", dt=0.001, seed=9902),
        replace(stock_ho[7], name="dt1_stock_drift_jturn", split="dt1ms", dt=0.001, seed=9903),
    ]
    dt1_bal = [
        replace(bal_ho[1], name="dt1_ballasted_sustained_wheelie", split="dt1ms", dt=0.001, seed=9904),
    ]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        s_ho, s_rows, _ = eval_suite(pool, stock_ho, "mlp", stock_nd)
        b_ho, b_rows, _ = eval_suite(pool, bal_ho, "mlp", bal_nd)
        s_dt1, s_dt1_rows, _ = eval_suite(pool, dt1_stock, "mlp", stock_nd)
        b_dt1, b_dt1_rows, _ = eval_suite(pool, dt1_bal, "mlp", bal_nd)
    return {
        "stock_held_out": s_ho,
        "ballasted_held_out": b_ho,
        "stock_dt1ms": s_dt1,
        "ballasted_dt1ms": b_dt1,
        "stock_rows": s_rows,
        "ballasted_rows": b_rows,
        "dt1_stock_rows": s_dt1_rows,
        "dt1_bal_rows": b_dt1_rows,
    }


def build_wheelie_dr_train_episodes():
    """Stock MuJoCo training episodes + Gazebo-identified actuator DR (265-350 RPM, raw+PID)."""
    from sim.mujoco.wheelie_acrobatics_train import build_wheelie_suites

    train_eps, _ = build_wheelie_suites()
    stock_tr = [e for e in train_eps if not e.ballasted]
    dr_eps = list(stock_tr)
    # Add Gazebo-aligned 265 RPM + velocity-PID lag/overshoot DR branches strictly from train split
    for idx, ep in enumerate(stock_tr):
        if ep.kind in ("stock_dynamic_wheelie", "stock_curb_hop"):
            if idx % 2 == 0:
                dr_eps.append(replace(
                    ep,
                    name=f"{ep.name}_gz265pid",
                    free_speed_rpm=265.0,
                    motor_mode="pid",
                    seed=ep.seed + 1000,
                ))
            else:
                dr_eps.append(replace(
                    ep,
                    name=f"{ep.name}_gz265raw",
                    free_speed_rpm=265.0,
                    motor_mode="raw",
                    lag_s=0.014,
                    seed=ep.seed + 2000,
                ))
    return stock_tr, dr_eps


def eval_mujoco_ball_heldout(ball_nd: dict, workers: int = 8) -> dict:
    """Exact held-out MuJoCo evaluation: all 12 unseen courses + 4 unseen dt=0.001 s checks."""
    from sim.mujoco.ball_steer_fusion import (
        _init_worker,
        _precompute_one_snap,
        build_course_suites,
        eval_suite,
    )

    _, held_c = build_course_suites(base_seed=151)
    dt1_c = [replace(held_c[ki * 3], name=f"dt1_{held_c[ki * 3].kind}", dt=0.001) for ki in range(4)]
    with ProcessPoolExecutor(max_workers=workers) as pre_pool:
        snaps = dict(pre_pool.map(_precompute_one_snap, held_c + dt1_c))
    with ProcessPoolExecutor(max_workers=workers, initializer=_init_worker, initargs=(snaps,)) as pool:
        ho_agg, ho_rows = eval_suite(pool, held_c, "BS3_fp32_tier1_fused", ball_nd)
        dt1_agg, dt1_rows = eval_suite(pool, dt1_c, "BS3_fp32_tier1_fused", ball_nd)
    return {
        "held_out": ho_agg,
        "dt1ms": dt1_agg,
        "held_out_rows": ho_rows,
        "dt1ms_rows": dt1_rows,
    }


def build_ball_dr_train_courses():
    """Standard 20 MuJoCo train courses + Gazebo-identified stiff/low-lag/265RPM/crown-proxy DR."""
    from sim.mujoco.ball_steer_fusion import build_course_suites

    train_c, _ = build_course_suites(base_seed=151)
    dr_extra = []
    # Add 12 Gazebo-aligned DR courses (3 per course kind, strictly from train instances/releases)
    for ki in range(4):
        for i in range(3):
            base = train_c[ki * 5 + i]
            dr_extra.append(replace(
                base,
                name=f"{base.name}_gzdr",
                lag_s=0.025 if i % 2 == 0 else 0.045,
                delay_s=0.02,
                free_speed_rpm=265.0 if i < 2 else 305.0,
                gyro_bias_scale=2.2 if i == 0 else 1.4,
                use_causal_crown_proxy=True,
                stiff_contact=True,
                low_lag=True,
                seed=base.seed + 3000,
            ))
    return train_c, train_c + dr_extra


# ---------------------------------------------------------------------------
# Target A: Dual-Engine Wheelie Co-Training
# ---------------------------------------------------------------------------

def cotrain_wheelie(
    work_dir: Path,
    *,
    image: str = DEFAULT_IMAGE,
    workers: int = 10,
    mj_gens: int = 14,
    mj_pop: int = 20,
    gz_gens: int = 6,
    gz_pop: int = 6,
    seed: int = 701,
) -> dict:
    """Two-stage co-training for WHEELIE_MODE_STOCK (54p / 216 B)."""
    from sim.mujoco.wheelie_acrobatics_train import _aggregate_rows, _worker_wh, eval_suite

    stock_init, bal_init = current_wheelie_nets()
    stock_tr, dr_eps = build_wheelie_dr_train_episodes()
    n_hid = int(stock_init["n_hid"])
    mu = np.asarray(stock_init["params"], dtype=np.float64)
    dim = len(mu)
    rng = np.random.default_rng(seed)

    print(
        f"\n=== Target A: Wheelie Co-Training (Stage 1: MuJoCo DR {len(dr_eps)} eps, "
        f"gens={mj_gens}, pop={mj_pop}) ===",
        flush=True,
    )
    with ProcessPoolExecutor(max_workers=workers) as pool:
        base_mj_agg, _, _ = eval_suite(pool, stock_tr, "mlp", stock_init)
        base_dr_agg, _, _ = eval_suite(pool, dr_eps, "mlp", stock_init)
        best_p = mu.copy()
        best_dr_score = float(base_dr_agg["composite_score"])
        best_mj_score = float(base_mj_agg["composite_score"])
        best_obj = 0.55 * best_mj_score + 0.45 * best_dr_score
        print(
            f"  [Wh-S1-DR] gen 00 | mj_tr={best_mj_score:6.2f} dr_tr={best_dr_score:6.2f} "
            f"obj={best_obj:6.2f}",
            flush=True,
        )

        sigma = 0.085
        nc = len(dr_eps)
        n_base = len(stock_tr)
        for gen in range(1, mj_gens + 1):
            cands = [best_p.copy()]
            for _ in range((mj_pop - 1) // 2):
                eps = rng.normal(0.0, sigma, dim)
                cands.append(mu + eps)
                cands.append(mu - eps)
            while len(cands) < mj_pop:
                cands.append(mu + rng.normal(0.0, sigma, dim))

            tasks = [(ep, "mlp", {"n_hid": n_hid, "params": v.tolist()}, False) for v in cands for ep in dr_eps]
            outs = list(pool.map(_worker_wh, tasks))
            scored = []
            for ci, v in enumerate(cands):
                rows = [o[0] for o in outs[ci * nc:(ci + 1) * nc]]
                agg_mj = _aggregate_rows(rows[:n_base])
                agg_dr = _aggregate_rows(rows)
                mj_s = float(agg_mj["composite_score"])
                dr_s = float(agg_dr["composite_score"])
                # Guard against MuJoCo stock regression
                reg_pen = 3.0 * max(0.0, base_mj_agg["composite_score"] - 0.5 - mj_s)
                obj = 0.55 * mj_s + 0.45 * dr_s - reg_pen - 0.008 * float(np.mean(v * v))
                scored.append((obj, v, mj_s, dr_s))
            scored.sort(key=lambda x: x[0], reverse=True)
            elites = scored[:max(4, mj_pop // 3)]
            ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
            ws /= ws.sum()
            mu = 0.65 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.35 * mu
            if elites[0][0] > best_obj:
                best_obj = elites[0][0]
                best_p = elites[0][1].copy()
                best_mj_score = elites[0][2]
                best_dr_score = elites[0][3]
            sigma = max(0.025, sigma * 0.90)
            if gen % 2 == 0 or gen == mj_gens:
                print(
                    f"  [Wh-S1-DR] gen {gen:02d} | mj_tr={best_mj_score:6.2f} dr_tr={best_dr_score:6.2f} "
                    f"obj={best_obj:6.2f} sigma={sigma:.3f}",
                    flush=True,
                )

        # Stage 2: Dual-Engine MuJoCo + Gazebo ES Polish (strictly training seeds 100, 101!)
        print(
            f"\n=== Target A: Wheelie Stage 2 Dual-Engine MuJoCo + Gazebo ES Polish "
            f"(gz_seeds={WHEELIE_TRAIN_SEEDS}, gens={gz_gens}, pop={gz_pop}) ===",
            flush=True,
        )
        # Evaluate BOTH stock_init and Stage-1 DR winner on Gazebo train seeds to pick best start
        s1_nd = {"n_hid": n_hid, "params": [round(float(x), 6) for x in best_p.tolist()], "param_count": dim, "fp32_bytes": dim * 4}
        gz_init = eval_gazebo_wheelie(stock_init, WHEELIE_TRAIN_SEEDS, ("pid", "duty"), work_dir / "wh_s2_init", image=image, tag_prefix="whi")
        gz_s1 = eval_gazebo_wheelie(s1_nd, WHEELIE_TRAIN_SEEDS, ("pid", "duty"), work_dir / "wh_s2_s1", image=image, tag_prefix="whs1")
        print(
            f"  [Wh-S2-Dual] init: mj_tr={base_mj_agg['composite_score']:.2f} gz_tr={gz_init['overall_score']:.2f} "
            f"(pid={gz_init['modes']['pid']['mean_score']:.2f}, duty={gz_init['modes']['duty']['mean_score']:.2f})",
            flush=True,
        )
        print(
            f"  [Wh-S2-Dual] S1DR: mj_tr={best_mj_score:.2f} gz_tr={gz_s1['overall_score']:.2f} "
            f"(pid={gz_s1['modes']['pid']['mean_score']:.2f}, duty={gz_s1['modes']['duty']['mean_score']:.2f})",
            flush=True,
        )

        mj_floor = float(base_mj_agg["composite_score"]) - 1.0

        def _wh_dual_obj(mj_s: float, gz_res: dict, mj_curb_clear: float = 100.0) -> tuple[float, int]:
            gz_s = float(gz_res["overall_score"])
            slams_tot = (
                sum(v_sc["rear_slams_total"] for v_sc in gz_res["modes"]["pid"]["by_scenario"].values())
                + sum(v_sc["rear_slams_total"] for v_sc in gz_res["modes"]["duty"]["by_scenario"].values())
            )
            gz_curb_miss = (
                (len(WHEELIE_TRAIN_SEEDS) - gz_res["modes"]["pid"]["by_scenario"]["gz_stock_curb_hop_15mm"]["cleared_count"])
                + (len(WHEELIE_TRAIN_SEEDS) - gz_res["modes"]["duty"]["by_scenario"]["gz_stock_curb_hop_15mm"]["cleared_count"])
            )
            reg_pen = 4.0 * max(0.0, mj_floor - mj_s) + 2.0 * max(0.0, 100.0 - mj_curb_clear)
            return float(0.45 * mj_s + 0.55 * gz_s - 18.0 * slams_tot - 30.0 * gz_curb_miss - reg_pen), int(slams_tot)

        # Start Stage 2 from whichever has better dual score (using identical objective!)
        init_curb = float(base_mj_agg["by_kind"]["stock_curb_hop"]["clear_pct"])
        s1_mj_agg, _, _ = eval_suite(pool, stock_tr, "mlp", s1_nd)
        s1_curb = float(s1_mj_agg["by_kind"]["stock_curb_hop"]["clear_pct"])
        dual_init, slams_init = _wh_dual_obj(float(base_mj_agg["composite_score"]), gz_init, init_curb)
        dual_s1, slams_s1 = _wh_dual_obj(float(best_mj_score), gz_s1, s1_curb)
        print(
            f"  [Wh-S2-Dual] dual_obj init={dual_init:.2f} (slams={slams_init}) "
            f"vs S1DR={dual_s1:.2f} (slams={slams_s1})",
            flush=True,
        )
        if dual_s1 >= dual_init:
            cur_best_p = best_p.copy()
            cur_best_obj = dual_s1
            cur_best_mj = best_mj_score
            cur_best_gz = float(gz_s1["overall_score"])
        else:
            cur_best_p = np.asarray(stock_init["params"], dtype=np.float64)
            cur_best_obj = dual_init
            cur_best_mj = float(base_mj_agg["composite_score"])
            cur_best_gz = float(gz_init["overall_score"])

        mu2 = cur_best_p.copy()
        sigma2 = 0.028
        for gen in range(1, gz_gens + 1):
            # Pre-screen 24 MuJoCo candidates cheaply -> promote top `gz_pop` to live Gazebo!
            pre_cands = []
            for _ in range(12):
                eps = rng.normal(0.0, sigma2, dim)
                pre_cands.append(mu2 + eps)
                pre_cands.append(mu2 - eps)
            pre_tasks = [(ep, "mlp", {"n_hid": n_hid, "params": v.tolist()}, False) for v in pre_cands for ep in dr_eps]
            pre_outs = list(pool.map(_worker_wh, pre_tasks))
            pre_scored = []
            for ci, v in enumerate(pre_cands):
                rows = [o[0] for o in pre_outs[ci * nc:(ci + 1) * nc]]
                agg_mj_c = _aggregate_rows(rows[:n_base])
                mj_s = float(agg_mj_c["composite_score"])
                mj_curb = float(agg_mj_c["by_kind"]["stock_curb_hop"]["clear_pct"])
                dr_s = float(_aggregate_rows(rows)["composite_score"])
                reg_p = 6.0 * max(0.0, mj_floor - mj_s) + 1.5 * max(0.0, 100.0 - mj_curb)
                pre_scored.append((0.45 * mj_s + 0.55 * dr_s - reg_p, v, mj_s, mj_curb))
            pre_scored.sort(key=lambda x: x[0], reverse=True)
            shortlist = pre_scored[:gz_pop]

            # Evaluate shortlisted candidates in Gazebo (training seeds 100, 101; both pid and duty)
            gz_scored = []
            for ci, (_, v, mj_s, mj_curb) in enumerate(shortlist):
                cand_nd = {"n_hid": n_hid, "params": [round(float(x), 6) for x in v.tolist()]}
                gz_res = eval_gazebo_wheelie(
                    cand_nd,
                    WHEELIE_TRAIN_SEEDS,
                    ("pid", "duty"),
                    work_dir / f"wh_s2_g{gen}_c{ci}",
                    image=image,
                    tag_prefix=f"wg{gen}c{ci}",
                    max_workers=4,
                )
                gz_s = float(gz_res["overall_score"])
                obj, slams_tot = _wh_dual_obj(mj_s, gz_res, mj_curb)
                gz_scored.append((obj, v, mj_s, gz_s, slams_tot))

            gz_scored.sort(key=lambda x: x[0], reverse=True)
            elites = gz_scored[:max(2, len(gz_scored) // 2)]
            ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
            ws /= ws.sum()
            mu2 = 0.60 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.40 * mu2
            if elites[0][0] > cur_best_obj:
                cur_best_obj = elites[0][0]
                cur_best_p = elites[0][1].copy()
                cur_best_mj = elites[0][2]
                cur_best_gz = elites[0][3]
            sigma2 = max(0.020, sigma2 * 0.85)
            print(
                f"  [Wh-S2-Dual] gen {gen:02d} | best_obj={cur_best_obj:6.2f} mj_tr={cur_best_mj:6.2f} "
                f"gz_tr={cur_best_gz:6.2f} top_slams={elites[0][4]}",
                flush=True,
            )

    cand_stock_nd = {
        "n_hid": n_hid,
        "params": [round(float(x), 6) for x in cur_best_p.tolist()],
        "param_count": dim,
        "fp32_bytes": dim * 4,
    }
    return {
        "stock_candidate": cand_stock_nd,
        "ballasted_policy": bal_init,
        "stage1_policy": s1_nd,
        "train_summary": {
            "init_mj_tr": round(float(base_mj_agg["composite_score"]), 2),
            "init_gz_tr": gz_init["overall_score"],
            "s1_dr_mj_tr": round(float(best_mj_score), 2),
            "s1_dr_gz_tr": gz_s1["overall_score"],
            "final_mj_tr": round(float(cur_best_mj), 2),
            "final_gz_tr": round(float(cur_best_gz), 2),
        },
    }


# ---------------------------------------------------------------------------
# Target B: Dual-Engine Ball Steer Co-Training
# ---------------------------------------------------------------------------

def cotrain_ball_steer(
    work_dir: Path,
    *,
    image: str = DEFAULT_IMAGE,
    workers: int = 10,
    mj_gens: int = 10,
    mj_pop: int = 16,
    gz_gens: int = 6,
    gz_pop: int = 6,
    seed: int = 801,
) -> dict:
    """Two-stage co-training for BallSteerFP32 (16 -> 12 -> 2, 230p / 920 B)."""
    from sim.mujoco.ball_steer_fusion import (
        N_OUT,
        _eval_worker,
        _init_worker,
        _precompute_one_snap,
        aggregate_metrics,
        eval_suite,
    )

    init_nd = current_ball_steer_net()
    n_in = int(init_nd["n_in"])
    n_hid = int(init_nd["n_hid"])
    mu = np.asarray(init_nd["params"], dtype=np.float64)
    dim = len(mu)
    rng = np.random.default_rng(seed)

    train_c, dr_c = build_ball_dr_train_courses()
    n_base = len(train_c)
    nc = len(dr_c)
    print(
        f"\n=== Target B: Ball Steer Co-Training (Stage 1: MuJoCo DR {nc} courses, "
        f"gens={mj_gens}, pop={mj_pop}) ===",
        flush=True,
    )
    t_sn = time.perf_counter()
    with ProcessPoolExecutor(max_workers=workers) as pre_pool:
        snaps = dict(pre_pool.map(_precompute_one_snap, dr_c))
    print(f"  Precomputed {len(snaps)} ball release snapshots in {time.perf_counter() - t_sn:.1f}s", flush=True)

    # Balance step sizes: units 0-1 have W2=4.545 linear pass-through, units 2-11 start at W2=0
    step_scale = np.ones(dim, dtype=np.float64)
    step_scale[:2 * n_in] = 0.22
    step_scale[n_in * n_hid:n_in * n_hid + n_hid] = 0.45
    w2_start = n_in * n_hid + n_hid
    step_scale[w2_start:w2_start + n_hid * N_OUT] = 0.40
    step_scale[-N_OUT:] = 0.25

    with ProcessPoolExecutor(max_workers=workers, initializer=_init_worker, initargs=(snaps,)) as pool:
        base_mj_agg, _ = eval_suite(pool, train_c, "BS3_fp32_tier1_fused", init_nd)
        base_dr_agg, _ = eval_suite(pool, dr_c, "BS3_fp32_tier1_fused", init_nd)
        best_p = mu.copy()
        best_mj_score = float(base_mj_agg["mean_score"])
        best_dr_score = float(base_dr_agg["mean_score"])
        best_obj = 0.55 * best_mj_score + 0.45 * best_dr_score
        print(
            f"  [Ball-S1-DR] gen 00 | mj_tr={best_mj_score:6.2f} (surv={base_mj_agg['surv_pct']:.1f}%) "
            f"dr_tr={best_dr_score:6.2f} (surv={base_dr_agg['surv_pct']:.1f}%)",
            flush=True,
        )

        sigma = 0.08
        for gen in range(1, mj_gens + 1):
            cands = [best_p.copy()]
            for _ in range((mj_pop - 1) // 2):
                eps = rng.normal(0.0, sigma, dim) * step_scale
                cands.append(np.clip(mu + eps, -6.0, 6.0))
                cands.append(np.clip(mu - eps, -6.0, 6.0))
            while len(cands) < mj_pop:
                cands.append(np.clip(mu + rng.normal(0.0, sigma, dim) * step_scale, -6.0, 6.0))

            tasks = []
            for p in cands:
                nd = {"n_in": n_in, "n_hid": n_hid, "params": p.tolist()}
                for c in dr_c:
                    tasks.append((c, "BS3_fp32_tier1_fused", nd))
            rows = list(pool.map(_eval_worker, tasks))
            scored = []
            for ci, p in enumerate(cands):
                sub = rows[ci * nc:(ci + 1) * nc]
                agg_mj = aggregate_metrics(sub[:n_base])
                agg_dr = aggregate_metrics(sub)
                mj_s = float(agg_mj["mean_score"])
                dr_s = float(agg_dr["mean_score"])
                reg_pen = 1.5 * max(0.0, base_mj_agg["mean_score"] - 3.5 - mj_s)
                obj = 0.50 * mj_s + 0.50 * dr_s + 0.08 * float(agg_dr["min_score"]) - reg_pen
                scored.append((obj, p, mj_s, dr_s))
            scored.sort(key=lambda x: x[0], reverse=True)
            elites = scored[:max(4, mj_pop // 3)]
            ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
            ws /= ws.sum()
            mu = 0.65 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.35 * mu
            if elites[0][0] > best_obj:
                best_obj = elites[0][0]
                best_p = elites[0][1].copy()
                best_mj_score = elites[0][2]
                best_dr_score = elites[0][3]
            sigma = max(0.025, sigma * 0.90)
            if gen % 2 == 0 or gen == mj_gens:
                print(
                    f"  [Ball-S1-DR] gen {gen:02d} | mj_tr={best_mj_score:6.2f} dr_tr={best_dr_score:6.2f} "
                    f"obj={best_obj:6.2f} sigma={sigma:.3f}",
                    flush=True,
                )

        # Stage 2: Dual-Engine MuJoCo + Gazebo ES Polish (strictly training seeds 100, 101!)
        print(
            f"\n=== Target B: Ball Steer Stage 2 Dual-Engine MuJoCo + Gazebo ES Polish "
            f"(gz_seeds={BALL_TRAIN_SEEDS}, gens={gz_gens}, pop={gz_pop}) ===",
            flush=True,
        )
        s1_nd = {"n_in": n_in, "n_hid": n_hid, "params": [round(float(x), 6) for x in best_p.tolist()], "param_count": dim, "fp32_bytes": dim * 4}
        gz_init = eval_gazebo_ball(
            init_nd, BALL_TRAIN_SEEDS, motor_mode="duty", gyro_zero=True,
            work_dir=work_dir / "ball_s2_init", image=image, tag_prefix="bi", max_workers=6,
        )
        gz_s1 = eval_gazebo_ball(
            s1_nd, BALL_TRAIN_SEEDS, motor_mode="duty", gyro_zero=True,
            work_dir=work_dir / "ball_s2_s1", image=image, tag_prefix="bs1", max_workers=6,
        )
        print(
            f"  [Ball-S2-Dual] init: mj_tr={base_mj_agg['mean_score']:.2f} gz_tr={gz_init['overall_score']:.2f} "
            f"(600mm={gz_init['sizes']['600mm']['mean_surv_pct']:.1f}%, 250mm={gz_init['sizes']['250mm']['mean_surv_pct']:.1f}%)",
            flush=True,
        )
        print(
            f"  [Ball-S2-Dual] S1DR: mj_tr={best_mj_score:.2f} gz_tr={gz_s1['overall_score']:.2f} "
            f"(600mm={gz_s1['sizes']['600mm']['mean_surv_pct']:.1f}%, 250mm={gz_s1['sizes']['250mm']['mean_surv_pct']:.1f}%)",
            flush=True,
        )

        mj_floor = float(base_mj_agg["mean_score"]) - 3.5

        def _ball_dual_obj(mj_s: float, gz_res: dict) -> float:
            gz_s = float(gz_res["overall_score"])
            reg_pen = 1.5 * max(0.0, mj_floor - mj_s)
            return float(0.40 * mj_s + 0.60 * gz_s - reg_pen)

        dual_init = _ball_dual_obj(float(base_mj_agg["mean_score"]), gz_init)
        dual_s1 = _ball_dual_obj(float(best_mj_score), gz_s1)
        print(
            f"  [Ball-S2-Dual] dual_obj init={dual_init:.2f} vs S1DR={dual_s1:.2f}",
            flush=True,
        )
        if dual_s1 >= dual_init:
            cur_best_p = best_p.copy()
            cur_best_obj = dual_s1
            cur_best_mj = best_mj_score
            cur_best_gz = float(gz_s1["overall_score"])
        else:
            cur_best_p = np.asarray(init_nd["params"], dtype=np.float64)
            cur_best_obj = dual_init
            cur_best_mj = float(base_mj_agg["mean_score"])
            cur_best_gz = float(gz_init["overall_score"])

        mu2 = cur_best_p.copy()
        sigma2 = 0.095
        for gen in range(1, gz_gens + 1):
            # Pre-screen 16 MuJoCo candidates on train+DR -> top `gz_pop` go to live Gazebo!
            pre_cands = []
            for _ in range(8):
                eps = rng.normal(0.0, sigma2, dim) * step_scale
                pre_cands.append(np.clip(mu2 + eps, -6.0, 6.0))
                pre_cands.append(np.clip(mu2 - eps, -6.0, 6.0))
            pre_tasks = []
            for p in pre_cands:
                nd = {"n_in": n_in, "n_hid": n_hid, "params": p.tolist()}
                for c in dr_c:
                    pre_tasks.append((c, "BS3_fp32_tier1_fused", nd))
            pre_rows = list(pool.map(_eval_worker, pre_tasks))
            pre_scored = []
            for ci, p in enumerate(pre_cands):
                sub = pre_rows[ci * nc:(ci + 1) * nc]
                mj_s = float(aggregate_metrics(sub[:n_base])["mean_score"])
                dr_s = float(aggregate_metrics(sub)["mean_score"])
                reg_p = 1.5 * max(0.0, mj_floor - mj_s)
                pre_scored.append((0.45 * mj_s + 0.55 * dr_s - reg_p, mj_s, p))
            pre_scored.sort(key=lambda x: x[0], reverse=True)
            shortlist = [(mj_s, p) for _, mj_s, p in pre_scored[:gz_pop]]

            gz_scored = []
            for ci, (mj_s, p) in enumerate(shortlist):
                cand_nd = {"n_in": n_in, "n_hid": n_hid, "params": [round(float(x), 6) for x in p.tolist()]}
                gz_res = eval_gazebo_ball(
                    cand_nd,
                    (BALL_TRAIN_SEEDS[0],) if gen < gz_gens else BALL_TRAIN_SEEDS,
                    motor_mode="duty",
                    gyro_zero=True,
                    work_dir=work_dir / f"ball_s2_g{gen}_c{ci}",
                    image=image,
                    tag_prefix=f"bg{gen}c{ci}",
                    max_workers=6,
                )
                gz_s = float(gz_res["overall_score"])
                obj = _ball_dual_obj(mj_s, gz_res)
                gz_scored.append((obj, p, mj_s, gz_s, gz_res))

            gz_scored.sort(key=lambda x: x[0], reverse=True)
            elites = gz_scored[:max(2, len(gz_scored) // 2)]
            ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
            ws /= ws.sum()
            mu2 = 0.60 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.40 * mu2
            if elites[0][0] > cur_best_obj:
                cur_best_obj = elites[0][0]
                cur_best_p = elites[0][1].copy()
                cur_best_mj = elites[0][2]
                cur_best_gz = elites[0][3]
            sigma2 = max(0.025, sigma2 * 0.88)
            top_r = elites[0][4]
            print(
                f"  [Ball-S2-Dual] gen {gen:02d} | best_obj={cur_best_obj:6.2f} mj_tr={cur_best_mj:6.2f} "
                f"gz_tr={cur_best_gz:6.2f} (top 600mm={top_r['sizes']['600mm']['mean_surv_pct']:.1f}%, "
                f"250mm={top_r['sizes']['250mm']['mean_surv_pct']:.1f}%)",
                flush=True,
            )

    cand_nd = {
        "n_in": n_in,
        "n_hid": n_hid,
        "params": [round(float(x), 6) for x in cur_best_p.tolist()],
        "param_count": dim,
        "fp32_bytes": dim * 4,
    }
    return {
        "ball_candidate": cand_nd,
        "stage1_policy": s1_nd,
        "train_summary": {
            "init_mj_tr": round(float(base_mj_agg["mean_score"]), 2),
            "init_gz_tr": gz_init["overall_score"],
            "s1_dr_mj_tr": round(float(best_mj_score), 2),
            "s1_dr_gz_tr": gz_s1["overall_score"],
            "final_mj_tr": round(float(cur_best_mj), 2),
            "final_gz_tr": round(float(cur_best_gz), 2),
        },
    }


def _load_or_init(path: Path) -> dict:
    if path.exists():
        return json.loads(path.read_text(encoding="utf-8"))
    return {}


def _save_json(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2), encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser(description="Dual-Engine MuJoCo + Gazebo Control Co-Training")
    ap.add_argument(
        "--stage",
        choices=("baselines", "train-wheelie", "train-ball", "all"),
        default="all",
    )
    ap.add_argument("--image", default=DEFAULT_IMAGE)
    ap.add_argument("--work-dir", type=Path, default=Path("/tmp/openmbot_cotrain_ctrl"))
    ap.add_argument("--out", type=Path, default=DEFAULT_SCRATCH_OUT)
    ap.add_argument("--workers", type=int, default=min(12, multiprocessing.cpu_count()))
    ap.add_argument("--wh-mj-gens", type=int, default=14)
    ap.add_argument("--wh-gz-gens", type=int, default=5)
    ap.add_argument("--wh-gz-pop", type=int, default=5)
    ap.add_argument("--ball-mj-gens", type=int, default=10)
    ap.add_argument("--ball-gz-gens", type=int, default=5)
    ap.add_argument("--ball-gz-pop", type=int, default=5)
    args = ap.parse_args()

    t0 = time.monotonic()
    args.work_dir.mkdir(parents=True, exist_ok=True)
    report = _load_or_init(args.out)
    report.setdefault("meta", {})
    report["meta"].update({
        "image": args.image,
        "wheelie_train_seeds": list(WHEELIE_TRAIN_SEEDS),
        "wheelie_heldout_seeds": list(WHEELIE_HELDOUT_SEEDS),
        "ball_train_seeds": list(BALL_TRAIN_SEEDS),
        "ball_heldout_seeds": list(BALL_HELDOUT_SEEDS),
    })

    stock_base, bal_base = current_wheelie_nets()
    ball_base = current_ball_steer_net()

    if args.stage in ("baselines", "all"):
        print("=== STAGE: Recording BEFORE Baselines (MuJoCo + Gazebo Held-Out) ===", flush=True)
        wh_mj_before = eval_mujoco_wheelie_heldout(stock_base, bal_base, workers=args.workers)
        wh_gz_train_before = eval_gazebo_wheelie(
            stock_base, WHEELIE_TRAIN_SEEDS, ("pid", "duty"),
            args.work_dir / "base_wh_gz_tr", image=args.image, tag_prefix="bwt",
        )
        wh_gz_ho_before = eval_gazebo_wheelie(
            stock_base, WHEELIE_HELDOUT_SEEDS, ("pid", "duty"),
            args.work_dir / "base_wh_gz_ho", image=args.image, tag_prefix="bwh",
        )
        ball_mj_before = eval_mujoco_ball_heldout(ball_base, workers=args.workers)
        ball_m0 = eval_gazebo_ball(
            ball_base, BALL_HELDOUT_SEEDS, motor_mode="pid", gyro_zero=False,
            work_dir=args.work_dir / "base_ball_m0", image=args.image, tag_prefix="bm0",
        )
        ball_m1 = eval_gazebo_ball(
            ball_base, BALL_HELDOUT_SEEDS, motor_mode="duty", gyro_zero=True,
            work_dir=args.work_dir / "base_ball_m1", image=args.image, tag_prefix="bm1",
        )
        report["wheelie_before"] = {
            "policy_stock": stock_base,
            "policy_ballasted": bal_base,
            "mujoco_held_out": wh_mj_before,
            "gazebo_train": wh_gz_train_before,
            "gazebo_held_out": wh_gz_ho_before,
        }
        report["ball_before"] = {
            "policy": ball_base,
            "mujoco_held_out": ball_mj_before,
            "M0_baseline_pid": ball_m0,
            "M1_raw_duty_gyro_zero": ball_m1,
        }
        _save_json(args.out, report)
        print(f"Saved BEFORE baselines to {args.out} ({time.monotonic() - t0:.1f}s)", flush=True)

    if args.stage in ("train-wheelie", "all"):
        wh_train = cotrain_wheelie(
            args.work_dir / "train_wheelie",
            image=args.image,
            workers=args.workers,
            mj_gens=args.wh_mj_gens,
            gz_gens=args.wh_gz_gens,
            gz_pop=args.wh_gz_pop,
        )
        cand_s = wh_train["stock_candidate"]
        bal_p = wh_train["ballasted_policy"]
        wh_mj_after = eval_mujoco_wheelie_heldout(cand_s, bal_p, workers=args.workers)
        wh_gz_ho_after = eval_gazebo_wheelie(
            cand_s, WHEELIE_HELDOUT_SEEDS, ("pid", "duty"),
            args.work_dir / "after_wh_gz_ho", image=args.image, tag_prefix="awh",
        )
        report["wheelie_after"] = {
            "training": wh_train,
            "mujoco_held_out": wh_mj_after,
            "gazebo_held_out": wh_gz_ho_after,
        }
        _save_json(args.out, report)
        print(f"Saved Wheelie AFTER results to {args.out} ({time.monotonic() - t0:.1f}s)", flush=True)

    if args.stage in ("train-ball", "all"):
        ball_train = cotrain_ball_steer(
            args.work_dir / "train_ball",
            image=args.image,
            workers=args.workers,
            mj_gens=args.ball_mj_gens,
            gz_gens=args.ball_gz_gens,
            gz_pop=args.ball_gz_pop,
        )
        cand_b = ball_train["ball_candidate"]
        ball_mj_after = eval_mujoco_ball_heldout(cand_b, workers=args.workers)
        ball_m2_duty = eval_gazebo_ball(
            cand_b, BALL_HELDOUT_SEEDS, motor_mode="duty", gyro_zero=True,
            work_dir=args.work_dir / "after_ball_m2_duty", image=args.image, tag_prefix="bm2d",
        )
        ball_m2_pid = eval_gazebo_ball(
            cand_b, BALL_HELDOUT_SEEDS, motor_mode="pid", gyro_zero=False,
            work_dir=args.work_dir / "after_ball_m2_pid", image=args.image, tag_prefix="bm2p",
        )
        report["ball_after"] = {
            "training": ball_train,
            "mujoco_held_out": ball_mj_after,
            "M2_sim2sim_cotrained_duty": ball_m2_duty,
            "M2_sim2sim_cotrained_pid": ball_m2_pid,
        }
        _save_json(args.out, report)
        print(f"Saved Ball Steer AFTER results to {args.out} ({time.monotonic() - t0:.1f}s)", flush=True)

    report["meta"]["total_elapsed_s"] = round(time.monotonic() - t0, 1)
    _save_json(args.out, report)
    print(f"\nDone! Full report written to {args.out}", flush=True)


if __name__ == "__main__":
    main()
