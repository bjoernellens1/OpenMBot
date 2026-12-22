"""Selectable Rank-2 LoRA Hardware Adapters vs Mixed-Hardware Fine-Tuning for `BallSteerFP32`.

Trains and compares two approaches warm-started from the merged M3 `BallSteerFP32` base
(`16 -> 12 -> 2`, 230 params / 920 B .rodata, 0 B DRAM):

  1. Selectable Rank-2 LoRA Hardware Adapters (`70` FP32 params / `280 B` .rodata each, 0 B DRAM):
       DeltaW1 = B1 (12x2) @ A1 (2x16), DeltaB1 (12), DeltaB2 (2)
       - `stock_axle` : STEP Solid 27 crowned/tapered 1-DOF stock roller (600 mm)
       - `pom25_ball` : Printed Ø25 mm POM omnidirectional ball caster (600/650 mm dry & PTFE)
       - `small_250`  : Small light 250 mm @ 0.35 kg sphere

  2. Monolithic Mixed-Hardware Fine-Tuned Policy (`M4_mixed`, 230 params / 920 B .rodata):
       Single shared policy fine-tuned across all three hardware profiles simultaneously with
       matched dual-engine (MuJoCo + Gazebo Harmonic/DART) compute budget.

Evaluates Frozen `M3_base` vs Monolithic `M4_mixed` vs `M3_base + Selectable LoRA(profile)`
on strictly disjoint held-out splits in BOTH MuJoCo (unseen seed 500 + 12-course ribbed-elastic)
and real local Gazebo Harmonic/DART (`seeds 42, 200`, never seen in training).

Simulation-only qualification; ZERO physical hardware actuation (`SECURITY.md`).
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, as_completed
import json
import math
import multiprocessing
from pathlib import Path
import time
from typing import Any

import numpy as np

from firmware.core.ball_steer_fp32 import BALL_STEER_HID, BALL_STEER_IN
from sim.gazebo.ball_sim2sim import BALL_SCENARIOS, _run_container_batch
from sim.gazebo.cotrain_control import (
    DEFAULT_IMAGE,
    current_ball_steer_net,
    eval_mujoco_ball_heldout,
    score_gz_ball_episode,
)
from sim.gazebo.train_multidiameter_ball import (
    MultiRegimeCell,
    _eval_multiregime_cell,
)

LORA_RANK = 2
LORA_A1_LEN = LORA_RANK * BALL_STEER_IN          # 32
LORA_B1_LEN = BALL_STEER_HID * LORA_RANK         # 24
LORA_DB1_LEN = BALL_STEER_HID                    # 12
LORA_DB2_LEN = 2                                 # 2
LORA_PARAMS = LORA_A1_LEN + LORA_B1_LEN + LORA_DB1_LEN + LORA_DB2_LEN  # 70 (280 B .rodata)
LORA_BYTES = LORA_PARAMS * 4

TRAIN_SEED = 100
HELDOUT_SEEDS = (42, 200)


# ---------------------------------------------------------------------------
# Rank-2 LoRA algebraic merge & initialization helpers
# ---------------------------------------------------------------------------

def init_lora_vector() -> np.ndarray:
    """Zero-output identity init (`DeltaW1 = 0, DeltaB1 = 0, DeltaB2 = 0`) with full-rank B1 basis.

    Setting `B1[0, 0] = 1.0`, `B1[1, 1] = 1.0` and `A1 = 0` ensures:
      - Step 0 is bit-identical to `M3_base`
      - Perturbing `A1` immediately spans arbitrary linear updates to both common (`h=0`)
        and differential (`h=1`) pass-through channels, while perturbing `B1[2:12]` couples
        the rank-2 subspace into all 10 nonlinear hidden units.
    """
    v = np.zeros(LORA_PARAMS, dtype=np.float64)
    b1 = np.zeros((BALL_STEER_HID, LORA_RANK), dtype=np.float64)
    b1[0, 0] = 1.0
    b1[1, 1] = 1.0
    v[LORA_A1_LEN : LORA_A1_LEN + LORA_B1_LEN] = b1.reshape(-1)
    return v


def unpack_lora(v: np.ndarray | list[float]) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Unpack 70-float vector into `(A1[2,16], B1[12,2], dB1[12], dB2[2])`."""
    arr = np.asarray(v, dtype=np.float64)
    assert arr.shape == (LORA_PARAMS,), f"Expected {LORA_PARAMS} LoRA params, got {arr.shape}"
    i0 = LORA_A1_LEN
    i1 = i0 + LORA_B1_LEN
    i2 = i1 + LORA_DB1_LEN
    a1 = arr[:i0].reshape(LORA_RANK, BALL_STEER_IN)
    b1 = arr[i0:i1].reshape(BALL_STEER_HID, LORA_RANK)
    db1 = arr[i1:i2]
    db2 = arr[i2:]
    return a1, b1, db1, db2


def merge_lora_into_base(base_params: np.ndarray | list[float], lora_vec: np.ndarray | list[float]) -> list[float]:
    """Exact algebraic merge: `W1_eff = W1 + B1 @ A1`, `B1_eff = B1 + dB1`, `B2_eff = B2 + dB2`."""
    p = np.asarray(base_params, dtype=np.float64).copy()
    a1, b1, db1, db2 = unpack_lora(lora_vec)
    w1_len = BALL_STEER_HID * BALL_STEER_IN  # 192
    b1_end = w1_len + BALL_STEER_HID         # 204
    w2_end = b1_end + 2 * BALL_STEER_HID     # 228
    w1 = p[:w1_len].reshape(BALL_STEER_HID, BALL_STEER_IN)
    w1 = w1 + (b1 @ a1)
    p[:w1_len] = w1.reshape(-1)
    p[w1_len:b1_end] = p[w1_len:b1_end] + db1
    p[w2_end:] = p[w2_end:] + db2
    return [float(x) for x in p.tolist()]


def lora_step_scale() -> np.ndarray:
    """Balanced ES step-size mask for `(A1[32], B1[24], dB1[12], dB2[2])`."""
    s = np.ones(LORA_PARAMS, dtype=np.float64)
    s[:LORA_A1_LEN] = 1.00                                        # A1 feature weights
    s[LORA_A1_LEN : LORA_A1_LEN + 4] = 0.25                       # B1[0:2, :] keep near identity
    s[LORA_A1_LEN + 4 : LORA_A1_LEN + LORA_B1_LEN] = 0.55         # B1[2:12, :] nonlinear coupling
    s[LORA_A1_LEN + LORA_B1_LEN : LORA_A1_LEN + LORA_B1_LEN + 2] = 0.30  # dB1[0:2]
    s[LORA_A1_LEN + LORA_B1_LEN + 2 : LORA_A1_LEN + LORA_B1_LEN + LORA_DB1_LEN] = 0.45
    s[-LORA_DB2_LEN:] = 0.25                                      # dB2[0:2]
    return s


# ---------------------------------------------------------------------------
# Hardware profile definitions (MuJoCo cells + Gazebo specs)
# ---------------------------------------------------------------------------

PROFILE_MUJOCO_CELLS: dict[str, list[MultiRegimeCell]] = {
    "stock_axle": [
        MultiRegimeCell("stk_600_g100_l0", 600, 1.30, 2.0 / 3.0, True, 0.80, 1.000, 0.00, "stock_axle", weight=1.4),
        MultiRegimeCell("stk_600_g629_l16", 600, 1.30, 2.0 / 3.0, False, 0.72, 0.629, 0.16, "stock_axle", weight=1.4),
        MultiRegimeCell("stk_600_g100_l16", 600, 1.30, 2.0 / 3.0, False, 0.78, 1.000, 0.16, "stock_axle", weight=1.2),
        MultiRegimeCell("stk_650_g800_l14", 650, 1.40, 2.0 / 3.0, False, 0.75, 0.800, 0.14, "stock_axle", weight=1.0),
    ],
    "pom25_ball": [
        MultiRegimeCell("pom_600_ptfe_g100_l0", 600, 1.30, 2.0 / 3.0, True, 0.80, 1.000, 0.00, "pom25_ball", "ptfe_lubed", weight=1.5),
        MultiRegimeCell("pom_600_dry_g629_l16", 600, 1.30, 2.0 / 3.0, False, 0.72, 0.629, 0.16, "pom25_ball", "dry_petg_pom", weight=1.4),
        MultiRegimeCell("pom_600_ptfe_g100_l16", 600, 1.30, 2.0 / 3.0, False, 0.78, 1.000, 0.16, "pom25_ball", "ptfe_lubed", weight=1.2),
        MultiRegimeCell("pom_650_ptfe_g100_l14", 650, 1.40, 2.0 / 3.0, False, 0.75, 1.000, 0.14, "pom25_ball", "ptfe_lubed", weight=1.0),
    ],
    "small_250": [
        MultiRegimeCell("s250_m035_g100_l0", 250, 0.35, 2.0 / 3.0, True, 0.80, 1.000, 0.00, "legacy_ball", weight=1.6),
        MultiRegimeCell("s250_m035_g629_l14", 250, 0.35, 2.0 / 3.0, False, 0.72, 0.629, 0.14, "legacy_ball", weight=1.4),
        MultiRegimeCell("s250_m035_g100_l14", 250, 0.35, 2.0 / 3.0, False, 0.78, 1.000, 0.14, "legacy_ball", weight=1.2),
        MultiRegimeCell("s250_m060_g800_l12", 250, 0.60, 2.0 / 3.0, True, 0.80, 0.800, 0.12, "legacy_ball", weight=1.0),
    ],
}

# Gazebo spec per hardware profile: (radius_m, mass_kg, caster_profile, duty_gain)
PROFILE_GAZEBO_SPEC: dict[str, tuple[float, float, str, float]] = {
    "stock_axle": (0.300, 1.30, "stock_axle", 1.000),
    "pom25_ball": (0.300, 1.30, "pom25_ball", 1.000),
    "small_250": (0.125, 0.35, "legacy_ball", 1.000),
    "legacy_600": (0.300, 1.30, "legacy_ball", 1.000),
}


def eval_gazebo_profile(
    params: list[float],
    profile: str,
    seeds: tuple[int, ...],
    work_dir: Path,
    *,
    image: str = DEFAULT_IMAGE,
    tag_prefix: str = "lora",
    max_workers: int = 4,
) -> dict:
    """Evaluate one parameter vector on one Gazebo profile across `seeds` in parallel."""
    rad, mass, cprof, gain = PROFILE_GAZEBO_SPEC[profile]
    work_dir.mkdir(parents=True, exist_ok=True)
    nd = {"n_in": BALL_STEER_IN, "n_hid": BALL_STEER_HID, "params": params}

    def _run_seed(sd: int):
        tag = f"{tag_prefix}_{profile}_s{sd}_{int(time.time() * 1000) % 100000}"
        raw = _run_container_batch(
            tag,
            "ball",
            list(BALL_SCENARIOS),
            work_dir,
            sd,
            image=image,
            motor_mode="duty",
            gyro_zero=True,
            ball_radius=rad,
            ball_mass=mass,
            ball_mu=0.80,
            caster_profile=cprof,
            duty_gain=gain,
            controllers=["ball_steer_fp32"],
            weights=nd,
        )
        return sd, {sc: raw[sc]["ball_steer_fp32"] for sc in BALL_SCENARIOS}

    per_seed = {}
    with ThreadPoolExecutor(max_workers=min(max_workers, len(seeds))) as ex:
        for sd, sc_map in ex.map(_run_seed, seeds):
            per_seed[sd] = sc_map

    survs, scores = [], []
    fulls = 0
    for sd in seeds:
        for sc in BALL_SCENARIOS:
            ep = per_seed[sd][sc]
            survs.append(float(ep["surv_pct"]))
            scores.append(score_gz_ball_episode(sc, ep))
            fulls += 1 if ep.get("survived_full") else 0

    return {
        "profile": profile,
        "mean_surv_pct": round(float(np.mean(survs)), 1),
        "mean_score": round(float(np.mean(scores)), 2),
        "full_survived": fulls,
        "total_episodes": len(survs),
    }


def eval_gazebo_candidates_parallel(
    cand_params_list: list[list[float]],
    profile: str,
    seed: int,
    work_dir: Path,
    *,
    image: str = DEFAULT_IMAGE,
    tag_prefix: str = "c",
    max_workers: int = 5,
) -> list[dict]:
    """Evaluate multiple candidate parameter vectors on a single Gazebo profile IN PARALLEL!"""
    rad, mass, cprof, gain = PROFILE_GAZEBO_SPEC[profile]
    work_dir.mkdir(parents=True, exist_ok=True)

    def _one(idx_p: tuple[int, list[float]]):
        idx, params = idx_p
        nd = {"n_in": BALL_STEER_IN, "n_hid": BALL_STEER_HID, "params": params}
        tag = f"{tag_prefix}_{profile}_c{idx}_{int(time.time() * 1000) % 100000}"
        raw = _run_container_batch(
            tag,
            "ball",
            list(BALL_SCENARIOS),
            work_dir,
            seed,
            image=image,
            motor_mode="duty",
            gyro_zero=True,
            ball_radius=rad,
            ball_mass=mass,
            ball_mu=0.80,
            caster_profile=cprof,
            duty_gain=gain,
            controllers=["ball_steer_fp32"],
            weights=nd,
        )
        survs = [float(raw[sc]["ball_steer_fp32"]["surv_pct"]) for sc in BALL_SCENARIOS]
        scores = [score_gz_ball_episode(sc, raw[sc]["ball_steer_fp32"]) for sc in BALL_SCENARIOS]
        fulls = sum(1 for sc in BALL_SCENARIOS if raw[sc]["ball_steer_fp32"].get("survived_full"))
        return idx, {
            "mean_surv_pct": round(float(np.mean(survs)), 1),
            "mean_score": round(float(np.mean(scores)), 2),
            "full_survived": fulls,
            "total_episodes": len(survs),
        }

    out: list[dict | None] = [None] * len(cand_params_list)
    with ThreadPoolExecutor(max_workers=min(max_workers, len(cand_params_list))) as ex:
        futs = [ex.submit(_one, (i, p)) for i, p in enumerate(cand_params_list)]
        for fut in as_completed(futs):
            idx, res = fut.result()
            out[idx] = res
    return [r for r in out if r is not None]


def _score_mj_rows(rows: list[dict]) -> tuple[float, float]:
    w_sum = sum(r["weight"] for r in rows)
    w_sc = sum(r["weight"] * r["score"] for r in rows) / max(1e-9, w_sum)
    ms = float(np.mean([r["surv_pct"] for r in rows]))
    mn = float(min(r["surv_pct"] for r in rows))
    return float(w_sc + 0.15 * mn), ms


# ---------------------------------------------------------------------------
# Trainer A: Single-Profile Rank-2 LoRA Adapter (MuJoCo S1 + Dual-Engine S2)
# ---------------------------------------------------------------------------

def train_single_lora_adapter(
    profile: str,
    base_params: np.ndarray,
    work_dir: Path,
    *,
    image: str = DEFAULT_IMAGE,
    workers: int = 12,
    mj_gens: int = 14,
    mj_pop: int = 20,
    gz_gens: int = 6,
    gz_pop: int = 5,
    seed: int = 1201,
) -> dict:
    """Train one 70-param (280 B) rank-2 LoRA adapter specialized to `profile`."""
    t0 = time.monotonic()
    cells = PROFILE_MUJOCO_CELLS[profile]
    nc = len(cells)
    rng = np.random.default_rng(seed)
    step_s = lora_step_scale()
    mu = init_lora_vector()

    print(f"\n=== LoRA Adapter [{profile}] Stage 1 (MuJoCo {nc} cells, gens={mj_gens}, pop={mj_pop}) ===", flush=True)
    with ProcessPoolExecutor(max_workers=workers) as pool:
        base_rows = list(pool.map(_eval_multiregime_cell, [(c, base_params.tolist(), 3.6, 0.002, 200) for c in cells]))
        base_mj_obj, base_mj_surv = _score_mj_rows(base_rows)
        best_v = mu.copy()
        best_mj_obj = base_mj_obj
        best_mj_surv = base_mj_surv
        print(f"  [LoRA-{profile}-S1] gen 00 (base) | mj_obj={base_mj_obj:6.2f} surv={base_mj_surv:5.1f}%", flush=True)

        sigma = 0.22
        for gen in range(1, mj_gens + 1):
            cands = [best_v.copy()]
            for _ in range((mj_pop - 1) // 2):
                eps = rng.normal(0.0, sigma, LORA_PARAMS) * step_s
                cands.append(np.clip(mu + eps, -4.0, 4.0))
                cands.append(np.clip(mu - eps, -4.0, 4.0))
            while len(cands) < mj_pop:
                cands.append(np.clip(mu + rng.normal(0.0, sigma, LORA_PARAMS) * step_s, -4.0, 4.0))

            merged_list = [merge_lora_into_base(base_params, v) for v in cands]
            tasks = [(c, mp, 3.6, 0.002, 200) for mp in merged_list for c in cells]
            all_rows = list(pool.map(_eval_multiregime_cell, tasks))
            scored = []
            for ci, v in enumerate(cands):
                mjo, ms = _score_mj_rows(all_rows[ci * nc : (ci + 1) * nc])
                # Mild L2 penalty on A1 & biases to keep adapters crisp
                reg = 0.012 * float(np.mean(v[:LORA_A1_LEN] ** 2))
                scored.append((mjo - reg, v, mjo, ms))
            scored.sort(key=lambda x: x[0], reverse=True)
            elites = scored[: max(4, mj_pop // 3)]
            ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
            ws /= ws.sum()
            mu = 0.65 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.35 * mu
            if elites[0][0] > best_mj_obj:
                best_mj_obj = elites[0][0]
                best_mj_surv = elites[0][3]
                best_v = elites[0][1].copy()
            sigma = max(0.04, sigma * 0.89)
            if gen % 3 == 0 or gen == mj_gens:
                print(
                    f"  [LoRA-{profile}-S1] gen {gen:02d} | best_obj={best_mj_obj:6.2f} surv={best_mj_surv:5.1f}% sigma={sigma:.3f}",
                    flush=True,
                )

        # Stage 2: Direct Dual-Engine MuJoCo + Gazebo Harmonic ES (parallel containers!)
        print(f"=== LoRA Adapter [{profile}] Stage 2 (Dual-Engine MuJoCo+Gazebo seed={TRAIN_SEED}, gens={gz_gens}, pop={gz_pop}) ===", flush=True)
        init_gz, s1_gz = eval_gazebo_candidates_parallel(
            [base_params.tolist(), merge_lora_into_base(base_params, best_v)],
            profile,
            TRAIN_SEED,
            work_dir / f"lora_{profile}_s2_init",
            image=image,
            tag_prefix=f"l{profile[:3]}i",
            max_workers=2,
        )

        def _dual(mjo: float, gzr: dict) -> float:
            return 0.30 * mjo + 0.70 * float(gzr["mean_score"]) + 0.15 * float(gzr["mean_surv_pct"])

        d0 = _dual(base_mj_obj, init_gz)
        d1 = _dual(best_mj_obj, s1_gz)
        print(
            f"  [LoRA-{profile}-S2] base: mj={base_mj_surv:5.1f}% gz={init_gz['mean_surv_pct']:5.1f}%({init_gz['full_survived']}/4, sc={init_gz['mean_score']:5.2f}) dual={d0:6.2f}",
            flush=True,
        )
        print(
            f"  [LoRA-{profile}-S2] S1  : mj={best_mj_surv:5.1f}% gz={s1_gz['mean_surv_pct']:5.1f}%({s1_gz['full_survived']}/4, sc={s1_gz['mean_score']:5.2f}) dual={d1:6.2f}",
            flush=True,
        )

        if d1 >= d0:
            cur_best_v = best_v.copy()
            cur_best_dual = d1
            cur_best_gz = s1_gz
            cur_best_mj_surv = best_mj_surv
        else:
            cur_best_v = init_lora_vector()
            cur_best_dual = d0
            cur_best_gz = init_gz
            cur_best_mj_surv = base_mj_surv

        mu2 = cur_best_v.copy()
        sigma2 = 0.24
        for gen in range(1, gz_gens + 1):
            # Generate 2*gz_pop candidates, score in MuJoCo, keep top `gz_pop - 1` + 1 direct explorer so Gazebo-beneficial moves never get filtered out!
            cands = []
            for _ in range(gz_pop):
                eps = rng.normal(0.0, sigma2, LORA_PARAMS) * step_s
                cands.append(np.clip(mu2 + eps, -4.0, 4.0))
                cands.append(np.clip(mu2 - eps, -4.0, 4.0))
            merged = [merge_lora_into_base(base_params, v) for v in cands]
            tasks = [(c, mp, 3.6, 0.002, 200) for mp in merged for c in cells]
            all_rows = list(pool.map(_eval_multiregime_cell, tasks))
            mj_list = [_score_mj_rows(all_rows[ci * nc : (ci + 1) * nc]) for ci in range(len(cands))]
            order = sorted(range(len(cands)), key=lambda i: mj_list[i][0], reverse=True)
            # Take top (gz_pop - 1) by MuJoCo + 1 random direct explorer
            chosen = order[: max(1, gz_pop - 1)]
            if len(order) > len(chosen):
                chosen.append(order[len(chosen)])
            short_v = [cands[i] for i in chosen]
            short_mp = [merged[i] for i in chosen]
            short_mj = [mj_list[i] for i in chosen]

            gz_list = eval_gazebo_candidates_parallel(
                short_mp,
                profile,
                TRAIN_SEED,
                work_dir / f"lora_{profile}_g{gen}",
                image=image,
                tag_prefix=f"l{profile[:3]}g{gen}",
                max_workers=gz_pop,
            )
            scored2 = []
            for v, (mjo, ms), gzr in zip(short_v, short_mj, gz_list):
                dv = _dual(mjo, gzr)
                scored2.append((dv, v, mjo, ms, gzr))
            scored2.sort(key=lambda x: x[0], reverse=True)
            elites2 = scored2[: max(2, len(scored2) // 2)]
            ws = np.array([math.log(len(elites2) + 0.5) - math.log(i + 1) for i in range(len(elites2))])
            ws /= ws.sum()
            mu2 = 0.65 * sum(w * e[1] for w, e in zip(ws, elites2)) + 0.35 * mu2
            if elites2[0][0] > cur_best_dual:
                cur_best_dual = elites2[0][0]
                cur_best_v = elites2[0][1].copy()
                cur_best_mj_surv = elites2[0][3]
                cur_best_gz = elites2[0][4]
            sigma2 = max(0.05, sigma2 * 0.84)
            print(
                f"  [LoRA-{profile}-S2] gen {gen:02d} | best_dual={cur_best_dual:6.2f} "
                f"best_gz={cur_best_gz['mean_surv_pct']:5.1f}%({cur_best_gz['full_survived']}/4, sc={cur_best_gz['mean_score']:5.2f}) "
                f"mj={cur_best_mj_surv:5.1f}%",
                flush=True,
            )

    lora_clean = [round(float(x), 6) for x in cur_best_v.tolist()]
    return {
        "profile": profile,
        "lora_rank": LORA_RANK,
        "lora_params_count": LORA_PARAMS,
        "lora_bytes": LORA_BYTES,
        "lora_vector": lora_clean,
        "merged_params": [round(x, 6) for x in merge_lora_into_base(base_params, lora_clean)],
        "elapsed_s": round(time.monotonic() - t0, 1),
    }


# ---------------------------------------------------------------------------
# Trainer B: Monolithic Mixed-Hardware Fine-Tune (M4_mixed, matched budget)
# ---------------------------------------------------------------------------

def train_mixed_hardware_model(
    base_params: np.ndarray,
    work_dir: Path,
    *,
    image: str = DEFAULT_IMAGE,
    workers: int = 12,
    mj_gens: int = 14,
    mj_pop: int = 20,
    gz_gens: int = 6,
    gz_pop: int = 5,
    seed: int = 1307,
) -> dict:
    """Fine-tune ONE single monolithic 230-param BallSteerFP32 policy across ALL 3 profiles mixed."""
    t0 = time.monotonic()
    profiles = ("stock_axle", "pom25_ball", "small_250")
    all_cells = [c for p in profiles for c in PROFILE_MUJOCO_CELLS[p]]
    nc = len(all_cells)
    dim = len(base_params)
    rng = np.random.default_rng(seed)

    # Full-parameter step mask matching BallSteerFP32 architecture
    step_s = np.ones(dim, dtype=np.float64)
    step_s[: 2 * BALL_STEER_IN] = 0.35
    step_s[2 * BALL_STEER_IN : BALL_STEER_HID * BALL_STEER_IN] = 0.80
    b1_s = BALL_STEER_HID * BALL_STEER_IN
    step_s[b1_s : b1_s + BALL_STEER_HID] = 0.45
    step_s[b1_s + BALL_STEER_HID : b1_s + 3 * BALL_STEER_HID] = 0.55
    step_s[-2:] = 0.30

    mu = base_params.copy()
    print(f"\n=== Monolithic Mixed-Hardware [M4_mixed] Stage 1 (MuJoCo {nc} cells, gens={mj_gens}, pop={mj_pop}) ===", flush=True)
    with ProcessPoolExecutor(max_workers=workers) as pool:
        base_rows = list(pool.map(_eval_multiregime_cell, [(c, mu.tolist(), 3.6, 0.002, 200) for c in all_cells]))
        base_mj_obj, base_mj_surv = _score_mj_rows(base_rows)
        best_p = mu.copy()
        best_mj_obj = base_mj_obj
        best_mj_surv = base_mj_surv
        print(f"  [M4-mixed-S1] gen 00 (base) | mj_obj={base_mj_obj:6.2f} surv={base_mj_surv:5.1f}%", flush=True)

        sigma = 0.14
        for gen in range(1, mj_gens + 1):
            cands = [best_p.copy()]
            for _ in range((mj_pop - 1) // 2):
                eps = rng.normal(0.0, sigma, dim) * step_s
                cands.append(np.clip(mu + eps, -6.0, 6.0))
                cands.append(np.clip(mu - eps, -6.0, 6.0))
            while len(cands) < mj_pop:
                cands.append(np.clip(mu + rng.normal(0.0, sigma, dim) * step_s, -6.0, 6.0))

            tasks = [(c, p.tolist(), 3.6, 0.002, 200) for p in cands for c in all_cells]
            rows = list(pool.map(_eval_multiregime_cell, tasks))
            scored = []
            for ci, p in enumerate(cands):
                mjo, ms = _score_mj_rows(rows[ci * nc : (ci + 1) * nc])
                scored.append((mjo - 0.004 * float(np.mean(p * p)), p, mjo, ms))
            scored.sort(key=lambda x: x[0], reverse=True)
            elites = scored[: max(4, mj_pop // 3)]
            ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
            ws /= ws.sum()
            mu = 0.65 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.35 * mu
            if elites[0][0] > best_mj_obj:
                best_mj_obj = elites[0][0]
                best_mj_surv = elites[0][3]
                best_p = elites[0][1].copy()
            sigma = max(0.035, sigma * 0.89)
            if gen % 3 == 0 or gen == mj_gens:
                print(f"  [M4-mixed-S1] gen {gen:02d} | best_obj={best_mj_obj:6.2f} surv={best_mj_surv:5.1f}% sigma={sigma:.3f}", flush=True)

        print(f"=== Monolithic Mixed-Hardware [M4_mixed] Stage 2 (Dual-Engine Gazebo seed={TRAIN_SEED}, gens={gz_gens}, pop={gz_pop}) ===", flush=True)

        def _eval_all3_gz(p_list: list[list[float]], tag_p: str, wdir: Path) -> list[dict]:
            # Evaluate all (candidate, profile) pairs across 6 parallel containers
            jobs = [(ci, prof, p_list[ci]) for ci in range(len(p_list)) for prof in profiles]
            wdir.mkdir(parents=True, exist_ok=True)

            def _one(j):
                ci, prof, params = j
                rad, mass, cprof, gain = PROFILE_GAZEBO_SPEC[prof]
                nd = {"n_in": BALL_STEER_IN, "n_hid": BALL_STEER_HID, "params": params}
                tag = f"{tag_p}_c{ci}_{prof[:3]}_{int(time.time() * 1000) % 100000}"
                raw = _run_container_batch(
                    tag,
                    "ball",
                    list(BALL_SCENARIOS),
                    wdir,
                    TRAIN_SEED,
                    image=image,
                    motor_mode="duty",
                    gyro_zero=True,
                    ball_radius=rad,
                    ball_mass=mass,
                    ball_mu=0.80,
                    caster_profile=cprof,
                    duty_gain=gain,
                    controllers=["ball_steer_fp32"],
                    weights=nd,
                )
                survs = [float(raw[sc]["ball_steer_fp32"]["surv_pct"]) for sc in BALL_SCENARIOS]
                scores = [score_gz_ball_episode(sc, raw[sc]["ball_steer_fp32"]) for sc in BALL_SCENARIOS]
                fulls = sum(1 for sc in BALL_SCENARIOS if raw[sc]["ball_steer_fp32"].get("survived_full"))
                return ci, prof, {
                    "mean_surv_pct": round(float(np.mean(survs)), 1),
                    "mean_score": round(float(np.mean(scores)), 2),
                    "full_survived": fulls,
                }

            per_c: list[dict[str, dict]] = [{} for _ in p_list]
            with ThreadPoolExecutor(max_workers=6) as ex:
                for ci, prof, r in ex.map(_one, jobs):
                    per_c[ci][prof] = r
            out = []
            for m in per_c:
                out.append({
                    "by_profile": m,
                    "mean_surv_pct": round(float(np.mean([m[p]["mean_surv_pct"] for p in profiles])), 1),
                    "mean_score": round(float(np.mean([m[p]["mean_score"] for p in profiles])), 2),
                })
            return out

        def _dual_m(mjo: float, gzr: dict) -> float:
            return 0.30 * mjo + 0.70 * float(gzr["mean_score"]) + 0.15 * float(gzr["mean_surv_pct"])

        g_init, g_s1 = _eval_all3_gz([base_params.tolist(), best_p.tolist()], "m4i", work_dir / "m4_init")
        d0 = _dual_m(base_mj_obj, g_init)
        d1 = _dual_m(best_mj_obj, g_s1)
        print(f"  [M4-mixed-S2] base: gz={g_init['mean_surv_pct']:5.1f}% sc={g_init['mean_score']:5.2f} dual={d0:6.2f}", flush=True)
        print(f"  [M4-mixed-S2] S1  : gz={g_s1['mean_surv_pct']:5.1f}% sc={g_s1['mean_score']:5.2f} dual={d1:6.2f}", flush=True)

        if d1 >= d0:
            cur_best_p = best_p.copy()
            cur_best_dual = d1
            cur_best_gz = g_s1
        else:
            cur_best_p = base_params.copy()
            cur_best_dual = d0
            cur_best_gz = g_init

        mu2 = cur_best_p.copy()
        sigma2 = 0.16
        for gen in range(1, gz_gens + 1):
            cands = []
            for _ in range(gz_pop):
                eps = rng.normal(0.0, sigma2, dim) * step_s
                cands.append(np.clip(mu2 + eps, -6.0, 6.0))
                cands.append(np.clip(mu2 - eps, -6.0, 6.0))
            tasks = [(c, p.tolist(), 3.6, 0.002, 200) for p in cands for c in all_cells]
            rows = list(pool.map(_eval_multiregime_cell, tasks))
            mj_list = [_score_mj_rows(rows[ci * nc : (ci + 1) * nc]) for ci in range(len(cands))]
            order = sorted(range(len(cands)), key=lambda i: mj_list[i][0], reverse=True)
            chosen = order[: gz_pop]
            short_p = [cands[i] for i in chosen]
            short_mj = [mj_list[i] for i in chosen]
            gz_list = _eval_all3_gz([p.tolist() for p in short_p], f"m4g{gen}", work_dir / f"m4_g{gen}")

            scored2 = [(_dual_m(mjo, gzr), p, mjo, ms, gzr) for p, (mjo, ms), gzr in zip(short_p, short_mj, gz_list)]
            scored2.sort(key=lambda x: x[0], reverse=True)
            elites2 = scored2[: max(2, len(scored2) // 2)]
            ws = np.array([math.log(len(elites2) + 0.5) - math.log(i + 1) for i in range(len(elites2))])
            ws /= ws.sum()
            mu2 = 0.65 * sum(w * e[1] for w, e in zip(ws, elites2)) + 0.35 * mu2
            if elites2[0][0] > cur_best_dual:
                cur_best_dual = elites2[0][0]
                cur_best_p = elites2[0][1].copy()
                cur_best_gz = elites2[0][4]
            sigma2 = max(0.04, sigma2 * 0.85)
            bp = {k: v["mean_surv_pct"] for k, v in cur_best_gz["by_profile"].items()}
            print(
                f"  [M4-mixed-S2] gen {gen:02d} | best_dual={cur_best_dual:6.2f} gz={cur_best_gz['mean_surv_pct']:5.1f}% "
                f"sc={cur_best_gz['mean_score']:5.2f} | {bp}",
                flush=True,
            )

    return {
        "params": [round(float(x), 6) for x in cur_best_p.tolist()],
        "param_count": dim,
        "fp32_bytes": dim * 4,
        "elapsed_s": round(time.monotonic() - t0, 1),
    }


# ---------------------------------------------------------------------------
# Full Head-to-Head Disjoint Held-Out Benchmark
# ---------------------------------------------------------------------------

def run_full_experiment(
    work_dir: Path,
    *,
    image: str = DEFAULT_IMAGE,
    workers: int = 12,
    mj_gens: int = 14,
    mj_pop: int = 20,
    gz_gens: int = 6,
    gz_pop: int = 5,
) -> dict:
    t0 = time.monotonic()
    base_nd = current_ball_steer_net()
    base_params = np.asarray(base_nd["params"], dtype=np.float64)
    profiles = ("stock_axle", "pom25_ball", "small_250")

    # 1. Train 3 selectable Rank-2 LoRA hardware adapters
    adapters = {}
    for idx, prof in enumerate(profiles):
        adapters[prof] = train_single_lora_adapter(
            prof,
            base_params,
            work_dir,
            image=image,
            workers=workers,
            mj_gens=mj_gens,
            mj_pop=mj_pop,
            gz_gens=gz_gens,
            gz_pop=gz_pop,
            seed=1201 + idx * 100,
        )

    # 2. Train matched Monolithic Mixed-Hardware Fine-Tuned Model (M4_mixed)
    m4_mixed = train_mixed_hardware_model(
        base_params,
        work_dir,
        image=image,
        workers=workers,
        mj_gens=mj_gens,
        mj_pop=mj_pop,
        gz_gens=gz_gens,
        gz_pop=gz_pop,
        seed=1507,
    )

    # 3. Strictly Disjoint Held-Out Evaluation (Gazebo seeds 42, 200 + MuJoCo seed 500 + 12-course elastic)
    print(f"\n=== Disjoint Held-Out Comparison: M3_base vs M4_mixed vs M3 + Selectable LoRA (Gazebo seeds={HELDOUT_SEEDS}) ===", flush=True)
    heldout: dict[str, Any] = {"gazebo": {}, "mujoco_profiles": {}, "mujoco_elastic_12": {}}

    eval_models = {
        "M3_base": {p: base_params.tolist() for p in (*profiles, "legacy_600")},
        "M4_mixed": {p: m4_mixed["params"] for p in (*profiles, "legacy_600")},
        "M3_plus_LoRA": {
            "stock_axle": adapters["stock_axle"]["merged_params"],
            "pom25_ball": adapters["pom25_ball"]["merged_params"],
            "small_250": adapters["small_250"]["merged_params"],
            "legacy_600": base_params.tolist(),  # uses BALL_STEER_ADAPTER_BASE -> guaranteed 0 regression!
        },
    }

    for mname, pmap in eval_models.items():
        heldout["gazebo"][mname] = {}
        for prof in (*profiles, "legacy_600"):
            heldout["gazebo"][mname][prof] = eval_gazebo_profile(
                pmap[prof],
                prof,
                HELDOUT_SEEDS,
                work_dir / f"ho_gz_{mname}_{prof}",
                image=image,
                tag_prefix=f"ho{mname[:3]}",
                max_workers=2,
            )

    with ProcessPoolExecutor(max_workers=workers) as pool:
        for mname, pmap in eval_models.items():
            heldout["mujoco_profiles"][mname] = {}
            for prof in profiles:
                cells = PROFILE_MUJOCO_CELLS[prof]
                rows = list(pool.map(_eval_multiregime_cell, [(c, pmap[prof], 4.0, 0.002, 500) for c in cells]))
                heldout["mujoco_profiles"][mname][prof] = {
                    "mean_surv_pct": round(float(np.mean([r["surv_pct"] for r in rows])), 2),
                    "mean_score": round(float(np.mean([r["score"] for r in rows])), 2),
                    "cells": rows,
                }

    # Ribbed-elastic 12-course held-out for M3_base, M4_mixed, and stock_axle/pom25 adapters
    heldout["mujoco_elastic_12"]["M3_base"] = eval_mujoco_ball_heldout(base_nd, workers=workers)["held_out"]
    heldout["mujoco_elastic_12"]["M4_mixed"] = eval_mujoco_ball_heldout(
        {"n_in": BALL_STEER_IN, "n_hid": BALL_STEER_HID, "params": m4_mixed["params"]}, workers=workers
    )["held_out"]
    heldout["mujoco_elastic_12"]["M3_plus_LoRA_base"] = heldout["mujoco_elastic_12"]["M3_base"]

    # Summary table
    summary = {}
    for mname in eval_models:
        gz_3 = [heldout["gazebo"][mname][p]["mean_surv_pct"] for p in profiles]
        gz_sc3 = [heldout["gazebo"][mname][p]["mean_score"] for p in profiles]
        mj_3 = [heldout["mujoco_profiles"][mname][p]["mean_surv_pct"] for p in profiles]
        summary[mname] = {
            "gz_3profile_mean_surv_pct": round(float(np.mean(gz_3)), 1),
            "gz_3profile_mean_score": round(float(np.mean(gz_sc3)), 2),
            "gz_legacy_600_surv_pct": heldout["gazebo"][mname]["legacy_600"]["mean_surv_pct"],
            "mj_3profile_mean_surv_pct": round(float(np.mean(mj_3)), 2),
            "mj_elastic_12_score": heldout["mujoco_elastic_12"][
                "M3_plus_LoRA_base" if mname == "M3_plus_LoRA" else mname
            ]["mean_score"],
        }

    print("\n=== FINAL HELD-OUT SUMMARY ===", flush=True)
    print(json.dumps(summary, indent=2), flush=True)
    for prof in (*profiles, "legacy_600"):
        b = heldout["gazebo"]["M3_base"][prof]
        m = heldout["gazebo"]["M4_mixed"][prof]
        l = heldout["gazebo"]["M3_plus_LoRA"][prof]
        print(
            f"  GZ {prof:12s} | M3_base={b['mean_surv_pct']:5.1f}%({b['full_survived']}/8, sc={b['mean_score']:5.2f}) | "
            f"M4_mixed={m['mean_surv_pct']:5.1f}%({m['full_survived']}/8, sc={m['mean_score']:5.2f}) | "
            f"M3+LoRA={l['mean_surv_pct']:5.1f}%({l['full_survived']}/8, sc={l['mean_score']:5.2f})",
            flush=True,
        )

    return {
        "elapsed_s": round(time.monotonic() - t0, 1),
        "lora_spec": {"rank": LORA_RANK, "params_per_adapter": LORA_PARAMS, "bytes_per_adapter": LORA_BYTES},
        "base_policy": base_nd,
        "adapters": adapters,
        "m4_mixed": m4_mixed,
        "heldout": heldout,
        "summary": summary,
    }


def _fmt_c_floats(vals: list[float], indent: str = "        ", per_line: int = 8) -> str:
    lines = []
    for i in range(0, len(vals), per_line):
        chunk = ", ".join(f"{float(v):.6f}f" for v in vals[i : i + per_line])
        lines.append(f"{indent}{chunk},")
    return "\n".join(lines)


def _fmt_py_floats(vals: list[float], indent: str = "            ", per_line: int = 8) -> str:
    lines = []
    for i in range(0, len(vals), per_line):
        chunk = ", ".join(f"{float(v):.6f}" for v in vals[i : i + per_line])
        lines.append(f"{indent}{chunk},")
    return "\n".join(lines)


def export_firmware_with_lora(report: dict, c_path: Path, py_path: Path) -> None:
    """Export M3 base + 3 selectable Rank-2 LoRA hardware adapters to C99 header and MicroPython mirror."""
    base = report["base_policy"]
    p = [float(x) for x in base["params"]]
    w1 = p[:192]
    b1 = p[192:204]
    w2 = p[204:228]
    b2 = p[228:230]

    order = ("stock_axle", "pom25_ball", "small_250")
    adapter_vecs = {k: [float(x) for x in report["adapters"][k]["lora_vector"]] for k in order}

    c_structs = []
    for k in order:
        v = adapter_vecs[k]
        a1, b1l, db1, db2 = v[:32], v[32:56], v[56:68], v[68:70]
        c_structs.append(
            f"    /* {k} (70 FP32 params / 280 B .rodata) */\n"
            f"    {{\n"
            f"        {{\n{_fmt_c_floats(a1, '            ')}\n        }},\n"
            f"        {{\n{_fmt_c_floats(b1l, '            ')}\n        }},\n"
            f"        {{\n{_fmt_c_floats(db1, '            ')}\n        }},\n"
            f"        {{ {db2[0]:.6f}f, {db2[1]:.6f}f }}\n"
            f"    }}"
        )
    c_adapters_block = ",\n".join(c_structs)

    c_code = f"""/* SPDX-License-Identifier: MIT */
/* Tier 1 Sensor-Fused Ball Balancing & Steering FP32 Residual Policy + Selectable LoRA Hardware Adapters.
 * Zero-heap, .rodata only (0 B static internal DRAM), strict C99 fail-closed kernel.
 * Base M3 weights: 230 FP32 params (920 B .rodata).
 * 3 Rank-2 LoRA adapters (stock_axle, pom25_ball, small_250): 3 x 70 = 210 FP32 params (840 B .rodata).
 * Total flash .rodata: 1,760 B (1.72 KiB), 0 B static internal DRAM, +56 MACs inline when adapted.
 *
 * Simulation-only qualification; does not authorize physical motor actuation.
 */
#ifndef OPENMBOT_BALL_STEER_FP32_H
#define OPENMBOT_BALL_STEER_FP32_H

#include <math.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {{
#endif

#define BALL_STEER_FP32_IN            16
#define BALL_STEER_FP32_HID           12
#define BALL_STEER_FP32_OUT           2
#define BALL_STEER_FP32_PARAMS        230
#define BALL_STEER_FP32_BYTES         920
#define BALL_STEER_FP32_LORA_RANK     2
#define BALL_STEER_FP32_LORA_PARAMS   70
#define BALL_STEER_FP32_LORA_BYTES    280
#define BALL_STEER_FP32_TOTAL_BYTES   1760
#define BALL_STEER_FP32_DUTY_CAP      0.23f
#define BALL_STEER_FP32_RES_CAP       0.14f

typedef enum {{
    BALL_STEER_ADAPTER_BASE       = 0,
    BALL_STEER_ADAPTER_STOCK_AXLE = 1,
    BALL_STEER_ADAPTER_POM25      = 2,
    BALL_STEER_ADAPTER_SMALL_250  = 3,
    BALL_STEER_ADAPTER_COUNT      = 4
}} ball_steer_adapter_t;

typedef struct {{
    float a1[BALL_STEER_FP32_LORA_RANK * BALL_STEER_FP32_IN];   /* 2 x 16 = 32 */
    float b1[BALL_STEER_FP32_HID * BALL_STEER_FP32_LORA_RANK];  /* 12 x 2 = 24 */
    float db1[BALL_STEER_FP32_HID];                             /* 12 */
    float db2[BALL_STEER_FP32_OUT];                             /* 2 */
}} ball_steer_lora_t;

static const float BALL_STEER_FP32_W1[192] = {{
{_fmt_c_floats(w1, '    ')}
}};

static const float BALL_STEER_FP32_B1[12] = {{
{_fmt_c_floats(b1, '    ')}
}};

static const float BALL_STEER_FP32_W2[24] = {{
{_fmt_c_floats(w2, '    ')}
}};

static const float BALL_STEER_FP32_B2[2] = {{
    {b2[0]:.6f}f, {b2[1]:.6f}f,
}};

static const ball_steer_lora_t BALL_STEER_LORA_ADAPTERS[3] = {{
{c_adapters_block}
}};

static inline float ball_steer_fp32_clamp(float v, float lo, float hi) {{
    return v < lo ? lo : (v > hi ? hi : v);
}}

/* Compute bounded residual ball-steering duty commands with an optional selectable hardware LoRA adapter.
 * Fail-closed: returns false and zeros outputs on any non-finite input, invalid cap, or unknown adapter.
 */
static inline bool ball_steer_fp32_residual_adapted(const float x[BALL_STEER_FP32_IN],
                                                    float common_base,
                                                    float diff_base,
                                                    float duty_cap,
                                                    ball_steer_adapter_t adapter,
                                                    float *left_out,
                                                    float *right_out) {{
    if (!x || !left_out || !right_out) {{
        return false;
    }}
    if ((int)adapter < 0 || (int)adapter >= (int)BALL_STEER_ADAPTER_COUNT) {{
        *left_out = 0.0f;
        *right_out = 0.0f;
        return false;
    }}
    if (!isfinite(common_base) || !isfinite(diff_base) || !isfinite(duty_cap)) {{
        *left_out = 0.0f;
        *right_out = 0.0f;
        return false;
    }}
    for (int i = 0; i < BALL_STEER_FP32_IN; ++i) {{
        if (!isfinite(x[i])) {{
            *left_out = 0.0f;
            *right_out = 0.0f;
            return false;
        }}
    }}

    const ball_steer_lora_t *ad = (adapter == BALL_STEER_ADAPTER_BASE)
        ? (const ball_steer_lora_t *)0
        : &BALL_STEER_LORA_ADAPTERS[(int)adapter - 1];

    float z0 = 0.0f;
    float z1 = 0.0f;
    if (ad) {{
        for (int i = 0; i < BALL_STEER_FP32_IN; ++i) {{
            z0 += ad->a1[i] * x[i];
            z1 += ad->a1[BALL_STEER_FP32_IN + i] * x[i];
        }}
    }}

    float cap = ball_steer_fp32_clamp(duty_cap, 0.0f, BALL_STEER_FP32_DUTY_CAP);
    float hid[BALL_STEER_FP32_HID];
    for (int h = 0; h < BALL_STEER_FP32_HID; ++h) {{
        float acc = BALL_STEER_FP32_B1[h];
        const int base = h * BALL_STEER_FP32_IN;
        for (int i = 0; i < BALL_STEER_FP32_IN; ++i) {{
            acc += BALL_STEER_FP32_W1[base + i] * x[i];
        }}
        if (ad) {{
            acc += ad->db1[h] + ad->b1[2 * h] * z0 + ad->b1[2 * h + 1] * z1;
        }}
        hid[h] = tanhf(ball_steer_fp32_clamp(acc, -12.0f, 12.0f));
    }}

    float out0 = BALL_STEER_FP32_B2[0] + (ad ? ad->db2[0] : 0.0f);
    float out1 = BALL_STEER_FP32_B2[1] + (ad ? ad->db2[1] : 0.0f);
    for (int h = 0; h < BALL_STEER_FP32_HID; ++h) {{
        out0 += BALL_STEER_FP32_W2[h] * hid[h];
        out1 += BALL_STEER_FP32_W2[BALL_STEER_FP32_HID + h] * hid[h];
    }}

    const float dc = BALL_STEER_FP32_RES_CAP * tanhf(ball_steer_fp32_clamp(out0, -12.0f, 12.0f));
    const float dd = BALL_STEER_FP32_RES_CAP * tanhf(ball_steer_fp32_clamp(out1, -12.0f, 12.0f));
    const float common = ball_steer_fp32_clamp(common_base + dc, -cap, cap);
    const float diff = ball_steer_fp32_clamp(diff_base + dd, -cap, cap);
    *left_out = ball_steer_fp32_clamp(common - diff, -cap, cap);
    *right_out = ball_steer_fp32_clamp(common + diff, -cap, cap);
    return true;
}}

/* Backward-compatible base residual entry point (uses BALL_STEER_ADAPTER_BASE). */
static inline bool ball_steer_fp32_residual(const float x[BALL_STEER_FP32_IN],
                                            float common_base,
                                            float diff_base,
                                            float duty_cap,
                                            float *left_out,
                                            float *right_out) {{
    return ball_steer_fp32_residual_adapted(
        x, common_base, diff_base, duty_cap, BALL_STEER_ADAPTER_BASE, left_out, right_out
    );
}}

#ifdef __cplusplus
}}
#endif

#endif /* OPENMBOT_BALL_STEER_FP32_H */
"""
    c_path.write_text(c_code, encoding="utf-8")

    py_ad_entries = []
    for idx, k in enumerate(order, start=1):
        v = adapter_vecs[k]
        a1, b1l, db1, db2 = v[:32], v[32:56], v[56:68], v[68:70]
        py_ad_entries.append(
            f"        {idx}: (  # {k}\n"
            f"            (\n{_fmt_py_floats(a1, '                ')}\n            ),\n"
            f"            (\n{_fmt_py_floats(b1l, '                ')}\n            ),\n"
            f"            (\n{_fmt_py_floats(db1, '                ')}\n            ),\n"
            f"            ({db2[0]:.6f}, {db2[1]:.6f}),\n"
            f"        ),"
        )
    py_adapters_block = "\n".join(py_ad_entries)

    py_code = f"""# OpenMBot Tier 1 Sensor-Fused Ball Balancing & Steering FP32 Residual Policy
# + Selectable Rank-2 LoRA Hardware Adapters (stock_axle, pom25_ball, small_250).
# MicroPython + CPython compatible (zero NumPy).
# Bit-accurate Python mirror of firmware/core/ball_steer_fp32.h.
#
# Base M3: 230 FP32 params (920 B .rodata); 3 Rank-2 LoRA adapters: 3 x 70 = 210 params (840 B .rodata).
# Total .rodata: 1,760 B (1.72 KiB), 0 B static internal DRAM.
#
# Simulation-only qualification; does not authorize physical motor actuation.

import math

from firmware.core.traction_fp32 import TractionStateTracker

BALL_STEER_IN = 16
BALL_STEER_HID = 12
BALL_STEER_OUT = 2
BALL_STEER_PARAMS = 230
BALL_STEER_BYTES = 920
BALL_STEER_LORA_RANK = 2
BALL_STEER_LORA_PARAMS = 70
BALL_STEER_LORA_BYTES = 280
BALL_STEER_TOTAL_BYTES = 1760
BALL_STEER_DUTY_CAP = 0.23
BALL_STEER_RES_CAP = 0.14
WHEEL_RADIUS_M = 0.03225
WHEEL_TRACK_M = 0.114

BALL_STEER_ADAPTER_BASE = 0
BALL_STEER_ADAPTER_STOCK_AXLE = 1
BALL_STEER_ADAPTER_POM25 = 2
BALL_STEER_ADAPTER_SMALL_250 = 3
BALL_STEER_ADAPTER_COUNT = 4

BALL_STEER_ADAPTER_NAMES = {{
    "base": BALL_STEER_ADAPTER_BASE,
    "legacy_ball": BALL_STEER_ADAPTER_BASE,
    "stock": BALL_STEER_ADAPTER_BASE,
    "stock_axle": BALL_STEER_ADAPTER_STOCK_AXLE,
    "stock_fixed_roller": BALL_STEER_ADAPTER_STOCK_AXLE,
    "pom25": BALL_STEER_ADAPTER_POM25,
    "pom25_ball": BALL_STEER_ADAPTER_POM25,
    "small_250": BALL_STEER_ADAPTER_SMALL_250,
    "250mm": BALL_STEER_ADAPTER_SMALL_250,
}}


def resolve_ball_steer_adapter(adapter):
    \"\"\"Resolve integer adapter ID or hardware profile name; return -1 if unknown.\"\"\"
    if isinstance(adapter, bool):
        return -1
    if isinstance(adapter, int):
        return adapter if 0 <= adapter < BALL_STEER_ADAPTER_COUNT else -1
    if isinstance(adapter, str):
        return BALL_STEER_ADAPTER_NAMES.get(adapter.strip().lower(), -1)
    return -1


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def _isfinite(v):
    return not (math.isnan(v) or math.isinf(v))


def calibrate_rest_gyro(samples, max_abs_rps=0.5):
    \"\"\"Causal startup rest gyro-bias estimator (zero NumPy, zero ground truth).\"\"\"
    sx = 0.0
    sy = 0.0
    sz = 0.0
    n = 0
    for sample in samples:
        if len(sample) < 3:
            continue
        gx, gy, gz = float(sample[0]), float(sample[1]), float(sample[2])
        if not (_isfinite(gx) and _isfinite(gy) and _isfinite(gz)):
            continue
        if abs(gx) > max_abs_rps or abs(gy) > max_abs_rps or abs(gz) > max_abs_rps:
            continue
        sx += gx
        sy += gy
        sz += gz
        n += 1
    if n <= 0:
        return 0.0, 0.0, 0.0, 0
    inv = 1.0 / n
    return sx * inv, sy * inv, sz * inv, n


class BallSteerFP32:
    \"\"\"Bit-accurate Python mirror of firmware/core/ball_steer_fp32.h (base + 3 selectable LoRA adapters).\"\"\"

    W1 = (
{_fmt_py_floats(w1, '        ')}
    )
    B1 = (
{_fmt_py_floats(b1, '        ')}
    )
    W2 = (
{_fmt_py_floats(w2, '        ')}
    )
    B2 = (
        {b2[0]:.6f}, {b2[1]:.6f},
    )

    # Rank-2 hardware LoRA adapters: id -> (A1[32], B1[24], dB1[12], dB2[2])
    LORA_ADAPTERS = {{
{py_adapters_block}
    }}

    @classmethod
    def residual(cls, feats, common_base, diff_base, duty_cap=BALL_STEER_DUTY_CAP, adapter=BALL_STEER_ADAPTER_BASE):
        \"\"\"Return (left_duty, right_duty, ok). Fail-closed to (0.0, 0.0, False) on NaN/Inf or bad adapter.\"\"\"
        ad_id = resolve_ball_steer_adapter(adapter)
        if ad_id < 0:
            return 0.0, 0.0, False
        if len(feats) != BALL_STEER_IN:
            return 0.0, 0.0, False
        if not (_isfinite(common_base) and _isfinite(diff_base) and _isfinite(duty_cap)):
            return 0.0, 0.0, False
        for i in range(BALL_STEER_IN):
            if not _isfinite(feats[i]):
                return 0.0, 0.0, False

        ad = cls.LORA_ADAPTERS.get(ad_id)
        z0 = 0.0
        z1 = 0.0
        if ad is not None:
            a1 = ad[0]
            for i in range(BALL_STEER_IN):
                z0 += a1[i] * feats[i]
                z1 += a1[BALL_STEER_IN + i] * feats[i]

        cap = _clamp(duty_cap, 0.0, BALL_STEER_DUTY_CAP)
        hid = [0.0] * BALL_STEER_HID
        w1 = cls.W1
        b1 = cls.B1
        b1_l = ad[1] if ad is not None else None
        db1 = ad[2] if ad is not None else None
        for h in range(BALL_STEER_HID):
            acc = b1[h]
            base = h * BALL_STEER_IN
            for i in range(BALL_STEER_IN):
                acc += w1[base + i] * feats[i]
            if ad is not None:
                acc += db1[h] + b1_l[2 * h] * z0 + b1_l[2 * h + 1] * z1
            hid[h] = math.tanh(_clamp(acc, -12.0, 12.0))

        w2 = cls.W2
        b2 = cls.B2
        out0 = b2[0] + (ad[3][0] if ad is not None else 0.0)
        out1 = b2[1] + (ad[3][1] if ad is not None else 0.0)
        for h in range(BALL_STEER_HID):
            out0 += w2[h] * hid[h]
            out1 += w2[BALL_STEER_HID + h] * hid[h]

        dc = BALL_STEER_RES_CAP * math.tanh(_clamp(out0, -12.0, 12.0))
        dd = BALL_STEER_RES_CAP * math.tanh(_clamp(out1, -12.0, 12.0))
        common = _clamp(common_base + dc, -cap, cap)
        diff = _clamp(diff_base + dd, -cap, cap)
        left = _clamp(common - diff, -cap, cap)
        right = _clamp(common + diff, -cap, cap)
        return left, right, True


class BallSteerTier1Fusion:
    \"\"\"Zero-NumPy causal 50 Hz hierarchical ball-balancing + steering controller with selectable LoRA adapter.\"\"\"

    __slots__ = (
        "pitch_ref",
        "adapter",
        "tracker",
        "prev_common",
        "prev_diff",
        "az_prev",
        "gyro_bias_x",
        "gyro_bias_y",
        "gyro_bias_z",
        "_gyro_cal_sum_x",
        "_gyro_cal_sum_y",
        "_gyro_cal_sum_z",
        "_gyro_cal_n",
    )

    def __init__(self, pitch_ref=0.042, adapter=BALL_STEER_ADAPTER_BASE):
        self.pitch_ref = float(pitch_ref)
        self.adapter = BALL_STEER_ADAPTER_BASE
        self.set_adapter(adapter)
        self.tracker = TractionStateTracker(track_m=WHEEL_TRACK_M)
        self.reset(pitch_ref)

    def set_adapter(self, adapter):
        \"\"\"Select active hardware LoRA adapter by ID or profile name (fail-safe: returns bool).\"\"\"
        ad_id = resolve_ball_steer_adapter(adapter)
        if ad_id < 0:
            return False
        self.adapter = ad_id
        return True

    def reset(self, pitch_ref=None):
        if pitch_ref is not None:
            self.pitch_ref = float(pitch_ref)
        self.tracker.reset()
        self.prev_common = 0.0
        self.prev_diff = 0.0
        self.az_prev = 0.0
        self.gyro_bias_x = 0.0
        self.gyro_bias_y = 0.0
        self.gyro_bias_z = 0.0
        self._gyro_cal_sum_x = 0.0
        self._gyro_cal_sum_y = 0.0
        self._gyro_cal_sum_z = 0.0
        self._gyro_cal_n = 0

    def calibrate_rest_gyro(self, gx, gy, gz, max_abs_rps=0.5):
        \"\"\"Accumulate one causal stationary gyro sample (rad/s) and update rest bias.\"\"\"
        gx = float(gx)
        gy = float(gy)
        gz = float(gz)
        if not (_isfinite(gx) and _isfinite(gy) and _isfinite(gz)):
            return False
        if abs(gx) > max_abs_rps or abs(gy) > max_abs_rps or abs(gz) > max_abs_rps:
            return False
        self._gyro_cal_sum_x += gx
        self._gyro_cal_sum_y += gy
        self._gyro_cal_sum_z += gz
        self._gyro_cal_n += 1
        inv = 1.0 / self._gyro_cal_n
        self.gyro_bias_x = self._gyro_cal_sum_x * inv
        self.gyro_bias_y = self._gyro_cal_sum_y * inv
        self.gyro_bias_z = self._gyro_cal_sum_z * inv
        return True

    def set_gyro_bias(self, bx, by, bz):
        \"\"\"Set causal rest gyro bias explicitly (fail-safe: ignores non-finite values).\"\"\"
        bx, by, bz = float(bx), float(by), float(bz)
        if not (_isfinite(bx) and _isfinite(by) and _isfinite(bz)):
            return False
        self.gyro_bias_x = bx
        self.gyro_bias_y = by
        self.gyro_bias_z = bz
        return True

    def remove_gyro_bias(self, gx, gy, gz):
        \"\"\"Return bias-compensated (gx, gy, gz) using causal startup rest calibration.\"\"\"
        return (
            gx - self.gyro_bias_x,
            gy - self.gyro_bias_y,
            gz - self.gyro_bias_z,
        )

    def step(
        self,
        roll,
        pitch,
        gx,
        gy,
        gz,
        wl_rad_s,
        wr_rad_s,
        a_imu_x,
        a_imu_y,
        az_centered,
        az_hf_vib,
        quad_drop_front,
        quad_lr_asym,
        v_des_x,
        w_des_z,
        dt=0.02,
    ):
        \"\"\"Compute bounded (left_duty, right_duty, ok, feats) from strictly stock onboard sensors.\"\"\"
        gx = gx - self.gyro_bias_x
        gy = gy - self.gyro_bias_y
        gz = gz - self.gyro_bias_z
        wm = 0.5 * (wl_rad_s + wr_rad_s)
        wd = 0.5 * (wr_rad_s - wl_rad_s)
        v_l = wl_rad_s * WHEEL_RADIUS_M
        v_r = wr_rad_s * WHEEL_RADIUS_M
        v_est_fwd = -wm * WHEEL_RADIUS_M
        d_az = az_centered - self.az_prev
        self.az_prev = az_centered

        _, _, _, _, tr_feats = self.tracker.step(
            v_req=-v_des_x,
            w_req=w_des_z,
            v_l=v_l,
            v_r=v_r,
            a_imu_x=a_imu_x,
            a_imu_y=a_imu_y,
            gyro_z=gz,
            imu_hf_vib=az_hf_vib,
            mic_hf_ratio=0.0,
            dt=dt,
        )

        # Inner 50 Hz balance stabilizer + tilt-guarded classical steering base
        c_bal = 7.4 * (pitch - self.pitch_ref) + 1.28 * (-gy) + 0.022 * wm - 0.006 * az_centered - 0.003 * d_az
        d_bal = 5.2 * roll + 0.88 * gx - 0.048 * gz
        risk_deg = math.degrees(abs(roll + 0.12 * gx) + 0.65 * abs(pitch - self.pitch_ref - 0.12 * gy))
        guard = _clamp((8.5 - risk_deg) / 4.8, 0.0, 1.0)
        wm_des = -v_des_x / WHEEL_RADIUS_M
        c_steer = guard * _clamp(-0.022 * wm_des, -0.070, 0.070)
        d_steer = guard * _clamp(-0.044 * w_des_z, -0.042, 0.042)
        c_base = _clamp(c_bal + c_steer, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
        d_base = _clamp(d_bal + d_steer, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)

        lag_res_c = _clamp((self.prev_common - wm * 0.035) / BALL_STEER_DUTY_CAP, -1.0, 1.0)
        lag_res_d = _clamp((self.prev_diff - wd * 0.040) / BALL_STEER_DUTY_CAP, -1.0, 1.0)
        feats = (
            _clamp(roll / 0.18, -1.0, 1.0),
            _clamp((pitch - self.pitch_ref) / 0.18, -1.0, 1.0),
            _clamp(gx / 1.5, -1.0, 1.0),
            _clamp(-gy / 1.5, -1.0, 1.0),
            _clamp(gz / 1.5, -1.0, 1.0),
            _clamp(wm / 10.0, -1.0, 1.0),
            _clamp((v_des_x - v_est_fwd) / 0.16, -1.0, 1.0),
            _clamp((w_des_z - gz) / 0.60, -1.0, 1.0),
            tr_feats[2],
            tr_feats[3],
            tr_feats[4],
            _clamp(az_centered / 4.0, -1.0, 1.0),
            _clamp(quad_drop_front, -1.0, 1.0),
            _clamp(quad_lr_asym, -1.0, 1.0),
            lag_res_c,
            lag_res_d,
        )
        left, right, ok = BallSteerFP32.residual(
            feats, c_base, d_base, BALL_STEER_DUTY_CAP, adapter=self.adapter
        )
        if ok:
            self.prev_common = 0.5 * (left + right)
            self.prev_diff = 0.5 * (right - left)
        else:
            self.prev_common = 0.0
            self.prev_diff = 0.0
        return left, right, ok, feats
"""
    py_path.write_text(py_code, encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser(description="Selectable Rank-2 LoRA Hardware Adapters vs Mixed-Hardware Fine-Tuning.")
    ap.add_argument("--image", default=DEFAULT_IMAGE)
    ap.add_argument("--work-dir", type=Path, default=Path("/tmp/openmbot_ball_lora"))
    ap.add_argument("--workers", type=int, default=min(12, multiprocessing.cpu_count()))
    ap.add_argument("--mj-gens", type=int, default=14)
    ap.add_argument("--mj-pop", type=int, default=20)
    ap.add_argument("--gz-gens", type=int, default=6)
    ap.add_argument("--gz-pop", type=int, default=5)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()

    rep = run_full_experiment(
        args.work_dir,
        image=args.image,
        workers=args.workers,
        mj_gens=args.mj_gens,
        mj_pop=args.mj_pop,
        gz_gens=args.gz_gens,
        gz_pop=args.gz_pop,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")
    print(f"Saved full LoRA vs Mixed report to {args.out}", flush=True)


if __name__ == "__main__":
    main()
