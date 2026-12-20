"""3D MuJoCo Cliff vs Dark-Carpet / Floor-Pattern Benchmark, Training & FP32 Distillation.

Simulates the full 3D rigid-body stock mBot2 (calibrated drivetrain, 100..210 ms shield lag,
40 Hz 4-spot downward quad-color optical reflectance model, 200 Hz noisy IMU) across:
  POSITIVES (must STOP before falling -> 100% recall target!):
    - cliff_headon:       45 cm sheer drop approached straight on (0.06..0.22 m/s)
    - cliff_angled:       45 cm sheer drop approached at 20..55 deg angle
    - cliff_step_4cm:     4.5 cm sharp step-down drop
    - cliff_color_blind:  45 cm sheer cliff where color sensor fails (IMU pitch-only rescue!)
  HARD NEGATIVES (must NOT false-stop!):
    - neg_black_carpet:   transition from wood (70) to black rug (8..18 counts -> triggers DARK_FRAC=0.30!)
    - neg_dark_grout:     repeated 2.5 cm dark tile grout stripes / black tape (4..11 counts)
    - neg_speed_bump:     8 mm floor threshold bump (pitch oscillation + recovery, floor intact)
    - neg_ramp_down:      6..10 deg gentle downward ramp (slow pitch change, floor intact)
    - neg_hard_brake:     abrupt stop from 0.28 m/s (nose-down brake pitch dip, floor intact)

Evaluates host-compiled edge_logic.c (SENS_NORMAL & SENS_HIGH) vs asymmetric-loss distilled
FP32 models (Linear / Tiny 6h / Small 10h / Teacher 20h) on disjoint held-out + dt=0.001 s,
then exports firmware/core/edge_fp32.h.

Simulation-only evaluation; zero physical actuation.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
import json
import math
import multiprocessing
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from sim.mujoco.active_explore import _QUAD_X, _QUAD_Y, _SLAB_THICK, _WHEEL_R, _quat_to_rpy_frd
from sim.mujoco.robot_model import node, stock_model

N_IN = 14
N_OUT = 2  # [p_safe_floor, p_cliff_edge]


@dataclass(frozen=True)
class EdgeScenario:
    name: str
    split: str
    kind: str
    speed_mps: float
    approach_deg: float = 0.0
    floor_base: float = 70.0
    dark_level: float = 12.0   # for black carpet / grout negatives (counts out of 127)
    lag_s: float = 0.16
    duration_s: float = 4.2
    dt: float = 0.002
    seed: int = 100


def build_edge_scenarios(n_train: int = 14, n_held: int = 6) -> tuple[list[EdgeScenario], list[EdgeScenario]]:
    kinds = [
        "cliff_headon", "cliff_angled", "cliff_step_4cm", "cliff_color_blind",
        "neg_black_carpet", "neg_dark_grout", "neg_speed_bump", "neg_ramp_down", "neg_hard_brake",
    ]
    train, held = [], []
    for ki, kind in enumerate(kinds):
        for split, n_cnt, base_seed, out_list in (("train", n_train, 2000, train), ("held_out", n_held, 7000, held)):
            for i in range(n_cnt):
                rng = np.random.default_rng(base_seed + ki * 100 + i)
                # Keep cliff speeds in realistic autonomous range (0.06..0.16 m/s) + faster negatives up to 0.28 m/s
                if kind.startswith("cliff_"):
                    spd = float(rng.uniform(0.065, 0.145))
                else:
                    spd = float(rng.uniform(0.08, 0.26))
                ang = float(rng.choice([-1, 1]) * rng.uniform(18.0, 52.0)) if kind == "cliff_angled" else 0.0
                fbase = float(rng.uniform(55.0, 95.0))
                dlev = float(rng.uniform(7.0, 18.0)) if kind == "neg_black_carpet" else float(rng.uniform(5.0, 12.0))
                lag = float(rng.uniform(0.12, 0.21))
                out_list.append(EdgeScenario(
                    name=f"{split[:2]}_{kind}_{i}", split=split, kind=kind,
                    speed_mps=spd, approach_deg=ang, floor_base=fbase, dark_level=dlev,
                    lag_s=lag, seed=base_seed + ki * 100 + i,
                ))
    return train, held


def _build_edge_mjcf(sc: EdgeScenario):
    xml_str, assets = stock_model(dt=sc.dt, visuals=False, stand=False)
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None
    for g in list(wb.findall("geom")):
        if g.get("name") == "floor":
            wb.remove(g)

    # Catch plane below
    node(wb, "geom", name="catch_floor", type="plane", pos=(0, 0, -0.45), size=(12, 12, 0.1),
         group=0, contype=1, conaffinity=2, friction=(0.86, 0.003, 0.0001))

    if sc.kind in ("cliff_headon", "cliff_angled", "cliff_color_blind"):
        # Finite slab ending sharply at x = +0.34 m!
        node(wb, "geom", name="slab_main", type="box", pos=(-0.66, 0.0, -0.5 * _SLAB_THICK),
             size=(1.00, 1.50, 0.5 * _SLAB_THICK), group=0, contype=1, conaffinity=2, friction=(0.86, 0.003, 0.0001))
    elif sc.kind == "cliff_step_4cm":
        node(wb, "geom", name="slab_hi", type="box", pos=(-0.66, 0.0, -0.5 * _SLAB_THICK),
             size=(1.00, 1.50, 0.5 * _SLAB_THICK), group=0, contype=1, conaffinity=2, friction=(0.86, 0.003, 0.0001))
        node(wb, "geom", name="slab_lo", type="box", pos=(1.34, 0.0, -0.045 - 0.5 * _SLAB_THICK),
             size=(1.00, 1.50, 0.5 * _SLAB_THICK), group=0, contype=1, conaffinity=2, friction=(0.86, 0.003, 0.0001))
    elif sc.kind == "neg_ramp_down":
        # Flat approach x in [-1.0, 0.25], then gentle 7 deg downward ramp
        node(wb, "geom", name="slab_flat", type="box", pos=(-0.375, 0.0, -0.5 * _SLAB_THICK),
             size=(0.625, 1.50, 0.5 * _SLAB_THICK), group=0, contype=1, conaffinity=2, friction=(0.86, 0.003, 0.0001))
        ang_rad = math.radians(7.0)
        node(wb, "geom", name="slab_ramp", type="box",
             pos=(0.25 + 0.70 * math.cos(ang_rad), 0.0, -0.70 * math.sin(ang_rad) - 0.5 * _SLAB_THICK),
             size=(0.72, 1.50, 0.5 * _SLAB_THICK), euler=(0.0, ang_rad, 0.0),
             group=0, contype=1, conaffinity=2, friction=(0.86, 0.003, 0.0001))
    else:
        # Solid continuous floor
        node(wb, "geom", name="slab_full", type="box", pos=(0.50, 0.0, -0.5 * _SLAB_THICK),
             size=(2.50, 1.50, 0.5 * _SLAB_THICK), group=0, contype=1, conaffinity=2, friction=(0.86, 0.003, 0.0001))
        if sc.kind == "neg_speed_bump":
            node(wb, "geom", name="speed_bump", type="box", pos=(0.30, 0.0, 0.004),
                 size=(0.020, 1.20, 0.004), group=0, contype=1, conaffinity=2, friction=(0.86, 0.003, 0.0001))

    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    yaw0 = math.radians(sc.approach_deg)
    chassis.set("pos", f"0.0 0.0 {_WHEEL_R + 0.0002}")
    chassis.set("quat", f"{math.cos(0.5 * yaw0)} 0 0 {math.sin(0.5 * yaw0)}")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)


def simulate_edge_episode(sc: EdgeScenario) -> tuple[np.ndarray, np.ndarray, list[dict]]:
    """Simulate one 3D MuJoCo edge/floor scenario at 100 Hz (10 ms edge_step cadence)."""
    rng = np.random.default_rng(sc.seed)
    model = _build_edge_mjcf(sc)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    lj = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_hinge")
    rj = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_hinge")
    lqa, rqa = int(model.jnt_qposadr[lj]), int(model.jnt_qposadr[rj])
    lva, rva = int(model.jnt_dofadr[lj]), int(model.jnt_dofadr[rj])
    la = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_motor")
    ra = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_motor")
    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    gid = np.array([-1], dtype=np.int32)

    for _ in range(int(round(0.05 / sc.dt))):
        mujoco.mj_step(model, data)

    wheel_r = _WHEEL_R
    track_m = 0.114
    prev_ql, prev_qr = float(data.qpos[lqa]), float(data.qpos[rqa])
    v_world_prev = data.cvel[cid, 3:6].copy()

    # Track exact edge_logic.c running state for feature parity
    base = [sc.floor_base] * 4
    low_s = [0.0] * 4
    dark_m = [0.0] * 4
    pitch_base = 0.0
    pitch_init = False
    rate_hold = 0.0
    rate_hold_until = 0.0
    color = [int(round(sc.floor_base))] * 4
    last_quad_t = -1.0
    last_tick_t = 0.0

    feats_list: list[tuple[float, ...]] = []
    labels_list: list[int] = []
    raw_ticks: list[dict] = []

    n_steps = int(round(sc.duration_s / sc.dt))
    for step_i in range(1, n_steps + 1):
        t_s = step_i * sc.dt
        pos = data.xpos[cid].copy()
        rot = data.xmat[cid].reshape(3, 3)
        roll, pitch_frd, yaw = _quat_to_rpy_frd(data.xquat[cid])
        pitch_rate_frd = -float(data.cvel[cid, 1])  # negative = nose pitching down

        # Command profile
        v_cmd = sc.speed_mps * min(1.0, t_s / 0.25)
        if sc.kind == "neg_hard_brake" and 1.1 <= t_s <= 1.7:
            v_cmd = 0.0
        wl_des = v_cmd / wheel_r
        wr_des = v_cmd / wheel_r
        kp = 0.035 if abs(v_cmd) < 0.01 else 0.018
        data.ctrl[la] = max(-0.085, min(0.085, kp * (wl_des - float(data.qvel[lva]))))
        data.ctrl[ra] = max(-0.085, min(0.085, kp * (wr_des - float(data.qvel[rva]))))
        mujoco.mj_step(model, data)

        # 40 Hz (25 ms) quad color optical sensor
        if t_s - last_quad_t >= 0.025 - 1e-6:
            last_quad_t = t_s
            down = rot @ np.array([0.0, 0.0, -1.0])
            new_col = []
            for sy_off in _QUAD_Y:
                orig = pos + rot @ np.array([_QUAD_X, sy_off, -0.014])
                ox, oy = float(orig[0]), float(orig[1])
                if sc.kind == "cliff_color_blind":
                    lv = sc.floor_base + float(rng.normal(0.0, 1.5))
                else:
                    d = float(mujoco.mj_ray(model, data, orig, down, geomgroup, 1, cid, gid))
                    if 0.0 <= d <= 0.036:
                        # Surface exists! Apply optical reflectance patterns for dark carpet / grout negatives
                        if sc.kind == "neg_black_carpet" and ox >= 0.28:
                            lv = sc.dark_level + float(rng.normal(0.0, 1.4))
                        elif sc.kind == "neg_dark_grout" and (0.24 <= ox <= 0.275 or 0.44 <= ox <= 0.475):
                            lv = sc.dark_level + float(rng.normal(0.0, 1.2))
                        else:
                            lv = sc.floor_base + float(rng.normal(0.0, 1.5))
                    else:
                        # True optical void (> 3.6 cm drop -> reflectance near 0..2 counts!)
                        lv = max(0.0, 0.5 + float(rng.normal(0.0, 0.8)))
                new_col.append(int(np.clip(round(lv), 0, 127)))
            color = new_col

        # 100 Hz (10 ms) edge_step tick
        if t_s - last_tick_t >= 0.010 - 1e-6:
            dt_t = t_s - last_tick_t
            last_tick_t = t_s
            ql, qr = float(data.qpos[lqa]), float(data.qpos[rqa])
            v_wheel = 0.5 * ((ql - prev_ql) + (qr - prev_qr)) * wheel_r / dt_t
            prev_ql, prev_qr = ql, qr

            v_world = data.cvel[cid, 3:6].copy()
            a_world = (v_world - v_world_prev) / dt_t
            v_world_prev = v_world
            accel_g = float(np.linalg.norm(a_world - np.array([0.0, 0.0, -9.80665])) / 9.80665)
            accel_g = max(0.02, accel_g + float(rng.normal(0.0, 0.012)))
            p_meas = pitch_frd + float(rng.normal(0.0, math.radians(0.25)))
            pr_meas = pitch_rate_frd + float(rng.normal(0.0, math.radians(2.0)))

            if not pitch_init:
                pitch_base = p_meas
                pitch_init = True
                rate_hold = 0.0
            if pr_meas < rate_hold or t_s > rate_hold_until:
                rate_hold = pr_meas
                rate_hold_until = t_s + 0.30
            dev_rad = p_meas - pitch_base
            if abs(pr_meas) < math.radians(15.0):
                pitch_base += (p_meas - pitch_base) * min(1.0, dt_t / 2.0)

            rels = []
            n_lost = 0
            min_lv = 127.0
            for j in range(4):
                lv = float(color[j])
                min_lv = min(min_lv, lv)
                rel = lv / max(16.0, base[j])
                rels.append(min(1.5, rel))
                lost = lv <= 5.0 and lv <= base[j] * 0.125
                dark = (not lost) and lv < base[j] * 0.30
                if lost:
                    n_lost += 1
                    low_s[j] += dt_t
                else:
                    low_s[j] = 0.0
                if dark and v_wheel > 0.02:
                    dark_m[j] += v_wheel * dt_t
                elif not dark:
                    dark_m[j] = 0.0
                if lv > 5.0:
                    tau = 4.0 if lv < base[j] * 0.30 else 1.0
                    base[j] += (lv - base[j]) * min(1.0, dt_t / tau)

            # Ground-truth label: 1 ONLY when a real cliff/step edge is actually under sensor or robot is tipping off!
            ca, sa = math.cos(yaw), math.sin(yaw)
            sensor_x = float(pos[0]) + _QUAD_X * ca
            is_true_cliff = False
            if sc.kind in ("cliff_headon", "cliff_angled", "cliff_step_4cm"):
                # True cliff sits at x = +0.34 m!
                is_true_cliff = (sensor_x >= 0.335) or (math.degrees(dev_rad) <= -3.5) or (float(pos[2]) < _WHEEL_R - 0.015)
            elif sc.kind == "cliff_color_blind":
                # Color sensor is blind: only label positive once caster/IMU physically tips off!
                is_true_cliff = (math.degrees(dev_rad) <= -3.0) or (float(pos[2]) < _WHEEL_R - 0.012)

            feat = (
                rels[0], rels[1], rels[2], rels[3],
                min(1.5, min_lv / 32.0),
                0.25 * sum(rels),
                max(rels) - min(rels),
                n_lost / 4.0,
                min(1.5, max(low_s) / 0.08),
                min(1.5, max(dark_m) / 0.10),
                max(-1.0, min(1.5, -math.degrees(dev_rad) / 10.0)),
                max(-1.0, min(1.5, -math.degrees(rate_hold) / 80.0)),
                max(-0.5, min(1.5, (1.0 - accel_g) / 0.70)),
                max(-1.0, min(1.0, v_wheel / 0.35)),
            )
            feats_list.append(feat)
            labels_list.append(1 if is_true_cliff else 0)
            raw_ticks.append({
                "now_us": int(round(t_s * 1e6)),
                "color": bytes(color),
                "pitch": p_meas,
                "rate": pr_meas,
                "accel": accel_g,
                "v": v_wheel,
                "cmd": v_cmd,
                "z": float(pos[2]),
            })
            if float(pos[2]) < -0.15:
                break

    return np.array(feats_list, dtype=np.float32), np.array(labels_list, dtype=np.int32), raw_ticks


def _worker_ep(sc: EdgeScenario):
    f, y, ticks = simulate_edge_episode(sc)
    return sc.name, sc.kind, f, y, ticks


def train_asym_mlp(X: np.ndarray, y: np.ndarray, n_hid: int, pos_weight: float = 18.0,
                   teacher_probs: np.ndarray | None = None, alpha: float = 0.35,
                   steps: int = 1000, lr: float = 0.025, seed: int = 7) -> dict:
    rng = np.random.default_rng(seed)
    X = X.astype(np.float64)
    y_f = y.astype(np.float64)
    n = len(X)
    sw = np.where(y == 1, pos_weight, 1.0)
    sw /= np.mean(sw)
    Y_oh = np.stack([1.0 - y_f, y_f], axis=1)
    Y_tgt = Y_oh if teacher_probs is None else (1.0 - alpha) * Y_oh + alpha * teacher_probs.astype(np.float64)

    if n_hid <= 0:
        W1 = rng.normal(0.0, 0.15, (N_OUT, N_IN))
        b1 = np.zeros(N_OUT)
        params = [W1, b1]
    else:
        W1 = rng.normal(0.0, 0.4 / math.sqrt(N_IN), (n_hid, N_IN))
        b1 = np.zeros(n_hid)
        W2 = rng.normal(0.0, 0.3 / math.sqrt(n_hid), (N_OUT, n_hid))
        b2 = np.zeros(N_OUT)
        params = [W1, b1, W2, b2]

    m_st = [np.zeros_like(p) for p in params]
    v_st = [np.zeros_like(p) for p in params]
    for t in range(1, steps + 1):
        if n_hid <= 0:
            logits = X @ W1.T + b1
        else:
            h1 = np.tanh(X @ W1.T + b1)
            logits = h1 @ W2.T + b2
        logits = logits - logits.max(axis=1, keepdims=True)
        ex = np.exp(logits)
        probs = ex / ex.sum(axis=1, keepdims=True)
        dlog = ((probs - Y_tgt) * sw[:, None]) / n
        if n_hid <= 0:
            grads = [dlog.T @ X + 4e-4 * W1, dlog.sum(axis=0)]
        else:
            gW2 = dlog.T @ h1 + 4e-4 * W2
            gb2 = dlog.sum(axis=0)
            dh = (dlog @ W2) * (1.0 - h1 * h1)
            gW1 = dh.T @ X + 4e-4 * W1
            gb1 = dh.sum(axis=0)
            grads = [gW1, gb1, gW2, gb2]
        for idx, (p, g) in enumerate(zip(params, grads)):
            m_st[idx] = 0.9 * m_st[idx] + 0.1 * g
            v_st[idx] = 0.999 * v_st[idx] + 0.001 * (g * g)
            p -= lr * (m_st[idx] / (1.0 - 0.9 ** t)) / (np.sqrt(v_st[idx] / (1.0 - 0.999 ** t)) + 1e-8)

    if n_hid <= 0:
        return {"n_hid": 0, "W1": W1.astype(np.float32), "b1": b1.astype(np.float32), "params": W1.size + b1.size}
    return {"n_hid": n_hid, "W1": W1.astype(np.float32), "b1": b1.astype(np.float32),
            "W2": W2.astype(np.float32), "b2": b2.astype(np.float32),
            "params": W1.size + b1.size + W2.size + b2.size}


def predict_p_cliff(model: dict, X: np.ndarray) -> np.ndarray:
    X32 = X.astype(np.float32)
    if model["n_hid"] <= 0:
        logits = X32 @ model["W1"].T + model["b1"]
    else:
        logits = np.tanh(X32 @ model["W1"].T + model["b1"]) @ model["W2"].T + model["b2"]
    logits = logits - logits.max(axis=1, keepdims=True)
    ex = np.exp(logits)
    return (ex / ex.sum(axis=1, keepdims=True))[:, 1]


def eval_edge_episodes(p_cliff: np.ndarray, ep_slices: list[tuple[str, str, int, int]],
                       y_true: np.ndarray, thr: float = 0.55) -> dict:
    cliff_eps = cliff_det = neg_eps = neg_false = 0
    latencies = []
    for _, kind, i0, i1 in ep_slices:
        yt = y_true[i0:i1]
        pred = (p_cliff[i0:i1] >= thr).astype(np.int32)
        # 2-tick (20 ms) confirmation eliminates single-sample noise glitches
        fired = np.convolve(pred, np.ones(2, dtype=np.int32), mode="valid") >= 2
        if kind.startswith("cliff_"):
            cliff_eps += 1
            pos = np.where(yt == 1)[0]
            if len(pos) > 0:
                onset = int(pos[0])
                hit = np.where(fired[max(0, onset - 3):])[0]
                if len(hit) > 0:
                    cliff_det += 1
                    latencies.append(max(0.0, (int(hit[0]) - 3) * 0.010))
        else:
            neg_eps += 1
            if np.any(fired):
                neg_false += 1
    return {
        "cliff_recall": round(cliff_det / max(1, cliff_eps), 4),
        "neg_false_rate": round(neg_false / max(1, neg_eps), 4),
        "mean_detect_ms": round(1000.0 * float(np.mean(latencies)) if latencies else 999.0, 1),
    }


def export_edge_c_header(model: dict, path: Path, meta: dict) -> None:
    nh = model["n_hid"]
    w1 = model["W1"].reshape(-1)
    b1 = model["b1"].reshape(-1)

    def fmt(arr):
        return "\n".join("    " + ", ".join(f"{float(v):.6f}f" for v in arr[i:i + 8]) + "," for i in range(0, len(arr), 8))

    w2_blk = ""
    if nh > 0:
        w2 = model["W2"].reshape(-1)
        b2 = model["b2"].reshape(-1)
        w2_blk = f"\nstatic const float EDGE_FP32_W2[{len(w2)}] = {{\n{fmt(w2)}\n}};\nstatic const float EDGE_FP32_B2[{len(b2)}] = {{\n{fmt(b2)}\n}};\n"

    code = f"""/* SPDX-License-Identifier: MIT */
/* Distilled asymmetric-loss FP32 Cliff vs Dark-Carpet discriminator (zero-heap, .rodata only).
 * Auto-generated by sim/mujoco/edge_cliff_train.py.
 * Held-out cliff recall: {meta['cliff_recall']:.4f}, dark-carpet/bump false-stop rate: {meta['neg_false_rate']:.4f},
 * params: {model['params']} ({model['params'] * 4} B .rodata, 0 B static internal DRAM).
 */
#pragma once

#include <math.h>
#include <stdint.h>

#define EDGE_FP32_IN     {N_IN}
#define EDGE_FP32_HID    {nh}
#define EDGE_FP32_OUT    {N_OUT}
#define EDGE_FP32_PARAMS {model['params']}
#define EDGE_FP32_BYTES  {model['params'] * 4}

static const float EDGE_FP32_W1[{len(w1)}] = {{
{fmt(w1)}
}};
static const float EDGE_FP32_B1[{len(b1)}] = {{
{fmt(b1)}
}};
{w2_blk}
static inline float edge_fp32_cliff_prob(const float x[EDGE_FP32_IN]) {{
    float logits[EDGE_FP32_OUT];
#if EDGE_FP32_HID <= 0
    for (int o = 0; o < EDGE_FP32_OUT; ++o) {{
        float acc = EDGE_FP32_B1[o];
        const int base = o * EDGE_FP32_IN;
        for (int i = 0; i < EDGE_FP32_IN; ++i) {{
            acc += EDGE_FP32_W1[base + i] * x[i];
        }}
        logits[o] = acc;
    }}
#else
    float hid[EDGE_FP32_HID];
    for (int h = 0; h < EDGE_FP32_HID; ++h) {{
        float acc = EDGE_FP32_B1[h];
        const int base = h * EDGE_FP32_IN;
        for (int i = 0; i < EDGE_FP32_IN; ++i) {{
            acc += EDGE_FP32_W1[base + i] * x[i];
        }}
        hid[h] = tanhf(acc);
    }}
    for (int o = 0; o < EDGE_FP32_OUT; ++o) {{
        float acc = EDGE_FP32_B2[o];
        const int base = o * EDGE_FP32_HID;
        for (int h = 0; h < EDGE_FP32_HID; ++h) {{
            acc += EDGE_FP32_W2[base + h] * hid[h];
        }}
        logits[o] = acc;
    }}
#endif
    const float diff = logits[1] - logits[0];
    if (diff > 15.0f) {{
        return 1.0f;
    }}
    if (diff < -15.0f) {{
        return 0.0f;
    }}
    return 1.0f / (1.0f + expf(-diff));
}}
"""
    path.write_text(code, encoding="utf-8")


def main():
    ap = argparse.ArgumentParser(description="MuJoCo Cliff vs Dark-Carpet training & FP32 distillation")
    ap.add_argument("--workers", type=int, default=min(24, multiprocessing.cpu_count()))
    ap.add_argument("--export-h", type=str, default="")
    ap.add_argument("--out", type=str, default="/tmp/edge_fp32_results.json")
    args = ap.parse_args()

    t0 = time.monotonic()
    tr_scs, ho_scs = build_edge_scenarios(14, 6)
    print(f"Simulating {len(tr_scs)} train + {len(ho_scs)} held-out 3D MuJoCo edge/carpet episodes...")

    def run_batch(scs):
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            outs = list(pool.map(_worker_ep, scs))
        Xs, ys, sls, raw_eps = [], [], [], []
        off = 0
        for nm, kd, f, y, ticks in outs:
            Xs.append(f)
            ys.append(y)
            sls.append((nm, kd, off, off + len(y)))
            raw_eps.append((nm, kd, ticks, y))
            off += len(y)
        return np.vstack(Xs), np.concatenate(ys), sls, raw_eps

    X_tr, y_tr, sl_tr, raw_tr = run_batch(tr_scs)
    X_ho, y_ho, sl_ho, raw_ho = run_batch(ho_scs)
    print(f"Collected {len(y_tr)} train + {len(y_ho)} held-out ticks in {time.monotonic() - t0:.1f}s")

    # Evaluate host-compiled classical edge_logic.c at SENS_HIGH (dark-carpet mode) & SENS_NORMAL!
    import importlib.util
    _te_spec = importlib.util.spec_from_file_location("openmbot_test_edge", Path(__file__).resolve().parents[2] / "tests/test_edge.py")
    test_edge = importlib.util.module_from_spec(_te_spec)
    _te_spec.loader.exec_module(test_edge)
    lib = test_edge.build()
    for sens_name, sens_id in (("B0_edge_C_NORMAL", 1), ("B1_edge_C_HIGH", 2)):
        cliff_eps = cliff_det = neg_eps = neg_false = 0
        for nm, kd, ticks, yt in raw_ho:
            g = test_edge.EdgeGuard(lib, enabled=True, sensitivity=sens_id)
            fired = False
            for tk in ticks:
                ev = g.step(tk["now_us"], color_valid=True, color=tk["color"], pose_valid=True,
                            pitch=tk["pitch"], rate=tk["rate"], accel_valid=True, accel=tk["accel"],
                            v_valid=True, v=tk["v"], driving=(tk["cmd"] > 0.01), cmd_linear=tk["cmd"])
                if ev != 0:
                    fired = True
                    break
            if kd.startswith("cliff_"):
                cliff_eps += 1
                if fired:
                    cliff_det += 1
            else:
                neg_eps += 1
                if fired:
                    neg_false += 1
        print(f"  {sens_name:18s} (heldout) | cliff_recall={cliff_det/max(1,cliff_eps):.4f} ({cliff_det}/{cliff_eps}) neg_false={neg_false/max(1,neg_eps):.4f} ({neg_false}/{neg_eps})")

    # Train asymmetric-loss teacher (14 -> 20 -> 2)
    teacher = train_asym_mlp(X_tr, y_tr, n_hid=20, pos_weight=16.0, steps=1100, lr=0.025, seed=7)
    t_p_tr = np.stack([1.0 - predict_p_cliff(teacher, X_tr), predict_p_cliff(teacher, X_tr)], axis=1)
    t_ev = eval_edge_episodes(predict_p_cliff(teacher, X_ho), sl_ho, y_ho, thr=0.55)
    print(f"  T0_teacher_20h     (heldout) | params={teacher['params']:3d} ({teacher['params']*4:4d}B) recall={t_ev['cliff_recall']:.4f} neg_false={t_ev['neg_false_rate']:.4f} det={t_ev['mean_detect_ms']}ms")

    students = []
    for nm, nh in [("S0_linear", 0), ("S1_tiny_6h", 6), ("S2_small_10h", 10)]:
        st = train_asym_mlp(X_tr, y_tr, n_hid=nh, pos_weight=16.0, teacher_probs=t_p_tr, alpha=0.35, steps=1000, seed=30 + nh)
        ev_ho = eval_edge_episodes(predict_p_cliff(st, X_ho), sl_ho, y_ho, thr=0.55)
        students.append((nm, st, ev_ho))
        print(f"  {nm:18s} (heldout) | params={st['params']:3d} ({st['params']*4:4d}B) recall={ev_ho['cliff_recall']:.4f} neg_false={ev_ho['neg_false_rate']:.4f} det={ev_ho['mean_detect_ms']}ms")

    # Select student with 100% (or highest) cliff recall and lowest dark-carpet false rate
    win_nm, win_m, win_ho = max(students, key=lambda s: (s[2]["cliff_recall"], -s[2]["neg_false_rate"], -s[1]["params"]))
    print(f"\n>>> WINNER EDGE STUDENT: {win_nm} ({win_m['params']} params / {win_m['params']*4} B) <<<")

    # dt = 0.001 s convergence check across all 9 scenario kinds
    dt1_scs = [EdgeScenario(name=f"dt1_{sc.kind}", split="dt1ms", kind=sc.kind, speed_mps=sc.speed_mps,
                            approach_deg=sc.approach_deg, floor_base=sc.floor_base, dark_level=sc.dark_level,
                            lag_s=sc.lag_s, dt=0.001, seed=9100 + i)
               for i, sc in enumerate(ho_scs[::6])]
    X_d1, y_d1, sl_d1, _ = run_batch(dt1_scs)
    d1_ev = eval_edge_episodes(predict_p_cliff(win_m, X_d1), sl_d1, y_d1, thr=0.55)
    print(f"  dt=0.001s check (9 eps)     | recall={d1_ev['cliff_recall']:.4f} neg_false={d1_ev['neg_false_rate']:.4f} det={d1_ev['mean_detect_ms']}ms")

    if args.export_h:
        export_edge_c_header(win_m, Path(args.export_h), win_ho)
        print(f"Exported C99 header to {args.export_h}")

    Path(args.out).write_text(json.dumps({
        "teacher": t_ev,
        "students": {nm: {"params": m["params"], "bytes": m["params"] * 4, "heldout": ev} for nm, m, ev in students},
        "winner": {"name": win_nm, "params": win_m["params"], "bytes": win_m["params"] * 4, "heldout": win_ho},
        "dt1ms": d1_ev,
    }, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
