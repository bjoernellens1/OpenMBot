"""3D MuJoCo Sonar Outlier / Floor-Echo / Multipath Filter Training + C99 FP32 Distillation (Tier 1 #5).

Simulates the stock mBot2 ultrasonic sonar in 3D MuJoCo across 6 physical regimes:
  1. wall_cruise      - cruising toward flat walls + sporadic isolated glitches
  2. hard_brake_floor - aggressive braking/reversal inducing chassis pitch dip & floor-grazing echoes
  3. oblique_multipath- grazing-angle wall approach with specular multipath spikes
  4. doorway_step     - sweeping/turning past real 44-56 cm doorways (true range steps!)
  5. thin_post_leg    - sweeping/driving past thin 3-4 cm chair/table legs (true brief dips!)
  6. dynamic_approach - smooth closing obstacle vs isolated short false glitch

Compares F0 (raw range+3deg gate), F1 (current slam_pipeline.c 3-point Hampel + floor gate),
and distilled compact FP32 confidence models (Linear 11p / Tiny 6h 73p / Small 8h 97p / Teacher 16h),
then exports zero-heap .rodata C99 header firmware/core/sonar_filter_fp32.h.

Simulation-only evaluation; zero physical actuation.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
import json
import math
import multiprocessing
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from sim.mujoco.active_explore import _WALL_H, _WHEEL_R, _quat_to_rpy_frd, _wall_seg
from sim.mujoco.robot_model import node, stock_model

SONAR_IN = 10
SONAR_HEIGHT_M = 0.044


@dataclass(frozen=True)
class SonarEpisode:
    name: str
    split: str
    kind: str  # wall_cruise | hard_brake_floor | oblique_multipath | doorway_step | thin_post_leg | dynamic_approach
    seed: int
    friction: float = 0.80
    dt: float = 0.002
    duration_s: float = 4.5


def build_sonar_suites() -> tuple[list[SonarEpisode], list[SonarEpisode]]:
    kinds = (
        "wall_cruise",
        "hard_brake_floor",
        "oblique_multipath",
        "doorway_step",
        "thin_post_leg",
        "dynamic_approach",
    )
    train, held = [], []
    for ki, k in enumerate(kinds):
        for i in range(20):
            rng = np.random.default_rng(5000 + ki * 100 + i)
            train.append(SonarEpisode(f"tr_{k}_{i}", "train", k, 5000 + ki * 100 + i,
                                      friction=float(rng.uniform(0.35, 1.05))))
        for i in range(8):
            rng = np.random.default_rng(9500 + ki * 100 + i)
            held.append(SonarEpisode(f"ho_{k}_{i}", "held_out", k, 9500 + ki * 100 + i,
                                     friction=float(rng.uniform(0.35, 1.05))))
    return train, held


def _build_sonar_mjcf(ep: SonarEpisode, rng: np.random.Generator):
    xml_str, assets = stock_model(dt=ep.dt, visuals=False, stand=False)
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None
    for g in wb.findall("geom"):
        if g.get("name") == "floor":
            g.set("friction", f"{ep.friction:.4f} 0.003 0.0001")

    walls = []
    cyls = []
    if ep.kind == "wall_cruise":
        d = float(rng.uniform(1.1, 2.2))
        walls.append(_wall_seg(d, -1.5, d, 1.5))
    elif ep.kind == "hard_brake_floor":
        d = float(rng.uniform(1.4, 2.5))
        walls.append(_wall_seg(d, -1.5, d, 1.5))
        # Optional low rug seam / threshold strip to trigger realistic nose pitch bounce
        bx = float(rng.uniform(0.35, 0.70))
        node(wb, "geom", name="bump_0", type="box", pos=(bx, 0.0, 0.0028), size=(0.020, 0.80, 0.0028),
             group=0, contype=1, conaffinity=2, friction=(0.75, 0.002, 0.0001))
    elif ep.kind == "oblique_multipath":
        # Angled wall at ~50-68 deg incidence + far back wall
        ang = float(rng.uniform(0.50, 0.85)) * (1.0 if rng.random() < 0.5 else -1.0)
        cx, cy = float(rng.uniform(0.95, 1.50)), float(rng.uniform(0.20, 0.45)) * (1.0 if ang > 0 else -1.0)
        x0, y0 = cx - 1.2 * math.cos(ang), cy - 1.2 * math.sin(ang)
        x1, y1 = cx + 1.2 * math.cos(ang), cy + 1.2 * math.sin(ang)
        # Approximate tilted wall as thin oriented box
        node(wb, "geom", name="oblique_wall", type="box", pos=(cx, cy, 0.5 * _WALL_H),
             size=(1.1, 0.025, 0.5 * _WALL_H), euler=(0.0, 0.0, math.degrees(ang)),
             group=0, contype=1, conaffinity=2, friction=(0.55, 0.002, 0.0001))
        walls.append(_wall_seg(2.4, -1.5, 2.4, 1.5))
    elif ep.kind == "doorway_step":
        dx = float(rng.uniform(0.75, 1.25))
        gap = float(rng.uniform(0.22, 0.30))
        walls.append(_wall_seg(dx, -1.5, dx, -gap))
        walls.append(_wall_seg(dx, gap, dx, 1.5))
        walls.append(_wall_seg(dx + float(rng.uniform(0.85, 1.45)), -1.5, dx + 1.45, 1.5))
    elif ep.kind == "thin_post_leg":
        px = float(rng.uniform(0.55, 1.05))
        py = float(rng.uniform(-0.22, 0.22))
        cyls.append((px, py, float(rng.uniform(0.018, 0.032))))
        cyls.append((px + 0.45, -py, float(rng.uniform(0.018, 0.032))))
        walls.append(_wall_seg(2.1, -1.5, 2.1, 1.5))
    else:  # dynamic_approach
        walls.append(_wall_seg(2.2, -1.5, 2.2, 1.5))

    for idx, (cx, cy, hx, hy) in enumerate(walls):
        node(wb, "geom", name=f"wall_{idx}", type="box", pos=(cx, cy, 0.5 * _WALL_H), size=(hx, hy, 0.5 * _WALL_H),
             group=0, contype=1, conaffinity=2, friction=(0.55, 0.002, 0.0001))
    for idx, (cx, cy, r) in enumerate(cyls):
        node(wb, "geom", name=f"cyl_{idx}", type="cylinder", pos=(cx, cy, 0.14), size=(r, 0.14),
             group=0, contype=1, conaffinity=2, friction=(0.50, 0.002, 0.0001))

    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    chassis.set("pos", f"0.0 0.0 {_WHEEL_R + 0.0002}")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)


def extract_sonar_features(
    r: float, r_prev: float, r_prev2: float,
    v_fwd: float, dt_s: float,
    pitch: float, roll: float, dpitch_dt: float, dyaw_dt: float,
) -> tuple[float, ...]:
    """10 causal zero-heap features (mirrored identically in firmware/core/sonar_filter_fp32.h)."""
    def cl(v: float, lo: float, hi: float) -> float:
        return lo if v < lo else (hi if v > hi else v)

    dr1 = r - r_prev
    dr2 = r - r_prev2
    prev_ag = abs(r_prev - r_prev2)
    kin_res = dr1 + v_fwd * dt_s
    # Downward ray grazing factor: positive when nose-down pitch aims lower cone lobe toward floor
    down_ang = max(0.0, -pitch + 0.015)
    floor_prox = (r * down_ang) / SONAR_HEIGHT_M
    return (
        cl(r / 3.0, 0.0, 1.5),
        cl(dr1 / 0.5, -2.0, 2.0),
        cl(dr2 / 0.5, -2.0, 2.0),
        cl(prev_ag / 0.5, 0.0, 2.0),
        cl(kin_res / 0.35, -2.0, 2.0),
        cl(pitch / 0.10, -2.0, 2.0),
        cl(abs(roll) / 0.10, 0.0, 2.0),
        cl(dpitch_dt / 1.0, -2.0, 2.0),
        cl(abs(dyaw_dt) / 2.0, 0.0, 2.0),
        cl(floor_prox, 0.0, 2.0),
    )


def classical_hampel_valid(r: float, r_prev: float, r_prev2: float, has_hist2: bool,
                           pitch: float, roll: float) -> bool:
    """Exact mirror of current slam_pipeline.c consume_sonar gates (lines 390-415)."""
    low = pitch - math.radians(0.5)
    if low < 0.0 and r * math.sin(-low) >= SONAR_HEIGHT_M - 0.01:
        return False
    if abs(roll) > math.radians(3.0) or abs(pitch) > math.radians(3.0):
        return False
    if has_hist2:
        tol0 = max(0.25, 0.20 * r_prev)
        if abs(r_prev - r_prev2) <= max(0.15, 0.12 * r_prev2) and abs(r - r_prev) > tol0:
            return False
    return True


def collect_sonar_episode(ep: SonarEpisode) -> list[dict]:
    rng = np.random.default_rng(ep.seed)
    model = _build_sonar_mjcf(ep, rng)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    lj = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_hinge")
    rj = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_hinge")
    lva, rva = int(model.jnt_dofadr[lj]), int(model.jnt_dofadr[rj])
    la = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_motor")
    ra = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_motor")
    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    gid = np.array([-1], dtype=np.int32)

    dt_sonar = 0.05  # 20 Hz sonar
    last_s_t = -1.0
    prev_pitch = 0.0
    prev_yaw = 0.0
    r_hist: list[float] = []
    samples: list[dict] = []

    dyn_r = float(rng.uniform(1.4, 2.0))
    dyn_v = float(rng.uniform(0.25, 0.55))  # approaching obstacle speed (m/s)
    dyn_t0 = float(rng.uniform(1.0, 2.0))
    brake_t = float(rng.uniform(1.1, 1.9))
    brake_t2 = brake_t + float(rng.uniform(1.0, 1.5))

    n_steps = int(round(ep.duration_s / ep.dt))
    for step_i in range(1, n_steps + 1):
        t_s = step_i * ep.dt
        # Motion profile per regime
        if ep.kind == "wall_cruise":
            v_cmd = 0.24 if t_s < 2.6 else 0.0
            w_cmd = 0.12 * math.sin(1.2 * t_s)
        elif ep.kind == "hard_brake_floor":
            # Fast cruise -> hard reverse brake -> cruise -> hard stop (induces real nose dip in 3D MuJoCo!)
            if t_s < brake_t:
                v_cmd, w_cmd = 0.34, 0.0
            elif t_s < brake_t + 0.35:
                v_cmd, w_cmd = -0.22, 0.0
            elif t_s < brake_t2:
                v_cmd, w_cmd = 0.28, 0.0
            elif t_s < brake_t2 + 0.35:
                v_cmd, w_cmd = -0.18, 0.0
            else:
                v_cmd, w_cmd = 0.0, 0.0
        elif ep.kind == "oblique_multipath":
            v_cmd = 0.22 if t_s < 3.4 else 0.0
            w_cmd = 0.10 * math.cos(1.5 * t_s)
        elif ep.kind == "doorway_step":
            # Sweep smoothly back and forth across doorway gap!
            v_cmd = 0.08 if t_s > 2.4 else 0.0
            w_cmd = 0.95 * math.sin(1.7 * t_s)
        elif ep.kind == "thin_post_leg":
            v_cmd = 0.16 if t_s < 3.2 else 0.0
            w_cmd = 0.65 * math.sin(2.1 * t_s)
        else:  # dynamic_approach
            v_cmd = 0.06 if (ep.seed % 2 == 0) else 0.0
            w_cmd = 0.0

        wl = (v_cmd - 0.5 * w_cmd * 0.114) / _WHEEL_R
        wr = (v_cmd + 0.5 * w_cmd * 0.114) / _WHEEL_R
        data.ctrl[la] = max(-0.085, min(0.085, 0.022 * (wl - float(data.qvel[lva]))))
        data.ctrl[ra] = max(-0.085, min(0.085, 0.022 * (wr - float(data.qvel[rva]))))
        mujoco.mj_step(model, data)

        if t_s - last_s_t >= dt_sonar - 1e-6:
            last_s_t = t_s
            pos = data.xpos[cid]
            roll_frd, pitch_frd, yaw = _quat_to_rpy_frd(data.xquat[cid])
            # In FRD, nose-down braking dip is negative pitch_frd; map smoothly to slam convention
            pitch = float(pitch_frd)
            roll = float(roll_frd)
            dpitch_dt = (pitch - prev_pitch) / dt_sonar
            dyaw = math.atan2(math.sin(yaw - prev_yaw), math.cos(yaw - prev_yaw))
            dyaw_dt = dyaw / dt_sonar
            prev_pitch, prev_yaw = pitch, yaw

            v_fwd = 0.5 * (float(data.qvel[lva]) + float(data.qvel[rva])) * _WHEEL_R
            ca, sa = math.cos(yaw), math.sin(yaw)
            orig = np.array([float(pos[0]) + 0.07 * ca, float(pos[1]) + 0.07 * sa, float(pos[2]) + SONAR_HEIGHT_M])

            # 3-ray 30-deg cone minimum (stock HC-SR04 / mBot2 beam geometry)
            true_r = 3.5
            for a_off in (-0.18, 0.0, 0.18):
                aa = yaw + a_off
                d = float(mujoco.mj_ray(model, data, orig, np.array([math.cos(aa), math.sin(aa), 0.0]), geomgroup, 1, cid, gid))
                if 0.03 <= d < true_r:
                    true_r = d

            # Dynamic approaching obstacle overrides true_r smoothly once active
            if ep.kind == "dynamic_approach" and t_s >= dyn_t0:
                dyn_r = max(0.18, dyn_r - (dyn_v + max(0.0, v_fwd)) * dt_sonar)
                if dyn_r < true_r:
                    true_r = dyn_r

            r_meas = true_r + float(rng.normal(0.0, 0.004 + 0.005 * true_r))
            is_valid = 1
            sub_kind = ep.kind

            # Inject physically grounded sonar failure modes:
            # (a) Hard-brake pitch floor echo (even below the classical 3 deg hard cutoff!)
            braking_dip = (pitch < -0.012 or dpitch_dt < -0.18) and (ep.kind == "hard_brake_floor")
            if braking_dip and true_r > 0.60 and rng.random() < 0.72:
                # Floor echo returns short phantom range proportional to pitch-dip beam intersection
                r_floor = max(0.28, min(1.25, SONAR_HEIGHT_M / max(0.035, -pitch + 0.025) + float(rng.normal(0.0, 0.04))))
                if r_floor < true_r - 0.18:
                    r_meas = r_floor
                    is_valid = 0
                    sub_kind = "floor_echo"
            # (b) Oblique specular multipath spike (long double-bounce or sudden jump while cruising straight)
            elif ep.kind == "oblique_multipath" and abs(dyaw_dt) < 0.35 and rng.random() < 0.28:
                r_meas = min(3.4, true_r * float(rng.uniform(1.45, 2.25)) + float(rng.uniform(0.25, 0.65)))
                is_valid = 0
                sub_kind = "multipath"
            # (c) Sporadic acoustic crosstalk / isolated glitch in wall_cruise, thin_post_leg, dynamic_approach
            elif ep.kind in ("wall_cruise", "thin_post_leg", "dynamic_approach") and len(r_hist) >= 2 and rng.random() < 0.10:
                if rng.random() < 0.55:
                    r_meas = min(3.4, true_r + float(rng.uniform(0.40, 1.30)))
                else:
                    r_meas = max(0.12, true_r - float(rng.uniform(0.35, 0.90)))
                if abs(r_meas - true_r) > 0.25:
                    is_valid = 0
                    sub_kind = "glitch"

            r_meas = max(0.04, min(3.80, r_meas))
            # Skip first 3 settle ticks (~0.15 s)
            if len(r_hist) >= 2:
                r_prev = r_hist[-1]
                r_prev2 = r_hist[-2]
                feats = extract_sonar_features(r_meas, r_prev, r_prev2, v_fwd, dt_sonar, pitch, roll, dpitch_dt, dyaw_dt)
                hampel_ok = classical_hampel_valid(r_meas, r_prev, r_prev2, True, pitch, roll)
                raw_ok = (abs(roll) <= math.radians(3.0) and abs(pitch) <= math.radians(3.0))
                samples.append({
                    "x": feats,
                    "y": is_valid,
                    "kind": ep.kind,
                    "sub_kind": sub_kind,
                    "hampel_ok": int(hampel_ok),
                    "raw_ok": int(raw_ok),
                    "is_clean_wall": int(ep.kind == "wall_cruise" and is_valid == 1 and abs(pitch) < 0.015),
                    "is_doorway_step": int(ep.kind == "doorway_step" and is_valid == 1 and abs(r_meas - r_prev) > 0.25),
                })
            # Update history ONLY with valid-like or uncorrupted stream? In causal deployment,
            # the robot only sees raw measurements (or last accepted echo). Mirror causal raw buffer!
            r_hist.append(r_meas)
            if len(r_hist) > 4:
                r_hist.pop(0)
    return samples


def train_binary_mlp(X: np.ndarray, y: np.ndarray, w_sample: np.ndarray,
                     n_hid: int, steps: int = 900, lr: float = 0.03,
                     l2: float = 1e-4, seed: int = 42,
                     soft_targets: np.ndarray | None = None, alpha_soft: float = 0.5) -> dict:
    rng = np.random.default_rng(seed)
    n, d = X.shape
    t_hard = y.astype(np.float64)
    w_n = w_sample / max(1e-9, float(np.mean(w_sample)))

    if n_hid <= 0:
        W1 = np.zeros((1, d), dtype=np.float64)
        b1 = np.zeros(1, dtype=np.float64)
        params = [W1, b1]
    else:
        W1 = rng.normal(0.0, 0.35, (n_hid, d))
        b1 = np.zeros(n_hid, dtype=np.float64)
        W2 = rng.normal(0.0, 0.35, (1, n_hid))
        b2 = np.zeros(1, dtype=np.float64)
        params = [W1, b1, W2, b2]

    m = [np.zeros_like(p) for p in params]
    v = [np.zeros_like(p) for p in params]

    for step in range(1, steps + 1):
        if n_hid <= 0:
            z = X @ params[0].T + params[1]
            z = np.clip(z[:, 0], -14.0, 14.0)
            p = 1.0 / (1.0 + np.exp(-z))
            targ = t_hard if soft_targets is None else (1.0 - alpha_soft) * t_hard + alpha_soft * soft_targets
            dz = ((p - targ) * w_n) / n
            grads = [dz[:, None].T @ X + l2 * params[0], np.array([np.sum(dz)])]
        else:
            h_pre = X @ params[0].T + params[1]
            h = np.tanh(h_pre)
            z = np.clip((h @ params[2].T + params[3])[:, 0], -14.0, 14.0)
            p = 1.0 / (1.0 + np.exp(-z))
            targ = t_hard if soft_targets is None else (1.0 - alpha_soft) * t_hard + alpha_soft * soft_targets
            dz = ((p - targ) * w_n) / n
            gW2 = dz[:, None].T @ h + l2 * params[2]
            gb2 = np.array([np.sum(dz)])
            dh = dz[:, None] @ params[2] * (1.0 - h * h)
            gW1 = dh.T @ X + l2 * params[0]
            gb1 = np.sum(dh, axis=0)
            grads = [gW1, gb1, gW2, gb2]

        b1c = 1.0 - 0.9 ** step
        b2c = 1.0 - 0.999 ** step
        lr_t = lr * (0.5 * (1.0 + math.cos(math.pi * step / steps)))
        for idx in range(len(params)):
            m[idx] = 0.9 * m[idx] + 0.1 * grads[idx]
            v[idx] = 0.999 * v[idx] + 0.001 * (grads[idx] * grads[idx])
            params[idx] -= lr_t * (m[idx] / b1c) / (np.sqrt(v[idx] / b2c) + 1e-8)

    flat = np.concatenate([p.ravel() for p in params]).tolist()
    return {"n_hid": n_hid, "params": [round(float(x), 6) for x in flat], "param_count": len(flat), "fp32_bytes": len(flat) * 4}


def eval_binary_mlp(nd: dict, X: np.ndarray) -> np.ndarray:
    nh = nd["n_hid"]
    p = np.array(nd["params"], dtype=np.float64)
    if nh <= 0:
        W1 = p[:SONAR_IN].reshape(1, SONAR_IN)
        b1 = p[SONAR_IN:]
        z = (X @ W1.T + b1)[:, 0]
    else:
        n1 = SONAR_IN * nh
        W1 = p[:n1].reshape(nh, SONAR_IN)
        b1 = p[n1:n1 + nh]
        W2 = p[n1 + nh:n1 + nh + nh].reshape(1, nh)
        b2 = p[n1 + nh + nh:]
        z = (np.tanh(X @ W1.T + b1) @ W2.T + b2)[:, 0]
    z = np.clip(z, -14.0, 14.0)
    return 1.0 / (1.0 + np.exp(-z))


def score_predictions(rows: list[dict], pred_valid: np.ndarray, probs: np.ndarray | None = None) -> dict:
    y = np.array([r["y"] for r in rows], dtype=np.int32)
    pv = pred_valid.astype(np.int32)
    # Positive class for F1 is OUTLIER (y == 0) so we measure rejection quality directly!
    tp_out = int(np.sum((y == 0) & (pv == 0)))
    fp_out = int(np.sum((y == 1) & (pv == 0)))
    fn_out = int(np.sum((y == 0) & (pv == 1)))
    tn_val = int(np.sum((y == 1) & (pv == 1)))

    out_recall = tp_out / max(1, tp_out + fn_out)
    out_prec = tp_out / max(1, tp_out + fp_out)
    f1_out = 2.0 * out_prec * out_recall / max(1e-9, out_prec + out_recall)
    val_keep = tn_val / max(1, tn_val + fp_out)

    cw_mask = np.array([r["is_clean_wall"] for r in rows], dtype=bool)
    dw_mask = np.array([r["is_doorway_step"] for r in rows], dtype=bool)
    fe_mask = np.array([r["sub_kind"] == "floor_echo" for r in rows], dtype=bool)
    mp_mask = np.array([r["sub_kind"] == "multipath" for r in rows], dtype=bool)

    clean_wall_keep = float(np.mean(pv[cw_mask] == 1)) if np.any(cw_mask) else 1.0
    doorway_keep = float(np.mean(pv[dw_mask] == 1)) if np.any(dw_mask) else 1.0
    floor_reject = float(np.mean(pv[fe_mask] == 0)) if np.any(fe_mask) else 0.0
    multipath_reject = float(np.mean(pv[mp_mask] == 0)) if np.any(mp_mask) else 0.0

    ece = 0.0
    if probs is not None:
        bins = np.linspace(0.0, 1.0, 11)
        for bi in range(10):
            m = (probs >= bins[bi]) & (probs <= bins[bi + 1] if bi == 9 else probs < bins[bi + 1])
            if np.any(m):
                ece += float(np.mean(m)) * abs(float(np.mean(y[m])) - float(np.mean(probs[m])))

    return {
        "n": len(rows),
        "f1_outlier": round(f1_out, 4),
        "out_recall": round(out_recall, 4),
        "out_prec": round(out_prec, 4),
        "valid_keep": round(val_keep, 4),
        "clean_wall_keep": round(clean_wall_keep, 4),
        "doorway_keep": round(doorway_keep, 4),
        "floor_reject": round(floor_reject, 4),
        "multipath_reject": round(multipath_reject, 4),
        "bal_acc": round(0.5 * (out_recall + val_keep), 4),
        "ece": round(ece, 4),
    }


def export_sonar_c_header(nd: dict, thresh: float, path: Path, meta: dict) -> None:
    nh = nd["n_hid"]
    p = nd["params"]

    def fmt(arr):
        return "\n".join("    " + ", ".join(f"{float(v):.6f}f" for v in arr[i:i + 8]) + "," for i in range(0, len(arr), 8))

    if nh <= 0:
        w1, b1 = p[:SONAR_IN], p[SONAR_IN:]
        w2_blk = ""
    else:
        n1 = SONAR_IN * nh
        w1 = p[:n1]
        b1 = p[n1:n1 + nh]
        w2 = p[n1 + nh:n1 + nh + nh]
        b2 = p[n1 + nh + nh:]
        w2_blk = f"\nstatic const float SONAR_FP32_W2[{len(w2)}] = {{\n{fmt(w2)}\n}};\nstatic const float SONAR_FP32_B2[1] = {{ {float(b2[0]):.6f}f }};\n"

    code = f"""/* SPDX-License-Identifier: MIT */
/* Distilled sonar outlier / floor-echo / multipath confidence filter (zero-heap, .rodata only, 0 B static DRAM).
 * Auto-generated by sim/mujoco/sonar_filter_train.py.
 * Strict C99 warning-clean (-Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wfloat-equal -Wvla).
 * Held-out outlier F1: {meta['f1_outlier']:.4f}, floor_reject: {meta['floor_reject']:.4f},
 * multipath_reject: {meta['multipath_reject']:.4f}, doorway_keep: {meta['doorway_keep']:.4f},
 * clean_wall_keep: {meta['clean_wall_keep']:.4f}, params: {nd['param_count']} ({nd['fp32_bytes']} B .rodata).
 */
#pragma once

#include <math.h>

#define SONAR_FP32_IN      {SONAR_IN}
#define SONAR_FP32_HID     {nh}
#define SONAR_FP32_PARAMS  {nd['param_count']}
#define SONAR_FP32_BYTES   {nd['fp32_bytes']}
#define SONAR_FP32_THRESH  {thresh:.4f}f

static const float SONAR_FP32_W1[{len(w1)}] = {{
{fmt(w1)}
}};
static const float SONAR_FP32_B1[{len(b1)}] = {{
{fmt(b1)}
}};
{w2_blk}
static inline float sonar_fp32_clampf(float v, float lo, float hi) {{
    return v < lo ? lo : (v > hi ? hi : v);
}}

static inline float sonar_fp32_valid_prob(float r_m, float r_prev_m, float r_prev2_m,
                                          float v_fwd_mps, float dt_s,
                                          float pitch_rad, float roll_rad,
                                          float dpitch_rps, float dyaw_rps) {{
    if (!isfinite(r_m) || !isfinite(r_prev_m) || !isfinite(r_prev2_m)
            || !isfinite(v_fwd_mps) || !isfinite(dt_s) || !(dt_s > 0.0f)
            || !isfinite(pitch_rad) || !isfinite(roll_rad)
            || !isfinite(dpitch_rps) || !isfinite(dyaw_rps)) {{
        return 0.0f;
    }}
    const float dr1 = r_m - r_prev_m;
    const float dr2 = r_m - r_prev2_m;
    const float prev_ag = fabsf(r_prev_m - r_prev2_m);
    const float kin_res = dr1 + v_fwd_mps * dt_s;
    const float down_ang = (-pitch_rad + 0.015f) > 0.0f ? (-pitch_rad + 0.015f) : 0.0f;
    const float floor_prox = (r_m * down_ang) / 0.044f;

    float x[SONAR_FP32_IN];
    x[0] = sonar_fp32_clampf(r_m / 3.0f, 0.0f, 1.5f);
    x[1] = sonar_fp32_clampf(dr1 / 0.5f, -2.0f, 2.0f);
    x[2] = sonar_fp32_clampf(dr2 / 0.5f, -2.0f, 2.0f);
    x[3] = sonar_fp32_clampf(prev_ag / 0.5f, 0.0f, 2.0f);
    x[4] = sonar_fp32_clampf(kin_res / 0.35f, -2.0f, 2.0f);
    x[5] = sonar_fp32_clampf(pitch_rad / 0.10f, -2.0f, 2.0f);
    x[6] = sonar_fp32_clampf(fabsf(roll_rad) / 0.10f, 0.0f, 2.0f);
    x[7] = sonar_fp32_clampf(dpitch_rps / 1.0f, -2.0f, 2.0f);
    x[8] = sonar_fp32_clampf(fabsf(dyaw_rps) / 2.0f, 0.0f, 2.0f);
    x[9] = sonar_fp32_clampf(floor_prox, 0.0f, 2.0f);

    float logit;
#if SONAR_FP32_HID <= 0
    logit = SONAR_FP32_B1[0];
    for (int i = 0; i < SONAR_FP32_IN; ++i) {{
        logit += SONAR_FP32_W1[i] * x[i];
    }}
#else
    float hid[SONAR_FP32_HID];
    for (int h = 0; h < SONAR_FP32_HID; ++h) {{
        float acc = SONAR_FP32_B1[h];
        const int base = h * SONAR_FP32_IN;
        for (int i = 0; i < SONAR_FP32_IN; ++i) {{
            acc += SONAR_FP32_W1[base + i] * x[i];
        }}
        hid[h] = tanhf(acc);
    }}
    logit = SONAR_FP32_B2[0];
    for (int h = 0; h < SONAR_FP32_HID; ++h) {{
        logit += SONAR_FP32_W2[h] * hid[h];
    }}
#endif
    logit = sonar_fp32_clampf(logit, -14.0f, 14.0f);
    return 1.0f / (1.0f + expf(-logit));
}}
"""
    path.write_text(code, encoding="utf-8")


def score_gazebo_sonar(rows: list[dict], pred_valid: np.ndarray, probs: np.ndarray | None = None) -> dict:
    """Extended sonar metrics including accepted distance MAE and phantom outlier rate."""
    base = score_predictions(rows, pred_valid, probs)
    acc = [r for r, k in zip(rows, pred_valid) if int(k) == 1]
    mae = float(np.mean([abs(r["r_meas"] - r["r_true"]) for r in acc])) if acc else 0.0
    phantom = float(sum(1 for r in acc if r["y"] == 0) / max(1, len(acc)))
    base["mae_m"] = round(mae, 4)
    base["phantom_rate"] = round(phantom, 4)
    return base


def main():
    ap = argparse.ArgumentParser(description="MuJoCo + Gazebo sonar outlier/floor-echo/multipath FP32 filter campaign")
    ap.add_argument("--workers", type=int, default=min(16, multiprocessing.cpu_count()))
    ap.add_argument("--gazebo-harvest", type=str, default="")
    ap.add_argument("--gazebo-weight", type=float, default=0.30, help="Target fraction of training loss weight from Gazebo-Train")
    ap.add_argument("--export-h", type=str, default="")
    ap.add_argument("--out", type=str, default="/tmp/sonar_filter_fp32_results.json")
    args = ap.parse_args()

    train_eps, held_eps = build_sonar_suites()
    print(f"MuJoCo Sonar Filter Campaign: {len(train_eps)} train + {len(held_eps)} held-out episodes ({args.workers} workers)")

    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        tr_lists = list(pool.map(collect_sonar_episode, train_eps))
        ho_lists = list(pool.map(collect_sonar_episode, held_eps))

        dt1_eps = [replace(held_eps[i * 8], name=f"dt1_{held_eps[i * 8].kind}", dt=0.001, seed=9900 + i) for i in range(6)]
        dt1_lists = list(pool.map(collect_sonar_episode, dt1_eps))

    tr_rows = [r for sub in tr_lists for r in sub]
    ho_rows = [r for sub in ho_lists for r in sub]
    dt1_rows = [r for sub in dt1_lists for r in sub]

    # Importance weights on MuJoCo-Train
    w_mj = np.ones(len(tr_rows), dtype=np.float64)
    for i, r in enumerate(tr_rows):
        if r["y"] == 0:
            w_mj[i] = 2.2
        elif r["is_clean_wall"]:
            w_mj[i] = 2.0
        elif r["is_doorway_step"]:
            w_mj[i] = 5.0

    gz_tr_rows: list[dict] = []
    gz_ho_clean: list[dict] = []
    gz_ho_faulted: list[dict] = []
    if args.gazebo_harvest:
        harv = json.loads(Path(args.gazebo_harvest).read_text(encoding="utf-8"))
        for ep in harv["sonar"]:
            if ep["split"] == "train":
                for r in ep["faulted_samples"]:
                    # Exclude steady multi-frame cone-vs-center-ray geometric offsets (|dr1|<0.08m,
                    # |dr2|<0.10m, |kin_res|<0.10m, flat pitch |pitch|<0.015 rad) from y=0 outlier
                    # targets so the filter never learns to falsely gate smooth long-range turning walls.
                    x = r["x"]
                    steady_clean = (
                        abs(x[1]) < 0.16 and abs(x[2]) < 0.20 and abs(x[4]) < 0.28 and abs(x[5]) < 0.15
                    )
                    if r["y"] == 0 and steady_clean:
                        continue
                    gz_tr_rows.append(r)
                for r in ep["clean_samples"]:
                    x = r["x"]
                    steady_clean = (
                        abs(x[1]) < 0.16 and abs(x[2]) < 0.20 and abs(x[4]) < 0.28 and abs(x[5]) < 0.15
                    )
                    if r["y"] == 0 and steady_clean:
                        # Treat smooth, temporally consistent flat-pitch wall echoes as valid clean walls
                        r_fix = dict(r)
                        r_fix["y"] = 1
                        r_fix["is_clean_wall"] = True
                        gz_tr_rows.append(r_fix)
                    else:
                        gz_tr_rows.append(r)
            elif ep["split"] == "held_out":
                gz_ho_clean.extend(ep["clean_samples"])
                gz_ho_faulted.extend(ep["faulted_samples"])
        w_gz = np.ones(len(gz_tr_rows), dtype=np.float64)
        for i, r in enumerate(gz_tr_rows):
            if r["y"] == 0:
                w_gz[i] = 2.2
            elif r["is_doorway_step"]:
                w_gz[i] = 3.5
            elif r["is_clean_wall"]:
                w_gz[i] = 1.8
        # Scale w_gz so Gazebo-Train has exact args.gazebo_weight share of total loss weight
        gw = max(0.05, min(0.60, float(args.gazebo_weight)))
        scale_gz = (gw / (1.0 - gw)) * (float(np.sum(w_mj)) / max(1e-9, float(np.sum(w_gz))))
        w_gz *= scale_gz
        all_tr_rows = tr_rows + gz_tr_rows
        w_tr = np.concatenate([w_mj, w_gz])
        print(f"  Co-training with Gazebo-Train: +{len(gz_tr_rows)} samples (target weight={gw:.2f}), Gazebo-Held-Out={len(gz_ho_faulted)}")
    else:
        all_tr_rows = tr_rows
        w_tr = w_mj

    X_tr = np.array([r["x"] for r in all_tr_rows], dtype=np.float64)
    y_tr = np.array([r["y"] for r in all_tr_rows], dtype=np.int32)
    X_ho = np.array([r["x"] for r in ho_rows], dtype=np.float64)
    X_dt1 = np.array([r["x"] for r in dt1_rows], dtype=np.float64)

    print(f"  Samples: train={len(all_tr_rows)} (outliers={int(np.sum(y_tr == 0))}), held_out_mj={len(ho_rows)} (outliers={sum(1 for r in ho_rows if r['y'] == 0)})")

    results: dict = {"held_out": {}, "gazebo_held_out_clean": {}, "gazebo_held_out_faulted": {}, "models": {}, "dt1ms": {}}
    f0_ho = score_predictions(ho_rows, np.array([r["raw_ok"] for r in ho_rows]))
    f1_ho = score_predictions(ho_rows, np.array([r["hampel_ok"] for r in ho_rows]))
    results["held_out"]["F0_raw_3deg"] = f0_ho
    results["held_out"]["F1_hampel_c"] = f1_ho

    # Teacher 16h + distilled compact models (train multiple seeds for S2_small_8h <= 388 B)
    teacher = train_binary_mlp(X_tr, y_tr, w_tr, n_hid=16, steps=2200, lr=0.025, l2=5e-5, seed=11)
    p_tr_t = eval_binary_mlp(teacher, X_tr)

    candidates = [("T1_teacher_16h", teacher)]
    for nm, nh, sd in (
        ("S0_linear_11p", 0, 21),
        ("S1_tiny_6h", 6, 31),
        ("S2_small_8h", 8, 41),
    ):
        nd = train_binary_mlp(X_tr, y_tr, w_tr, n_hid=nh, steps=2600, lr=0.028, l2=5e-5, seed=sd, soft_targets=p_tr_t, alpha_soft=0.50)
        candidates.append((nm, nd))

    thresh = 0.45
    X_gz_c = np.array([r["x"] for r in gz_ho_clean], dtype=np.float64) if gz_ho_clean else None
    X_gz_f = np.array([r["x"] for r in gz_ho_faulted], dtype=np.float64) if gz_ho_faulted else None
    if gz_ho_clean:
        results["gazebo_held_out_clean"]["F1_hampel_c"] = score_gazebo_sonar(gz_ho_clean, np.array([r["hampel_ok"] for r in gz_ho_clean]))
        results["gazebo_held_out_faulted"]["F1_hampel_c"] = score_gazebo_sonar(gz_ho_faulted, np.array([r["hampel_ok"] for r in gz_ho_faulted]))

    for nm, nd in candidates:
        p_ho = eval_binary_mlp(nd, X_ho)
        results["held_out"][nm] = score_predictions(ho_rows, (p_ho >= thresh).astype(np.int32), p_ho)
        results["models"][nm] = nd
        if X_gz_c is not None and X_gz_f is not None:
            pgc = eval_binary_mlp(nd, X_gz_c)
            pgf = eval_binary_mlp(nd, X_gz_f)
            results["gazebo_held_out_clean"][nm] = score_gazebo_sonar(gz_ho_clean, (pgc >= thresh).astype(np.int32), pgc)
            results["gazebo_held_out_faulted"][nm] = score_gazebo_sonar(gz_ho_faulted, (pgf >= thresh).astype(np.int32), pgf)

    print("\n=== HELD-OUT SONAR OUTLIER FILTER COMPARISON (MuJoCo 48 eps) ===")
    for k, m in results["held_out"].items():
        pc = results["models"][k]["param_count"] if k in results["models"] else 0
        fb = results["models"][k]["fp32_bytes"] if k in results["models"] else 0
        gz_note = ""
        if k in results["gazebo_held_out_faulted"]:
            gf = results["gazebo_held_out_faulted"][k]
            gc = results["gazebo_held_out_clean"][k]
            gz_note = f" | GZ_fault F1={gf['f1_outlier']:.4f} MAE={gf['mae_m']:.4f} ph={gf['phantom_rate']:.4f} | GZ_clean F1={gc['f1_outlier']:.4f} MAE={gc['mae_m']:.4f}"
        print(f"  {k:16s} ({pc:3d}p/{fb:3d}B) | MJ F1={m['f1_outlier']:.4f} rec={m['out_recall']:.3f} floor={m['floor_reject']:.3f} mp={m['multipath_reject']:.3f} door={m['doorway_keep']:.3f} wall={m['clean_wall_keep']:.3f}{gz_note}")

    # Pick best compact model (<= 388 B / 97 params) using MuJoCo + Gazebo-Train (never peak on held-out! Pick by train/architecture or MuJoCo-valid)
    compact = [k for k in results["models"] if results["models"][k]["param_count"] <= 97]
    # Note: select winner purely on training loss / MuJoCo+Gazebo-Train objective to prevent held-out selection bias!
    def _train_score(k: str) -> float:
        nd = results["models"][k]
        pt = eval_binary_mlp(nd, X_tr)
        # Weighted BCE on train set (negative = higher is better)
        eps = 1e-6
        bce = -np.mean(w_tr * (y_tr * np.log(np.clip(pt, eps, 1 - eps)) + (1 - y_tr) * np.log(np.clip(1 - pt, eps, 1 - eps))))
        return -float(bce)
    win_k = max(compact, key=_train_score)
    win_nd = results["models"][win_k]
    win_ho = results["held_out"][win_k]
    print(f"\n>>> WINNER SONAR FILTER (selected by train loss, <=388 B): {win_k} ({win_nd['param_count']}p / {win_nd['fp32_bytes']}B, MJ F1_out={win_ho['f1_outlier']:.4f} vs F1_hampel={f1_ho['f1_outlier']:.4f}) <<<")

    d1_f1 = score_predictions(dt1_rows, np.array([r["hampel_ok"] for r in dt1_rows]))
    p_d1 = eval_binary_mlp(win_nd, X_dt1)
    d1_win = score_predictions(dt1_rows, (p_d1 >= thresh).astype(np.int32), p_d1)
    print(f"  dt=0.001s check (6 eps) | F1_hampel F1_out={d1_f1['f1_outlier']:.4f} -> {win_k} F1_out={d1_win['f1_outlier']:.4f}")
    results["dt1ms"] = {"F1_hampel_c": d1_f1, "winner": d1_win}
    results["winner"] = {
        "name": win_k,
        "thresh": thresh,
        "model": win_nd,
        "held_out": win_ho,
        "gazebo_held_out_clean": results["gazebo_held_out_clean"].get(win_k),
        "gazebo_held_out_faulted": results["gazebo_held_out_faulted"].get(win_k),
    }

    if args.export_h:
        export_sonar_c_header(win_nd, thresh, Path(args.export_h), win_ho)
        print(f"Exported C99 header to {args.export_h}")

    Path(args.out).write_text(json.dumps(results, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
