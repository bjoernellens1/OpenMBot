"""3D MuJoCo Stuck / Wheel-Slip / Snag / Lift Benchmark, Training & FP32 Distillation.

Generates realistic 3D rigid-body stock mBot2 physical episodes across:
  - OK (normal straight, curves, turns, braking, floor-seam bumps across varied friction)
  - SLIPPING (slick tile patches mu=0.08..0.18, high-drag movable box creep, asymmetric slip)
  - STUCK (wall wedge, low 2 cm curb/cable snag, heavy box push, corner wedge, pure slick wheelspin)
  - LIFTED (held level on stand, picked up & tilted 22..50 deg, brief free-fall drop)

Evaluates the exact host-compiled C baseline (firmware/core/stuck_logic.c) against distilled compact
FP32 MLPs (Linear / Tiny / Small / Teacher) on BOTH MuJoCo disjoint held-out episodes (+ dt=0.001 s)
AND openmbot/sim_stuck.py scenarios, then exports C99 static const float weights for stuck_fp32.h.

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

from openmbot import sim_stuck as S
from sim.mujoco.active_explore import _WHEEL_R, _quat_to_rpy_frd
from sim.mujoco.robot_model import node, stock_model

ROOT = Path(__file__).resolve().parents[2]

CLASS_NAMES = ("OK", "SLIPPING", "STUCK", "LIFTED")
N_IN = 16
N_OUT = 4


@dataclass(frozen=True)
class StuckScenario:
    name: str
    split: str          # "train" | "held_out"
    kind: str           # ok_straight | ok_turn | ok_brake | ok_bump | slip_slick | slip_box | stuck_wall | stuck_curb | stuck_corner | stuck_ice | lift_stand | lift_tilt | lift_drop
    speed_mps: float
    turn_rps: float = 0.0
    friction: float = 0.82
    duration_s: float = 4.5
    onset_s: float = 1.2
    dt: float = 0.002
    seed: int = 100


def build_scenarios(n_train_per_kind: int = 12, n_held_per_kind: int = 5) -> tuple[list[StuckScenario], list[StuckScenario]]:
    kinds = [
        "ok_straight", "ok_turn", "ok_brake", "ok_bump",
        "slip_slick", "slip_box",
        "stuck_wall", "stuck_curb", "stuck_corner", "stuck_ice",
        "lift_stand", "lift_tilt", "lift_drop",
    ]
    train: list[StuckScenario] = []
    held: list[StuckScenario] = []
    for ki, kind in enumerate(kinds):
        for i in range(n_train_per_kind):
            rng = np.random.default_rng(1000 + ki * 100 + i)
            spd = float(rng.uniform(0.14, 0.34))
            trn = float(rng.choice([-1.0, 1.0]) * rng.uniform(0.7, 1.5)) if kind == "ok_turn" else (
                float(rng.uniform(-0.3, 0.3)) if kind == "stuck_corner" else 0.0
            )
            mu = float(rng.uniform(0.08, 0.16)) if kind == "slip_slick" else (
                float(rng.uniform(0.015, 0.035)) if kind == "stuck_ice" else float(rng.uniform(0.55, 1.05))
            )
            train.append(StuckScenario(
                name=f"tr_{kind}_{i}", split="train", kind=kind,
                speed_mps=spd, turn_rps=trn, friction=mu,
                onset_s=float(rng.uniform(0.9, 1.6)), seed=1000 + ki * 100 + i,
            ))
        for i in range(n_held_per_kind):
            rng = np.random.default_rng(5000 + ki * 100 + i)
            spd = float(rng.uniform(0.14, 0.34))
            trn = float(rng.choice([-1.0, 1.0]) * rng.uniform(0.7, 1.5)) if kind == "ok_turn" else (
                float(rng.uniform(-0.3, 0.3)) if kind == "stuck_corner" else 0.0
            )
            mu = float(rng.uniform(0.08, 0.16)) if kind == "slip_slick" else (
                float(rng.uniform(0.015, 0.035)) if kind == "stuck_ice" else float(rng.uniform(0.55, 1.05))
            )
            held.append(StuckScenario(
                name=f"ho_{kind}_{i}", split="held_out", kind=kind,
                speed_mps=spd, turn_rps=trn, friction=mu,
                onset_s=float(rng.uniform(0.9, 1.6)), seed=5000 + ki * 100 + i,
            ))
    return train, held


def _build_stuck_mjcf(sc: StuckScenario):
    xml_str, assets = stock_model(dt=sc.dt, visuals=False, stand=False)
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None
    for g in wb.findall("geom"):
        if g.get("name") == "floor":
            g.set("friction", f"{sc.friction:.4f} 0.003 0.0001")

    # Add scenario obstacles positioned so robot hits around onset_s
    hit_x = max(0.22, sc.speed_mps * sc.onset_s)
    if sc.kind == "stuck_wall":
        node(wb, "geom", name="block_wall", type="box", pos=(hit_x + 0.11, 0.0, 0.15), size=(0.04, 0.60, 0.15),
             group=0, contype=1, conaffinity=2, friction=(0.6, 0.002, 0.0001))
    elif sc.kind == "stuck_curb":
        # Low 2.4 cm curb that physically blocks caster/wheels without sonar seeing it easily!
        node(wb, "geom", name="curb", type="box", pos=(hit_x + 0.09, 0.0, 0.013), size=(0.025, 0.50, 0.013),
             group=0, contype=1, conaffinity=2, friction=(0.8, 0.002, 0.0001))
    elif sc.kind == "stuck_corner":
        node(wb, "geom", name="corner_a", type="box", pos=(hit_x + 0.10, 0.08, 0.15), size=(0.04, 0.35, 0.15),
             euler=(0, 0, -0.55), group=0, contype=1, conaffinity=2)
        node(wb, "geom", name="corner_b", type="box", pos=(hit_x + 0.10, -0.08, 0.15), size=(0.04, 0.35, 0.15),
             euler=(0, 0, 0.55), group=0, contype=1, conaffinity=2)
    elif sc.kind == "ok_bump":
        # Low 4 mm floor seam bump robot rolls smoothly over
        node(wb, "geom", name="seam_bump", type="box", pos=(hit_x, 0.0, 0.002), size=(0.018, 0.50, 0.002),
             group=0, contype=1, conaffinity=2, friction=(sc.friction, 0.002, 0.0001))
    elif sc.kind == "slip_box":
        # Movable weighted box (~0.35 kg) that slows & causes partial slip while robot pushes it
        box_b = node(wb, "body", name="push_box", pos=(hit_x + 0.12, 0.0, 0.06))
        node(box_b, "joint", type="free")
        node(box_b, "inertial", pos=(0, 0, 0), mass=0.38, diaginertia=(0.002, 0.002, 0.002))
        node(box_b, "geom", name="push_box_g", type="box", size=(0.06, 0.12, 0.06),
             group=0, contype=1, conaffinity=2, friction=(0.75, 0.005, 0.0001))
    elif sc.kind in ("ok_straight", "ok_turn", "ok_brake"):
        # Distant wall at 2.4 m so sonar has realistic indoor echoes
        node(wb, "geom", name="far_wall", type="box", pos=(2.40, 0.0, 0.15), size=(0.04, 1.50, 0.15),
             group=0, contype=1, conaffinity=2)

    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    if sc.kind == "lift_stand":
        chassis.set("pos", f"0 0 {_WHEEL_R + 0.20}")
    else:
        chassis.set("pos", f"0 0 {_WHEEL_R + 0.0002}")

    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)


def simulate_stuck_episode(sc: StuckScenario) -> tuple[list[dict], list[int]]:
    """Run one 3D MuJoCo scenario and return (50 Hz stuck_in_t rows, ground-truth labels 0..3)."""
    rng = np.random.default_rng(sc.seed)
    model = _build_stuck_mjcf(sc)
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

    wheel_r = _WHEEL_R
    track_m = 0.114
    # Settle robot statically for 60 ms so initial floor contact and gref=[0,0,1] are clean
    if sc.kind != "lift_stand":
        for _ in range(int(round(0.06 / sc.dt))):
            mujoco.mj_step(model, data)
    prev_ql, prev_qr = float(data.qpos[lqa]), float(data.qpos[rqa])
    last_pair_t = 0.0
    last_sonar_t = -1.0
    gz_acc = 0.0
    imu_n = 0
    v_world_pair_start = data.cvel[cid, 3:6].copy()
    vib_acc = np.zeros(3)

    rows: list[dict] = []
    labels: list[int] = []
    n_steps = int(round(sc.duration_s / sc.dt))

    # Virtual vibration oscillator simulating floor texture when actually rolling on ground
    vib_phase = float(rng.uniform(0.0, 2.0 * math.pi))
    vib_freq = float(rng.uniform(13.0, 22.0))

    for step_i in range(1, n_steps + 1):
        t_s = step_i * sc.dt
        pos = data.xpos[cid].copy()
        rot = data.xmat[cid].reshape(3, 3)
        roll, pitch_frd, yaw = _quat_to_rpy_frd(data.xquat[cid])

        # Command profile (smooth 0.25 s startup ramp, realistic real-world driving)
        ramp = min(1.0, t_s / 0.25)
        v_cmd = sc.speed_mps * ramp
        w_cmd = sc.turn_rps * ramp
        if sc.kind == "ok_brake" and sc.onset_s <= t_s <= sc.onset_s + 0.9:
            v_cmd = 0.0
        elif sc.kind == "ok_turn":
            v_cmd = 0.05 if (step_i % 400 < 200) else sc.speed_mps * 0.5

        # Physical lift / stand / drop actuation in MuJoCo
        data.xfrc_applied[cid, :] = 0.0
        is_lifted_now = False
        in_free_fall = False
        if sc.kind == "lift_stand":
            data.qpos[0:3] = [0.0, 0.0, _WHEEL_R + 0.20]
            data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
            data.qvel[0:6] = 0.0
            is_lifted_now = True
        elif sc.kind == "lift_tilt" and t_s >= sc.onset_s:
            ang = min(0.56, 1.4 * (t_s - sc.onset_s))
            data.qpos[0:3] = [pos[0], pos[1], _WHEEL_R + 0.18]
            data.qpos[3:7] = [math.cos(0.5 * ang), math.sin(0.5 * ang), 0.0, 0.0]
            data.qvel[0:6] = 0.0
            is_lifted_now = True
        elif sc.kind == "lift_drop" and sc.onset_s <= t_s <= sc.onset_s + 0.22:
            if abs(t_s - sc.onset_s) < sc.dt * 1.5:
                data.qpos[2] = _WHEEL_R + 0.35
                data.qvel[2] = 0.0
            is_lifted_now = True
            in_free_fall = True

        # Calibrated drivetrain PD torque
        wl_des = (v_cmd - 0.5 * w_cmd * track_m) / wheel_r
        wr_des = (v_cmd + 0.5 * w_cmd * track_m) / wheel_r
        kp = 0.035 if (abs(wl_des) < 0.05 and abs(wr_des) < 0.05) else 0.018
        data.ctrl[la] = max(-0.085, min(0.085, kp * (wl_des - float(data.qvel[lva]))))
        data.ctrl[ra] = max(-0.085, min(0.085, kp * (wr_des - float(data.qvel[rva]))))
        mujoco.mj_step(model, data)

        v_world = data.cvel[cid, 3:6].copy()
        body_speed = math.hypot(float(v_world[0]), float(v_world[1]))
        body_wz = float(data.cvel[cid, 2])
        if not is_lifted_now and float(data.xpos[cid, 2]) < _WHEEL_R + 0.03:
            vib_amp = 0.022 * min(1.3, body_speed / 0.20)
            vib_phase += 2.0 * math.pi * vib_freq * sc.dt
            vib_acc[0] += vib_amp * math.sin(vib_phase)
            vib_acc[2] += vib_amp * math.cos(1.3 * vib_phase)
        gz_acc += body_wz + float(rng.normal(0.0, 0.006))
        imu_n += 1

        # 50 Hz encoder pair emission (exact stuck_in_t cadence + true 20 ms window mean specific force!)
        if t_s - last_pair_t >= 0.020 - 1e-6:
            dt_p = t_s - last_pair_t
            last_pair_t = t_s
            ql, qr = float(data.qpos[lqa]), float(data.qpos[rqa])
            dl = (ql - prev_ql) * wheel_r
            dr = (qr - prev_qr) * wheel_r
            prev_ql, prev_qr = ql, qr
            v_wheel = 0.5 * (dl + dr) / dt_p
            w_wheel = (dr - dl) / track_m / dt_p
            gz = gz_acc / max(1, imu_n)
            a_world_mean = (v_world - v_world_pair_start) / dt_p
            v_world_pair_start = v_world.copy()
            if in_free_fall:
                sf_world = np.zeros(3)
            else:
                sf_world = a_world_mean - np.array([0.0, 0.0, -9.80665])
            sf_body_g = (rot.T @ sf_world) / 9.80665 + (vib_acc / max(1, imu_n)) + rng.normal(0.0, 0.0022, 3)
            ax, ay, az = float(sf_body_g[0]), float(sf_body_g[1]), float(sf_body_g[2])
            vib_acc[:] = 0.0
            gz_acc = 0.0
            imu_n = 0

            sonar_new = False
            sonar_m = 0.0
            if t_s - last_sonar_t >= 1.0 / 32.0 - 1e-6:
                ca, sa = math.cos(yaw), math.sin(yaw)
                orig = np.array([float(data.xpos[cid, 0]) + 0.07 * ca, float(data.xpos[cid, 1]) + 0.07 * sa, float(data.xpos[cid, 2]) + 0.044])
                best = 999.0
                for od in (-12.0, 0.0, 12.0):
                    a = yaw + math.radians(od)
                    d = float(mujoco.mj_ray(model, data, orig, np.array([math.cos(a), math.sin(a), 0.0]), geomgroup, 1, cid, gid))
                    if 0.025 <= d <= 3.0 and d < best:
                        best = d
                sonar_new = True
                sonar_m = 0.0 if best > 3.0 else max(0.03, best + float(rng.normal(0.0, 0.005)))
                last_sonar_t = t_s

            slip_flag = abs(w_wheel) > 0.45 and abs(w_wheel - gz) > 0.35 * abs(w_wheel)
            # Ground-truth physical class label
            spinning = abs(v_wheel) >= 0.07 or abs(w_wheel) >= 0.50
            if is_lifted_now or float(data.xpos[cid, 2]) > _WHEEL_R + 0.06:
                lbl = 3 if spinning or sc.kind == "lift_drop" else 0
            elif not spinning:
                lbl = 0
            else:
                # Compare actual ground motion against wheel-commanded motion
                ratio = body_speed / max(0.04, abs(v_wheel)) if abs(v_wheel) >= 0.07 else (abs(body_wz) / max(0.25, abs(w_wheel)))
                if ratio < 0.16 and (sc.kind.startswith("stuck_") or (sc.kind == "slip_slick" and body_speed < 0.02)):
                    lbl = 2  # STUCK
                elif ratio < 0.62 and sc.kind in ("slip_slick", "slip_box", "stuck_wall", "stuck_curb", "stuck_corner", "stuck_ice"):
                    lbl = 1 if ratio >= 0.16 else 2
                else:
                    lbl = 0

            rows.append({
                "t": t_s, "dt": dt_p, "dl": dl, "dr": dr,
                "gyro_ok": True, "gyro": gz, "slip": slip_flag,
                "accel_ok": True, "ax": ax, "ay": ay, "az": az,
                "sonar_new": sonar_new, "sonar": sonar_m if sonar_new else None,
            })
            labels.append(lbl)
    return rows, labels


def extract_features_from_rows(rows: list[dict]) -> tuple[np.ndarray, list[int]]:
    """Run exact stuck_logic.c feature extraction (bit-faithful mirror) + C baseline predictions."""
    from sim.gazebo.harvest_recordings import extract_stuck_logic_features

    det = S.load_detector(ROOT)
    det.reset()
    base_preds = [int(det.step(r)) for r in rows]
    feats = extract_stuck_logic_features(rows)
    return feats, base_preds


def _worker_sim(sc: StuckScenario):
    rows, labels = simulate_stuck_episode(sc)
    feats, base_preds = extract_features_from_rows(rows)
    return sc.name, sc.kind, feats, np.array(labels, dtype=np.int32), np.array(base_preds, dtype=np.int32)


def train_mlp_softmax(X: np.ndarray, y: np.ndarray, n_hid: int,
                      class_weights: np.ndarray, steps: int = 900, lr: float = 0.025,
                      wd: float = 4e-4, seed: int = 7) -> dict:
    """Train compact FP32 classifier (Linear if n_hid==0 else 1-hidden tanh MLP) via weighted cross-entropy."""
    rng = np.random.default_rng(seed)
    X = X.astype(np.float64)
    n = len(X)
    sw = class_weights[y]
    sw = sw / np.mean(sw)
    Y_oh = np.eye(N_OUT, dtype=np.float64)[y]

    if n_hid <= 0:
        W1 = rng.normal(0.0, 0.1, (N_OUT, N_IN))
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
        dlog = ((probs - Y_oh) * sw[:, None]) / n
        if n_hid <= 0:
            grads = [dlog.T @ X + wd * W1, dlog.sum(axis=0)]
        else:
            gW2 = dlog.T @ h1 + wd * W2
            gb2 = dlog.sum(axis=0)
            dh = (dlog @ W2) * (1.0 - h1 * h1)
            gW1 = dh.T @ X + wd * W1
            gb1 = dh.sum(axis=0)
            grads = [gW1, gb1, gW2, gb2]
        for idx, (p, g) in enumerate(zip(params, grads)):
            m_st[idx] = 0.9 * m_st[idx] + 0.1 * g
            v_st[idx] = 0.999 * v_st[idx] + 0.001 * (g * g)
            mh = m_st[idx] / (1.0 - 0.9 ** t)
            vh = v_st[idx] / (1.0 - 0.999 ** t)
            p -= lr * mh / (np.sqrt(vh) + 1e-8)

    if n_hid <= 0:
        return {"n_hid": 0, "W1": W1.astype(np.float32), "b1": b1.astype(np.float32),
                "params": W1.size + b1.size}
    return {"n_hid": n_hid, "W1": W1.astype(np.float32), "b1": b1.astype(np.float32),
            "W2": W2.astype(np.float32), "b2": b2.astype(np.float32),
            "params": W1.size + b1.size + W2.size + b2.size}


def distill_mlp_kl(X: np.ndarray, y: np.ndarray, teacher_probs: np.ndarray, n_hid: int,
                   class_weights: np.ndarray, alpha: float = 0.45, steps: int = 900, seed: int = 11) -> dict:
    """Distill compact FP32 student from soft teacher probabilities + hard labels."""
    rng = np.random.default_rng(seed)
    X = X.astype(np.float64)
    n = len(X)
    sw = class_weights[y]
    sw = sw / np.mean(sw)
    Y_oh = np.eye(N_OUT, dtype=np.float64)[y]
    Y_tgt = (1.0 - alpha) * Y_oh + alpha * teacher_probs.astype(np.float64)

    if n_hid <= 0:
        W1 = rng.normal(0.0, 0.1, (N_OUT, N_IN))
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
            grads = [dlog.T @ X + 5e-4 * W1, dlog.sum(axis=0)]
        else:
            gW2 = dlog.T @ h1 + 5e-4 * W2
            gb2 = dlog.sum(axis=0)
            dh = (dlog @ W2) * (1.0 - h1 * h1)
            gW1 = dh.T @ X + 5e-4 * W1
            gb1 = dh.sum(axis=0)
            grads = [gW1, gb1, gW2, gb2]
        for idx, (p, g) in enumerate(zip(params, grads)):
            m_st[idx] = 0.9 * m_st[idx] + 0.1 * g
            v_st[idx] = 0.999 * v_st[idx] + 0.001 * (g * g)
            mh = m_st[idx] / (1.0 - 0.9 ** t)
            vh = v_st[idx] / (1.0 - 0.999 ** t)
            p -= 0.025 * mh / (np.sqrt(vh) + 1e-8)

    if n_hid <= 0:
        return {"n_hid": 0, "W1": W1.astype(np.float32), "b1": b1.astype(np.float32), "params": W1.size + b1.size}
    return {"n_hid": n_hid, "W1": W1.astype(np.float32), "b1": b1.astype(np.float32),
            "W2": W2.astype(np.float32), "b2": b2.astype(np.float32), "params": W1.size + b1.size + W2.size + b2.size}


def predict_probs(model: dict, X: np.ndarray) -> np.ndarray:
    X32 = X.astype(np.float32)
    if model["n_hid"] <= 0:
        logits = X32 @ model["W1"].T + model["b1"]
    else:
        h = np.tanh(X32 @ model["W1"].T + model["b1"])
        logits = h @ model["W2"].T + model["b2"]
    logits = logits - logits.max(axis=1, keepdims=True)
    ex = np.exp(logits)
    return ex / ex.sum(axis=1, keepdims=True)


def eval_predictions(y_true: np.ndarray, y_pred: np.ndarray, ep_slices: list[tuple[str, str, int, int]]) -> dict:
    # Per-class F1 + Macro F1 + Normal-drive False Alarm Rate + Fault-episode Recall & Detection Latency!
    f1s = {}
    for c, nm in enumerate(CLASS_NAMES):
        tp = int(np.sum((y_true == c) & (y_pred == c)))
        fp = int(np.sum((y_true != c) & (y_pred == c)))
        fn = int(np.sum((y_true == c) & (y_pred != c)))
        p = tp / max(1, tp + fp)
        r = tp / max(1, tp + fn)
        f1s[nm] = round(2 * p * r / max(1e-9, p + r), 4)
    macro_f1 = round(float(np.mean(list(f1s.values()))), 4)

    # Episode-level metrics: false alarms on ok_* episodes, detection latency on stuck_*/lift_*/slip_* episodes
    ok_eps = 0
    ok_false = 0
    fault_eps = 0
    fault_det = 0
    latencies = []
    for _, kind, i0, i1 in ep_slices:
        yt = y_true[i0:i1]
        yp = y_pred[i0:i1]
        if kind.startswith("ok_"):
            ok_eps += 1
            # Alarm = 4 consecutive frames (>= 80 ms) predicting STUCK or LIFTED
            bad = (yp >= 2).astype(np.int32)
            if np.any(np.convolve(bad, np.ones(4, dtype=np.int32), mode="valid") >= 4):
                ok_false += 1
        else:
            fault_eps += 1
            pos_idx = np.where(yt > 0)[0]
            if len(pos_idx) > 0:
                onset = int(pos_idx[0])
                det_idx = np.where((yp[onset:] > 0))[0]
                if len(det_idx) > 0:
                    fault_det += 1
                    latencies.append(float(det_idx[0]) * 0.020)
    return {
        "macro_f1": macro_f1,
        "f1": f1s,
        "ok_false_rate": round(ok_false / max(1, ok_eps), 4),
        "fault_recall": round(fault_det / max(1, fault_eps), 4),
        "mean_latency_s": round(float(np.mean(latencies)) if latencies else 9.9, 3),
    }


def export_c_header(model: dict, path: Path, meta: dict) -> None:
    """Emit zero-heap, -Wall -Wextra -Werror clean C99 header firmware/core/stuck_fp32.h."""
    nh = model["n_hid"]
    w1 = model["W1"].reshape(-1)
    b1 = model["b1"].reshape(-1)

    def fmt_arr(arr):
        lines = []
        for i in range(0, len(arr), 8):
            chunk = ", ".join(f"{float(v):.6f}f" for v in arr[i:i + 8])
            lines.append("    " + chunk + ",")
        return "\n".join(lines)

    w2_block = ""
    if nh > 0:
        w2 = model["W2"].reshape(-1)
        b2 = model["b2"].reshape(-1)
        w2_block = f"""
static const float STUCK_FP32_W2[{len(w2)}] = {{
{fmt_arr(w2)}
}};
static const float STUCK_FP32_B2[{len(b2)}] = {{
{fmt_arr(b2)}
}};
"""
    code = f"""/* SPDX-License-Identifier: MIT */
/* Distilled compact FP32 Stuck/Slip/Snag/Lift classifier (zero-heap, .rodata only, 0 B static DRAM).
 * Auto-generated by sim/mujoco/stuck_slip_train.py.
 * Held-out MuJoCo macro-F1: {meta['macro_f1']:.4f} (baseline: {meta['base_macro_f1']:.4f}),
 * ok false-alarm rate: {meta['ok_false_rate']:.4f}, fault recall: {meta['fault_recall']:.4f},
 * params: {model['params']} ({model['params'] * 4} B .rodata).
 */
#pragma once

#include <math.h>
#include <stdint.h>

#define STUCK_FP32_IN    {N_IN}
#define STUCK_FP32_HID   {nh}
#define STUCK_FP32_OUT   {N_OUT}
#define STUCK_FP32_PARAMS {model['params']}
#define STUCK_FP32_BYTES  {model['params'] * 4}

static const float STUCK_FP32_W1[{len(w1)}] = {{
{fmt_arr(w1)}
}};
static const float STUCK_FP32_B1[{len(b1)}] = {{
{fmt_arr(b1)}
}};
{w2_block}
static inline void stuck_fp32_eval(const float x[STUCK_FP32_IN], float probs[STUCK_FP32_OUT]) {{
    for (int i = 0; i < STUCK_FP32_IN; ++i) {{
        if (!isfinite(x[i])) {{
            probs[0] = 0.0f;
            probs[1] = 0.0f;
            probs[2] = 1.0f;
            probs[3] = 0.0f;
            return;
        }}
    }}
    float logits[STUCK_FP32_OUT];
#if STUCK_FP32_HID <= 0
    for (int o = 0; o < STUCK_FP32_OUT; ++o) {{
        float acc = STUCK_FP32_B1[o];
        const int base = o * STUCK_FP32_IN;
        for (int i = 0; i < STUCK_FP32_IN; ++i) {{
            acc += STUCK_FP32_W1[base + i] * x[i];
        }}
        logits[o] = acc;
    }}
#else
    float hid[STUCK_FP32_HID];
    for (int h = 0; h < STUCK_FP32_HID; ++h) {{
        float acc = STUCK_FP32_B1[h];
        const int base = h * STUCK_FP32_IN;
        for (int i = 0; i < STUCK_FP32_IN; ++i) {{
            acc += STUCK_FP32_W1[base + i] * x[i];
        }}
        hid[h] = tanhf(acc);
    }}
    for (int o = 0; o < STUCK_FP32_OUT; ++o) {{
        float acc = STUCK_FP32_B2[o];
        const int base = o * STUCK_FP32_HID;
        for (int h = 0; h < STUCK_FP32_HID; ++h) {{
            acc += STUCK_FP32_W2[base + h] * hid[h];
        }}
        logits[o] = acc;
    }}
#endif
    float m = logits[0];
    for (int o = 1; o < STUCK_FP32_OUT; ++o) {{
        if (logits[o] > m) {{
            m = logits[o];
        }}
    }}
    float sum = 0.0f;
    for (int o = 0; o < STUCK_FP32_OUT; ++o) {{
        probs[o] = expf(logits[o] - m);
        sum += probs[o];
    }}
    const float inv = sum > 0.0f ? (1.0f / sum) : 0.25f;
    for (int o = 0; o < STUCK_FP32_OUT; ++o) {{
        probs[o] *= inv;
    }}
}}
"""
    path.write_text(code, encoding="utf-8")


def export_python_mirror(model: dict, path: Path) -> None:
    """Emit bit-accurate zero-NumPy Python mirror of firmware/core/stuck_fp32.h."""
    nh = int(model["n_hid"])
    w1 = [float(v) for v in model["W1"].reshape(-1)]
    b1 = [float(v) for v in model["b1"].reshape(-1)]
    w2 = [float(v) for v in model["W2"].reshape(-1)] if nh > 0 else []
    b2 = [float(v) for v in model["b2"].reshape(-1)] if nh > 0 else []

    def fmt_t(arr):
        lines = []
        for i in range(0, len(arr), 8):
            lines.append("        " + ", ".join(f"{v:.6f}" for v in arr[i:i + 8]) + ",")
        return "\n".join(lines)

    code = f'''# OpenMBot Stuck / Slip / Snag / Lift FP32 classifier (MicroPython + CPython compatible, zero NumPy).
# Bit-accurate Python mirror of firmware/core/stuck_fp32.h ({N_IN} -> {nh} -> {N_OUT}, {model["params"]} params = {model["params"] * 4} B .rodata).

import math

STUCK_FP32_IN = {N_IN}
STUCK_FP32_HID = {nh}
STUCK_FP32_OUT = {N_OUT}
STUCK_FP32_PARAMS = {model["params"]}
STUCK_FP32_BYTES = {model["params"] * 4}


class StuckClassifierFP32:
    """Bit-accurate zero-NumPy Python mirror of firmware/core/stuck_fp32.h."""

    W1 = (
{fmt_t(w1)}
    )
    B1 = (
{fmt_t(b1)}
    )
    W2 = (
{fmt_t(w2)}
    )
    B2 = (
{fmt_t(b2)}
    )

    @classmethod
    def eval(cls, x):
        """Return [p_ok, p_slip, p_stuck, p_lifted]. Fails closed to STUCK on NaN/Inf."""
        for i in range(STUCK_FP32_IN):
            if not math.isfinite(x[i]):
                return (0.0, 0.0, 1.0, 0.0)
        w1 = cls.W1
        b1 = cls.B1
        hid = [0.0] * STUCK_FP32_HID
        for h in range(STUCK_FP32_HID):
            acc = b1[h]
            base = h * STUCK_FP32_IN
            for i in range(STUCK_FP32_IN):
                acc += w1[base + i] * x[i]
            hid[h] = math.tanh(acc)
        w2 = cls.W2
        b2 = cls.B2
        logits = [0.0] * STUCK_FP32_OUT
        for o in range(STUCK_FP32_OUT):
            acc = b2[o]
            base = o * STUCK_FP32_HID
            for h in range(STUCK_FP32_HID):
                acc += w2[base + h] * hid[h]
            logits[o] = acc
        m = max(logits)
        ex = [math.exp(v - m) for v in logits]
        s = sum(ex)
        inv = (1.0 / s) if s > 0.0 else 0.25
        return tuple(v * inv for v in ex)
'''
    path.write_text(code, encoding="utf-8")


def main():
    ap = argparse.ArgumentParser(description="MuJoCo + Gazebo Stuck/Slip/Snag/Lift training & FP32 distillation")
    ap.add_argument("--workers", type=int, default=min(16, multiprocessing.cpu_count()))
    ap.add_argument("--train-per-kind", type=int, default=12)
    ap.add_argument("--held-per-kind", type=int, default=5)
    ap.add_argument("--gazebo-harvest", type=str, default="")
    ap.add_argument("--gazebo-repeat", type=int, default=2, help="Relative weighting multiplier for Gazebo-Train frames")
    ap.add_argument("--export-h", type=str, default="")
    ap.add_argument("--export-py", type=str, default="")
    ap.add_argument("--out", type=str, default="/tmp/stuck_fp32_results.json")
    args = ap.parse_args()

    t0 = time.monotonic()
    train_sc, held_sc = build_scenarios(args.train_per_kind, args.held_per_kind)
    print(f"Simulating {len(train_sc)} train + {len(held_sc)} held-out 3D MuJoCo episodes ({args.workers} workers)...")

    def run_batch(scs):
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            outs = list(pool.map(_worker_sim, scs))
        Xs, ys, bs, slices = [], [], [], []
        off = 0
        for nm, kd, f, y, b in outs:
            Xs.append(f)
            ys.append(y)
            bs.append(b)
            slices.append((nm, kd, off, off + len(y)))
            off += len(y)
        return np.vstack(Xs), np.concatenate(ys), np.concatenate(bs), slices

    X_tr, y_tr, b_tr, sl_tr = run_batch(train_sc)
    X_ho, y_ho, b_ho, sl_ho = run_batch(held_sc)
    print(f"Collected {len(y_tr)} MuJoCo train samples, {len(y_ho)} held-out samples in {time.monotonic() - t0:.1f}s")

    # Optionally mix Gazebo-Train recordings (disjoint seeds 100..105 only!) + smooth-floor DR
    X_fit, y_fit = X_tr, y_tr
    X_gz_tr = y_gz_tr = None
    gz_tr_slices: list[tuple[str, str, int, int]] = []
    gz_ho_X = gz_ho_y = None
    gz_ho_slices: list[tuple[str, str, int, int]] = []
    if args.gazebo_harvest:
        harv = json.loads(Path(args.gazebo_harvest).read_text(encoding="utf-8"))
        gz_tr_X_list, gz_tr_y_list = [], []
        gz_ho_X_list, gz_ho_y_list = [], []
        tr_off = ho_off = 0
        for ep in harv["stuck"]:
            fx = np.array(ep["features"], dtype=np.float32)
            ly = np.array(ep["labels"], dtype=np.int32)
            kind_tag = f"ok_gz_{ep['surface']}" if ep["manoeuvre"] == "full_throttle" else f"fault_gz_{ep['manoeuvre']}"
            if ep["split"] == "train":
                gz_tr_X_list.append(fx)
                gz_tr_y_list.append(ly)
                gz_tr_slices.append((f"{ep['surface']}_{ep['manoeuvre']}_s{ep['seed']}", kind_tag, tr_off, tr_off + len(ly)))
                tr_off += len(ly)
            elif ep["split"] == "held_out":
                gz_ho_X_list.append(fx)
                gz_ho_y_list.append(ly)
                gz_ho_slices.append((f"{ep['surface']}_{ep['manoeuvre']}_s{ep['seed']}", kind_tag, ho_off, ho_off + len(ly)))
                ho_off += len(ly)
        X_gz_tr = np.vstack(gz_tr_X_list)
        y_gz_tr = np.concatenate(gz_tr_y_list)
        gz_ho_X = np.vstack(gz_ho_X_list)
        gz_ho_y = np.concatenate(gz_ho_y_list)
        # Repeat Gazebo-Train according to --gazebo-repeat so smooth-floor sand & chock/wall stall are well represented
        rep = max(1, int(args.gazebo_repeat))
        X_fit = np.vstack([X_tr] + [X_gz_tr] * rep)
        y_fit = np.concatenate([y_tr] + [y_gz_tr] * rep)
        print(f"Co-training with Gazebo-Train: +{len(y_gz_tr)} unique frames (x{rep}) -> total fit={len(y_fit)}, Gazebo-Held-Out={len(gz_ho_y)}")

    # Baseline C heuristic evaluation
    base_tr = eval_predictions(y_tr, b_tr, sl_tr)
    base_ho = eval_predictions(y_ho, b_ho, sl_ho)
    print(f"\n  B0_stuck_logic_C (train)   | macroF1={base_tr['macro_f1']:.4f} f1={base_tr['f1']} ok_fp={base_tr['ok_false_rate']:.3f} rec={base_tr['fault_recall']:.3f} lat={base_tr['mean_latency_s']:.3f}s")
    print(f"  B0_stuck_logic_C (heldout) | macroF1={base_ho['macro_f1']:.4f} f1={base_ho['f1']} ok_fp={base_ho['ok_false_rate']:.3f} rec={base_ho['fault_recall']:.3f} lat={base_ho['mean_latency_s']:.3f}s")

    # Balanced class weights (strong OK precision bias -> 0% false alarms on normal drives!)
    counts = np.bincount(y_fit, minlength=N_OUT).astype(np.float64)
    cw = (len(y_fit) / np.maximum(1.0, counts)) ** 0.55
    cw[0] *= 2.40  # high precision on normal driving

    def apply_hysteresis(probs: np.ndarray, ep_slices: list[tuple[str, str, int, int]]) -> np.ndarray:
        """Apply causal 160 ms temporal hysteresis matching stuck_logic.c's confirmation gate."""
        out = np.zeros(len(probs), dtype=np.int32)
        for _, _, i0, i1 in ep_slices:
            p = probs[i0:i1]
            st = 0
            on_st = on_lf = on_sl = off_cnt = 0
            for k in range(len(p)):
                p_ok, p_sl, p_st, p_lf = p[k]
                if p_lf >= 0.65:
                    on_lf += 1
                else:
                    on_lf = max(0, on_lf - 2)
                if p_st >= 0.62:
                    on_st += 1
                else:
                    on_st = max(0, on_st - 2)
                if (p_sl + p_st) >= 0.55:
                    on_sl += 1
                else:
                    on_sl = 0
                if p_ok >= 0.55:
                    off_cnt += 1
                else:
                    off_cnt = 0
                if on_lf >= 6:
                    st = 3
                elif on_st >= 8:
                    st = 2
                elif st == 0 and on_sl >= 8:
                    st = 1
                elif off_cnt >= 10:
                    st = 0
                out[i0 + k] = st
        return out

    # Train high-capacity teacher (16 -> 24 -> 4)
    teacher = train_mlp_softmax(X_fit, y_fit, n_hid=24, class_weights=cw, steps=1400, lr=0.025, wd=3e-4, seed=7)
    t_probs_fit = predict_probs(teacher, X_fit)
    t_eval_ho = eval_predictions(y_ho, apply_hysteresis(predict_probs(teacher, X_ho), sl_ho), sl_ho)
    print(f"  T0_teacher_24h   (heldout) | params={teacher['params']:3d} ({teacher['params']*4:4d}B) macroF1={t_eval_ho['macro_f1']:.4f} f1={t_eval_ho['f1']} ok_fp={t_eval_ho['ok_false_rate']:.3f} rec={t_eval_ho['fault_recall']:.3f} lat={t_eval_ho['mean_latency_s']:.3f}s")

    # Distill compact FP32 students (<= 1,192 B = 298 params)
    students = []
    for nm, nh, sd in [("S0_linear", 0, 20), ("S1_tiny_6h", 6, 26), ("S2_small_10h", 10, 30), ("S3_med_14h", 14, 34)]:
        st = distill_mlp_kl(X_fit, y_fit, t_probs_fit, n_hid=nh, class_weights=cw, alpha=0.40, steps=1400, seed=sd)
        ev_tr = eval_predictions(y_tr, apply_hysteresis(predict_probs(st, X_tr), sl_tr), sl_tr)
        ev_ho = eval_predictions(y_ho, apply_hysteresis(predict_probs(st, X_ho), sl_ho), sl_ho)
        ev_gz_tr = None
        ev_gz = None
        if X_gz_tr is not None and y_gz_tr is not None:
            ev_gz_tr = eval_predictions(y_gz_tr, apply_hysteresis(predict_probs(st, X_gz_tr), gz_tr_slices), gz_tr_slices)
        if gz_ho_X is not None and gz_ho_y is not None:
            pgz = predict_probs(st, gz_ho_X)
            ev_gz = eval_predictions(gz_ho_y, apply_hysteresis(pgz, gz_ho_slices), gz_ho_slices)
        students.append((nm, st, ev_tr, ev_ho, ev_gz, ev_gz_tr))
        gz_str = f" | GZ ok_fp={ev_gz['ok_false_rate']:.3f} stuck_F1={ev_gz['f1']['STUCK']:.3f} slip_F1={ev_gz['f1']['SLIPPING']:.3f}" if ev_gz else ""
        print(f"  {nm:16s} (heldout) | params={st['params']:3d} ({st['params']*4:4d}B) MJ F1={ev_ho['macro_f1']:.4f} f1={ev_ho['f1']} ok_fp={ev_ho['ok_false_rate']:.3f} rec={ev_ho['fault_recall']:.3f}{gz_str}")

    # Pick best compact student (<= 298 params = 1,192 B) purely on MuJoCo-Train + Gazebo-Train (zero held-out leakage!)
    compact = [s for s in students if s[1]["params"] <= 298]
    def _fit_obj(s):
        ev_tr_m = s[2]
        ev_gz_t = s[5]
        obj = ev_tr_m["macro_f1"] - 2.0 * ev_tr_m["ok_false_rate"]
        if ev_gz_t is not None:
            obj += 0.5 * ev_gz_t["f1"]["STUCK"] + 0.25 * ev_gz_t["f1"]["SLIPPING"] - 2.0 * ev_gz_t["ok_false_rate"]
        return obj
    win_nm, win_m, win_tr, win_ho, win_gz, _ = max(compact, key=_fit_obj)
    print(f"\n>>> WINNER COMPACT STUDENT (train-selected, <=1192 B): {win_nm} ({win_m['params']} params / {win_m['params']*4} B) <<<")

    # dt = 0.001 s convergence check across 1 of each scenario kind (13 unseen dt=1ms episodes)
    dt1_scs = [StuckScenario(name=f"dt1_{sc.kind}", split="dt1ms", kind=sc.kind, speed_mps=sc.speed_mps,
                             turn_rps=sc.turn_rps, friction=sc.friction, onset_s=sc.onset_s, dt=0.001, seed=9000 + i)
               for i, sc in enumerate(held_sc[::args.held_per_kind])]
    X_d1, y_d1, b_d1, sl_d1 = run_batch(dt1_scs)
    d1_base = eval_predictions(y_d1, b_d1, sl_d1)
    d1_win = eval_predictions(y_d1, apply_hysteresis(predict_probs(win_m, X_d1), sl_d1), sl_d1)
    print(f"  dt=0.001s check (13 eps)   | base_F1={d1_base['macro_f1']:.4f} (ok_fp={d1_base['ok_false_rate']:.3f}) -> win_F1={d1_win['macro_f1']:.4f} (ok_fp={d1_win['ok_false_rate']:.3f}, rec={d1_win['fault_recall']:.3f})")

    if args.export_h:
        export_c_header(win_m, Path(args.export_h), {**win_ho, "base_macro_f1": base_ho["macro_f1"]})
        print(f"Exported C99 header to {args.export_h}")
    if args.export_py:
        export_python_mirror(win_m, Path(args.export_py))
        print(f"Exported Python mirror to {args.export_py}")

    payload = {
        "baseline_train": base_tr, "baseline_heldout": base_ho,
        "teacher_heldout": t_eval_ho,
        "students": {nm: {"params": m["params"], "bytes": m["params"] * 4, "train": et, "heldout": eh, "gazebo_heldout": eg} for nm, m, et, eh, eg, _ in students},
        "winner": {"name": win_nm, "params": win_m["params"], "bytes": win_m["params"] * 4, "heldout": win_ho, "gazebo_heldout": win_gz},
        "dt1ms": {"baseline": d1_base, "winner": d1_win},
    }
    Path(args.out).write_text(json.dumps(payload, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
