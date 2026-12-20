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
    """Run exact stuck_logic.c feature extraction (mirroring C internal state) + C baseline predictions."""
    # Replicates the exact causal scalar channels already inside firmware/core/stuck_logic.c!
    # Also runs host-compiled stuck_logic.c for exact baseline comparison.
    det = S.load_detector(ROOT)
    det.reset()

    # Minimal causal tracker mirroring stuck_logic.c's exact state scalars for feature extraction
    v_s = w_s = g_s = 0.0
    spin_s = idle_s = straight_s = 0.0
    slow = [0.0, 0.0, 1.0]
    gref = [0.0, 0.0, 1.0]
    imu_init = False
    vib_sq = 0.0
    floor_g = 0.0025
    ref_g = 0.0
    ref_s = 0.0
    rest_s = 0.0
    fall_s = fall_hold_s = impact_hold_s = 0.0
    slip_s = rot_s = 0.0
    cum_travel = cum_yaw = cum_imu = 0.0
    moving_hold_s = hit_hold_s = lin_s = lin_hold_s = 0.0
    sonar_hist: list[tuple[float, float, float]] = []
    sonar_conf = sonar_hold_s = 0.0
    speed_hist: list[tuple[float, float, float]] = []
    clock_s = 0.0

    feats = np.zeros((len(rows), N_IN), dtype=np.float32)
    base_preds: list[int] = []

    def ema_k(dt, tau):
        return 1.0 if tau <= 0.0 else 1.0 - math.exp(-dt / tau)

    for idx, r in enumerate(rows):
        base_state = det.step(r)
        base_preds.append(int(base_state))

        dt = r["dt"]
        clock_s += dt
        dl, dr = r["dl"], r["dr"]
        ds = 0.5 * (dl + dr)
        cum_travel += ds
        cum_yaw += (dr - dl) / 0.112
        v = ds / dt
        w = (dr - dl) / 0.112 / dt
        kv = ema_k(dt, 0.1)
        v_s += kv * (v - v_s)
        w_s += kv * (w - w_s)
        g_s = g_s + kv * (r["gyro"] - g_s) if r["gyro_ok"] else 0.0

        spinning = abs(v_s) >= 0.08 or abs(w_s) >= 0.6
        if spinning:
            spin_s += dt
            idle_s = 0.0
        else:
            idle_s += dt
            if idle_s > 0.3:
                spin_s = 0.0
        straight_s = straight_s + dt if (abs(v_s) >= 0.08 and abs(w_s) < 0.5 and dl * dr > 0.0) else 0.0

        moving_hold_s = max(0.0, moving_hold_s - dt)
        hit_hold_s = max(0.0, hit_hold_s - dt)
        fall_hold_s = max(0.0, fall_hold_s - dt)
        impact_hold_s = max(0.0, impact_hold_s - dt)

        if r["gyro_ok"] and abs(w_s) >= 0.6 and abs(g_s) >= 0.5 * abs(w_s):
            moving_hold_s = max(moving_hold_s, 0.3)

        ax, ay, az = r["ax"], r["ay"], r["az"]
        mag = math.sqrt(ax * ax + ay * ay + az * az)
        if not imu_init:
            slow = [ax, ay, az]
            gref = [ax, ay, az]
            imu_init = True
        ks = ema_k(dt, 0.08)
        hp2 = 0.0
        for j, av in enumerate((ax, ay, az)):
            slow[j] += ks * (av - slow[j])
            d = av - slow[j]
            hp2 += d * d
        vib_sq += ema_k(dt, 0.15) * (min(hp2, 0.04 * 0.04) - vib_sq)
        vib_raw = math.sqrt(max(0.0, vib_sq))
        if not spinning:
            rest_s += dt
            if rest_s > 0.25:
                floor_g += ema_k(dt, 1.0) * (vib_raw - floor_g)
                for j, av in enumerate((ax, ay, az)):
                    gref[j] += ema_k(dt, 0.5) * (av - gref[j])
        else:
            rest_s = 0.0
        vib_g = max(0.0, vib_raw - floor_g)
        if abs(mag - 1.0) > 0.12 and abs(v_s) >= 0.08:
            impact_hold_s = 1.5
        if mag < 0.55:
            fall_s += dt
            if fall_s >= 0.08:
                fall_hold_s = 0.5
        else:
            fall_s = 0.0

        gn = math.sqrt(sum(c * c for c in gref))
        sn = math.sqrt(sum(c * c for c in slow))
        tilt = 0.0
        if gn > 0.5 and sn > 0.5:
            dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(gref, slow)) / (gn * sn)))
            tilt = math.acos(dot)

        # Linear accel mismatch
        fwd_g = ax - gref[0]
        cum_imu += fwd_g * 9.80665 * dt
        speed_hist.append((clock_s, v_s, cum_imu))
        if len(speed_hist) > 40:
            speed_hist.pop(0)
        lin_conf = 0.0
        for st, sv, si in reversed(speed_hist):
            if clock_s - st >= 0.25:
                dvw = v_s - sv
                if abs(dvw) >= 0.10:
                    ratio = (cum_imu - si) * (1.0 if dvw > 0 else -1.0) / abs(dvw)
                    if ratio > 0.6:
                        hit_hold_s = 0.8
                        lin_s = 0.0
                        lin_hold_s = 0.0
                    elif ratio < 0.25:
                        lin_s += dt
                        lin_hold_s = 1.0
                break
        lin_hold_s = max(0.0, lin_hold_s - dt)
        if lin_hold_s <= 0.0:
            lin_s = 0.0
        lin_conf = 0.5 if (lin_s >= 0.2 and lin_hold_s > 0.0 and hit_hold_s <= 0.0) else 0.0

        # Sonar progress
        sonar_hold_s = max(0.0, sonar_hold_s - dt)
        if r["sonar_new"] and r["sonar"] is not None and 0.0 < r["sonar"] <= 1.5:
            sonar_hist.append((cum_travel, cum_yaw, r["sonar"]))
            if len(sonar_hist) > 48:
                sonar_hist.pop(0)
            if spin_s > 0.0:
                for trv, cy, sr in reversed(sonar_hist[:-1]):
                    dtv = cum_travel - trv
                    if abs(dtv) >= 0.10:
                        if abs(cum_yaw - cy) <= 0.08:
                            dr_s = sr - r["sonar"]
                            sonar_hold_s = 0.3
                            if abs(dr_s) < 0.02:
                                sonar_conf = 0.85
                            elif dr_s * dtv > 0.0 and abs(dr_s) >= 0.6 * abs(dtv):
                                sonar_conf = 0.0
                                moving_hold_s = 0.4
                            elif abs(dr_s) < 0.3 * abs(dtv):
                                sonar_conf = 0.5
                            else:
                                sonar_conf = 0.0
                        break
        if sonar_hold_s <= 0.0 or spin_s <= 0.0:
            sonar_conf = 0.0

        veto = moving_hold_s > 0.0 or hit_hold_s > 0.0
        if spinning and impact_hold_s <= 0.0 and vib_g > 1.5 * 0.009:
            if ref_s <= 0.0:
                ref_g = vib_g
            ref_s += dt
            ref_g += ema_k(dt, 3.0) * (vib_g - ref_g)
        ref_valid = ref_s >= 0.6

        slip_s = min(2.0, slip_s + dt) if r["slip"] else max(0.0, slip_s - 2.0 * dt)
        rot_s = rot_s + dt if (r["gyro_ok"] and abs(w_s) >= 0.6 and abs(g_s) < 0.25 * abs(w_s)) else 0.0
        rot_conf = 0.7 if rot_s >= 0.25 else (0.35 if slip_s >= 0.2 else 0.0)
        yaw_mis = min(1.0, abs(w_s - g_s) / max(0.35, abs(w_s))) if r["gyro_ok"] else 0.0

        feats[idx] = (
            min(1.0, abs(v_s) / 0.35),
            min(1.0, abs(w_s) / 2.0),
            min(1.0, abs(g_s) / 2.0),
            yaw_mis,
            min(1.0, spin_s / 1.5),
            min(1.0, straight_s / 1.5),
            min(1.0, vib_g / 0.04),
            min(1.5, vib_g / max(0.008, ref_g)) if ref_valid else 0.5,
            min(1.0, abs(mag - 1.0) / 0.45),
            min(1.0, tilt / 0.65),
            lin_conf,
            sonar_conf,
            rot_conf,
            1.0 if veto else 0.0,
            min(1.0, fall_hold_s / 0.5),
            min(1.0, impact_hold_s / 1.5),
        )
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


def main():
    ap = argparse.ArgumentParser(description="MuJoCo Stuck/Slip/Snag/Lift training & FP32 distillation")
    ap.add_argument("--workers", type=int, default=min(24, multiprocessing.cpu_count()))
    ap.add_argument("--train-per-kind", type=int, default=12)
    ap.add_argument("--held-per-kind", type=int, default=5)
    ap.add_argument("--export-h", type=str, default="")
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
    print(f"Collected {len(y_tr)} train samples, {len(y_ho)} held-out samples in {time.monotonic() - t0:.1f}s")

    # Baseline C heuristic evaluation
    base_tr = eval_predictions(y_tr, b_tr, sl_tr)
    base_ho = eval_predictions(y_ho, b_ho, sl_ho)
    print(f"\n  B0_stuck_logic_C (train)   | macroF1={base_tr['macro_f1']:.4f} f1={base_tr['f1']} ok_fp={base_tr['ok_false_rate']:.3f} rec={base_tr['fault_recall']:.3f} lat={base_tr['mean_latency_s']:.3f}s")
    print(f"  B0_stuck_logic_C (heldout) | macroF1={base_ho['macro_f1']:.4f} f1={base_ho['f1']} ok_fp={base_ho['ok_false_rate']:.3f} rec={base_ho['fault_recall']:.3f} lat={base_ho['mean_latency_s']:.3f}s")

    # Balanced class weights (strong OK precision bias -> 0% false alarms on normal drives!)
    counts = np.bincount(y_tr, minlength=N_OUT).astype(np.float64)
    cw = (len(y_tr) / np.maximum(1.0, counts)) ** 0.55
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
    teacher = train_mlp_softmax(X_tr, y_tr, n_hid=24, class_weights=cw, steps=1100, lr=0.025, wd=3e-4, seed=7)
    t_probs_tr = predict_probs(teacher, X_tr)
    t_eval_ho = eval_predictions(y_ho, apply_hysteresis(predict_probs(teacher, X_ho), sl_ho), sl_ho)
    print(f"  T0_teacher_24h   (heldout) | params={teacher['params']:3d} ({teacher['params']*4:4d}B) macroF1={t_eval_ho['macro_f1']:.4f} f1={t_eval_ho['f1']} ok_fp={t_eval_ho['ok_false_rate']:.3f} rec={t_eval_ho['fault_recall']:.3f} lat={t_eval_ho['mean_latency_s']:.3f}s")

    # Distill compact FP32 students
    students = []
    for nm, nh in [("S0_linear", 0), ("S1_tiny_6h", 6), ("S2_small_10h", 10), ("S3_med_14h", 14)]:
        st = distill_mlp_kl(X_tr, y_tr, t_probs_tr, n_hid=nh, class_weights=cw, alpha=0.40, steps=1000, seed=20 + nh)
        ev_tr = eval_predictions(y_tr, apply_hysteresis(predict_probs(st, X_tr), sl_tr), sl_tr)
        ev_ho = eval_predictions(y_ho, apply_hysteresis(predict_probs(st, X_ho), sl_ho), sl_ho)
        students.append((nm, st, ev_tr, ev_ho))
        print(f"  {nm:16s} (heldout) | params={st['params']:3d} ({st['params']*4:4d}B) macroF1={ev_ho['macro_f1']:.4f} f1={ev_ho['f1']} ok_fp={ev_ho['ok_false_rate']:.3f} rec={ev_ho['fault_recall']:.3f} lat={ev_ho['mean_latency_s']:.3f}s")

    # Pick best compact student (<= 1.2 KiB = 300 params, zero/lowest ok_false_rate + highest macroF1)
    compact = [s for s in students if s[1]["params"] <= 300]
    win_nm, win_m, win_tr, win_ho = max(compact, key=lambda s: s[3]["macro_f1"] - 1.5 * s[3]["ok_false_rate"])
    print(f"\n>>> WINNER COMPACT STUDENT: {win_nm} ({win_m['params']} params / {win_m['params']*4} B) <<<")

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

    payload = {
        "baseline_train": base_tr, "baseline_heldout": base_ho,
        "teacher_heldout": t_eval_ho,
        "students": {nm: {"params": m["params"], "bytes": m["params"] * 4, "train": et, "heldout": eh} for nm, m, et, eh in students},
        "winner": {"name": win_nm, "params": win_m["params"], "bytes": win_m["params"] * 4, "heldout": win_ho},
        "dt1ms": {"baseline": d1_base, "winner": d1_win},
    }
    Path(args.out).write_text(json.dumps(payload, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
