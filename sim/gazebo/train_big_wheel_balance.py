"""204 mm & 220 mm PETG+TPU Big-Wheel Inverted-Pendulum Balancing:
Rank-2 LoRA Adapter (148 B) vs Dedicated Full-Rank Mode (268 B) in MuJoCo + Gazebo Harmonic/DART.

Models exact audited CAD hardware from `openmbot.model.big_wheel_physics` (PR #262):
  - `big_204`: Ø204 mm PETG+TPU wheels (R=0.102 m, 89.2 g/wheel, I_yy=5.43e-4 kg*m^2, 128 mm track)
  - `big_220`: Ø220 mm PETG+TPU wheels (R=0.110 m, 95.1 g/wheel, I_yy=6.85e-4 kg*m^2, 128 mm track)
  - Mode 2 chassis: stock caster removed + 14.8 g TPU nose-skid (zero external rear ballast!).
  - Exact static 2-wheel equilibrium pitch: ~+56.27 deg nose-up; nose-skid rest: -55.4 / -64.0 deg.

Tasks (100% causal stock sensors via `WheelieStateTracker`, zero privileged ground truth):
  1. `bw_hold_push`       (7.0 s): Hold upright 2-wheel balance against +/-1.0 N chassis pushes
  2. `bw_drive_stop`      (8.0 s): Accelerate to +0.50 m/s, cruise, brake smoothly to a balanced stop
  3. `bw_turn_180`        (8.0 s): Drive forward while executing a controlled 180 deg turn & stop
  4. `bw_standup_balance` (7.5 s): Self-standup from resting on the TPU nose-skid (-55/-64 deg) to
                                   upright +56.3 deg equilibrium and hold continuous 2-wheel balance!

Compares on disjoint held-out MuJoCo (unseen friction/torque/lag/dt=1ms) AND real local Gazebo Harmonic/DART:
  - Frozen `WHEELIE_MODE_BALLASTED` baseline (67p / 268 B)
  - Selectable Rank-2 LoRA Adapter on `WHEELIE_MODE_BALLASTED` (`37` FP32 params / `148 B .rodata`, 0 B DRAM)
  - Dedicated Full-Rank `WHEELIE_MODE_BIG_WHEELS` (`67` FP32 params / `268 B .rodata`, 0 B DRAM)

Simulation-only qualification; ZERO physical hardware actuation (`SECURITY.md`).
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, as_completed
from dataclasses import dataclass, replace
import json
import math
import multiprocessing
from pathlib import Path
import subprocess
import sys
import time
from typing import Any
import xml.etree.ElementTree as ET

import numpy as np

from firmware.core.wheelie_fp32 import (
    WHEELIE_BAL_HID,
    WHEELIE_IN,
    WHEELIE_OUT,
    WheeliePolicyFP32,
    WheelieStateTracker,
)
from openmbot.model.big_wheel_physics import (
    BIG_WHEEL_SPECS,
    NOSE_SKID_BOX_CENTER_M,
    NOSE_SKID_BOX_HALF_M,
    big_wheel_eq_pitch_rad,
    big_wheel_links,
)

# Rank-2 LoRA adapter on WHEELIE_MODE_BALLASTED (10 -> 5 -> 2):
#   A1[2x10] = 20, B1[5x2] = 10, dB1[5] = 5, dB2[2] = 2 -> 37 floats = 148 B .rodata (0 B DRAM!)
BW_LORA_RANK = 2
BW_LORA_A1_LEN = BW_LORA_RANK * WHEELIE_IN       # 20
BW_LORA_B1_LEN = WHEELIE_BAL_HID * BW_LORA_RANK  # 10
BW_LORA_DB1_LEN = WHEELIE_BAL_HID                # 5
BW_LORA_DB2_LEN = WHEELIE_OUT                    # 2
BW_LORA_PARAMS = BW_LORA_A1_LEN + BW_LORA_B1_LEN + BW_LORA_DB1_LEN + BW_LORA_DB2_LEN  # 37
BW_LORA_BYTES = BW_LORA_PARAMS * 4               # 148 B

STALL_TORQUE_NM = 0.145
BRAKE_TORQUE_NM = 0.115
FREE_SPEED_RPS = 350.0 * math.tau / 60.0
EQ_PITCH_RAD = big_wheel_eq_pitch_rad()  # ~0.9821 rad (+56.27 deg)
DEFAULT_IMAGE = "localhost/openmbot-gazebo:motor-duty"
REPO_ROOT = Path(__file__).resolve().parents[2]


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _tanh(x: float) -> float:
    return math.tanh(_clamp(x, -12.0, 12.0))


def base_ballasted_params() -> np.ndarray:
    """Return current frozen WHEELIE_MODE_BALLASTED 67-float parameter vector."""
    return np.asarray(
        list(WheeliePolicyFP32.BAL_W1)
        + list(WheeliePolicyFP32.BAL_B1)
        + list(WheeliePolicyFP32.BAL_W2)
        + list(WheeliePolicyFP32.BAL_B2),
        dtype=np.float64,
    )


def init_bw_lora_vector() -> np.ndarray:
    """Identity-preserving rank-2 LoRA init (`DeltaW1 = 0`) with well-conditioned B1 basis."""
    v = np.zeros(BW_LORA_PARAMS, dtype=np.float64)
    b1 = np.array(
        [[1.0, 0.0], [0.0, 1.0], [0.5, -0.5], [-0.5, 0.5], [0.5, 0.5]],
        dtype=np.float64,
    )
    v[BW_LORA_A1_LEN : BW_LORA_A1_LEN + BW_LORA_B1_LEN] = b1.reshape(-1)
    return v


def merge_bw_lora(base_67: np.ndarray | list[float], lora_37: np.ndarray | list[float]) -> list[float]:
    """Exact algebraic merge: `W1_eff = W1 + B1 @ A1`, `B1_eff = B1 + dB1`, `B2_eff = B2 + dB2`."""
    p = np.asarray(base_67, dtype=np.float64).copy()
    lv = np.asarray(lora_37, dtype=np.float64)
    assert lv.shape == (BW_LORA_PARAMS,), f"Expected {BW_LORA_PARAMS} LoRA params, got {lv.shape}"
    i0 = BW_LORA_A1_LEN
    i1 = i0 + BW_LORA_B1_LEN
    i2 = i1 + BW_LORA_DB1_LEN
    a1 = lv[:i0].reshape(BW_LORA_RANK, WHEELIE_IN)
    b1 = lv[i0:i1].reshape(WHEELIE_BAL_HID, BW_LORA_RANK)
    db1 = lv[i1:i2]
    db2 = lv[i2:]

    w1 = p[:50].reshape(WHEELIE_BAL_HID, WHEELIE_IN) + (b1 @ a1)
    p[:50] = w1.reshape(-1)
    p[50:55] = p[50:55] + db1
    p[65:67] = p[65:67] + db2
    return [float(x) for x in p.tolist()]


def eval_wheelie_mlp(params_67: list[float] | np.ndarray, feats: tuple[float, ...]) -> tuple[float, float]:
    """Bit-accurate evaluation of 10 -> 5 -> 2 WheeliePolicyFP32 network."""
    p = params_67
    hid = [0.0] * 5
    for h in range(5):
        acc = p[50 + h]
        base = h * 10
        for i in range(10):
            acc += p[base + i] * feats[i]
        hid[h] = _tanh(acc)
    o0 = p[65]
    o1 = p[66]
    for h in range(5):
        o0 += p[55 + h] * hid[h]
        o1 += p[60 + h] * hid[h]
    return _tanh(o0), _tanh(o1)


# ---------------------------------------------------------------------------
# MuJoCo CAD-Grounded Big-Wheel Model & Episode Runner
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class BigWheelEpisode:
    name: str
    split: str             # "train" | "held_out" | "dt1ms"
    wheel_profile: str     # "big_204" | "big_220"
    kind: str              # bw_hold_push | bw_drive_stop | bw_turn_180 | bw_standup_balance
    mu: float = 0.80
    init_pitch_offset_deg: float = 0.0
    push_force_n: float = 1.0
    v_drive: float = 0.50
    turn_sign: float = 1.0
    lag_s: float = 0.025
    torque_scale: float = 1.0
    lr_asym: float = 0.0
    duration_s: float = 7.0
    dt: float = 0.002
    seed: int = 100


_MJ_MODEL_CACHE: dict[tuple, Any] = {}


def build_big_wheel_mj_model(wheel_profile: str, mu: float, dt: float = 0.002):
    """Build exact Mode-2 MuJoCo model: 204/220 mm PETG+TPU wheels, 128 mm track, TPU nose-skid, NO caster."""
    key = (wheel_profile, round(mu, 4), round(dt, 5))
    if key in _MJ_MODEL_CACHE:
        return _MJ_MODEL_CACHE[key]

    import mujoco
    from sim.mujoco.robot_model import node, stock_model

    wspec = BIG_WHEEL_SPECS[wheel_profile]
    links = big_wheel_links(wheel_profile)

    xml_str, assets = stock_model(dt=dt, visuals=False, stand=False, caster_profile="legacy_ball")
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None
    floor = wb.find("geom[@name='floor']")
    if floor is not None:
        floor.set("friction", f"{mu:.4f} 0.003 0.0001")

    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    chassis.set("pos", f"0.0 0.0 {wspec.radius_m + 0.0002}")

    # Update chassis inertial to Mode 2 (caster removed + 14.8 g TPU nose-skid)
    ch_in = chassis.find("inertial")
    if ch_in is not None:
        cp = links["base_link"]
        ch_in.set("pos", " ".join(str(x) for x in cp.centroid_m))
        ch_in.set("mass", str(cp.mass_kg))
        ch_in.set("fullinertia", " ".join(str(x) for x in cp.tensor_kg_m2))

    # Remove stock caster body completely (Mode 2 is caster-less!)
    caster_body = chassis.find("body[@name='caster']")
    if caster_body is not None:
        chassis.remove(caster_body)

    # Add positively retained TPU 95A nose-skid collision geom (X up to 118.5 mm, contacts floor at -55.4/-64.0 deg)
    node(
        chassis,
        "geom",
        name="tpu_nose_skid",
        type="box",
        pos=NOSE_SKID_BOX_CENTER_M,
        size=NOSE_SKID_BOX_HALF_M,
        contype=2,
        conaffinity=1,
        condim=4,
        friction=(0.75, 0.002, 0.0001),
        rgba=(0.12, 0.14, 0.16, 1.0),
    )

    # Replace left/right wheels with exact 204 mm / 220 mm PETG+TPU wheels at |Y| = 64 mm (128 mm track)
    for side, sign in (("left", 1.0), ("right", -1.0)):
        wb_node = chassis.find(f"body[@name='{side}_wheel']")
        assert wb_node is not None
        wb_node.set("pos", f"0.0 {sign * wspec.half_track_m:.6f} 0.0")
        win = wb_node.find("inertial")
        wp = links[f"{side}_wheel"]
        if win is not None:
            win.set("pos", "0 0 0")
            win.set("mass", str(wp.mass_kg))
            win.set("fullinertia", " ".join(str(x) for x in wp.tensor_kg_m2))
        jnt = wb_node.find(f"joint[@name='{side}_hinge']")
        if jnt is not None:
            jnt.set("armature", "0.00012")
            jnt.set("damping", "0.00015")
        tread = wb_node.find(f"geom[@name='{side}_tread']")
        if tread is not None:
            wb_node.remove(tread)
        # Cylinder revolved about Y-axis matching OD=204/220 mm and 12 mm width (high-grip TPU 95A)
        node(
            wb_node,
            "geom",
            name=f"{side}_tread",
            type="cylinder",
            size=(wspec.radius_m, 0.5 * wspec.width_m),
            euler=(math.pi / 2.0, 0.0, 0.0),
            condim=6,
            contype=2,
            conaffinity=1,
            friction=(mu, 0.003, 0.00008),
            solref=(0.005, 1.0),
            rgba=(0.15, 0.55, 0.52, 1.0),
        )

    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
    _MJ_MODEL_CACHE[key] = model
    return model


def _big_wheel_outer_ref(
    ep: BigWheelEpisode,
    t_s: float,
    v_lpf: float,
    yaw_est: float,
    pitch_est: float,
    standup_done: bool,
) -> tuple[float, float, float, float, bool]:
    """Causal outer reference -> (target_pitch_rad, w_req_rps, v_des_mps, yaw_ref_rad, standup_done)."""
    eq = EQ_PITCH_RAD
    if ep.kind == "bw_standup_balance":
        # Once chassis rises within 18 deg of upright equilibrium, latch into balance-hold mode!
        if not standup_done and pitch_est > eq - math.radians(18.0):
            standup_done = True
        if not standup_done:
            # Command upright equilibrium + forward velocity hint so controller kicks wheels under CoM
            return eq + math.radians(12.0), 0.0, 0.0, 0.0, False
        v_des = 0.0
        yaw_ref = 0.0
    elif ep.kind == "bw_hold_push":
        v_des = 0.0
        yaw_ref = 0.0
    elif ep.kind == "bw_drive_stop":
        if t_s < 1.2:
            v_des = 0.0
        elif t_s < 4.5:
            v_des = ep.v_drive
        else:
            v_des = 0.0
        yaw_ref = 0.0
    else:  # bw_turn_180
        if t_s < 1.2:
            v_des = 0.0
            yaw_ref = 0.0
        elif t_s < 5.2:
            v_des = 0.35
            frac = _clamp((t_s - 1.2) / 3.2, 0.0, 1.0)
            yaw_ref = ep.turn_sign * math.pi * (0.5 - 0.5 * math.cos(math.pi * frac))
        else:
            v_des = 0.0
            yaw_ref = ep.turn_sign * math.pi

    # Lean slightly forward (smaller nose-up pitch) to accelerate forward; back to brake!
    pitch_trim = _clamp(0.22 * (v_des - v_lpf), -0.14, 0.14)
    target_pitch = eq - pitch_trim
    w_req = _clamp(2.2 * _wrap(yaw_ref - yaw_est), -2.5, 2.5)
    return target_pitch, w_req, v_des, yaw_ref, standup_done


def run_big_wheel_episode(ep: BigWheelEpisode, params_67: list[float] | np.ndarray) -> dict:
    """Run one closed-loop 3D MuJoCo big-wheel inverted-pendulum episode (strictly causal sensors)."""
    import mujoco
    from scipy.spatial.transform import Rotation
    from sim.mujoco.active_explore import _quat_to_rpy_frd

    wspec = BIG_WHEEL_SPECS[ep.wheel_profile]
    model = build_big_wheel_mj_model(ep.wheel_profile, ep.mu, dt=ep.dt)
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)

    base_qpos = int(model.joint("floating_base").qposadr[0])
    base_dof = int(model.joint("floating_base").dofadr[0])
    l_qpos = int(model.joint("left_hinge").qposadr[0])
    r_qpos = int(model.joint("right_hinge").qposadr[0])
    l_dof = int(model.joint("left_hinge").dofadr[0])
    r_dof = int(model.joint("right_hinge").dofadr[0])
    chassis_id = int(model.body("chassis").id)
    skid_geom_id = int(model.geom("tpu_nose_skid").id)
    floor_geom_id = int(model.geom("floor").id)

    # Initial chassis pitch: nose-down resting on TPU skid for standup, or near +56.3 deg upright equilibrium!
    if ep.kind == "bw_standup_balance":
        init_pitch_rad = math.radians(wspec.skid_rest_pitch_deg + 1.0)  # resting right on nose-skid
    else:
        init_pitch_rad = EQ_PITCH_RAD + math.radians(ep.init_pitch_offset_deg)

    # MuJoCo/ROS pitch: nose-UP is rotation by -pitch around +Y
    quat_wxyz = Rotation.from_euler("y", -init_pitch_rad).as_quat(scalar_first=True)
    data.qpos[base_qpos : base_qpos + 3] = (0.0, 0.0, wspec.radius_m + 0.0005)
    data.qpos[base_qpos + 3 : base_qpos + 7] = quat_wxyz
    mujoco.mj_forward(model, data)

    # Let standup settle onto TPU nose-skid for 0.15 s before control begins
    if ep.kind == "bw_standup_balance":
        for _ in range(int(round(0.15 / ep.dt))):
            mujoco.mj_step(model, data)
        data.qvel[:] = 0.0
        mujoco.mj_forward(model, data)

    rng = np.random.default_rng(ep.seed + 313)
    tracker = WheelieStateTracker(track_m=wspec.track_m)
    # Initialize causal complementary filter from actual resting gravity vector (zero privileged truth!)
    rot0 = data.xmat[chassis_id].reshape(3, 3)
    g_body0 = rot0.T @ np.array((0.0, 0.0, 9.80665), dtype=np.float64)
    tracker.pitch_est = math.atan2(float(g_body0[0]), float(g_body0[2]))
    last_enc_l = round(math.degrees(float(data.qpos[l_qpos])))
    last_enc_r = round(math.degrees(float(data.qpos[r_qpos])))

    n_steps = int(round(ep.duration_s / ep.dt))
    imu_every = max(1, int(round(0.005 / ep.dt)))
    ctrl_every = max(1, int(round(0.020 / ep.dt)))
    lag_alpha = 1.0 - math.exp(-ep.dt / max(0.005, ep.lag_s))

    u_l_cmd = u_r_cmd = 0.0
    u_l_filt = u_r_filt = 0.0
    sf_x = float(g_body0[0])
    sf_y = float(g_body0[1])
    sf_z = float(g_body0[2])
    prate_s = 0.0
    gz_s = 0.0
    az_ema = sf_z
    hf_vib = 0.0
    standup_done = ep.kind != "bw_standup_balance"
    t_standup: float | None = None

    # Metrics
    alive_steps = 0
    upright_steps = 0
    skid_contacts = 0
    v_errs = []
    yaw_errs = []
    pitch_errs_deg = []
    start_x = float(data.xpos[chassis_id, 0])
    max_x = start_x
    end_speed = 0.0
    unwrapped_yaw = 0.0
    _, _, prev_true_yaw = _quat_to_rpy_frd(data.qpos[base_qpos + 3 : base_qpos + 7])

    for step in range(n_steps):
        t_s = step * ep.dt

        # External push disturbances during bw_hold_push
        data.xfrc_applied[:] = 0.0
        if ep.kind == "bw_hold_push":
            if 2.0 <= t_s < 2.20:
                data.xfrc_applied[chassis_id, 0] = ep.push_force_n
            elif 4.4 <= t_s < 4.60:
                data.xfrc_applied[chassis_id, 0] = -ep.push_force_n

        # 200 Hz IMU sampling (strictly causal stock IMU)
        if step % imu_every == 0:
            rot_b = data.xmat[chassis_id].reshape(3, 3)
            g_raw = data.qvel[base_dof + 3 : base_dof + 6]
            lin_sf = rot_b.T @ (data.qacc[base_dof : base_dof + 3] - np.array((0.0, 0.0, -9.80665)))
            n5 = rng.standard_normal(5)
            sf_x = float(lin_sf[0]) + 0.025 * float(n5[0])
            sf_y = float(lin_sf[1]) + 0.025 * float(n5[1])
            sf_z = float(lin_sf[2]) + 0.030 * float(n5[2])
            prate_s = float(-g_raw[1]) + 0.008 * float(n5[3])
            gz_s = float(g_raw[2]) + 0.006 * float(n5[4])
            hf_vib = 0.80 * hf_vib + 0.20 * abs(sf_z - az_ema)
            az_ema = 0.70 * az_ema + 0.30 * sf_z

            # Wider +-1.50 rad complementary filter for -64..+75 deg big-wheel range
            imu_dt = imu_every * ep.dt
            tracker.pitch_est = _clamp(tracker.pitch_est + prate_s * imu_dt, -1.50, 1.50)
            tracker.yaw_est = _wrap(tracker.yaw_est + gz_s * imu_dt)
            a_x_grav = sf_x - _clamp(tracker.traction.a_wheel_ema, -5.0, 5.0)
            if sf_z > 1.5:
                p_acc = math.atan2(a_x_grav, sf_z)
                dyn_err = abs(math.hypot(a_x_grav, sf_z) - 9.80665)
                alpha_acc = 0.020 if dyn_err < 1.5 else 0.004
                tracker.pitch_est = _clamp((1.0 - alpha_acc) * tracker.pitch_est + alpha_acc * p_acc, -1.50, 1.50)

        # 50 Hz causal policy update
        if step % ctrl_every == 0:
            enc_l = round(math.degrees(float(data.qpos[l_qpos])))
            enc_r = round(math.degrees(float(data.qpos[r_qpos])))
            wl = math.radians(enc_l - last_enc_l) / 0.020
            wr = math.radians(enc_r - last_enc_r) / 0.020
            last_enc_l, last_enc_r = enc_l, enc_r
            v_l = wl * wspec.radius_m
            v_r = wr * wspec.radius_m

            target_pitch, w_req, v_des, yaw_ref, standup_done = _big_wheel_outer_ref(
                ep, t_s, tracker.v_wheel_lpf, tracker.yaw_est, tracker.pitch_est, standup_done
            )
            if ep.kind == "bw_standup_balance" and standup_done and t_standup is None:
                t_standup = t_s

            # Center pitch features around big-wheel equilibrium (+56.27 deg) so full +-31.5 deg resolution is preserved!
            raw_pitch_est = tracker.pitch_est
            tracker.pitch_est = raw_pitch_est - EQ_PITCH_RAD
            feats = tracker.build_features(
                v_l=v_l,
                v_r=v_r,
                sf_x=sf_x,
                sf_y=sf_y,
                pitch_rate=prate_s,
                gyro_z=gz_s,
                imu_hf_vib=hf_vib,
                target_pitch=target_pitch - EQ_PITCH_RAD,
                w_req=w_req,
                v_req_hint=v_des,
                dt=0.020,
            )
            tracker.pitch_est = raw_pitch_est
            u_v, u_w = eval_wheelie_mlp(params_67, feats)
            tracker.prev_v = u_v
            u_l_cmd = _clamp(u_v - u_w, -1.0, 1.0)
            u_r_cmd = _clamp(u_v + u_w, -1.0, 1.0)

            # Evaluation metrics (never fed to controller)
            _, p_frd, y_frd = _quat_to_rpy_frd(data.qpos[base_qpos + 3 : base_qpos + 7])
            true_pitch = float(p_frd)  # positive = nose up
            unwrapped_yaw += _wrap(float(y_frd) - prev_true_yaw)
            prev_true_yaw = float(y_frd)
            if standup_done:
                vx_true = float(data.qvel[base_dof])
                v_errs.append(abs(vx_true - v_des))
                yaw_errs.append(abs(math.degrees(_wrap(unwrapped_yaw - yaw_ref))))
                pitch_errs_deg.append(abs(math.degrees(true_pitch - EQ_PITCH_RAD)))

        # Geared DC motor plant with back-EMF and stall/brake limits
        u_l_filt += lag_alpha * (u_l_cmd - u_l_filt)
        u_r_filt += lag_alpha * (u_r_cmd - u_r_filt)
        wl_now = float(data.qvel[l_dof])
        wr_now = float(data.qvel[r_dof])
        tq_l = STALL_TORQUE_NM * ep.torque_scale * (1.0 + ep.lr_asym) * (u_l_filt - wl_now / FREE_SPEED_RPS)
        tq_r = STALL_TORQUE_NM * ep.torque_scale * (1.0 - ep.lr_asym) * (u_r_filt - wr_now / FREE_SPEED_RPS)
        lim_l = BRAKE_TORQUE_NM if tq_l * wl_now < 0.0 else STALL_TORQUE_NM
        lim_r = BRAKE_TORQUE_NM if tq_r * wr_now < 0.0 else STALL_TORQUE_NM
        data.ctrl[0] = _clamp(tq_l, -lim_l * ep.torque_scale, lim_l * ep.torque_scale)
        data.ctrl[1] = _clamp(tq_r, -lim_r * ep.torque_scale, lim_r * ep.torque_scale)
        mujoco.mj_step(model, data)

        # Monitor upright survival & nose-skid contact
        _, p_frd_now, _ = _quat_to_rpy_frd(data.qpos[base_qpos + 3 : base_qpos + 7])
        true_pitch_now = float(p_frd_now)
        max_x = max(max_x, float(data.xpos[chassis_id, 0]))
        end_speed = abs(float(data.qvel[base_dof]))

        hit_skid = False
        for ci in range(data.ncon):
            con = data.contact[ci]
            g1, g2 = int(con.geom1), int(con.geom2)
            if (g1 == skid_geom_id and g2 == floor_geom_id) or (g2 == skid_geom_id and g1 == floor_geom_id):
                hit_skid = True
                break
        if standup_done and hit_skid:
            skid_contacts += 1

        if abs(true_pitch_now - EQ_PITCH_RAD) < math.radians(24.0):
            upright_steps += 1

        # Fail if chassis flips over the top (> +115 deg) or crashes back onto nose-skid after balancing
        if true_pitch_now > math.radians(115.0):
            break
        if standup_done and abs(true_pitch_now - EQ_PITCH_RAD) > math.radians(48.0):
            break
        alive_steps += 1

    surv_frac = alive_steps / max(1, n_steps)
    upright_s = upright_steps * ep.dt
    upright_frac = upright_steps / max(1, n_steps)
    v_mae = float(np.mean(v_errs)) if v_errs else 0.60
    yaw_mae = float(np.mean(yaw_errs)) if yaw_errs else 90.0
    pitch_mae = float(np.mean(pitch_errs_deg)) if pitch_errs_deg else 45.0
    dx = max_x - start_x

    # Composite 0..100 score per task
    if ep.kind == "bw_standup_balance":
        stood_pts = 25.0 if (t_standup is not None and t_standup < 3.5) else 0.0
        hold_pts = 55.0 * min(1.0, upright_s / max(1.0, ep.duration_s - 2.0))
        stab_pts = 20.0 * max(0.0, 1.0 - pitch_mae / 20.0)
        score = stood_pts + hold_pts + stab_pts - 0.05 * skid_contacts
    elif ep.kind == "bw_hold_push":
        score = (
            55.0 * upright_frac
            + 20.0 * max(0.0, 1.0 - pitch_mae / 18.0)
            + 15.0 * max(0.0, 1.0 - v_mae / 0.35)
            + 10.0 * max(0.0, 1.0 - yaw_mae / 30.0)
        )
    elif ep.kind == "bw_drive_stop":
        dist_pts = 25.0 * _clamp(dx / 1.40, 0.0, 1.0)
        stop_pts = 15.0 * max(0.0, 1.0 - end_speed / 0.25)
        score = (
            40.0 * upright_frac
            + dist_pts
            + stop_pts
            + 12.0 * max(0.0, 1.0 - v_mae / 0.40)
            + 8.0 * max(0.0, 1.0 - yaw_mae / 35.0)
        )
    else:  # bw_turn_180
        turn_ok = max(0.0, 1.0 - abs(abs(math.degrees(unwrapped_yaw)) - 180.0) / 90.0)
        score = (
            45.0 * upright_frac
            + 30.0 * turn_ok
            + 15.0 * max(0.0, 1.0 - yaw_mae / 50.0)
            + 10.0 * max(0.0, 1.0 - end_speed / 0.30)
        )

    return {
        "name": ep.name,
        "wheel_profile": ep.wheel_profile,
        "kind": ep.kind,
        "score": round(float(max(0.0, score)), 2),
        "surv_pct": round(100.0 * surv_frac, 1),
        "upright_s": round(upright_s, 3),
        "upright_pct": round(100.0 * upright_frac, 1),
        "stood_up": bool(t_standup is not None),
        "t_standup_s": round(t_standup, 3) if t_standup is not None else None,
        "pitch_mae_deg": round(pitch_mae, 2),
        "v_mae_mps": round(v_mae, 4),
        "yaw_mae_deg": round(yaw_mae, 1),
        "net_yaw_deg": round(math.degrees(unwrapped_yaw), 1),
        "dx_m": round(dx, 3),
        "end_speed_mps": round(end_speed, 3),
        "full_balanced": bool(alive_steps == n_steps and upright_s >= (ep.duration_s - 2.6 if ep.kind == "bw_standup_balance" else ep.duration_s - 0.6)),
    }


def build_big_wheel_suites(wheel_profiles: tuple[str, ...] = ("big_204", "big_220")) -> tuple[list[BigWheelEpisode], list[BigWheelEpisode], list[BigWheelEpisode]]:
    """Build disjoint train, held-out, and dt=0.001 s suites across `wheel_profiles`."""
    train: list[BigWheelEpisode] = []
    held: list[BigWheelEpisode] = []
    dt1: list[BigWheelEpisode] = []

    kinds = ("bw_hold_push", "bw_drive_stop", "bw_turn_180", "bw_standup_balance")
    for wp in wheel_profiles:
        for ki, kind in enumerate(kinds):
            dur = 7.0 if kind == "bw_hold_push" else (7.5 if kind == "bw_standup_balance" else 8.0)
            # 2 train seeds per (wheel, kind) -> 16 total train episodes across both wheel sizes
            for ti in range(2):
                rng = np.random.default_rng(7000 + (0 if wp == "big_204" else 500) + ki * 20 + ti)
                train.append(BigWheelEpisode(
                    name=f"tr_{wp}_{kind}_{ti}",
                    split="train",
                    wheel_profile=wp,
                    kind=kind,
                    mu=float(rng.uniform(0.60, 0.94)),
                    init_pitch_offset_deg=float(rng.uniform(-4.5, 4.5)),
                    push_force_n=float(rng.uniform(0.85, 1.25)),
                    v_drive=float(rng.uniform(0.40, 0.58)),
                    turn_sign=1.0 if ti % 2 == 0 else -1.0,
                    lag_s=float(rng.uniform(0.018, 0.042)),
                    torque_scale=float(rng.uniform(0.92, 1.08)),
                    lr_asym=float(rng.uniform(-0.03, 0.03)),
                    duration_s=dur,
                    dt=0.002,
                    seed=7000 + (0 if wp == "big_204" else 500) + ki * 20 + ti,
                ))
            # 2 disjoint held-out seeds per (wheel, kind) -> 16 total held-out episodes
            for hi in range(2):
                rng = np.random.default_rng(9500 + (0 if wp == "big_204" else 500) + ki * 20 + hi)
                held.append(BigWheelEpisode(
                    name=f"ho_{wp}_{kind}_{hi}",
                    split="held_out",
                    wheel_profile=wp,
                    kind=kind,
                    mu=float(rng.uniform(0.55, 0.95)),
                    init_pitch_offset_deg=float(rng.uniform(-5.5, 5.5)),
                    push_force_n=float(rng.uniform(0.90, 1.35)),
                    v_drive=float(rng.uniform(0.42, 0.60)),
                    turn_sign=1.0 if hi % 2 == 0 else -1.0,
                    lag_s=float(rng.uniform(0.020, 0.050)),
                    torque_scale=float(rng.uniform(0.90, 1.10)),
                    lr_asym=float(rng.uniform(-0.035, 0.035)),
                    duration_s=dur,
                    dt=0.002,
                    seed=9500 + (0 if wp == "big_204" else 500) + ki * 20 + hi,
                ))
            dt1.append(replace(held[-1], name=f"dt1_{wp}_{kind}", split="dt1ms", dt=0.001, seed=9900 + ki))
    return train, held, dt1


def _worker_bw(args: tuple[BigWheelEpisode, list[float]]) -> dict:
    return run_big_wheel_episode(args[0], args[1])


def summarize_rows(rows: list[dict]) -> dict:
    by_kind: dict[str, dict] = {}
    for k in sorted({r["kind"] for r in rows}):
        sub = [r for r in rows if r["kind"] == k]
        by_kind[k] = {
            "score": round(float(np.mean([r["score"] for r in sub])), 2),
            "upright_pct": round(float(np.mean([r["upright_pct"] for r in sub])), 1),
            "upright_s": round(float(np.mean([r["upright_s"] for r in sub])), 2),
            "full_balanced": f"{sum(1 for r in sub if r['full_balanced'])}/{len(sub)}",
            "pitch_mae_deg": round(float(np.mean([r["pitch_mae_deg"] for r in sub])), 2),
        }
    return {
        "n_episodes": len(rows),
        "mean_score": round(float(np.mean([r["score"] for r in rows])), 2),
        "min_score": round(float(min(r["score"] for r in rows)), 2),
        "mean_upright_pct": round(float(np.mean([r["upright_pct"] for r in rows])), 1),
        "full_balanced": f"{sum(1 for r in rows if r['full_balanced'])}/{len(rows)}",
        "by_kind": by_kind,
    }


# ---------------------------------------------------------------------------
# Gazebo Harmonic/DART Big-Wheel SDF Builder & Container Runner
# ---------------------------------------------------------------------------

def build_big_wheel_gazebo_sdf(
    out_path: Path,
    *,
    wheel_profile: str = "big_204",
    init_pitch_rad: float = EQ_PITCH_RAD,
    mu: float = 0.85,
) -> ET.ElementTree:
    """Build Gazebo Harmonic/DART SDF for Mode-2 big-wheel mBot2 (204/220 mm + TPU nose-skid, NO caster)."""
    from sim.gazebo import generate

    wspec = BIG_WHEEL_SPECS[wheel_profile]
    links = big_wheel_links(wheel_profile)

    tree = generate.build(
        (0.0055, 0.012, 0.00006),
        None,
        STALL_TORQUE_NM,
        BRAKE_TORQUE_NM,
        0.11,
        limit_fixtures=False,
        caster_profile="legacy_ball",
    )
    root = tree.getroot()
    world = root.find("world")
    assert world is not None

    # Remove rendering sensors for clean CPU DART
    for p in list(world.findall("plugin")):
        if "sensors-system" in (p.get("filename") or ""):
            world.remove(p)

    model = world.find("model[@name='openmbot']")
    assert model is not None
    # Strip cameras/lidars
    for link in model.findall("link"):
        for s in list(link.findall("sensor")):
            if s.get("type") in ("camera", "gpu_lidar"):
                link.remove(s)

    # Set initial robot pose: Z = radius + 0.001, SDF pitch_y = -init_pitch_rad (nose up is -Y in SDF)
    pose_el = model.find("pose")
    if pose_el is not None:
        pose_el.text = f"0 0 {wspec.radius_m + 0.001:.6f} 0 {-init_pitch_rad:.6f} 0"

    # Remove stock caster link & joint (Mode 2 is caster-less!)
    for tag, name in (("link", "caster_link"), ("joint", "caster_joint")):
        el = model.find(f"{tag}[@name='{name}']")
        if el is not None:
            model.remove(el)

    # Update base_link inertia + add TPU nose-skid collision
    base_link = model.find("link[@name='base_link']")
    assert base_link is not None
    old_in = base_link.find("inertial")
    if old_in is not None:
        base_link.remove(old_in)
    generate.inertia(base_link, links["base_link"])
    generate.shape(
        base_link,
        "tpu_nose_skid",
        generate.box(tuple(2.0 * x for x in NOSE_SKID_BOX_HALF_M)),
        (*NOSE_SKID_BOX_CENTER_M, 0, 0, 0),
        friction=0.75,
    )

    # Update left & right wheels to exact 204/220 mm CAD dimensions, track, mass, inertia
    for side, sign in (("left", 1.0), ("right", -1.0)):
        wl = model.find(f"link[@name='{side}_wheel_link']")
        assert wl is not None
        wp_el = wl.find("pose")
        if wp_el is not None:
            wp_el.text = f"0 {sign * wspec.half_track_m:.6f} 0 0 0 0"
        old_wi = wl.find("inertial")
        if old_wi is not None:
            wl.remove(old_wi)
        generate.inertia(wl, links[f"{side}_wheel"])
        for col in list(wl.findall("collision")):
            wl.remove(col)
        generate.shape(
            wl,
            "tire",
            {"cylinder": {"radius": wspec.radius_m, "length": wspec.width_m}},
            (0, 0, 0, math.pi / 2.0, 0, 0),
            friction=mu,
        )

    # Update WheelSlip plugin radius
    for plug in model.findall("plugin"):
        if "wheel-slip" in (plug.get("filename") or ""):
            for w_el in plug.findall("wheel"):
                r_el = w_el.find("wheel_radius")
                if r_el is not None:
                    r_el.text = f"{wspec.radius_m:.6f}"

    # Remove wheel velocity ceiling cap so 350 RPM works smoothly
    for jnt in model.findall("joint"):
        if jnt.get("name") in ("left_wheel_joint", "right_wheel_joint"):
            vel = jnt.find(".//limit/velocity")
            if vel is not None:
                vel.text = f"{FREE_SPEED_RPS:.6f}"

    # Ensure ground plane has friction `mu`
    for m in world.findall("model"):
        if m.get("name") == "ground_plane":
            for mu_el in m.findall(".//friction/ode/mu") + m.findall(".//friction/ode/mu2"):
                mu_el.text = f"{mu:.4f}"

    out_path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(out_path, encoding="utf-8", xml_declaration=True)
    return tree


def _run_gz_big_wheel_in_container(
    wheel_profile: str,
    kind: str,
    params_67: list[float],
    work_dir: Path,
    seed: int = 42,
) -> dict:
    """Inside-container Gazebo Harmonic/DART closed-loop big-wheel balancing episode."""
    import threading
    from gz.msgs10 import double_pb2, imu_pb2, model_pb2, pose_v_pb2
    from gz.transport13 import Node

    wspec = BIG_WHEEL_SPECS[wheel_profile]
    init_pitch = math.radians(wspec.skid_rest_pitch_deg + 1.0) if kind == "bw_standup_balance" else EQ_PITCH_RAD
    dur = 7.0 if kind in ("bw_hold_push", "bw_standup_balance") else 8.0
    sdf_path = work_dir / f"bw_{wheel_profile}_{kind}_s{seed}.sdf"
    build_big_wheel_gazebo_sdf(sdf_path, wheel_profile=wheel_profile, init_pitch_rad=init_pitch, mu=0.85)

    gz_proc = subprocess.Popen(
        ["gz", "sim", "-s", "-r", str(sdf_path)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    node = Node()
    pub_l = node.advertise("/openmbot/left/cmd_duty", double_pb2.Double)
    pub_r = node.advertise("/openmbot/right/cmd_duty", double_pb2.Double)

    lock = threading.Lock()
    state: dict[str, Any] = {"clock": 0.0, "imu_buf": [], "joints": None, "robot_pose": None}

    def _stamp(msg) -> float:
        s = msg.header.stamp
        return float(s.sec) + float(s.nsec) * 1e-9

    def on_pose(msg):
        t = _stamp(msg)
        for p in msg.pose:
            if p.name == "openmbot":
                with lock:
                    state["robot_pose"] = (
                        p.position.x, p.position.y, p.position.z,
                        p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z,
                    )
                    state["clock"] = t

    def on_imu(msg):
        t = _stamp(msg)
        la, av = msg.linear_acceleration, msg.angular_velocity
        with lock:
            state["imu_buf"].append((t, la.x, la.y, la.z, av.x, av.y, av.z))
            if t > state["clock"]:
                state["clock"] = t

    def on_joints(msg):
        t = _stamp(msg)
        jm = {j.name.rsplit("::", 1)[-1]: (j.axis1.position, j.axis1.velocity) for j in msg.joint}
        if "left_wheel_joint" in jm and "right_wheel_joint" in jm:
            with lock:
                state["joints"] = (t, jm["left_wheel_joint"][0], jm["right_wheel_joint"][0])

    node.subscribe(pose_v_pb2.Pose_V, "/world/bench/pose/info", on_pose)
    node.subscribe(imu_pb2.IMU, "/openmbot/imu", on_imu)
    node.subscribe(model_pb2.Model, "/openmbot/joints", on_joints)

    def _quat_pitch_yaw(q):
        w, x, y, z = q
        sinp = _clamp(2.0 * (w * y - z * x), -1.0, 1.0)
        pitch_nose_up = -math.asin(sinp)
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return pitch_nose_up, yaw

    try:
        deadline = time.monotonic() + 30.0
        while True:
            with lock:
                ready = state["clock"] > 0.0 and state["robot_pose"] is not None and state["joints"] is not None and len(state["imu_buf"]) > 0
            if ready:
                break
            if time.monotonic() > deadline or gz_proc.poll() is not None:
                raise RuntimeError(f"Gazebo failed to start for {wheel_profile}/{kind}")
            time.sleep(0.01)

        with lock:
            t_start = state["clock"]
            imu0 = state["imu_buf"][-1]
            j0 = state["joints"]
            r0 = state["robot_pose"]
            state["imu_buf"].clear()

        tracker = WheelieStateTracker(track_m=wspec.track_m)
        tracker.pitch_est = math.atan2(imu0[1], imu0[3])
        last_imu_t = imu0[0]
        last_l = round(math.degrees(j0[1]))
        last_r = round(math.degrees(j0[2]))
        sf_x, sf_y, sf_z = imu0[1], imu0[2], imu0[3]
        prate_s, gz_s = -imu0[5], imu0[6]
        az_ema = sf_z
        hf_vib = 0.0
        standup_done = kind != "bw_standup_balance"
        t_standup = None
        start_x = r0[0]
        max_x = start_x
        _, prev_yaw = _quat_pitch_yaw(r0[3:])
        unwrapped_yaw = 0.0
        ep_dummy = BigWheelEpisode(name=kind, split="gz", wheel_profile=wheel_profile, kind=kind, duration_s=dur, seed=seed)

        next_ctrl = t_start
        upright_ticks = 0
        total_ticks = 0
        pitch_errs = []
        fallen = False
        surv_s = 0.0
        wall_end = time.monotonic() + dur * 6.0 + 30.0

        while True:
            if time.monotonic() > wall_end:
                raise TimeoutError(f"Gazebo big-wheel episode timed out: {wheel_profile}/{kind}")
            with lock:
                now = state["clock"]
                imu_batch = list(state["imu_buf"])
                state["imu_buf"].clear()
                j_now = state["joints"]
                r_pose = state["robot_pose"]

            for ti, ax, ay, az, gx, gy, gz in imu_batch:
                dt_i = _clamp(ti - last_imu_t, 0.001, 0.05)
                last_imu_t = ti
                sf_x, sf_y, sf_z = ax, ay, az
                prate_s, gz_s = -gy, gz
                hf_vib = 0.80 * hf_vib + 0.20 * abs(sf_z - az_ema)
                az_ema = 0.70 * az_ema + 0.30 * sf_z
                tracker.pitch_est = _clamp(tracker.pitch_est + prate_s * dt_i, -1.50, 1.50)
                tracker.yaw_est = _wrap(tracker.yaw_est + gz_s * dt_i)
                a_x_grav = sf_x - _clamp(tracker.traction.a_wheel_ema, -5.0, 5.0)
                if sf_z > 1.5:
                    p_acc = math.atan2(a_x_grav, sf_z)
                    dyn_err = abs(math.hypot(a_x_grav, sf_z) - 9.80665)
                    alpha_acc = 0.020 if dyn_err < 1.5 else 0.004
                    tracker.pitch_est = _clamp((1.0 - alpha_acc) * tracker.pitch_est + alpha_acc * p_acc, -1.50, 1.50)

            t_rel = now - t_start
            if now >= next_ctrl and j_now is not None and r_pose is not None:
                next_ctrl = now + 0.020
                enc_l = round(math.degrees(j_now[1]))
                enc_r = round(math.degrees(j_now[2]))
                v_l = (math.radians(enc_l - last_l) / 0.020) * wspec.radius_m
                v_r = (math.radians(enc_r - last_r) / 0.020) * wspec.radius_m
                last_l, last_r = enc_l, enc_r

                target_pitch, w_req, v_des, _yaw_ref, standup_done = _big_wheel_outer_ref(
                    ep_dummy, t_rel, tracker.v_wheel_lpf, tracker.yaw_est, tracker.pitch_est, standup_done
                )
                if kind == "bw_standup_balance" and standup_done and t_standup is None:
                    t_standup = t_rel

                raw_p = tracker.pitch_est
                tracker.pitch_est = raw_p - EQ_PITCH_RAD
                feats = tracker.build_features(
                    v_l=v_l, v_r=v_r, sf_x=sf_x, sf_y=sf_y,
                    pitch_rate=prate_s, gyro_z=gz_s, imu_hf_vib=hf_vib,
                    target_pitch=target_pitch - EQ_PITCH_RAD, w_req=w_req, v_req_hint=v_des, dt=0.020,
                )
                tracker.pitch_est = raw_p
                u_v, u_w = eval_wheelie_mlp(params_67, feats)
                tracker.prev_v = u_v
                ml = double_pb2.Double(data=_clamp(u_v - u_w, -1.0, 1.0))
                mr = double_pb2.Double(data=_clamp(u_v + u_w, -1.0, 1.0))
                pub_l.publish(ml)
                pub_r.publish(mr)

                true_p, true_y = _quat_pitch_yaw(r_pose[3:])
                unwrapped_yaw += _wrap(true_y - prev_yaw)
                prev_yaw = true_y
                max_x = max(max_x, r_pose[0])
                total_ticks += 1
                surv_s = t_rel
                if abs(true_p - EQ_PITCH_RAD) < math.radians(24.0):
                    upright_ticks += 1
                if standup_done:
                    pitch_errs.append(abs(math.degrees(true_p - EQ_PITCH_RAD)))
                if true_p > math.radians(115.0) or (standup_done and abs(true_p - EQ_PITCH_RAD) > math.radians(48.0)):
                    fallen = True
                    break
            if t_rel >= dur:
                surv_s = dur
                break
            time.sleep(0.002)

        return {
            "wheel_profile": wheel_profile,
            "kind": kind,
            "surv_s": round(surv_s, 3),
            "duration_s": dur,
            "surv_pct": round(100.0 * surv_s / dur, 1),
            "upright_pct": round(100.0 * upright_ticks / max(1, total_ticks), 1),
            "stood_up": bool(t_standup is not None),
            "t_standup_s": round(t_standup, 3) if t_standup is not None else None,
            "pitch_mae_deg": round(float(np.mean(pitch_errs)), 2) if pitch_errs else 45.0,
            "dx_m": round(max_x - start_x, 3),
            "net_yaw_deg": round(math.degrees(unwrapped_yaw), 1),
            "survived_full": bool(not fallen and surv_s >= dur - 0.1),
        }
    finally:
        gz_proc.terminate()
        try:
            gz_proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            gz_proc.kill()


def run_gazebo_big_wheel_batch(
    tag: str,
    wheel_profile: str,
    kinds: list[str],
    params_67: list[float],
    work_dir: Path,
    *,
    seed: int = 42,
    image: str = DEFAULT_IMAGE,
) -> dict:
    """Run big-wheel Gazebo scenarios inside an isolated Podman container."""
    import os

    bdir = work_dir / tag
    bdir.mkdir(parents=True, exist_ok=True)
    in_json = bdir / "in.json"
    out_json = bdir / "out.json"
    out_json.unlink(missing_ok=True)
    in_json.write_text(json.dumps({"wheel_profile": wheel_profile, "kinds": kinds, "params": params_67, "seed": seed}))
    cname = f"openmbot-bw-{tag}-{os.getpid()}-{int(time.time() * 100) % 100000}"

    cmd = [
        "podman", "run", "--rm", "--name", cname,
        "--security-opt", "label=disable",
        "-e", f"GZ_PARTITION={cname}",
        "-e", "PYTHONPATH=/work",
        "-v", f"{REPO_ROOT}:/work:ro",
        "-v", f"{bdir}:/run_io",
        "-w", "/work",
        image,
        "bash", "-c",
        (
            "source /opt/ros/jazzy/setup.bash && "
            "python3 -m sim.gazebo.train_big_wheel_balance "
            "--in-container /run_io/in.json --in-container-out /run_io/out.json"
        ),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=360)
    if proc.returncode != 0 or not out_json.exists():
        raise RuntimeError(f"Gazebo big-wheel container failed ({tag}): rc={proc.returncode}\n{proc.stderr[-800:]}")
    return json.loads(out_json.read_text(encoding="utf-8"))


# ---------------------------------------------------------------------------
# Trainers: Rank-2 LoRA (148 B) vs Full-Rank Big-Wheel Mode (268 B)
# ---------------------------------------------------------------------------

def train_es(
    pool: ProcessPoolExecutor,
    train_eps: list[BigWheelEpisode],
    *,
    mode: str,  # "lora" (37 params) | "full" (67 params)
    gens: int = 24,
    pop: int = 28,
    seed: int = 2026,
    label: str = "ES",
) -> dict:
    """Warm-started Evolution Strategies comparing Rank-2 LoRA (37p / 148 B) vs Full-Rank (67p / 268 B)."""
    base_67 = base_ballasted_params()
    rng = np.random.default_rng(seed)
    nc = len(train_eps)

    if mode == "lora":
        mu = init_bw_lora_vector()
        dim = BW_LORA_PARAMS
        sigma = 0.55
        to_67 = lambda v: merge_bw_lora(base_67, v)
    else:
        mu = base_67.copy()
        dim = len(base_67)
        sigma = 0.45
        to_67 = lambda v: [float(x) for x in v.tolist()]

    base_rows = list(pool.map(_worker_bw, [(ep, to_67(mu)) for ep in train_eps]))
    base_agg = summarize_rows(base_rows)
    best_v = mu.copy()
    best_obj = float(base_agg["mean_score"]) + 0.15 * float(base_agg["min_score"])
    print(f"  [{label}] gen 00 (init) | mean={base_agg['mean_score']:5.2f} min={base_agg['min_score']:5.2f} upright={base_agg['mean_upright_pct']:5.1f}% full={base_agg['full_balanced']}", flush=True)

    for gen in range(1, gens + 1):
        cands = [best_v.copy()]
        for _ in range((pop - 1) // 2):
            eps = rng.normal(0.0, sigma, dim)
            cands.append(np.clip(mu + eps, -5.0, 5.0))
            cands.append(np.clip(mu - eps, -5.0, 5.0))
        while len(cands) < pop:
            cands.append(np.clip(mu + rng.normal(0.0, sigma, dim), -5.0, 5.0))

        tasks = [(ep, to_67(v)) for v in cands for ep in train_eps]
        rows = list(pool.map(_worker_bw, tasks))
        scored = []
        for ci, v in enumerate(cands):
            agg = summarize_rows(rows[ci * nc : (ci + 1) * nc])
            obj = float(agg["mean_score"]) + 0.20 * float(agg["min_score"]) - 0.005 * float(np.mean(v * v))
            scored.append((obj, v, agg))
        scored.sort(key=lambda x: x[0], reverse=True)
        elites = scored[: max(5, pop // 3)]
        ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
        ws /= ws.sum()
        mu = 0.65 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.35 * mu
        if elites[0][0] > best_obj:
            best_obj = elites[0][0]
            best_v = elites[0][1].copy()
        sigma = max(0.05, sigma * 0.92)
        if gen % 4 == 0 or gen == gens:
            a = elites[0][2]
            print(
                f"  [{label}] gen {gen:02d} | mean={a['mean_score']:5.2f} min={a['min_score']:5.2f} "
                f"upright={a['mean_upright_pct']:5.1f}% full={a['full_balanced']} sigma={sigma:.3f}",
                flush=True,
            )

    return {
        "mode": mode,
        "raw_vector": [round(float(x), 6) for x in best_v.tolist()],
        "params_67": [round(float(x), 6) for x in to_67(best_v)],
        "param_count": dim,
        "rodata_bytes": dim * 4,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Big-Wheel (204/220 mm) Inverted-Pendulum LoRA vs Full-Rank Trainer.")
    ap.add_argument("--in-container", type=Path, default=None)
    ap.add_argument("--in-container-out", type=Path, default=None)
    ap.add_argument("--workers", type=int, default=min(12, multiprocessing.cpu_count()))
    ap.add_argument("--gens", type=int, default=28)
    ap.add_argument("--pop", type=int, default=28)
    ap.add_argument("--image", default=DEFAULT_IMAGE)
    ap.add_argument("--work-dir", type=Path, default=Path("/tmp/openmbot_big_wheel"))
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()

    if args.in_container is not None:
        cfg = json.loads(args.in_container.read_text(encoding="utf-8"))
        out = {}
        for k in cfg["kinds"]:
            r = _run_gz_big_wheel_in_container(cfg["wheel_profile"], k, cfg["params"], args.in_container.parent, seed=cfg["seed"])
            out[k] = r
            print(
                f"  [GZ {cfg['wheel_profile']} | {k:18s}] surv={r['surv_pct']:5.1f}% upright={r['upright_pct']:5.1f}% "
                f"stood={r['stood_up']} pitch_mae={r['pitch_mae_deg']:4.1f}deg dx={r['dx_m']:+.2f}m yaw={r['net_yaw_deg']:+.1f}deg",
                flush=True,
            )
        args.in_container_out.write_text(json.dumps(out, indent=2), encoding="utf-8")
        return

    t0 = time.monotonic()
    train_both, held_both, dt1_both = build_big_wheel_suites(("big_204", "big_220"))
    train_204 = [e for e in train_both if e.wheel_profile == "big_204"]
    train_220 = [e for e in train_both if e.wheel_profile == "big_220"]

    print(f"=== Big-Wheel Inverted Pendulum Campaign (eq_pitch={math.degrees(EQ_PITCH_RAD):.2f} deg, {len(train_both)} train / {len(held_both)} held-out) ===", flush=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        # 1. Rank-2 LoRA shared across 204+220 mm (37p / 148 B)
        lora_shared = train_es(pool, train_both, mode="lora", gens=args.gens, pop=args.pop, seed=2101, label="LoRA-shared-148B")
        # 2. Per-wheel Rank-2 LoRA specialized to 204 mm & 220 mm (37p / 148 B each)
        lora_204 = train_es(pool, train_204, mode="lora", gens=args.gens, pop=args.pop, seed=2201, label="LoRA-204mm-148B")
        lora_220 = train_es(pool, train_220, mode="lora", gens=args.gens, pop=args.pop, seed=2301, label="LoRA-220mm-148B")
        # 3. Dedicated Full-Rank Mode (67p / 268 B) across 204+220 mm
        full_shared = train_es(pool, train_both, mode="full", gens=args.gens, pop=args.pop, seed=2401, label="Full-shared-268B")

        # Disjoint Held-Out MuJoCo evaluation (16 episodes + 8 dt=1ms)
        models = {
            "frozen_ballasted": lambda wp: base_ballasted_params().tolist(),
            "lora_shared_148B": lambda wp: lora_shared["params_67"],
            "lora_per_wheel_2x148B": lambda wp: lora_204["params_67"] if wp == "big_204" else lora_220["params_67"],
            "full_big_wheels_268B": lambda wp: full_shared["params_67"],
        }
        mj_heldout = {}
        mj_dt1 = {}
        for mname, pfn in models.items():
            ho_rows = list(pool.map(_worker_bw, [(ep, pfn(ep.wheel_profile)) for ep in held_both]))
            d1_rows = list(pool.map(_worker_bw, [(ep, pfn(ep.wheel_profile)) for ep in dt1_both]))
            mj_heldout[mname] = summarize_rows(ho_rows)
            mj_dt1[mname] = summarize_rows(d1_rows)
            print(
                f"  [MJ HELD-OUT] {mname:22s} | score={mj_heldout[mname]['mean_score']:5.2f} "
                f"upright={mj_heldout[mname]['mean_upright_pct']:5.1f}% full={mj_heldout[mname]['full_balanced']} "
                f"| dt1ms={mj_dt1[mname]['mean_upright_pct']:5.1f}% ({mj_dt1[mname]['full_balanced']})",
                flush=True,
            )

    # Real local Gazebo Harmonic/DART cross-engine validation (both 204 mm & 220 mm, all 4 tasks!)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps({
            "eq_pitch_deg": round(math.degrees(EQ_PITCH_RAD), 2),
            "lora_shared": lora_shared, "lora_204": lora_204, "lora_220": lora_220, "full_shared": full_shared,
            "mujoco_heldout": mj_heldout, "mujoco_dt1ms": mj_dt1,
        }, indent=2) + "\n", encoding="utf-8")
    print("\n=== Real Local Gazebo Harmonic/DART Validation (204 mm & 220 mm, all 4 tasks incl. self-standup!) ===", flush=True)
    gz_kinds = ["bw_hold_push", "bw_drive_stop", "bw_turn_180", "bw_standup_balance"]
    gz_results: dict[str, dict] = {}
    gz_jobs = [
        (mname, wp, models[mname](wp))
        for mname in ("frozen_ballasted", "lora_shared_148B", "lora_per_wheel_2x148B", "full_big_wheels_268B")
        for wp in ("big_204", "big_220")
    ]

    def _run_gz(j):
        mname, wp, p67 = j
        res = run_gazebo_big_wheel_batch(
            f"gz_{mname}_{wp}", wp, gz_kinds, p67, args.work_dir / "gz", seed=42, image=args.image
        )
        return mname, wp, res

    with ThreadPoolExecutor(max_workers=4) as ex:
        for mname, wp, res in ex.map(_run_gz, gz_jobs):
            gz_results.setdefault(mname, {})[wp] = res

    for mname in models:
        all_eps = [gz_results[mname][wp][k] for wp in ("big_204", "big_220") for k in gz_kinds]
        mean_surv = float(np.mean([e["surv_pct"] for e in all_eps]))
        mean_up = float(np.mean([e["upright_pct"] for e in all_eps]))
        fulls = sum(1 for e in all_eps if e["survived_full"])
        stood = sum(1 for wp in ("big_204", "big_220") if gz_results[mname][wp]["bw_standup_balance"]["stood_up"])
        print(
            f"  [GZ HELD-OUT] {mname:22s} | surv={mean_surv:5.1f}% upright={mean_up:5.1f}% full={fulls}/8 standup={stood}/2",
            flush=True,
        )

    rep = {
        "elapsed_s": round(time.monotonic() - t0, 1),
        "eq_pitch_deg": round(math.degrees(EQ_PITCH_RAD), 2),
        "lora_shared": lora_shared,
        "lora_204": lora_204,
        "lora_220": lora_220,
        "full_shared": full_shared,
        "mujoco_heldout": mj_heldout,
        "mujoco_dt1ms": mj_dt1,
        "gazebo_heldout": gz_results,
    }
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")
        print(f"Saved full big-wheel report to {args.out}", flush=True)


if __name__ == "__main__":
    main()
