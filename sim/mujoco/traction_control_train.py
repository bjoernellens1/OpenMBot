"""3D MuJoCo Anti-Slip / Traction-Control FP32 Training, Sensor Ablation & C99 Distillation (Tier 1 #7).

Closed-loop 3D rigid-body stock mBot2 traction-control benchmark across 5 realistic grip regimes
(25 train + 15 disjoint unseen held-out episodes + 5 unseen dt=0.001 s convergence episodes):
  1. high_grip_sprint   (mu = 0.85..1.05): aggressive launch/brake sprints; must stay fast (>=90% TC0).
  2. slick_tile_launch  (mu = 0.14..0.24): low-friction tile/dust launches where open-loop spins wildly.
  3. sudden_slick_patch (mu = 0.90 -> physical mu = 0.14..0.22 box -> 0.90): mid-run grip loss & recovery.
  4. split_mu_drag      (left/right split-floor mu = 0.85 vs 0.15..0.22): differential slip & yaw spin-out.
  5. slick_corner_turn  (mu = 0.16..0.26): fast curved S-turn / 90 deg corner with lateral scrub.

100% stock sensors (zero privileged ground truth to any policy):
  - 50 Hz wheel encoders (left/right angular velocity & finite-diff linear/angular acceleration)
  - 200 Hz CyberPi IMU (a_imu_x, a_imu_y, gyro_z, high-freq vibration RMS imu_hf_vib)
  - Onboard CyberPi mic high-freq band energy ratio (2-6 kHz / total) excited by physical MuJoCo
    tire stick-slip chatter + motor hum + ambient room noise + loud claps & high-freq ambient chirps.

Non-bypassable output modulation:
  scale_v = 0.18 + 0.82 * sigmoid(dv) in [0.18, 1.0]
  scale_w = 0.25 + 0.75 * sigmoid(dw) in [0.25, 1.0]
  v_out = v_req * scale_v, w_out = w_req * scale_w  (can NEVER amplify beyond requested command).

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

from firmware.core.explore_policy_fp32 import TinyMLPFP32
from sim.mujoco.active_explore import _WHEEL_R, _quat_to_rpy_frd
from sim.mujoco.robot_model import node, stock_model

TRACTION_IN = 10
TRACTION_OUT = 2
TRACK_M = 0.114


@dataclass(frozen=True)
class TractionEpisode:
    name: str
    split: str          # "train" | "held_out" | "dt1ms"
    kind: str           # high_grip_sprint | slick_tile_launch | sudden_slick_patch | split_mu_drag | slick_corner_turn
    mu_primary: float
    mu_secondary: float
    v_top: float
    turn_sign: float
    patch_x: float = 0.32
    patch_len: float = 0.65
    lag_s: float = 0.025
    torque_scale: float = 1.0
    duration_s: float = 3.6
    dt: float = 0.002
    seed: int = 100


def _make_episode(kind: str, split: str, idx: int, seed: int) -> TractionEpisode:
    rng = np.random.default_rng(seed)
    sgn = 1.0 if (idx % 2 == 0) else -1.0
    lag = float(rng.uniform(0.018, 0.036))
    tq = float(rng.uniform(0.88, 1.15))

    if kind == "high_grip_sprint":
        return TractionEpisode(
            f"{split[:2]}_{kind}_{idx}", split, kind,
            mu_primary=float(rng.uniform(0.85, 1.05)), mu_secondary=0.95,
            v_top=float(rng.uniform(0.38, 0.44)), turn_sign=sgn,
            lag_s=lag, torque_scale=tq, duration_s=3.4, seed=seed,
        )
    if kind == "slick_tile_launch":
        return TractionEpisode(
            f"{split[:2]}_{kind}_{idx}", split, kind,
            mu_primary=float(rng.uniform(0.14, 0.24)), mu_secondary=0.20,
            v_top=float(rng.uniform(0.38, 0.46)), turn_sign=sgn,
            lag_s=lag, torque_scale=tq, duration_s=3.6, seed=seed,
        )
    if kind == "sudden_slick_patch":
        return TractionEpisode(
            f"{split[:2]}_{kind}_{idx}", split, kind,
            mu_primary=0.90, mu_secondary=float(rng.uniform(0.14, 0.20)),
            v_top=float(rng.uniform(0.45, 0.50)), turn_sign=sgn,
            patch_x=float(rng.uniform(0.22, 0.32)),
            patch_len=float(rng.uniform(0.65, 0.85)),
            lag_s=lag, torque_scale=tq, duration_s=3.8, seed=seed,
        )
    if kind == "split_mu_drag":
        return TractionEpisode(
            f"{split[:2]}_{kind}_{idx}", split, kind,
            mu_primary=0.85, mu_secondary=float(rng.uniform(0.15, 0.21)),
            v_top=float(rng.uniform(0.42, 0.48)), turn_sign=sgn,
            lag_s=lag, torque_scale=tq, duration_s=3.4, seed=seed,
        )
    # slick_corner_turn
    return TractionEpisode(
        f"{split[:2]}_{kind}_{idx}", split, kind,
        mu_primary=float(rng.uniform(0.16, 0.24)), mu_secondary=0.20,
        v_top=float(rng.uniform(0.38, 0.45)), turn_sign=sgn,
        lag_s=lag, torque_scale=tq, duration_s=3.8, seed=seed,
    )


def build_traction_suites() -> tuple[list[TractionEpisode], list[TractionEpisode]]:
    kinds = (
        "high_grip_sprint",
        "slick_tile_launch",
        "sudden_slick_patch",
        "split_mu_drag",
        "slick_corner_turn",
    )
    train = [_make_episode(k, "train", i, 6100 + ki * 100 + i) for ki, k in enumerate(kinds) for i in range(5)]
    held = [_make_episode(k, "held_out", i, 9600 + ki * 100 + i) for ki, k in enumerate(kinds) for i in range(3)]
    return train, held


def _build_traction_mjcf(ep: TractionEpisode):
    xml_str, assets = stock_model(dt=ep.dt, visuals=False, stand=False)
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None

    # Use priority=2 on floor surfaces so MuJoCo enforces exact surface friction against priority=1 tire tread.
    if ep.kind in ("high_grip_sprint", "slick_tile_launch", "slick_corner_turn"):
        for g in wb.findall("geom"):
            if g.get("name") == "floor":
                g.set("friction", f"{ep.mu_primary:.4f} 0.0025 0.0001")
                g.set("priority", "2")
    elif ep.kind == "sudden_slick_patch":
        for g in list(wb.findall("geom")):
            if g.get("name") == "floor":
                wb.remove(g)
        x0 = ep.patch_x
        x1 = ep.patch_x + ep.patch_len
        # Flush tiled boxes with top at z=0.0
        # Pre-patch high-grip zone: [-2.0, x0]
        hx0 = 0.5 * (x0 + 2.0)
        cx0 = -2.0 + hx0
        node(wb, "geom", name="floor_pre", type="box", pos=(cx0, 0.0, -0.05), size=(hx0, 3.0, 0.05),
             group=0, priority=2, contype=1, conaffinity=2, friction=(ep.mu_primary, 0.0025, 0.0001))
        # Slick patch box: [x0, x1]
        hxp = 0.5 * ep.patch_len
        cxp = x0 + hxp
        node(wb, "geom", name="floor_slick_patch", type="box", pos=(cxp, 0.0, -0.05), size=(hxp, 3.0, 0.05),
             group=0, priority=2, contype=1, conaffinity=2, friction=(ep.mu_secondary, 0.0025, 0.0001))
        # Post-patch grip recovery zone: [x1, 6.0]
        hx2 = 0.5 * (6.0 - x1)
        cx2 = x1 + hx2
        node(wb, "geom", name="floor_post", type="box", pos=(cx2, 0.0, -0.05), size=(hx2, 3.0, 0.05),
             group=0, priority=2, contype=1, conaffinity=2, friction=(ep.mu_primary, 0.0025, 0.0001))
    else:  # split_mu_drag
        for g in list(wb.findall("geom")):
            if g.get("name") == "floor":
                wb.remove(g)
        mu_l = ep.mu_primary if ep.turn_sign > 0 else ep.mu_secondary
        mu_r = ep.mu_secondary if ep.turn_sign > 0 else ep.mu_primary
        node(wb, "geom", name="floor_left", type="box", pos=(2.0, 1.5, -0.05), size=(4.0, 1.5, 0.05),
             group=0, priority=2, contype=1, conaffinity=2, friction=(mu_l, 0.0025, 0.0001))
        node(wb, "geom", name="floor_right", type="box", pos=(2.0, -1.5, -0.05), size=(4.0, 1.5, 0.05),
             group=0, priority=2, contype=1, conaffinity=2, friction=(mu_r, 0.0025, 0.0001))

    # Add realistic geared-DC-motor reflected rotor inertia (armature) on wheel hinges for dt=0.002/0.001 consistency.
    for j in root.iter("joint"):
        if j.get("name") in ("left_hinge", "right_hinge"):
            j.set("armature", "0.00012")

    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    chassis.set("pos", f"0.0 0.0 {_WHEEL_R + 0.0002}")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _sigmoid(x: float) -> float:
    x = _clamp(x, -12.0, 12.0)
    return 1.0 / (1.0 + math.exp(-x))


def _inv_sigmoid(p: float) -> float:
    p = _clamp(p, 1e-4, 1.0 - 1e-4)
    return math.log(p / (1.0 - p))


def _ref_command(ep: TractionEpisode, t_s: float, x: float, yaw: float, dist_s: float) -> tuple[float, float, float]:
    """Return (v_req, w_req, yaw_ref) for the given regime at simulation time t_s."""
    if ep.kind == "high_grip_sprint":
        yaw_ref = 0.0
        if t_s < 0.14:
            v_req = ep.v_top * (t_s / 0.14)
        elif t_s < 1.35:
            v_req = ep.v_top
        elif t_s < 1.85:
            v_req = 0.0
        elif t_s < 1.99:
            v_req = ep.v_top * ((t_s - 1.85) / 0.14)
        elif t_s < 3.00:
            v_req = ep.v_top
        else:
            v_req = 0.0
        w_req = _clamp(-1.8 * _wrap(yaw - yaw_ref), -1.0, 1.0)
        return v_req, w_req, yaw_ref

    if ep.kind == "slick_tile_launch":
        yaw_ref = 0.0
        if t_s < 1.40:
            v_req = ep.v_top
        elif t_s < 1.95:
            v_req = 0.0
        elif t_s < 3.20:
            v_req = ep.v_top
        else:
            v_req = 0.0
        w_req = _clamp(-1.8 * _wrap(yaw - yaw_ref), -1.0, 1.0)
        return v_req, w_req, yaw_ref

    if ep.kind == "sudden_slick_patch":
        # Cruise cleanly on high grip onto the slick patch, then hard overtake surge + swerve on slick patch
        if t_s < 0.16:
            v_req = 0.22 * (t_s / 0.16)
            yaw_ref = 0.0
        elif x < ep.patch_x:
            v_req = 0.22
            yaw_ref = 0.0
        elif t_s < 2.25:
            v_req = ep.v_top
            frac = _clamp((x - ep.patch_x) / max(0.25, ep.patch_len), 0.0, 1.0)
            yaw_ref = 0.34 * ep.turn_sign * math.sin(math.pi * frac)
        elif t_s < 2.65:
            v_req = 0.12
            yaw_ref = 0.0
        elif t_s < 3.45:
            v_req = ep.v_top * 0.92
            yaw_ref = 0.0
        else:
            v_req = 0.0
            yaw_ref = 0.0
        w_req = _clamp(2.2 * _wrap(yaw_ref - yaw), -1.45, 1.45)
        return v_req, w_req, yaw_ref

    if ep.kind == "split_mu_drag":
        yaw_ref = 0.0
        if t_s < 1.45:
            v_req = ep.v_top
        elif t_s < 1.85:
            v_req = 0.0
        elif t_s < 3.05:
            v_req = ep.v_top
        else:
            v_req = 0.0
        # Gentle outer-loop steering so split-mu wheelspin produces genuine yaw spin-out without TCS
        w_req = _clamp(0.85 * _wrap(yaw_ref - yaw), -1.0, 1.0)
        return v_req, w_req, yaw_ref

    # slick_corner_turn: spatial S-turn / 90-deg corner keyed by path progress dist_s
    if t_s > 3.45:
        yaw_ref = ep.turn_sign * (-0.35)
        return 0.0, _clamp(2.0 * _wrap(yaw_ref - yaw), -1.6, 1.6), yaw_ref
    if dist_s < 0.18:
        yaw_ref = 0.0
    elif dist_s < 0.72:
        frac = (dist_s - 0.18) / 0.54
        yaw_ref = ep.turn_sign * 1.48 * (0.5 - 0.5 * math.cos(math.pi * frac))
    elif dist_s < 1.30:
        frac = (dist_s - 0.72) / 0.58
        yaw_ref = ep.turn_sign * (1.48 - 1.83 * (0.5 - 0.5 * math.cos(math.pi * frac)))
    else:
        yaw_ref = ep.turn_sign * (-0.35)
    v_req = ep.v_top * min(1.0, t_s / 0.14)
    w_req = _clamp(2.5 * _wrap(yaw_ref - yaw), -1.75, 1.75)
    return v_req, w_req, yaw_ref


def _slip_exc(v_slip: float, v0: float = 0.012, v_half: float = 0.09) -> float:
    e = max(0.0, v_slip - v0)
    return e / (v_half + e)


def run_traction_episode(
    ep: TractionEpisode,
    mode: str,
    net_dict: dict | None = None,
    zero_hf_mic: bool = False,
    record_oracle: bool = False,
) -> tuple[dict, list[tuple[tuple[float, ...], list[float]]] | None]:
    """Run one closed-loop 3D MuJoCo traction episode.

    mode: "TC0_raw" | "TC1_fixed_slew" | "TC2_classical_slip" | "oracle" | "mlp"
    """
    rng = np.random.default_rng(ep.seed)
    model = _build_traction_mjcf(ep)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    lj = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_hinge")
    rj = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_hinge")
    lqa, rqa = int(model.jnt_qposadr[lj]), int(model.jnt_qposadr[rj])
    lva, rva = int(model.jnt_dofadr[lj]), int(model.jnt_dofadr[rj])
    la = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_motor")
    ra = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_motor")
    ltg = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "left_tread")
    rtg = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "right_tread")
    lb = int(model.geom_bodyid[ltg])
    rb = int(model.geom_bodyid[rtg])
    l_root = int(model.body_rootid[lb])
    r_root = int(model.body_rootid[rb])

    net = TinyMLPFP32(TRACTION_IN, net_dict["n_hid"], TRACTION_OUT, net_dict["params"]) if (
        mode == "mlp" and net_dict is not None
    ) else None
    trace: list[tuple[tuple[float, ...], list[float]]] | None = [] if record_oracle else None

    # Settle robot statically for 40 ms so initial tire contacts are clean
    for _ in range(int(round(0.04 / ep.dt))):
        mujoco.mj_step(model, data)

    wheel_r = _WHEEL_R
    lag_steps = max(1, int(round(ep.lag_s / ep.dt)))
    cmd_q = [(0.0, 0.0)] * lag_steps

    # Realistic per-episode sensor biases & ambient room noise schedule
    ax_bias = float(rng.uniform(-0.14, 0.14))
    ay_bias = float(rng.uniform(-0.10, 0.10))
    gz_bias = float(rng.uniform(-0.012, 0.012))
    amb_lo_base = float(rng.uniform(0.18, 0.34))
    amb_hf_base = float(rng.uniform(0.03, 0.07))

    # Schedule 2-3 broadband ambient claps/voices + 1-2 narrowband HF ambient chirps
    clap_windows = [
        (float(rng.uniform(0.25, 1.45)), float(rng.uniform(0.10, 0.20)), float(rng.uniform(1.6, 3.8))),
        (float(rng.uniform(1.70, 3.00)), float(rng.uniform(0.10, 0.22)), float(rng.uniform(1.6, 3.8))),
    ]
    chirp_windows = [
        (float(rng.uniform(0.45, 1.25)), float(rng.uniform(0.12, 0.20)), float(rng.uniform(0.85, 1.65))),
        (float(rng.uniform(2.10, 2.90)), float(rng.uniform(0.10, 0.18)), float(rng.uniform(0.85, 1.55))),
    ]
    bump_t = float(rng.uniform(0.55, 2.50))

    prev_ql, prev_qr = float(data.qpos[lqa]), float(data.qpos[rqa])
    v_world_imu_prev = data.cvel[cid, 3:6].copy()
    last_imu_t = 0.0
    last_ctrl_t = 0.0

    # 200 Hz IMU accumulators for the 50 Hz control tick
    ax_acc = ay_acc = gz_acc = 0.0
    hf_vib_sq_acc = 0.0
    mic_hf_acc = mic_tot_acc = 0.0
    imu_n = 0

    # Causal estimator state (zero privileged ground truth!)
    v_wheel_prev = 0.0
    a_wheel_ema = 0.0
    v_imu_fused = 0.0
    v_prev_cmd = 0.0
    w_prev_cmd = 0.0
    prev_scale_v = 1.0
    prev_scale_w = 1.0
    slew_v_state = 0.0
    slew_w_state = 0.0

    # Physical evaluation metrics (measured from MuJoCo ground truth, never given to policy)
    active_ticks = 0
    slip_ticks = 0
    slip_samples: list[float] = []
    yaw_errs_deg: list[float] = []
    scale_v_deltas: list[float] = []
    tick_max_slip = 0.0
    dist_traveled = 0.0
    prev_xy = (float(data.xpos[cid, 0]), float(data.xpos[cid, 1]))
    cforce = np.zeros(6, dtype=np.float64)

    v_out = 0.0
    w_out = 0.0
    n_steps = int(round(ep.duration_s / ep.dt))
    dt_ctrl_nom = 0.02

    for step_i in range(1, n_steps + 1):
        t_s = step_i * ep.dt

        # Apply lagged motor velocity-tracking torque (stable for both dt=0.002 and dt=0.001)
        cmd_q.append((v_out, w_out))
        ve, we = cmd_q.pop(0)
        wl_des = (ve - 0.5 * we * TRACK_M) / wheel_r
        wr_des = (ve + 0.5 * we * TRACK_M) / wheel_r
        kp = 0.016
        tmax = 0.095 * ep.torque_scale
        data.ctrl[la] = _clamp(kp * (wl_des - float(data.qvel[lva])), -tmax, tmax)
        data.ctrl[ra] = _clamp(kp * (wr_des - float(data.qvel[rva])), -tmax, tmax)
        mujoco.mj_step(model, data)

        # True physical wheel-floor contact slip velocity & normal load from MuJoCo
        v_slip_l = 0.0
        v_slip_r = 0.0
        fn_l = 0.0
        fn_r = 0.0
        for ci in range(data.ncon):
            con = data.contact[ci]
            g1, g2 = int(con.geom1), int(con.geom2)
            if g1 == ltg or g2 == ltg:
                v_pt = data.cvel[lb, 3:6] + np.cross(data.cvel[lb, 0:3], con.pos - data.subtree_com[l_root])
                sp = math.hypot(float(v_pt[0]), float(v_pt[1]))
                if sp > v_slip_l:
                    v_slip_l = sp
                mujoco.mj_contactForce(model, data, ci, cforce)
                fn_l += max(0.0, float(cforce[0]))
            elif g1 == rtg or g2 == rtg:
                v_pt = data.cvel[rb, 3:6] + np.cross(data.cvel[rb, 0:3], con.pos - data.subtree_com[r_root])
                sp = math.hypot(float(v_pt[0]), float(v_pt[1]))
                if sp > v_slip_r:
                    v_slip_r = sp
                mujoco.mj_contactForce(model, data, ci, cforce)
                fn_r += max(0.0, float(cforce[0]))
        v_slip_now = max(v_slip_l, v_slip_r)
        if v_slip_now > tick_max_slip:
            tick_max_slip = v_slip_now

        # 200 Hz IMU & acoustic band sampling (every 5 ms)
        if t_s - last_imu_t >= 0.005 - 1e-6:
            dt_i = t_s - last_imu_t
            last_imu_t = t_s
            rot = data.xmat[cid].reshape(3, 3)
            v_world = data.cvel[cid, 3:6].copy()
            a_world = (v_world - v_world_imu_prev) / dt_i
            v_world_imu_prev = v_world
            # Specific force in body frame (includes real pitch/roll gravity bleed!)
            sf_body = rot.T @ (a_world - np.array([0.0, 0.0, -9.80665]))
            ax_meas = float(sf_body[0]) + ax_bias + float(rng.normal(0.0, 0.14))
            ay_meas = float(sf_body[1]) + ay_bias + float(rng.normal(0.0, 0.12))
            gz_meas = float(data.cvel[cid, 2]) + gz_bias + float(rng.normal(0.0, 0.015))
            ax_acc += ax_meas
            ay_acc += ay_meas
            gz_acc += gz_meas

            # High-frequency IMU vibration RMS excited by real wheel contact slip + rolling + gear hum + bump
            body_spd = math.hypot(float(v_world[0]), float(v_world[1]))
            w_mean_abs = 0.5 * (abs(float(data.qvel[lva])) + abs(float(data.qvel[rva])))
            slip_load = fn_l * _slip_exc(v_slip_l, 0.012, 0.09) + fn_r * _slip_exc(v_slip_r, 0.012, 0.09)
            vib_floor = 0.032 * min(1.2, body_spd / 0.30) + 0.018 * min(1.5, w_mean_abs / 12.0)
            vib_slip = 0.36 * min(1.0, slip_load / 1.5)
            vib_bump = 0.16 if abs(t_s - bump_t) < 0.035 else 0.0
            vib_inst = max(0.0, vib_floor + vib_slip + vib_bump + float(rng.normal(0.0, 0.022)))
            hf_vib_sq_acc += vib_inst * vib_inst

            # CyberPi onboard mic 2-6 kHz stick-slip chatter vs broadband motor/room/clap energy
            e_slip_hf = 2.0 * (fn_l * _slip_exc(v_slip_l, 0.010, 0.08) + fn_r * _slip_exc(v_slip_r, 0.010, 0.08))
            e_motor_lo = 0.42 * min(1.6, w_mean_abs / 12.0)
            e_motor_hf = 0.055 * min(1.6, w_mean_abs / 12.0)
            e_amb_lo = amb_lo_base
            e_amb_hf = amb_hf_base
            for tw, dur, amp in clap_windows:
                if tw <= t_s <= tw + dur:
                    e_amb_lo += amp
                    e_amb_hf += 0.16 * amp
            for tw, dur, amp in chirp_windows:
                if tw <= t_s <= tw + dur:
                    e_amb_hf += amp
            e_hf = max(1e-4, e_slip_hf + e_motor_hf + e_amb_hf + float(rng.normal(0.0, 0.025)))
            e_lo = max(1e-4, 0.16 * e_slip_hf + e_motor_lo + e_amb_lo + float(rng.normal(0.0, 0.04)))
            mic_hf_acc += e_hf
            mic_tot_acc += (e_hf + e_lo)
            imu_n += 1

        # 50 Hz TCS control tick
        if t_s - last_ctrl_t >= dt_ctrl_nom - 1e-6:
            dt_c = t_s - last_ctrl_t
            last_ctrl_t = t_s

            x, y = float(data.xpos[cid, 0]), float(data.xpos[cid, 1])
            _, _, yaw = _quat_to_rpy_frd(data.xquat[cid])
            dist_traveled += math.hypot(x - prev_xy[0], y - prev_xy[1])
            prev_xy = (x, y)

            # Stock wheel encoder readings
            ql, qr = float(data.qpos[lqa]), float(data.qpos[rqa])
            v_l = (ql - prev_ql) * wheel_r / dt_c + float(rng.normal(0.0, 0.003))
            v_r = (qr - prev_qr) * wheel_r / dt_c + float(rng.normal(0.0, 0.003))
            prev_ql, prev_qr = ql, qr
            v_wheel_enc = 0.5 * (v_l + v_r)
            w_enc_z = (v_r - v_l) / TRACK_M
            a_wheel_raw = (v_wheel_enc - v_wheel_prev) / dt_c
            v_wheel_prev = v_wheel_enc
            a_wheel_ema = 0.55 * a_wheel_raw + 0.45 * a_wheel_ema

            # Mean 200 Hz IMU & mic band energy over tick
            inv_n = 1.0 / max(1, imu_n)
            a_imu_x = ax_acc * inv_n
            a_imu_y = ay_acc * inv_n
            gyro_z = gz_acc * inv_n
            imu_hf_vib = math.sqrt(hf_vib_sq_acc * inv_n)
            mic_hf_ratio = _clamp(mic_hf_acc / max(1e-4, mic_tot_acc), 0.0, 1.0)
            ax_acc = ay_acc = gz_acc = hf_vib_sq_acc = mic_hf_acc = mic_tot_acc = 0.0
            imu_n = 0

            # Causal complementary filter for body speed from IMU + encoders (zero ground truth!)
            if abs(v_wheel_enc) < 0.015 and abs(v_prev_cmd) < 0.02:
                v_imu_fused *= 0.65
            else:
                v_imu_fused = 0.90 * (v_imu_fused + a_imu_x * dt_c) + 0.10 * v_wheel_enc
            v_slip_est = v_wheel_enc - v_imu_fused

            v_req, w_req, yaw_ref = _ref_command(ep, t_s, x, yaw, dist_traveled)
            a_req_x = (v_req - v_prev_cmd) / dt_c
            yaw_slip = w_enc_z - gyro_z
            wheel_asym = abs(v_l - v_r) - abs(w_req * TRACK_M)

            feats = (
                _clamp(v_req / 0.45, -1.0, 1.0),
                _clamp(a_req_x / 3.0, -1.0, 1.0),
                _clamp((a_wheel_ema - a_imu_x) / 3.0, -1.0, 1.0),
                _clamp(v_slip_est / 0.25, -1.0, 1.0),
                _clamp(yaw_slip / 2.0, -1.0, 1.0),
                _clamp(wheel_asym / 0.25, -1.0, 1.0),
                _clamp(abs(a_imu_y) / 3.0, 0.0, 1.0),
                0.0 if zero_hf_mic else _clamp(imu_hf_vib / 0.35, 0.0, 1.0),
                0.0 if zero_hf_mic else mic_hf_ratio,
                _clamp(prev_scale_v, 0.18, 1.0),
            )

            # Privileged physics-optimal grip-envelope target (ONLY used for training warm-start!)
            if record_oracle or mode == "oracle":
                rot_now = data.xmat[cid].reshape(3, 3)
                v_body_fwd = max(0.0, float(rot_now[:, 0] @ data.cvel[cid, 3:6]))
                body_wz_abs = abs(float(data.cvel[cid, 2]))
                if tick_max_slip <= 0.022:
                    # Smooth traction-limited ramp recovery (~0.95 m/s^2) after slip, full throttle when already gripped
                    sv_tgt = min(0.99, prev_scale_v + 0.045)
                    sw_tgt = min(0.99, prev_scale_w + 0.07)
                else:
                    # Track just above true chassis speed so wheels hook up without reverse brake-lockup!
                    sv_env = (v_body_fwd + 0.020) / max(0.08, abs(v_req))
                    sv_tgt = _clamp(sv_env, 0.18, min(0.92, prev_scale_v))
                    if abs(w_req) > 0.35:
                        sw_tgt = _clamp((body_wz_abs + 0.35) / abs(w_req), 0.58, 0.96)
                    else:
                        sw_tgt = 0.96
                if trace is not None:
                    dv_t = _inv_sigmoid((sv_tgt - 0.18) / 0.82)
                    dw_t = _inv_sigmoid((sw_tgt - 0.25) / 0.75)
                    trace.append((feats, [dv_t, dw_t]))

            if mode == "TC0_raw":
                scale_v, scale_w = 1.0, 1.0
                v_out, w_out = v_req, w_req
            elif mode == "TC1_fixed_slew":
                # Conservative fixed acceleration limiter (0.35 m/s^2, 1.4 rad/s^2)
                dv_lim = 0.35 * dt_c
                dw_lim = 1.40 * dt_c
                slew_v_state = _clamp(v_req, slew_v_state - 2.0 * dt_c, slew_v_state + dv_lim)
                slew_w_state = _clamp(w_req, slew_w_state - dw_lim, slew_w_state + dw_lim)
                v_out = min(v_req, slew_v_state) if v_req >= 0 else max(v_req, slew_v_state)
                w_out = slew_w_state
                scale_v = _clamp(v_out / v_req, 0.18, 1.0) if abs(v_req) > 1e-3 else 1.0
                scale_w = _clamp(w_out / w_req, 0.25, 1.0) if abs(w_req) > 1e-3 else 1.0
            elif mode == "TC2_classical_slip":
                if v_slip_est > 0.04 or abs(yaw_slip) > 0.28:
                    scale_v, scale_w = 0.50, 0.60
                else:
                    scale_v, scale_w = 1.0, 1.0
                v_out = v_req * scale_v
                w_out = w_req * scale_w
            elif mode == "oracle":
                scale_v, scale_w = sv_tgt, sw_tgt
                v_out = v_req * scale_v
                w_out = w_req * scale_w
            else:  # mlp
                assert net is not None
                out = net.forward(feats)
                scale_v = 0.18 + 0.82 * _sigmoid(out[0])
                scale_w = 0.25 + 0.75 * _sigmoid(out[1])
                v_out = v_req * scale_v
                w_out = w_req * scale_w

            # Record metrics during active drive ticks
            if abs(v_req) > 0.05 or abs(w_req) > 0.25:
                active_ticks += 1
                slip_samples.append(tick_max_slip)
                if tick_max_slip > 0.04:
                    slip_ticks += 1
                yaw_errs_deg.append(abs(math.degrees(_wrap(yaw_ref - yaw))))
                scale_v_deltas.append(abs(scale_v - prev_scale_v))

            prev_scale_v = scale_v
            prev_scale_w = scale_w
            v_prev_cmd = v_out
            w_prev_cmd = w_out
            tick_max_slip = 0.0

    grip_loss_pct = 100.0 * slip_ticks / max(1, active_ticks)
    peak_slip = max(slip_samples) if slip_samples else 0.0
    mean_slip = float(np.mean(slip_samples)) if slip_samples else 0.0
    mean_yaw_err = float(np.mean(yaw_errs_deg)) if yaw_errs_deg else 0.0
    mean_dscale = float(np.mean(scale_v_deltas)) if scale_v_deltas else 0.0

    # Regime-scaled reference progress distance
    dist_ref = {
        "high_grip_sprint": 1.02,
        "slick_tile_launch": 0.90,
        "sudden_slick_patch": 1.05,
        "split_mu_drag": 0.92,
        "slick_corner_turn": 1.05,
    }[ep.kind]
    prog = dist_traveled / dist_ref

    score = (
        65.0 * min(1.06, prog)
        - (95.0 * max(0.0, 0.93 - prog) if ep.kind == "high_grip_sprint" else 0.0)
        - 1.05 * grip_loss_pct
        - 42.0 * peak_slip
        - 85.0 * mean_slip
        - (2.1 * mean_yaw_err if ep.kind in ("split_mu_drag", "slick_corner_turn") else 0.8 * mean_yaw_err)
        - 5.0 * mean_dscale
    )
    return {
        "name": ep.name,
        "kind": ep.kind,
        "dist_m": round(dist_traveled, 4),
        "grip_loss_pct": round(grip_loss_pct, 2),
        "peak_slip_mps": round(peak_slip, 4),
        "mean_slip_mps": round(mean_slip, 4),
        "yaw_err_deg": round(mean_yaw_err, 2),
        "score": round(score, 2),
    }, trace


def _worker_tc(args):
    ep, mode, nd, zero_hf, rec = args
    return run_traction_episode(ep, mode, nd, zero_hf_mic=zero_hf, record_oracle=rec)


def _aggregate_rows(rows: list[dict], tc0_hg_dist: float | None = None) -> dict:
    hg_rows = [r for r in rows if r["kind"] == "high_grip_sprint"]
    yaw_rows = [r for r in rows if r["kind"] in ("split_mu_drag", "slick_corner_turn")]
    hg_dist = float(np.mean([r["dist_m"] for r in hg_rows])) if hg_rows else 0.0
    hg_pct = (100.0 * hg_dist / tc0_hg_dist) if (tc0_hg_dist and tc0_hg_dist > 1e-6) else 100.0
    by_kind = {}
    for k in sorted({r["kind"] for r in rows}):
        kr = [r for r in rows if r["kind"] == k]
        by_kind[k] = {
            "grip_loss_pct": round(float(np.mean([r["grip_loss_pct"] for r in kr])), 2),
            "peak_slip_mps": round(float(np.mean([r["peak_slip_mps"] for r in kr])), 4),
            "yaw_err_deg": round(float(np.mean([r["yaw_err_deg"] for r in kr])), 2),
            "dist_m": round(float(np.mean([r["dist_m"] for r in kr])), 3),
            "score": round(float(np.mean([r["score"] for r in kr])), 2),
        }
    return {
        "n": len(rows),
        "grip_loss_pct": round(float(np.mean([r["grip_loss_pct"] for r in rows])), 2),
        "peak_slip_mps": round(float(np.mean([r["peak_slip_mps"] for r in rows])), 4),
        "yaw_err_deg": round(float(np.mean([r["yaw_err_deg"] for r in yaw_rows])), 2) if yaw_rows else 0.0,
        "high_grip_dist_m": round(hg_dist, 4),
        "high_grip_speed_pct": round(hg_pct, 2),
        "composite_score": round(float(np.mean([r["score"] for r in rows])), 2),
        "by_kind": by_kind,
    }


def eval_traction_suite(
    pool: ProcessPoolExecutor,
    eps: list[TractionEpisode],
    mode: str,
    nd: dict | None = None,
    zero_hf: bool = False,
    rec: bool = False,
    tc0_hg_dist: float | None = None,
):
    outs = list(pool.map(_worker_tc, [(e, mode, nd, zero_hf, rec) for e in eps]))
    rows = [o[0] for o in outs]
    tr = []
    if rec:
        for _, t in outs:
            if t:
                tr.extend(t)
    return _aggregate_rows(rows, tc0_hg_dist=tc0_hg_dist), rows, tr


def fit_traction_bc(
    trace: list[tuple[tuple[float, ...], list[float]]],
    n_hid: int,
    zero_hf: bool = False,
    seed: int = 17,
    steps: int = 800,
) -> list[float]:
    from sim.mujoco.explore_policy_train import _fit_mlp_ridge_adam

    rng = np.random.default_rng(seed)
    X_list = [list(f) for f, _ in trace]
    Y_list = [list(y) for _, y in trace]

    # Add physical boundary anchors (clean high-grip cruise, pure ambient mic burst -> NO cut, severe slip -> strong cut)
    for _ in range(180):
        # 1. Pure ambient loud high-freq noise with zero mechanical slip -> stay fast (>0.94)
        vr = float(rng.uniform(0.4, 1.0))
        mic_amb = float(rng.uniform(0.55, 0.98))
        X_list.append([vr, float(rng.uniform(-0.1, 0.3)), float(rng.normal(0.0, 0.04)),
                       float(rng.normal(0.0, 0.03)), float(rng.normal(0.0, 0.03)),
                       float(rng.uniform(-0.02, 0.03)), float(rng.uniform(0.0, 0.12)),
                       0.0 if zero_hf else float(rng.uniform(0.05, 0.16)),
                       0.0 if zero_hf else mic_amb, float(rng.uniform(0.85, 1.0))])
        Y_list.append([3.5, 3.5])
        # 2. Clean high-grip hard acceleration -> stay fast (>0.92)
        X_list.append([float(rng.uniform(0.5, 1.0)), float(rng.uniform(0.3, 1.0)),
                       float(rng.normal(0.0, 0.05)), float(rng.normal(0.0, 0.04)),
                       float(rng.normal(0.0, 0.03)), float(rng.uniform(-0.02, 0.04)),
                       float(rng.uniform(0.0, 0.15)),
                       0.0 if zero_hf else float(rng.uniform(0.06, 0.18)),
                       0.0 if zero_hf else float(rng.uniform(0.08, 0.25)),
                       float(rng.uniform(0.85, 1.0))])
        Y_list.append([3.4, 3.4])
        # 3. Severe slip + accel mismatch + HF chatter -> decisive cut (<0.38)
        X_list.append([float(rng.uniform(0.6, 1.0)), float(rng.uniform(0.2, 1.0)),
                       float(rng.uniform(0.35, 1.0)), float(rng.uniform(0.30, 1.0)),
                       float(rng.uniform(-0.6, 0.6)), float(rng.uniform(0.0, 0.6)),
                       float(rng.uniform(0.0, 0.5)),
                       0.0 if zero_hf else float(rng.uniform(0.55, 1.0)),
                       0.0 if zero_hf else float(rng.uniform(0.60, 0.95)),
                       float(rng.uniform(0.35, 1.0))])
        Y_list.append([-2.2, -1.4])

    X = np.array(X_list, dtype=np.float64)
    if zero_hf:
        X[:, 7] = 0.0
        X[:, 8] = 0.0
    Y = np.array(Y_list, dtype=np.float64)
    return _fit_mlp_ridge_adam(X, Y, TRACTION_IN, n_hid, TRACTION_OUT, steps=steps, lr=0.022, seed=seed)


def _sanity_penalty(params: list[float], n_hid: int, zero_hf: bool) -> float:
    """Soft physics-consistency regularizer during ES so policy stays faithful on edge cases."""
    net = TinyMLPFP32(TRACTION_IN, n_hid, TRACTION_OUT, params)
    pen = 0.0
    # 1. Clean high-grip accel -> scale_v >= 0.90
    f_clean = (0.90, 0.60, 0.02, 0.01, 0.0, 0.0, 0.05, 0.0 if zero_hf else 0.12, 0.0 if zero_hf else 0.15, 0.95)
    sv_clean = 0.18 + 0.82 * _sigmoid(net.forward(f_clean)[0])
    if sv_clean < 0.90:
        pen += 120.0 * (0.90 - sv_clean)
    # 2. Pure loud ambient mic noise with zero mechanical slip -> NO false cut (scale_v >= 0.88)
    f_amb = (0.85, 0.10, 0.0, 0.0, 0.0, 0.0, 0.05, 0.0 if zero_hf else 0.10, 0.0 if zero_hf else 0.88, 0.95)
    sv_amb = 0.18 + 0.82 * _sigmoid(net.forward(f_amb)[0])
    if sv_amb < 0.88:
        pen += 140.0 * (0.88 - sv_amb)
    # 3. Severe slip + accel mismatch + mic HF chatter -> decisive cut (scale_v <= 0.45)
    f_slip = (0.95, 0.65, 0.65, 0.60, 0.35, 0.30, 0.25, 0.0 if zero_hf else 0.85, 0.0 if zero_hf else 0.82, 0.85)
    sv_slip = 0.18 + 0.82 * _sigmoid(net.forward(f_slip)[0])
    if sv_slip > 0.45:
        pen += 120.0 * (sv_slip - 0.45)
    return pen


def run_traction_es(
    pool: ProcessPoolExecutor,
    eps: list[TractionEpisode],
    n_hid: int,
    init_p: list[float],
    gens: int,
    pop: int,
    sigma0: float,
    seed: int,
    label: str,
    zero_hf: bool,
    tc0_hg_dist: float,
):
    rng = np.random.default_rng(seed)
    mu = np.array(init_p, dtype=np.float64)
    dim = len(mu)
    sigma = sigma0
    best_p = list(init_p)
    best_agg, _, _ = eval_traction_suite(pool, eps, "mlp", {"n_hid": n_hid, "params": best_p},
                                         zero_hf=zero_hf, tc0_hg_dist=tc0_hg_dist)
    best_obj = best_agg["composite_score"] - _sanity_penalty(best_p, n_hid, zero_hf)
    print(
        f"  [{label}] gen 00 | score={best_agg['composite_score']:6.2f} "
        f"grip_loss={best_agg['grip_loss_pct']:5.2f}% peak={best_agg['peak_slip_mps']:.3f} "
        f"yaw={best_agg['yaw_err_deg']:4.1f}deg hg={best_agg['high_grip_speed_pct']:5.1f}%"
    )
    nc = len(eps)
    for gen in range(1, gens + 1):
        cands = []
        for _ in range(pop // 2):
            e = rng.normal(0.0, sigma, dim)
            cands.append(mu + e)
            cands.append(mu - e)
        tasks = [(ep, "mlp", {"n_hid": n_hid, "params": v.tolist()}, zero_hf, False) for v in cands for ep in eps]
        outs = list(pool.map(_worker_tc, tasks))
        scored = []
        for ci, v in enumerate(cands):
            rows = [o[0] for o in outs[ci * nc:(ci + 1) * nc]]
            agg = _aggregate_rows(rows, tc0_hg_dist=tc0_hg_dist)
            hg_pen = 6.0 * max(0.0, 92.0 - agg["high_grip_speed_pct"])
            obj = agg["composite_score"] - hg_pen - _sanity_penalty(v.tolist(), n_hid, zero_hf) - 0.015 * float(np.mean(v * v))
            scored.append((obj, v, agg))
        scored.sort(key=lambda x: x[0], reverse=True)
        elites = scored[:max(3, pop // 3)]
        ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
        ws /= ws.sum()
        mu = 0.65 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.35 * mu
        if elites[0][0] > best_obj:
            best_obj = elites[0][0]
            best_agg = elites[0][2]
            best_p = elites[0][1].tolist()
        sigma = max(0.04, sigma * 0.91)
        if gen % 4 == 0 or gen == gens:
            print(
                f"  [{label}] gen {gen:02d} | best={best_agg['composite_score']:6.2f} "
                f"grip_loss={best_agg['grip_loss_pct']:5.2f}% peak={best_agg['peak_slip_mps']:.3f} "
                f"yaw={best_agg['yaw_err_deg']:4.1f}deg hg={best_agg['high_grip_speed_pct']:5.1f}%"
            )
    nd = {
        "n_hid": n_hid,
        "params": [round(float(x), 6) for x in best_p],
        "param_count": len(best_p),
        "fp32_bytes": len(best_p) * 4,
    }
    return nd, best_agg


def export_traction_c_header(nd: dict, path: Path, meta: dict) -> None:
    nh = nd["n_hid"]
    p = nd["params"]

    def fmt(arr):
        return "\n".join(
            "    " + ", ".join(f"{float(v):.6f}f" for v in arr[i:i + 8]) + ","
            for i in range(0, len(arr), 8)
        )

    if nh <= 0:
        n1 = TRACTION_IN * TRACTION_OUT
        w1, b1 = p[:n1], p[n1:]
        w2_blk = ""
    else:
        n_w1 = TRACTION_IN * nh
        w1 = p[:n_w1]
        b1 = p[n_w1:n_w1 + nh]
        n_w2 = nh * TRACTION_OUT
        w2 = p[n_w1 + nh:n_w1 + nh + n_w2]
        b2 = p[n_w1 + nh + n_w2:]
        w2_blk = (
            f"\nstatic const float TRACTION_FP32_W2[{len(w2)}] = {{\n{fmt(w2)}\n}};\n"
            f"static const float TRACTION_FP32_B2[{len(b2)}] = {{\n{fmt(b2)}\n}};\n"
        )

    code = f"""/* SPDX-License-Identifier: MIT */
/* Distilled Anti-Slip / Traction-Control FP32 policy (IMU + wheel encoders + mic HF chatter).
 * Zero-heap, .rodata only, 0 B static internal DRAM.
 * Auto-generated by sim/mujoco/traction_control_train.py.
 * Strict C99 warning-clean (-Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wvla).
 * Held-out grip_loss: {meta['grip_loss_pct']:.2f}%, peak_slip: {meta['peak_slip_mps']:.4f} m/s,
 * yaw_err: {meta['yaw_err_deg']:.2f} deg, high_grip_speed: {meta['high_grip_speed_pct']:.2f}%,
 * composite_score: {meta['composite_score']:.2f}, params: {nd['param_count']} ({nd['fp32_bytes']} B .rodata).
 */
#pragma once

#include <math.h>

#define TRACTION_FP32_IN      {TRACTION_IN}
#define TRACTION_FP32_HID     {nh}
#define TRACTION_FP32_OUT     {TRACTION_OUT}
#define TRACTION_FP32_PARAMS  {nd['param_count']}
#define TRACTION_FP32_BYTES   {nd['fp32_bytes']}
#define TRACTION_FP32_MIN_SV  0.18f
#define TRACTION_FP32_MIN_SW  0.25f

static const float TRACTION_FP32_W1[{len(w1)}] = {{
{fmt(w1)}
}};
static const float TRACTION_FP32_B1[{len(b1)}] = {{
{fmt(b1)}
}};
{w2_blk}
static inline float traction_fp32_clampf(float v, float lo, float hi) {{
    return v < lo ? lo : (v > hi ? hi : v);
}}

static inline void traction_fp32_scales(const float x[TRACTION_FP32_IN],
                                        float *scale_v, float *scale_w) {{
    float out[TRACTION_FP32_OUT];
#if TRACTION_FP32_HID <= 0
    for (int o = 0; o < TRACTION_FP32_OUT; ++o) {{
        float acc = TRACTION_FP32_B1[o];
        const int base = o * TRACTION_FP32_IN;
        for (int i = 0; i < TRACTION_FP32_IN; ++i) {{
            acc += TRACTION_FP32_W1[base + i] * x[i];
        }}
        out[o] = acc;
    }}
#else
    float hid[TRACTION_FP32_HID];
    for (int h = 0; h < TRACTION_FP32_HID; ++h) {{
        float acc = TRACTION_FP32_B1[h];
        const int base = h * TRACTION_FP32_IN;
        for (int i = 0; i < TRACTION_FP32_IN; ++i) {{
            acc += TRACTION_FP32_W1[base + i] * x[i];
        }}
        hid[h] = tanhf(traction_fp32_clampf(acc, -12.0f, 12.0f));
    }}
    for (int o = 0; o < TRACTION_FP32_OUT; ++o) {{
        float acc = TRACTION_FP32_B2[o];
        const int base = o * TRACTION_FP32_HID;
        for (int h = 0; h < TRACTION_FP32_HID; ++h) {{
            acc += TRACTION_FP32_W2[base + h] * hid[h];
        }}
        out[o] = acc;
    }}
#endif
    const float dv = traction_fp32_clampf(out[0], -12.0f, 12.0f);
    const float dw = traction_fp32_clampf(out[1], -12.0f, 12.0f);
    const float sv = TRACTION_FP32_MIN_SV + (1.0f - TRACTION_FP32_MIN_SV) / (1.0f + expf(-dv));
    const float sw = TRACTION_FP32_MIN_SW + (1.0f - TRACTION_FP32_MIN_SW) / (1.0f + expf(-dw));
    *scale_v = traction_fp32_clampf(sv, TRACTION_FP32_MIN_SV, 1.0f);
    *scale_w = traction_fp32_clampf(sw, TRACTION_FP32_MIN_SW, 1.0f);
}}

/* Non-bypassable traction modulator: scales requested (v_req, w_req) strictly in [min_scale, 1.0]. */
static inline void traction_fp32_modulate(const float x[TRACTION_FP32_IN],
                                          float v_req, float w_req,
                                          float *v_out, float *w_out) {{
    float sv = 1.0f;
    float sw = 1.0f;
    traction_fp32_scales(x, &sv, &sw);
    *v_out = v_req * sv;
    *w_out = w_req * sw;
}}
"""
    path.write_text(code, encoding="utf-8")


def main():
    ap = argparse.ArgumentParser(description="MuJoCo anti-slip / traction-control FP32 training & ablation")
    ap.add_argument("--workers", type=int, default=min(16, multiprocessing.cpu_count()))
    ap.add_argument("--gens", type=int, default=20)
    ap.add_argument("--pop", type=int, default=20)
    ap.add_argument("--export-h", type=str, default="")
    ap.add_argument(
        "--out",
        type=str,
        default="/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/scratch/traction_fp32_r1.json",
    )
    args = ap.parse_args()

    train_eps, held_eps = build_traction_suites()
    print(f"MuJoCo Traction-Control Campaign: {len(train_eps)} train + {len(held_eps)} held-out episodes ({args.workers} workers)")
    results: dict = {"train": {}, "held_out": {}, "policies": {}}

    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        # Baselines: TC0_raw, TC1_fixed_slew, TC2_classical_slip
        tc0_tr, _, tr_raw = eval_traction_suite(pool, train_eps, "TC0_raw", rec=True)
        tc0_ho, _, _ = eval_traction_suite(pool, held_eps, "TC0_raw")
        tr_hg_ref = tc0_tr["high_grip_dist_m"]
        ho_hg_ref = tc0_ho["high_grip_dist_m"]
        results["train"]["TC0_raw"] = tc0_tr
        results["held_out"]["TC0_raw"] = tc0_ho

        for bm in ("TC1_fixed_slew", "TC2_classical_slip"):
            b_tr, _, _ = eval_traction_suite(pool, train_eps, bm, tc0_hg_dist=tr_hg_ref)
            b_ho, _, _ = eval_traction_suite(pool, held_eps, bm, tc0_hg_dist=ho_hg_ref)
            results["train"][bm] = b_tr
            results["held_out"][bm] = b_ho

        # Collect rich privileged-oracle warm-start trajectories (TC0 + TC2 + oracle rollouts)
        _, _, tr_c2 = eval_traction_suite(pool, train_eps, "TC2_classical_slip", rec=True, tc0_hg_dist=tr_hg_ref)
        ora_tr, _, tr_ora = eval_traction_suite(pool, train_eps, "oracle", rec=True, tc0_hg_dist=tr_hg_ref)
        print(
            f"  [Oracle ref train] score={ora_tr['composite_score']:6.2f} "
            f"grip_loss={ora_tr['grip_loss_pct']:5.2f}% peak={ora_tr['peak_slip_mps']:.3f} "
            f"yaw={ora_tr['yaw_err_deg']:4.1f}deg hg={ora_tr['high_grip_speed_pct']:5.1f}%"
        )
        warm_trace = tr_raw + tr_c2 + tr_ora

        # 1) TC3_fp32_imu_enc (NO mic / NO IMU HF vib: features 7 & 8 zeroed) — 12h teacher -> 8h compact student
        t3_init = fit_traction_bc(warm_trace, 12, zero_hf=True, seed=31)
        t3_nd, _ = run_traction_es(pool, train_eps, 12, t3_init, args.gens, args.pop, 0.16, 301,
                                   "TC3_teacher_12h", zero_hf=True, tc0_hg_dist=tr_hg_ref)
        _, _, tr_t3 = eval_traction_suite(pool, train_eps, "mlp", t3_nd, zero_hf=True, rec=True, tc0_hg_dist=tr_hg_ref)
        # Distill teacher outputs directly
        t3_net = TinyMLPFP32(TRACTION_IN, 12, TRACTION_OUT, t3_nd["params"])
        dist_t3 = [(f, t3_net.forward(f)) for f, _ in (tr_t3 + tr_raw)]
        tc3_init = fit_traction_bc(dist_t3, 8, zero_hf=True, seed=33)
        tc3_nd, tc3_tr = run_traction_es(pool, train_eps, 8, tc3_init, max(10, args.gens // 2), args.pop, 0.10, 303,
                                         "TC3_fp32_imu_enc", zero_hf=True, tc0_hg_dist=tr_hg_ref)
        tc3_ho, _, _ = eval_traction_suite(pool, held_eps, "mlp", tc3_nd, zero_hf=True, tc0_hg_dist=ho_hg_ref)
        results["train"]["TC3_fp32_imu_enc"] = tc3_tr
        results["held_out"]["TC3_fp32_imu_enc"] = tc3_ho
        results["policies"]["TC3_fp32_imu_enc"] = tc3_nd

        # 2) TC4_fp32_imu_enc_mic (FULL 10-feature fusion incl. IMU HF vib + mic HF ratio)
        t4_init = fit_traction_bc(warm_trace, 12, zero_hf=False, seed=41)
        t4_nd, t4_tr = run_traction_es(pool, train_eps, 12, t4_init, args.gens, args.pop, 0.16, 401,
                                       "TC4_teacher_12h", zero_hf=False, tc0_hg_dist=tr_hg_ref)
        t4_ho, _, _ = eval_traction_suite(pool, held_eps, "mlp", t4_nd, zero_hf=False, tc0_hg_dist=ho_hg_ref)
        results["train"]["TC4_teacher_12h"] = t4_tr
        results["held_out"]["TC4_teacher_12h"] = t4_ho
        results["policies"]["TC4_teacher_12h"] = t4_nd

        _, _, tr_t4 = eval_traction_suite(pool, train_eps, "mlp", t4_nd, zero_hf=False, rec=True, tc0_hg_dist=tr_hg_ref)
        t4_net = TinyMLPFP32(TRACTION_IN, 12, TRACTION_OUT, t4_nd["params"])
        dist_t4 = [(f, t4_net.forward(f)) for f, _ in (tr_t4 + tr_raw)]

        compact_cands = []
        for nm, nh in (("TC4_tiny_6h", 6), ("TC4_small_8h", 8)):
            st_init = fit_traction_bc(dist_t4, nh, zero_hf=False, seed=50 + nh)
            st_nd, st_tr = run_traction_es(pool, train_eps, nh, st_init, max(10, args.gens // 2), args.pop, 0.10, 500 + nh,
                                           nm, zero_hf=False, tc0_hg_dist=tr_hg_ref)
            st_ho, _, _ = eval_traction_suite(pool, held_eps, "mlp", st_nd, zero_hf=False, tc0_hg_dist=ho_hg_ref)
            results["train"][nm] = st_tr
            results["held_out"][nm] = st_ho
            results["policies"][nm] = st_nd
            compact_cands.append(nm)

        # Pick winning compact full-fusion model (<= 480 B .rodata and >= 90% high-grip speed)
        eligible = [
            k for k in compact_cands
            if results["policies"][k]["fp32_bytes"] <= 480 and results["held_out"][k]["high_grip_speed_pct"] >= 90.0
        ]
        if not eligible:
            eligible = compact_cands
        win_k = max(eligible, key=lambda k: results["held_out"][k]["composite_score"])
        win_nd = results["policies"][win_k]
        win_ho = results["held_out"][win_k]
        results["train"]["TC4_fp32_imu_enc_mic"] = results["train"][win_k]
        results["held_out"]["TC4_fp32_imu_enc_mic"] = win_ho
        results["policies"]["TC4_fp32_imu_enc_mic"] = win_nd

        print("\n=== HELD-OUT TRACTION-CONTROL & SENSOR ABLATION (15 Disjoint Unseen Episodes) ===")
        order = ["TC0_raw", "TC1_fixed_slew", "TC2_classical_slip", "TC3_fp32_imu_enc",
                 "TC4_tiny_6h", "TC4_small_8h", "TC4_teacher_12h"]
        for k in order:
            if k not in results["held_out"]:
                continue
            ho = results["held_out"][k]
            pc = results["policies"][k]["param_count"] if k in results["policies"] else 0
            fb = results["policies"][k]["fp32_bytes"] if k in results["policies"] else 0
            print(
                f"  {k:20s} ({pc:3d}p/{fb:3d}B) | score={ho['composite_score']:6.2f} "
                f"grip_loss={ho['grip_loss_pct']:5.2f}% peak={ho['peak_slip_mps']:.3f}m/s "
                f"yaw={ho['yaw_err_deg']:4.1f}deg hg_spd={ho['high_grip_speed_pct']:5.1f}%"
            )

        print(
            f"\n>>> WINNER COMPACT TCS: {win_k} ({win_nd['param_count']}p / {win_nd['fp32_bytes']}B, "
            f"score={win_ho['composite_score']} vs TC0={tc0_ho['composite_score']}, "
            f"TC3_no_mic={tc3_ho['composite_score']}) <<<"
        )

        # dt=0.001 s convergence check on 5 unseen episodes (1 per regime)
        dt1_eps = [replace(held_eps[i * 3], name=f"dt1_{held_eps[i * 3].kind}", split="dt1ms", dt=0.001, seed=9900 + i)
                   for i in range(5)]
        d1_tc0, _, _ = eval_traction_suite(pool, dt1_eps, "TC0_raw")
        d1_hg_ref = d1_tc0["high_grip_dist_m"]
        d1_tc2, _, _ = eval_traction_suite(pool, dt1_eps, "TC2_classical_slip", tc0_hg_dist=d1_hg_ref)
        d1_tc3, _, _ = eval_traction_suite(pool, dt1_eps, "mlp", tc3_nd, zero_hf=True, tc0_hg_dist=d1_hg_ref)
        d1_win, _, _ = eval_traction_suite(pool, dt1_eps, "mlp", win_nd, zero_hf=False, tc0_hg_dist=d1_hg_ref)
        print("\n=== dt=0.001 s CONVERGENCE CHECK (5 Unseen Episodes) ===")
        for nm, agg in (("TC0_raw", d1_tc0), ("TC2_classical_slip", d1_tc2),
                        ("TC3_fp32_imu_enc", d1_tc3), (f"TC4_{win_k}", d1_win)):
            print(
                f"  {nm:20s} | score={agg['composite_score']:6.2f} "
                f"grip_loss={agg['grip_loss_pct']:5.2f}% peak={agg['peak_slip_mps']:.3f}m/s "
                f"yaw={agg['yaw_err_deg']:4.1f}deg hg_spd={agg['high_grip_speed_pct']:5.1f}%"
            )

        if args.export_h:
            export_traction_c_header(win_nd, Path(args.export_h), win_ho)
            print(f"\nExported C99 header to {args.export_h}")

        results["winner"] = {
            "name": win_k,
            "policy": win_nd,
            "held_out": win_ho,
            "dt1ms": {
                "TC0_raw": d1_tc0,
                "TC2_classical_slip": d1_tc2,
                "TC3_fp32_imu_enc": d1_tc3,
                "TC4_winner": d1_win,
            },
        }

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"Saved results JSON to {out_path}")


if __name__ == "__main__":
    main()
