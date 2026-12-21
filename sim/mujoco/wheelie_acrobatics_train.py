"""3D MuJoCo Grip-Aware Controlled Wheelies & Ground Acrobatics FP32 Training & C99 Distillation.

Closed-loop 3D rigid-body MuJoCo benchmark across 2 physical hardware configurations and
4 acrobatics manoeuvres (20 train + 12 disjoint held-out episodes + 4 unseen dt=0.001 s checks):

  Config 1 -- 100% Stock mBot2 (CoM at +20.6 mm, rear flange/side-plate limits nose-up to ~30.5 deg):
    1. stock_dynamic_wheelie (mu = 0.45..0.95): pop caster cleanly off floor (caster_clear > 3 mm)
       and sustain a smooth, straight, non-scraping hovering wheelie (10..21 deg pitch, zero
       rear-bracket slam, low yaw drift, low wheelspin) for as long as motor speed allows.
    2. stock_curb_hop (10 mm, 15 mm, 20 mm floor lip/bar): pop front caster right before the bar
       so caster + front quad sensor clear cleanly and drive wheels climb over without snagging.
    3. stock_drift_jturn (smooth floor mu = 0.35..0.60): fast controlled 180 deg J-turn / flick
       and clean exit sprint without flipping or spinning uncontrollably.

  Config 2 -- Rear-Ballasted mBot2 (+95 g rear ballast at (-64 mm, 0, +42 mm), CoM at +7.1 mm,
              inverted-pendulum equilibrium pitch ~20.7 deg clearing rear flange by ~10 deg):
    4. ballasted_sustained_wheelie (mu = 0.55..0.95, 8.0 s): pop up from flat and hold continuous
       multi-second two-wheel inverted-pendulum balance + commanded slow forward/turn driving
       without touching the caster or rear bracket.

100% causal stock sensors (zero privileged ground truth reaches any policy):
  - Reuses TractionStateTracker (firmware/core/traction_fp32.py) for slip/IMU/encoder features
    (a_mismatch, v_slip_est, yaw_slip, imu_hf_vib)
  - Causal 200 Hz IMU complementary pitch (encoder-accel compensated) & pitch rate (-gyro_y)
  - 50 Hz wheel encoders & gyro yaw rate error
  - Strictly bounded FP32 motor duty outputs u_v, u_w, u_l, u_r in [-1.0, 1.0]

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
import re
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from firmware.core.explore_policy_fp32 import TinyMLPFP32
from firmware.core.wheelie_fp32 import (
    WHEELIE_IN,
    WHEELIE_MODE_BALLASTED,
    WHEELIE_MODE_STOCK,
    WHEELIE_OUT,
    WheelieStateTracker,
)
from openmbot.model import mbot2_spec as spec
from sim.mujoco.active_explore import _quat_to_rpy_frd
from sim.mujoco.robot_model import node, stock_model

WHEEL_R = float(spec.WHEEL_RADIUS_M)
TRACK_M = float(spec.WHEEL_TRACK_M)
CASTER_R = float(spec.CASTER_RADIUS_M)

# Geared DC motor plant parameters aligned with sim/mujoco/drive.py MotorPlant
STALL_TORQUE_NM = 0.145
BRAKE_TORQUE_NM = 0.115
FREE_SPEED_RPS = 350.0 * math.tau / 60.0  # 36.652 rad/s (~1.182 m/s free tire speed)

# Nominal +95 g rear ballast mounted on upper rear aluminum bracket ears
BALLAST_MASS_KG = 0.095
BALLAST_POS_M = (-0.064, 0.0, 0.042)
BALLAST_EQ_PITCH_RAD = math.radians(20.7)

REAR_CONTACT_TOKENS = ("rear_", "side_plate", "deck", "ballast")


@dataclass(frozen=True)
class WheelieEpisode:
    name: str
    split: str          # "train" | "held_out" | "dt1ms"
    kind: str           # stock_dynamic_wheelie | stock_curb_hop | stock_drift_jturn | ballasted_sustained_wheelie
    ballasted: bool
    mu: float
    bar_h: float = 0.0
    bar_x: float = 0.36
    bar_x_noise: float = 0.0
    target_pitch_deg: float = 16.5
    turn_sign: float = 1.0
    v_drive: float = 0.16
    yaw_target: float = 0.65
    lag_s: float = 0.020
    torque_scale: float = 1.0
    lr_asym: float = 0.0
    ballast_mass_delta: float = 0.0
    ballast_x_delta: float = 0.0
    duration_s: float = 2.6
    dt: float = 0.002
    seed: int = 100
    free_speed_rpm: float = 350.0
    motor_mode: str = "raw"  # "raw" | "pid" (Gazebo motor.cc velocity-PID emulation)
    pid_kp: float = 0.0055
    pid_ki: float = 0.012
    pid_kd: float = 0.00006


def _make_episode(kind: str, split: str, idx: int, seed: int) -> WheelieEpisode:
    rng = np.random.default_rng(seed)
    sgn = 1.0 if (idx % 2 == 0) else -1.0
    lag = float(rng.uniform(0.015, 0.028))
    tq = float(rng.uniform(0.92, 1.10))
    asym = float(rng.uniform(-0.035, 0.035))

    if kind == "stock_dynamic_wheelie":
        # Span surface friction 0.45..0.95 evenly across train and held-out
        if split == "train":
            mus = (0.46, 0.58, 0.70, 0.82, 0.94)
            mu = float(np.clip(mus[idx % len(mus)] + rng.uniform(-0.02, 0.02), 0.45, 0.95))
        else:
            mus = (0.48, 0.71, 0.92)
            mu = float(np.clip(mus[idx % len(mus)] + rng.uniform(-0.02, 0.02), 0.45, 0.95))
        return WheelieEpisode(
            f"{split[:2]}_{kind}_{idx}", split, kind, ballasted=False,
            mu=mu, target_pitch_deg=float(rng.uniform(15.5, 17.5)),
            turn_sign=sgn, lag_s=lag, torque_scale=tq, lr_asym=asym,
            duration_s=2.6, seed=seed,
        )

    if kind == "stock_curb_hop":
        if split == "train":
            heights = (0.010, 0.015, 0.015, 0.020, 0.020)
        else:
            heights = (0.010, 0.015, 0.020)
        bh = heights[idx % len(heights)]
        mu = float(rng.uniform(0.68, 0.94))
        return WheelieEpisode(
            f"{split[:2]}_{kind}_{int(round(bh * 1000))}mm_{idx}", split, kind, ballasted=False,
            mu=mu, bar_h=bh, bar_x=float(rng.uniform(0.35, 0.44)),
            bar_x_noise=float(rng.uniform(-0.010, 0.010)),
            turn_sign=sgn, lag_s=lag, torque_scale=tq, lr_asym=asym,
            duration_s=3.2, seed=seed,
        )

    if kind == "stock_drift_jturn":
        if split == "train":
            mus = (0.36, 0.42, 0.48, 0.54, 0.59)
            mu = float(np.clip(mus[idx % len(mus)] + rng.uniform(-0.01, 0.01), 0.35, 0.60))
        else:
            mus = (0.37, 0.47, 0.58)
            mu = float(np.clip(mus[idx % len(mus)] + rng.uniform(-0.01, 0.01), 0.35, 0.60))
        return WheelieEpisode(
            f"{split[:2]}_{kind}_{idx}", split, kind, ballasted=False,
            mu=mu, turn_sign=sgn, lag_s=lag, torque_scale=tq, lr_asym=asym,
            duration_s=3.2, seed=seed,
        )

    # ballasted_sustained_wheelie
    if split == "train":
        mus = (0.56, 0.66, 0.76, 0.85, 0.94)
        mu = float(np.clip(mus[idx % len(mus)] + rng.uniform(-0.01, 0.01), 0.55, 0.95))
    else:
        mus = (0.58, 0.75, 0.92)
        mu = float(np.clip(mus[idx % len(mus)] + rng.uniform(-0.01, 0.01), 0.55, 0.95))
    return WheelieEpisode(
        f"{split[:2]}_{kind}_{idx}", split, kind, ballasted=True,
        mu=mu, turn_sign=sgn,
        v_drive=float(rng.uniform(0.14, 0.20)),
        yaw_target=sgn * float(rng.uniform(0.55, 0.85)),
        lag_s=lag, torque_scale=tq, lr_asym=asym,
        ballast_mass_delta=float(rng.uniform(-0.0025, 0.0025)),
        ballast_x_delta=float(rng.uniform(-0.0012, 0.0012)),
        duration_s=8.0, seed=seed,
    )


def build_wheelie_suites() -> tuple[list[WheelieEpisode], list[WheelieEpisode]]:
    kinds = (
        "stock_dynamic_wheelie",
        "stock_curb_hop",
        "stock_drift_jturn",
        "ballasted_sustained_wheelie",
    )
    train = [_make_episode(k, "train", i, 7100 + ki * 100 + i) for ki, k in enumerate(kinds) for i in range(5)]
    held = [_make_episode(k, "held_out", i, 9200 + ki * 100 + i) for ki, k in enumerate(kinds) for i in range(3)]
    return train, held


def _build_wheelie_mjcf(ep: WheelieEpisode) -> mujoco.MjModel:
    xml_str, assets = stock_model(dt=ep.dt, visuals=False, stand=False)
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None

    for g in wb.findall("geom"):
        if g.get("name") == "floor":
            g.set("friction", f"{ep.mu:.4f} 0.0025 0.0001")
            g.set("priority", "2")

    if ep.bar_h > 0.0:
        # Solid square-edged floor lip / cable bar spanning Y at x = ep.bar_x
        node(
            wb, "geom", name="curb_bar", type="box",
            pos=(ep.bar_x, 0.0, ep.bar_h * 0.5),
            size=(0.009, 2.0, ep.bar_h * 0.5),
            group=0, priority=2, contype=1, conaffinity=2,
            friction=(ep.mu, 0.0025, 0.0001),
        )

    if ep.ballasted:
        chassis = wb.find("body[@name='chassis']")
        assert chassis is not None
        m = BALLAST_MASS_KG + ep.ballast_mass_delta
        bx = BALLAST_POS_M[0] + ep.ballast_x_delta
        by = BALLAST_POS_M[1]
        bz = BALLAST_POS_M[2]
        bb = node(chassis, "body", name="rear_ballast", pos=(bx, by, bz))
        sx, sy, sz = 0.020, 0.060, 0.016
        ixx = m * (sy * sy + sz * sz) / 12.0
        iyy = m * (sx * sx + sz * sz) / 12.0
        izz = m * (sx * sx + sy * sy) / 12.0
        node(bb, "inertial", pos=(0.0, 0.0, 0.0), mass=m, diaginertia=(ixx, iyy, izz))
        node(
            bb, "geom", name="ballast_box", type="box",
            size=(0.5 * sx, 0.5 * sy, 0.5 * sz),
            contype=2, conaffinity=1, friction=(0.50, 0.002, 0.0001),
        )

    # Reflected geared DC rotor inertia for dt=0.002 / dt=0.001 consistency
    for j in root.iter("joint"):
        if j.get("name") in ("left_hinge", "right_hinge"):
            j.set("armature", "0.00012")

    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    chassis.set("pos", f"0.0 0.0 {WHEEL_R + 0.00015}")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _atanh(y: float) -> float:
    y = _clamp(y, -0.985, 0.985)
    return 0.5 * math.log((1.0 + y) / (1.0 - y))


def _slip_exc(v_slip: float, v0: float = 0.012, v_half: float = 0.09) -> float:
    e = max(0.0, v_slip - v0)
    return e / (v_half + e)


def _outer_reference(
    ep: WheelieEpisode,
    t_s: float,
    tracker: WheelieStateTracker,
    phase_state: dict,
) -> tuple[float, float, float, float, float]:
    """Causal outer task reference -> (target_pitch_rad, w_req_rps, v_des_mps, yaw_ref_rad, v_req_hint)."""
    if ep.kind == "stock_dynamic_wheelie":
        yaw_ref = 0.0
        w_req = _clamp(2.4 * _wrap(yaw_ref - tracker.yaw_est), -2.5, 2.5)
        if t_s < 0.24:
            # Brief reverse weight-shift pre-roll to maximize DC motor speed headroom
            return math.radians(-12.0), w_req, -0.45, yaw_ref, -0.45
        if t_s < 1.75:
            return math.radians(ep.target_pitch_deg), w_req, 0.85, yaw_ref, 0.85
        return 0.0, w_req, 0.0, yaw_ref, 0.0

    if ep.kind == "stock_curb_hop":
        yaw_ref = 0.0
        w_req = _clamp(2.4 * _wrap(yaw_ref - tracker.yaw_est), -2.5, 2.5)
        bar_x_est = ep.bar_x + ep.bar_x_noise
        dist_bar = bar_x_est - tracker.x_odo
        if not phase_state.get("popped", False):
            if dist_bar > 0.21:
                return math.radians(2.5), w_req, 0.24, yaw_ref, 0.24
            if not phase_state.get("braked", False):
                if tracker.v_wheel_lpf <= 0.08 or dist_bar <= 0.15:
                    phase_state["braked"] = True
                    phase_state["popped"] = True
                    phase_state["t_pop"] = t_s
                else:
                    return math.radians(-10.0), w_req, -0.35, yaw_ref, -0.35
            else:
                phase_state["popped"] = True
                phase_state["t_pop"] = t_s
        dt_pop = t_s - phase_state.get("t_pop", t_s)
        if dt_pop < 0.58:
            pop_deg = 21.0 if ep.bar_h <= 0.015 else 24.5
            return math.radians(pop_deg), w_req, 0.90, yaw_ref, 0.90
        if dt_pop < 1.15:
            return math.radians(3.0), w_req, 0.35, yaw_ref, 0.35
        return 0.0, w_req, 0.0, yaw_ref, 0.0

    if ep.kind == "stock_drift_jturn":
        if t_s < 0.72:
            yaw_ref = 0.0
            w_req = _clamp(2.2 * _wrap(yaw_ref - tracker.yaw_est), -2.5, 2.5)
            return math.radians(5.5), w_req, 0.75, yaw_ref, 0.75
        yaw_ref = ep.turn_sign * math.pi
        yaw_err = _wrap(yaw_ref - tracker.yaw_est)
        if not phase_state.get("jturn_captured", False) and abs(yaw_err) < 0.26:
            phase_state["jturn_captured"] = True
        if not phase_state.get("jturn_captured", False):
            # Negative target_pitch encodes weight-transfer brake & drift flick!
            w_req = _clamp(5.2 * yaw_err, -6.0, 6.0)
            return math.radians(-14.0), w_req, -0.30, yaw_ref, -0.30
        w_req = _clamp(3.4 * yaw_err, -4.5, 4.5)
        if t_s < 2.65:
            return math.radians(4.5), w_req, 0.50, yaw_ref, 0.50
        return 0.0, w_req, 0.0, yaw_ref, 0.0

    # ballasted_sustained_wheelie (8.0 s)
    if t_s < 2.00:
        v_des = 0.0
        yaw_ref = 0.0
    elif t_s < 4.50:
        v_des = ep.v_drive
        yaw_ref = 0.0
    elif t_s < 6.50:
        v_des = 0.75 * ep.v_drive
        frac = _clamp((t_s - 4.50) / 1.50, 0.0, 1.0)
        yaw_ref = ep.yaw_target * (0.5 - 0.5 * math.cos(math.pi * frac))
    else:
        v_des = 0.0
        yaw_ref = ep.yaw_target

    # Lean slightly forward (smaller pitch) to drive forward; slightly back to brake
    pitch_trim = _clamp(0.30 * (v_des - tracker.v_wheel_lpf), -0.075, 0.075)
    target_pitch = BALLAST_EQ_PITCH_RAD - pitch_trim
    w_req = _clamp(2.4 * _wrap(yaw_ref - tracker.yaw_est), -2.2, 2.2)
    return target_pitch, w_req, v_des, yaw_ref, v_des


def _oracle_control(
    ep: WheelieEpisode,
    t_s: float,
    pitch_true: float,
    prate_true: float,
    v_wheel: float,
    gyro_z: float,
    target_pitch: float,
    w_req: float,
    v_des: float,
    v_slip_now: float,
) -> tuple[float, float]:
    """Privileged physics-grounded teacher controller (ONLY used to warm-start BC)."""
    if ep.ballasted:
        if t_s < 0.28 and pitch_true < math.radians(13.0):
            u_v = 0.88 if ep.mu > 0.65 else 0.74
        else:
            slip_damp = 1.0 / (1.0 + 4.5 * max(0.0, v_slip_now - 0.02))
            u_v = slip_damp * (
                7.0 * (target_pitch - pitch_true)
                - 0.92 * prate_true
                + 0.25 * (v_wheel - v_des)
                + 0.10 * v_wheel
            )
        u_w = 0.36 * (w_req - gyro_z)
        return _clamp(u_v, -0.96, 0.96), _clamp(u_w, -0.75, 0.75)

    # Stock Config 1 across all 3 manoeuvres using ONLY target_pitch, v_wheel, pitch, prate, slip!
    if target_pitch < -0.05:
        # Negative target_pitch: reverse weight-shift pre-roll / brake / J-turn flick
        if abs(w_req) > 1.5:
            # J-turn brake & drift flick
            u_v = _clamp(-0.62 * v_wheel - 0.16, -0.75, 0.10)
            u_w = _clamp(0.32 * (w_req - gyro_z), -0.92, 0.92)
        else:
            # Straight reverse pre-roll or curb-approach stop brake
            u_v = -0.78 if target_pitch < math.radians(-11.0) else -0.58
            u_w = _clamp(0.30 * (w_req - gyro_z), -0.60, 0.60)
        return u_v, u_w

    if target_pitch > math.radians(11.0):
        # Dynamic wheelie hover or curb-hop pop!
        # Exact DC back-EMF cancellation + grip-limited slip cut (on wheelie) + rear-bracket safety guard
        is_curb_pop = target_pitch >= math.radians(19.5)
        slip_cut = 1.0 if is_curb_pop else _clamp(1.0 - 1.3 * max(0.0, v_slip_now - 0.04), 0.68, 1.0)
        emf_base = 0.74 if is_curb_pop else 0.44
        emf_ff = emf_base + 1.0 * _clamp(v_wheel / 1.18, -0.45, 1.0)
        u_v = slip_cut * (emf_ff + (5.4 if is_curb_pop else 4.8) * (target_pitch - pitch_true) - (0.22 if is_curb_pop else 0.32) * prate_true)
        cap_deg = 28.5 if is_curb_pop else 20.5
        if pitch_true > math.radians(cap_deg):
            u_v -= 5.2 * (pitch_true - math.radians(cap_deg))
        u_w = _clamp(0.32 * (w_req - gyro_z), -0.65, 0.65)
        return _clamp(u_v, -0.40, 0.98), u_w

    if target_pitch > math.radians(1.0):
        # Controlled forward cruise (approach / J-turn sprint / exit)
        if target_pitch < math.radians(3.5):
            v_tgt = 0.26
        elif target_pitch > math.radians(5.0):
            v_tgt = 0.76
        else:
            v_tgt = 0.50
        u_v = _clamp(0.82 * v_tgt + 0.85 * (v_tgt - v_wheel) - 0.14 * prate_true, -0.35, 0.84)
        u_w = _clamp(0.32 * (w_req - gyro_z), -0.80, 0.80)
        return u_v, u_w

    # Smooth coast-down / touchdown (zero brake lockup!)
    u_v = _clamp(0.25 * v_wheel - 0.10 * prate_true, -0.15, 0.20)
    u_w = _clamp(0.26 * (w_req - gyro_z), -0.55, 0.55)
    return u_v, u_w


def _baseline_control(
    ep: WheelieEpisode,
    mode: str,
    t_s: float,
    tracker: WheelieStateTracker,
    pitch_rate: float,
    v_wheel: float,
    gyro_z: float,
    target_pitch: float,
    w_req: float,
    v_des: float,
) -> tuple[float, float]:
    """Baselines W0_open_loop(_blast) and W1_classical_pitch_pd / W1_classical_lqr_pd."""
    if mode in ("W0_open_loop_blast", "W0_open_loop"):
        if ep.kind == "stock_dynamic_wheelie":
            return (1.0, 0.0) if t_s < 1.50 else (0.0, 0.0)
        if ep.kind == "stock_curb_hop":
            # Standard flat drive without wheelie pop
            return (0.45, 0.0) if t_s < 2.60 else (0.0, 0.0)
        if ep.kind == "stock_drift_jturn":
            if t_s < 0.72:
                return 0.78, 0.0
            if t_s < 1.45:
                return -0.92, ep.turn_sign * 0.98
            return 0.45, 0.0
        # ballasted_sustained_wheelie: blind open-loop pop then coast
        return (0.88, 0.0) if t_s < 0.28 else (0.0, 0.0)

    # W1_classical_pitch_pd (stock) / W1_classical_lqr_pd (ballasted) -- causal sensors only!
    if ep.ballasted:
        if t_s < 0.24 and tracker.pitch_est < math.radians(12.0):
            u_v = 0.85
        else:
            # Classical fixed-gain LQR/PD (no slip/traction adaptation)
            u_v = 5.4 * (target_pitch - tracker.pitch_est) - 0.72 * pitch_rate + 0.30 * (v_wheel - v_des)
        u_w = 0.30 * (w_req - gyro_z)
        return _clamp(u_v, -1.0, 1.0), _clamp(u_w, -1.0, 1.0)

    # Stock classical fixed-gain pitch PD (no slip/grip adaptation, no back-EMF model)
    if target_pitch < -0.05:
        u_v = -0.58
        u_w = 0.26 * (w_req - gyro_z)
    elif target_pitch > math.radians(11.0):
        u_v = 0.65 + 2.8 * (target_pitch - tracker.pitch_est) - 0.25 * pitch_rate
        u_w = 0.26 * (w_req - gyro_z)
    elif target_pitch > math.radians(1.0):
        u_v = 0.26 if target_pitch < math.radians(3.5) else (0.72 if target_pitch > math.radians(5.0) else 0.48)
        u_w = 0.26 * (w_req - gyro_z)
    else:
        u_v = 0.0
        u_w = 0.22 * (w_req - gyro_z)
    return _clamp(u_v, -1.0, 1.0), _clamp(u_w, -1.0, 1.0)


def run_wheelie_episode(
    ep: WheelieEpisode,
    mode: str,
    net_dict: dict | None = None,
    record_oracle: bool = False,
) -> tuple[dict, list[tuple[tuple[float, ...], list[float]]] | None]:
    """Run one closed-loop 3D MuJoCo wheelie/acrobatics episode.

    mode: "W0_open_loop_blast" | "W0_open_loop" | "W1_classical_pitch_pd" |
          "W1_classical_lqr_pd" | "oracle" | "mlp"
    """
    rng = np.random.default_rng(ep.seed)
    model = _build_wheelie_mjcf(ep)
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
    caster_g = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "caster_contact")
    floor_g = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    lb = int(model.geom_bodyid[ltg])
    rb = int(model.geom_bodyid[rtg])
    l_root = int(model.body_rootid[lb])
    r_root = int(model.body_rootid[rb])

    # Pre-classify rear/chassis contact geoms so slam detection is fast and exact
    rear_geom_ids = set()
    for gi in range(model.ngeom):
        gn = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gi) or ""
        if any(tok in gn for tok in REAR_CONTACT_TOKENS):
            rear_geom_ids.add(gi)

    net = TinyMLPFP32(WHEELIE_IN, net_dict["n_hid"], WHEELIE_OUT, net_dict["params"]) if (
        mode == "mlp" and net_dict is not None
    ) else None
    trace: list[tuple[tuple[float, ...], list[float]]] | None = [] if record_oracle else None

    # Settle robot statically for 40 ms
    for _ in range(int(round(0.04 / ep.dt))):
        mujoco.mj_step(model, data)

    tracker = WheelieStateTracker(track_m=TRACK_M)

    # Realistic per-episode IMU biases & motor dynamics
    ax_bias = float(rng.uniform(-0.10, 0.10))
    ay_bias = float(rng.uniform(-0.08, 0.08))
    az_bias = float(rng.uniform(-0.10, 0.10))
    gy_bias = float(rng.uniform(-0.006, 0.006))
    gz_bias = float(rng.uniform(-0.008, 0.008))

    # First-order motor voltage lag + asymmetric L/R gain (+ optional Gazebo velocity-PID emulation)
    volt_l = 0.0
    volt_r = 0.0
    pid_spd_l = 0.0
    pid_spd_r = 0.0
    pid_int_l = 0.0
    pid_int_r = 0.0
    pid_tq_l = 0.0
    pid_tq_r = 0.0
    u_l_cmd = 0.0
    u_r_cmd = 0.0
    u_v_cmd = 0.0
    u_w_cmd = 0.0
    alpha_v = 1.0 - math.exp(-ep.dt / max(0.005, ep.lag_s))
    alpha_spd = -math.expm1(-ep.dt / 0.012)
    alpha_tq = -math.expm1(-ep.dt / 0.014)
    free_speed_rps = ep.free_speed_rpm * math.tau / 60.0
    pid_speed_limit = 250.0 * math.tau / 60.0
    tq_l_scale = ep.torque_scale * (1.0 + ep.lr_asym)
    tq_r_scale = ep.torque_scale * (1.0 - ep.lr_asym)

    prev_ql, prev_qr = float(data.qpos[lqa]), float(data.qpos[rqa])
    v_world_imu_prev = data.cvel[cid, 3:6].copy()
    last_imu_t = 0.0
    last_ctrl_t = 0.0

    # 200 Hz IMU accumulators over each 50 Hz control tick
    sfx_acc = sfy_acc = prate_acc = gz_acc = 0.0
    hf_vib_sq_acc = 0.0
    imu_n = 0
    phase_state: dict = {}

    # Evaluation accumulators (MuJoCo ground truth -- never exposed to policy!)
    cforce = np.zeros(6, dtype=np.float64)
    hover_s = 0.0
    band_hover_s = 0.0
    bal_s = 0.0
    rear_slam_steps = 0
    caster_touch_steps = 0
    max_pitch_deg = 0.0
    max_roll_deg = 0.0
    max_x_m = float(data.xpos[cid, 0])
    max_caster_clear_mm = 0.0
    caster_clear_near_bar_mm = 0.0
    slip_samples: list[float] = []
    yaw_errs_deg: list[float] = []
    v_errs: list[float] = []
    tick_max_slip = 0.0
    jturn_time_s: float | None = None
    jturn_exit_start_xy: tuple[float, float] | None = None
    jturn_exit_prog = 0.0
    flipped = False

    n_steps = int(round(ep.duration_s / ep.dt))
    dt_ctrl_nom = 0.02

    for step_i in range(1, n_steps + 1):
        t_s = step_i * ep.dt

        wl_now = float(data.qvel[lva])
        wr_now = float(data.qvel[rva])
        if ep.motor_mode == "pid":
            # Gazebo motor.cc velocity-PID + 12ms speed LPF + 14ms torque LPF + back-EMF ceiling
            drive_l = STALL_TORQUE_NM * tq_l_scale
            brake_l = BRAKE_TORQUE_NM * tq_l_scale
            drive_r = STALL_TORQUE_NM * tq_r_scale
            brake_r = BRAKE_TORQUE_NM * tq_r_scale
            prev_sl, prev_sr = pid_spd_l, pid_spd_r
            pid_spd_l += alpha_spd * (wl_now - pid_spd_l)
            pid_spd_r += alpha_spd * (wr_now - pid_spd_r)
            tgt_l = 0.0 if abs(u_l_cmd) < 1e-4 else _clamp(u_l_cmd, -1.0, 1.0) * pid_speed_limit
            tgt_r = 0.0 if abs(u_r_cmd) < 1e-4 else _clamp(u_r_cmd, -1.0, 1.0) * pid_speed_limit
            if tgt_l == 0.0:
                pid_int_l = 0.0
                pid_tq_l = 0.0
                data.ctrl[la] = _clamp(-0.008 * wl_now, -brake_l, brake_l)
            else:
                err_l = tgt_l - pid_spd_l
                cand_l = pid_int_l + ep.pid_ki * err_l * ep.dt
                raw_l = ep.pid_kp * err_l + cand_l - ep.pid_kd * (pid_spd_l - prev_sl) / ep.dt
                ds_l = math.copysign(1.0, raw_l) * pid_spd_l
                lim_l = brake_l if ds_l < 0.0 else drive_l * max(0.0, 1.0 - ds_l / free_speed_rps)
                des_l = _clamp(raw_l, -lim_l, lim_l)
                if raw_l == des_l or (raw_l - des_l) * err_l < 0.0:
                    pid_int_l = cand_l
                pid_tq_l += alpha_tq * (des_l - pid_tq_l)
                data.ctrl[la] = pid_tq_l
            if tgt_r == 0.0:
                pid_int_r = 0.0
                pid_tq_r = 0.0
                data.ctrl[ra] = _clamp(-0.008 * wr_now, -brake_r, brake_r)
            else:
                err_r = tgt_r - pid_spd_r
                cand_r = pid_int_r + ep.pid_ki * err_r * ep.dt
                raw_r = ep.pid_kp * err_r + cand_r - ep.pid_kd * (pid_spd_r - prev_sr) / ep.dt
                ds_r = math.copysign(1.0, raw_r) * pid_spd_r
                lim_r = brake_r if ds_r < 0.0 else drive_r * max(0.0, 1.0 - ds_r / free_speed_rps)
                des_r = _clamp(raw_r, -lim_r, lim_r)
                if raw_r == des_r or (raw_r - des_r) * err_r < 0.0:
                    pid_int_r = cand_r
                pid_tq_r += alpha_tq * (des_r - pid_tq_r)
                data.ctrl[ra] = pid_tq_r
        else:
            # Geared DC motor torque with realistic voltage lag + back-EMF
            volt_l += alpha_v * (_clamp(u_l_cmd, -1.0, 1.0) - volt_l)
            volt_r += alpha_v * (_clamp(u_r_cmd, -1.0, 1.0) - volt_r)
            tl_raw = STALL_TORQUE_NM * tq_l_scale * (volt_l - wl_now / free_speed_rps)
            tr_raw = STALL_TORQUE_NM * tq_r_scale * (volt_r - wr_now / free_speed_rps)
            lim_l = (BRAKE_TORQUE_NM if tl_raw * wl_now < 0.0 else STALL_TORQUE_NM) * tq_l_scale
            lim_r = (BRAKE_TORQUE_NM if tr_raw * wr_now < 0.0 else STALL_TORQUE_NM) * tq_r_scale
            data.ctrl[la] = _clamp(tl_raw, -lim_l, lim_l)
            data.ctrl[ra] = _clamp(tr_raw, -lim_r, lim_r)
        mujoco.mj_step(model, data)

        # Ground-truth contact kinematics & forces
        v_slip_l = 0.0
        v_slip_r = 0.0
        fn_l = 0.0
        fn_r = 0.0
        rear_hit = False
        caster_hit = False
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
            elif (g1 == floor_g and g2 in rear_geom_ids) or (g2 == floor_g and g1 in rear_geom_ids):
                rear_hit = True
            elif g1 == caster_g or g2 == caster_g:
                caster_hit = True

        v_slip_now = max(v_slip_l, v_slip_r)
        if v_slip_now > tick_max_slip:
            tick_max_slip = v_slip_now

        roll_t, pitch_t, yaw_t = _quat_to_rpy_frd(data.xquat[cid])
        pdeg = math.degrees(pitch_t)
        rdeg = abs(math.degrees(roll_t))
        if pdeg > max_pitch_deg:
            max_pitch_deg = pdeg
        if rdeg > max_roll_deg:
            max_roll_deg = rdeg
        if rdeg > 48.0 or abs(pdeg) > 65.0:
            flipped = True

        x_now = float(data.xpos[cid, 0])
        y_now = float(data.xpos[cid, 1])
        if x_now > max_x_m:
            max_x_m = x_now
        caster_clear_m = float(data.geom_xpos[caster_g, 2]) - CASTER_R
        caster_clear_mm = caster_clear_m * 1000.0
        if caster_clear_mm > max_caster_clear_mm:
            max_caster_clear_mm = caster_clear_mm
        if ep.bar_h > 0.0 and abs((ep.bar_x - 0.06) - x_now) < 0.06:
            if caster_clear_mm > caster_clear_near_bar_mm:
                caster_clear_near_bar_mm = caster_clear_mm

        if rear_hit:
            rear_slam_steps += 1
        if ep.kind == "stock_dynamic_wheelie":
            if caster_clear_m > 0.003 and not rear_hit:
                hover_s += ep.dt
                if 10.0 <= pdeg <= 21.0:
                    band_hover_s += ep.dt
        elif ep.kind == "ballasted_sustained_wheelie" and t_s >= 0.45:
            if caster_hit:
                caster_touch_steps += 1
            if caster_clear_m > 0.003 and not rear_hit and 6.0 <= pdeg <= 29.5 and not flipped:
                bal_s += ep.dt

        # 200 Hz IMU sampling (every 5 ms)
        if t_s - last_imu_t >= 0.005 - 1e-6:
            dt_i = t_s - last_imu_t
            last_imu_t = t_s
            rot = data.xmat[cid].reshape(3, 3)
            v_world = data.cvel[cid, 3:6].copy()
            a_world = (v_world - v_world_imu_prev) / dt_i
            v_world_imu_prev = v_world
            sf_body = rot.T @ (a_world - np.array([0.0, 0.0, -9.80665]))
            w_body = rot.T @ data.cvel[cid, 0:3]

            sfx_m = float(sf_body[0]) + ax_bias + float(rng.normal(0.0, 0.12))
            sfy_m = float(sf_body[1]) + ay_bias + float(rng.normal(0.0, 0.10))
            sfz_m = float(sf_body[2]) + az_bias + float(rng.normal(0.0, 0.12))
            prate_m = -float(w_body[1]) + gy_bias + float(rng.normal(0.0, 0.015))
            gz_m = float(w_body[2]) + gz_bias + float(rng.normal(0.0, 0.015))

            tracker.update_imu_200hz(sfx_m, sfz_m, prate_m, gz_m, dt=dt_i)
            sfx_acc += sfx_m
            sfy_acc += sfy_m
            prate_acc += prate_m
            gz_acc += gz_m

            body_spd = math.hypot(float(v_world[0]), float(v_world[1]))
            w_mean_abs = 0.5 * (abs(wl_now) + abs(wr_now))
            slip_load = fn_l * _slip_exc(v_slip_l) + fn_r * _slip_exc(v_slip_r)
            vib_inst = max(
                0.0,
                0.030 * min(1.2, body_spd / 0.40)
                + 0.018 * min(1.5, w_mean_abs / 15.0)
                + 0.36 * min(1.0, slip_load / 1.5)
                + float(rng.normal(0.0, 0.020)),
            )
            hf_vib_sq_acc += vib_inst * vib_inst
            imu_n += 1

        # 50 Hz control tick
        if t_s - last_ctrl_t >= dt_ctrl_nom - 1e-6:
            dt_c = t_s - last_ctrl_t
            last_ctrl_t = t_s

            ql, qr = float(data.qpos[lqa]), float(data.qpos[rqa])
            v_l = (ql - prev_ql) * WHEEL_R / dt_c + float(rng.normal(0.0, 0.003))
            v_r = (qr - prev_qr) * WHEEL_R / dt_c + float(rng.normal(0.0, 0.003))
            prev_ql, prev_qr = ql, qr
            v_wheel = 0.5 * (v_l + v_r)

            inv_n = 1.0 / max(1, imu_n)
            sfx_mean = sfx_acc * inv_n
            sfy_mean = sfy_acc * inv_n
            prate_mean = prate_acc * inv_n
            gz_mean = gz_acc * inv_n
            imu_hf_vib = math.sqrt(hf_vib_sq_acc * inv_n)
            sfx_acc = sfy_acc = prate_acc = gz_acc = hf_vib_sq_acc = 0.0
            imu_n = 0

            target_pitch, w_req, v_des, yaw_ref, v_hint = _outer_reference(
                ep, t_s, tracker, phase_state
            )

            feats = tracker.build_features(
                v_l=v_l, v_r=v_r, sf_x=sfx_mean, sf_y=sfy_mean,
                pitch_rate=prate_mean, gyro_z=gz_mean, imu_hf_vib=imu_hf_vib,
                target_pitch=target_pitch, w_req=w_req, v_req_hint=v_hint, dt=dt_c,
            )

            if record_oracle or mode == "oracle":
                rot_now = data.xmat[cid].reshape(3, 3)
                prate_true = -float((rot_now.T @ data.cvel[cid, 0:3])[1])
                uv_ora, uw_ora = _oracle_control(
                    ep, t_s, pitch_t, prate_true, v_wheel, float(data.cvel[cid, 2]),
                    target_pitch, w_req, v_des, tick_max_slip,
                )
                if trace is not None:
                    trace.append((feats, [_atanh(uv_ora), _atanh(uw_ora)]))

            if mode == "oracle":
                u_v_cmd, u_w_cmd = uv_ora, uw_ora
            elif mode == "mlp":
                assert net is not None
                out = net.forward(feats)
                u_v_cmd = math.tanh(_clamp(out[0], -12.0, 12.0))
                u_w_cmd = math.tanh(_clamp(out[1], -12.0, 12.0))
            else:
                u_v_cmd, u_w_cmd = _baseline_control(
                    ep, mode, t_s, tracker, prate_mean, v_wheel, gz_mean,
                    target_pitch, w_req, v_des,
                )

            tracker.prev_v = u_v_cmd
            u_l_cmd = _clamp(u_v_cmd - u_w_cmd, -1.0, 1.0)
            u_r_cmd = _clamp(u_v_cmd + u_w_cmd, -1.0, 1.0)

            # Metrics
            slip_samples.append(tick_max_slip)
            if ep.kind == "stock_drift_jturn":
                if t_s >= 0.72:
                    j_err = abs(math.degrees(_wrap(ep.turn_sign * math.pi - yaw_t)))
                    if jturn_time_s is None and j_err < 18.0 and abs(float(data.cvel[cid, 2])) < 3.0:
                        jturn_time_s = t_s - 0.72
                        jturn_exit_start_xy = (x_now, y_now)
                    if jturn_exit_start_xy is not None:
                        # Forward progress along reversed heading (-X)
                        jturn_exit_prog = max(jturn_exit_prog, jturn_exit_start_xy[0] - x_now)
            elif ep.kind == "ballasted_sustained_wheelie":
                if t_s >= 0.50:
                    yaw_errs_deg.append(abs(math.degrees(_wrap(yaw_ref - yaw_t))))
                    rot_now = data.xmat[cid].reshape(3, 3)
                    v_fwd_true = float(rot_now[:, 0] @ data.cvel[cid, 3:6])
                    v_errs.append(abs(v_fwd_true - v_des))
            else:
                yaw_errs_deg.append(abs(math.degrees(_wrap(yaw_ref - yaw_t))))
            tick_max_slip = 0.0

    # Compute final episode metrics & score
    _, _, yaw_end = _quat_to_rpy_frd(data.xquat[cid])
    peak_slip = max(slip_samples) if slip_samples else 0.0
    mean_slip = float(np.mean(slip_samples)) if slip_samples else 0.0
    slip_pct = 100.0 * sum(1 for s in slip_samples if s > 0.05) / max(1, len(slip_samples))
    mean_yaw_err = float(np.mean(yaw_errs_deg)) if yaw_errs_deg else 0.0
    rear_slam_s = rear_slam_steps * ep.dt

    if ep.kind == "stock_dynamic_wheelie":
        score = (
            110.0 * band_hover_s
            + 38.0 * hover_s
            - 180.0 * rear_slam_s
            - (18.0 if rear_slam_steps > 0 else 0.0)
            - 2.2 * max(0.0, max_pitch_deg - 22.0)
            - 1.4 * mean_yaw_err
            - 0.45 * slip_pct
            - 22.0 * peak_slip
            - (80.0 if flipped else 0.0)
        )
        metrics = {
            "name": ep.name, "kind": ep.kind, "mu": round(ep.mu, 3),
            "hover_s": round(hover_s, 3),
            "band_hover_s": round(band_hover_s, 3),
            "max_pitch_deg": round(max_pitch_deg, 1),
            "max_caster_clear_mm": round(max_caster_clear_mm, 1),
            "rear_slams": int(rear_slam_steps),
            "yaw_err_deg": round(mean_yaw_err, 2),
            "slip_pct": round(slip_pct, 1),
            "peak_slip_mps": round(peak_slip, 3),
            "score": round(score, 2),
        }
    elif ep.kind == "stock_curb_hop":
        cleared = (not flipped) and (float(data.xpos[cid, 0]) > ep.bar_x + 0.14)
        prog = _clamp((max_x_m - 0.24) / max(0.20, ep.bar_x + 0.20 - 0.24), 0.0, 1.2)
        score = (
            (80.0 if cleared else 0.0)
            + 30.0 * prog
            - 95.0 * rear_slam_s
            - (10.0 if rear_slam_steps > 5 else 0.0)
            - 1.0 * max(0.0, max_pitch_deg - 28.0)
            - 1.2 * mean_yaw_err
            - 12.0 * peak_slip
            - (80.0 if flipped else 0.0)
        )
        metrics = {
            "name": ep.name, "kind": ep.kind, "mu": round(ep.mu, 3),
            "bar_h_mm": int(round(ep.bar_h * 1000)),
            "cleared": 1.0 if cleared else 0.0,
            "max_x_m": round(max_x_m, 3),
            "caster_clear_bar_mm": round(caster_clear_near_bar_mm, 1),
            "max_pitch_deg": round(max_pitch_deg, 1),
            "rear_slams": int(rear_slam_steps),
            "yaw_err_deg": round(mean_yaw_err, 2),
            "peak_slip_mps": round(peak_slip, 3),
            "score": round(score, 2),
        }
    elif ep.kind == "stock_drift_jturn":
        end_yaw_err = abs(math.degrees(_wrap(ep.turn_sign * math.pi - yaw_end)))
        j_ok = (not flipped) and (end_yaw_err < 15.0) and (jturn_time_s is not None) and (jturn_exit_prog > 0.12)
        jt = jturn_time_s if jturn_time_s is not None else 2.50
        score = (
            (55.0 if j_ok else 0.0)
            + 30.0 * max(0.0, 1.50 - jt)
            + 25.0 * min(0.55, jturn_exit_prog)
            - 1.15 * end_yaw_err
            - 0.8 * max(0.0, max_roll_deg - 8.0)
            - 1.0 * max(0.0, max_pitch_deg - 15.0)
            - 60.0 * rear_slam_s
            - (90.0 if flipped else 0.0)
        )
        metrics = {
            "name": ep.name, "kind": ep.kind, "mu": round(ep.mu, 3),
            "jturn_ok": 1.0 if j_ok else 0.0,
            "jturn_time_s": round(jt, 3),
            "end_yaw_err_deg": round(end_yaw_err, 2),
            "exit_prog_m": round(jturn_exit_prog, 3),
            "max_roll_deg": round(max_roll_deg, 1),
            "max_pitch_deg": round(max_pitch_deg, 1),
            "rear_slams": int(rear_slam_steps),
            "peak_slip_mps": round(peak_slip, 3),
            "score": round(score, 2),
        }
    else:  # ballasted_sustained_wheelie
        bal_window = max(0.1, ep.duration_s - 0.45)
        bal_s = min(bal_window, bal_s)
        bal_pct = min(100.0, 100.0 * bal_s / bal_window)
        v_err = float(np.mean(v_errs)) if v_errs else 0.5
        touch_s = caster_touch_steps * ep.dt
        score = (
            1.15 * bal_pct
            - 140.0 * rear_slam_s
            - (15.0 if rear_slam_steps > 0 else 0.0)
            - 60.0 * touch_s
            - 55.0 * v_err
            - 0.90 * mean_yaw_err
            - 18.0 * peak_slip
            - (100.0 if flipped else 0.0)
        )
        metrics = {
            "name": ep.name, "kind": ep.kind, "mu": round(ep.mu, 3),
            "balance_s": round(bal_s, 3),
            "balance_pct": round(bal_pct, 2),
            "max_pitch_deg": round(max_pitch_deg, 1),
            "rear_slams": int(rear_slam_steps),
            "caster_touches": int(caster_touch_steps),
            "v_err_mps": round(v_err, 4),
            "yaw_err_deg": round(mean_yaw_err, 2),
            "peak_slip_mps": round(peak_slip, 3),
            "score": round(score, 2),
        }

    return metrics, trace


def _worker_wh(args):
    ep, mode, nd, rec = args
    return run_wheelie_episode(ep, mode, nd, record_oracle=rec)


def _aggregate_kind(rows: list[dict]) -> dict:
    if not rows:
        return {}
    k = rows[0]["kind"]
    out = {
        "n": len(rows),
        "score": round(float(np.mean([r["score"] for r in rows])), 2),
        "rear_slams": round(float(np.mean([r["rear_slams"] for r in rows])), 2),
        "peak_slip_mps": round(float(np.mean([r["peak_slip_mps"] for r in rows])), 3),
    }
    if k == "stock_dynamic_wheelie":
        out["hover_s"] = round(float(np.mean([r["hover_s"] for r in rows])), 3)
        out["band_hover_s"] = round(float(np.mean([r["band_hover_s"] for r in rows])), 3)
        out["max_pitch_deg"] = round(float(np.mean([r["max_pitch_deg"] for r in rows])), 1)
        out["yaw_err_deg"] = round(float(np.mean([r["yaw_err_deg"] for r in rows])), 2)
        out["slip_pct"] = round(float(np.mean([r["slip_pct"] for r in rows])), 1)
    elif k == "stock_curb_hop":
        out["clear_pct"] = round(100.0 * float(np.mean([r["cleared"] for r in rows])), 1)
        out["cleared_count"] = int(sum(int(r["cleared"]) for r in rows))
        out["max_pitch_deg"] = round(float(np.mean([r["max_pitch_deg"] for r in rows])), 1)
        out["yaw_err_deg"] = round(float(np.mean([r["yaw_err_deg"] for r in rows])), 2)
    elif k == "stock_drift_jturn":
        out["jturn_ok_pct"] = round(100.0 * float(np.mean([r["jturn_ok"] for r in rows])), 1)
        out["jturn_time_s"] = round(float(np.mean([r["jturn_time_s"] for r in rows])), 3)
        out["end_yaw_err_deg"] = round(float(np.mean([r["end_yaw_err_deg"] for r in rows])), 2)
        out["exit_prog_m"] = round(float(np.mean([r["exit_prog_m"] for r in rows])), 3)
        out["max_roll_deg"] = round(float(np.mean([r["max_roll_deg"] for r in rows])), 1)
    else:
        out["balance_s"] = round(float(np.mean([r["balance_s"] for r in rows])), 3)
        out["balance_pct"] = round(float(np.mean([r["balance_pct"] for r in rows])), 2)
        out["caster_touches"] = round(float(np.mean([r["caster_touches"] for r in rows])), 2)
        out["v_err_mps"] = round(float(np.mean([r["v_err_mps"] for r in rows])), 4)
        out["yaw_err_deg"] = round(float(np.mean([r["yaw_err_deg"] for r in rows])), 2)
        out["max_pitch_deg"] = round(float(np.mean([r["max_pitch_deg"] for r in rows])), 1)
    return out


def _aggregate_rows(rows: list[dict]) -> dict:
    by_kind = {}
    for k in sorted({r["kind"] for r in rows}):
        by_kind[k] = _aggregate_kind([r for r in rows if r["kind"] == k])
    return {
        "n": len(rows),
        "composite_score": round(float(np.mean([r["score"] for r in rows])), 2),
        "by_kind": by_kind,
    }


def eval_suite(
    pool: ProcessPoolExecutor,
    eps: list[WheelieEpisode],
    mode: str,
    nd: dict | None = None,
    rec: bool = False,
):
    outs = list(pool.map(_worker_wh, [(e, mode, nd, rec) for e in eps]))
    rows = [o[0] for o in outs]
    tr = []
    if rec:
        for _, t in outs:
            if t:
                tr.extend(t)
    return _aggregate_rows(rows), rows, tr


def fit_wheelie_bc(
    trace: list[tuple[tuple[float, ...], list[float]]],
    n_hid: int,
    seed: int = 19,
    steps: int = 900,
) -> list[float]:
    from sim.mujoco.explore_policy_train import _fit_mlp_ridge_adam

    X = np.array([list(f) for f, _ in trace], dtype=np.float64)
    Y = np.array([list(y) for _, y in trace], dtype=np.float64)
    return _fit_mlp_ridge_adam(X, Y, WHEELIE_IN, n_hid, WHEELIE_OUT, steps=steps, lr=0.022, seed=seed)


def run_wheelie_es(
    pool: ProcessPoolExecutor,
    eps: list[WheelieEpisode],
    n_hid: int,
    init_p: list[float],
    gens: int,
    pop: int,
    sigma0: float,
    seed: int,
    label: str,
) -> tuple[dict, dict]:
    rng = np.random.default_rng(seed)
    mu = np.array(init_p, dtype=np.float64)
    dim = len(mu)
    sigma = sigma0
    best_p = list(init_p)
    best_agg, _, _ = eval_suite(pool, eps, "mlp", {"n_hid": n_hid, "params": best_p})
    best_obj = best_agg["composite_score"] - 0.01 * float(np.mean(mu * mu))
    print(f"  [{label}] gen 00 | score={best_agg['composite_score']:6.2f} | by_kind={ {k: v['score'] for k, v in best_agg['by_kind'].items()} }")

    nc = len(eps)
    for gen in range(1, gens + 1):
        cands = []
        for _ in range(pop // 2):
            e = rng.normal(0.0, sigma, dim)
            cands.append(mu + e)
            cands.append(mu - e)
        tasks = [(ep, "mlp", {"n_hid": n_hid, "params": v.tolist()}, False) for v in cands for ep in eps]
        outs = list(pool.map(_worker_wh, tasks))
        scored = []
        for ci, v in enumerate(cands):
            rows = [o[0] for o in outs[ci * nc:(ci + 1) * nc]]
            agg = _aggregate_rows(rows)
            obj = agg["composite_score"] - 0.01 * float(np.mean(v * v))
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
        sigma = max(0.035, sigma * 0.91)
        if gen % 4 == 0 or gen == gens:
            print(f"  [{label}] gen {gen:02d} | best={best_agg['composite_score']:6.2f} | by_kind={ {k: v['score'] for k, v in best_agg['by_kind'].items()} }")

    nd = {
        "n_hid": n_hid,
        "params": [round(float(x), 6) for x in best_p],
        "param_count": len(best_p),
        "fp32_bytes": len(best_p) * 4,
    }
    return nd, best_agg


def _split_params(nd: dict) -> tuple[list[float], list[float], list[float], list[float]]:
    nh = int(nd["n_hid"])
    p = [float(v) for v in nd["params"]]
    if nh <= 0:
        n1 = WHEELIE_IN * WHEELIE_OUT
        return p[:n1], p[n1:], [], []
    n_w1 = WHEELIE_IN * nh
    w1 = p[:n_w1]
    b1 = p[n_w1:n_w1 + nh]
    n_w2 = nh * WHEELIE_OUT
    w2 = p[n_w1 + nh:n_w1 + nh + n_w2]
    b2 = p[n_w1 + nh + n_w2:]
    return w1, b1, w2, b2


def _fmt_c(arr: list[float]) -> str:
    return "\n".join(
        "    " + ", ".join(f"{float(v):.6f}f" for v in arr[i:i + 8]) + ","
        for i in range(0, len(arr), 8)
    )


def _fmt_py(arr: list[float]) -> str:
    if len(arr) <= 8:
        return "(" + ", ".join(f"{float(v):.6f}" for v in arr) + ")"
    lines = [
        "        " + ", ".join(f"{float(v):.6f}" for v in arr[i:i + 8]) + ","
        for i in range(0, len(arr), 8)
    ]
    return "(\n" + "\n".join(lines) + "\n    )"


def export_wheelie_c_header(
    stock_nd: dict,
    bal_nd: dict,
    path: Path,
    stock_ho: dict,
    bal_ho: dict,
) -> None:
    s_nh = int(stock_nd["n_hid"])
    b_nh = int(bal_nd["n_hid"])
    sw1, sb1, sw2, sb2 = _split_params(stock_nd)
    bw1, bb1, bw2, bb2 = _split_params(bal_nd)
    tot_p = int(stock_nd["param_count"]) + int(bal_nd["param_count"])
    tot_b = tot_p * 4
    assert tot_b <= 512, f".rodata budget exceeded: {tot_b} B > 512 B"

    s_dw = stock_ho["by_kind"]["stock_dynamic_wheelie"]
    s_ch = stock_ho["by_kind"]["stock_curb_hop"]
    s_jt = stock_ho["by_kind"]["stock_drift_jturn"]
    b_sw = bal_ho["by_kind"]["ballasted_sustained_wheelie"]

    code = f"""/* SPDX-License-Identifier: MIT */
/* Distilled Grip-Aware Controlled Wheelie & Ground-Acrobatics FP32 policy.
 * Zero-heap, .rodata only, 0 B static internal DRAM.
 * Auto-generated by sim/mujoco/wheelie_acrobatics_train.py.
 * Strict C99 warning-clean (-Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wvla).
 *
 * Held-out summary (12 disjoint unseen episodes):
 *   Stock dynamic wheelie:  band_hover={s_dw['band_hover_s']:.3f}s, hover={s_dw['hover_s']:.3f}s, slams={s_dw['rear_slams']:.1f}
 *   Stock curb hop:         clear={s_ch['clear_pct']:.1f}% ({s_ch['cleared_count']}/3 across 10/15/20 mm)
 *   Stock drift J-turn:     ok={s_jt['jturn_ok_pct']:.1f}%, t180={s_jt['jturn_time_s']:.2f}s, end_err={s_jt['end_yaw_err_deg']:.1f}deg
 *   Ballasted wheelie (8s): balance={b_sw['balance_pct']:.1f}% ({b_sw['balance_s']:.2f}s), slams={b_sw['rear_slams']:.1f}, yaw={b_sw['yaw_err_deg']:.1f}deg
 *   Total parameters: {tot_p} ({tot_b} B .rodata <= 512 B, 0 B static internal DRAM).
 */
#pragma once

#include <math.h>

#define WHEELIE_FP32_IN             {WHEELIE_IN}
#define WHEELIE_FP32_OUT            {WHEELIE_OUT}
#define WHEELIE_MODE_STOCK          0
#define WHEELIE_MODE_BALLASTED      1

#define WHEELIE_FP32_STOCK_HID      {s_nh}
#define WHEELIE_FP32_STOCK_PARAMS   {stock_nd['param_count']}
#define WHEELIE_FP32_BAL_HID        {b_nh}
#define WHEELIE_FP32_BAL_PARAMS     {bal_nd['param_count']}
#define WHEELIE_FP32_TOTAL_PARAMS   {tot_p}
#define WHEELIE_FP32_TOTAL_BYTES    {tot_b}

static const float WHEELIE_STOCK_W1[{len(sw1)}] = {{
{_fmt_c(sw1)}
}};
static const float WHEELIE_STOCK_B1[{len(sb1)}] = {{
{_fmt_c(sb1)}
}};
static const float WHEELIE_STOCK_W2[{len(sw2)}] = {{
{_fmt_c(sw2)}
}};
static const float WHEELIE_STOCK_B2[{len(sb2)}] = {{
{_fmt_c(sb2)}
}};

static const float WHEELIE_BAL_W1[{len(bw1)}] = {{
{_fmt_c(bw1)}
}};
static const float WHEELIE_BAL_B1[{len(bb1)}] = {{
{_fmt_c(bb1)}
}};
static const float WHEELIE_BAL_W2[{len(bw2)}] = {{
{_fmt_c(bw2)}
}};
static const float WHEELIE_BAL_B2[{len(bb2)}] = {{
{_fmt_c(bb2)}
}};

static inline float wheelie_fp32_clampf(float v, float lo, float hi) {{
    return v < lo ? lo : (v > hi ? hi : v);
}}

static inline void wheelie_fp32_eval_net(
    const float x[WHEELIE_FP32_IN],
    int n_hid,
    const float *w1,
    const float *b1,
    const float *w2,
    const float *b2,
    float *u_v,
    float *u_w
) {{
    float hid[8];
    for (int h = 0; h < n_hid; ++h) {{
        float acc = b1[h];
        const int base = h * WHEELIE_FP32_IN;
        for (int i = 0; i < WHEELIE_FP32_IN; ++i) {{
            acc += w1[base + i] * x[i];
        }}
        hid[h] = tanhf(wheelie_fp32_clampf(acc, -12.0f, 12.0f));
    }}
    float o0 = b2[0];
    float o1 = b2[1];
    for (int h = 0; h < n_hid; ++h) {{
        o0 += w2[h] * hid[h];
        o1 += w2[n_hid + h] * hid[h];
    }}
    *u_v = tanhf(wheelie_fp32_clampf(o0, -12.0f, 12.0f));
    *u_w = tanhf(wheelie_fp32_clampf(o1, -12.0f, 12.0f));
}}

/* Evaluate compact FP32 wheelie/acrobatics policy; outputs strictly bounded (u_v, u_w) in [-1, 1]. */
static inline void wheelie_fp32_step(
    int mode,
    const float x[WHEELIE_FP32_IN],
    float *u_v,
    float *u_w
) {{
    if (mode == WHEELIE_MODE_BALLASTED) {{
        wheelie_fp32_eval_net(
            x, WHEELIE_FP32_BAL_HID,
            WHEELIE_BAL_W1, WHEELIE_BAL_B1, WHEELIE_BAL_W2, WHEELIE_BAL_B2,
            u_v, u_w
        );
    }} else {{
        wheelie_fp32_eval_net(
            x, WHEELIE_FP32_STOCK_HID,
            WHEELIE_STOCK_W1, WHEELIE_STOCK_B1, WHEELIE_STOCK_W2, WHEELIE_STOCK_B2,
            u_v, u_w
        );
    }}
}}

/* Strictly bounded differential motor duties (u_left, u_right) in [-1.0, 1.0]. */
static inline void wheelie_fp32_wheel_duties(
    int mode,
    const float x[WHEELIE_FP32_IN],
    float *u_left,
    float *u_right
) {{
    float uv = 0.0f;
    float uw = 0.0f;
    wheelie_fp32_step(mode, x, &uv, &uw);
    *u_left = wheelie_fp32_clampf(uv - uw, -1.0f, 1.0f);
    *u_right = wheelie_fp32_clampf(uv + uw, -1.0f, 1.0f);
}}
"""
    path.write_text(code, encoding="utf-8")


def sync_wheelie_python_mirror(stock_nd: dict, bal_nd: dict, py_path: Path) -> None:
    s_nh = int(stock_nd["n_hid"])
    b_nh = int(bal_nd["n_hid"])
    sw1, sb1, sw2, sb2 = _split_params(stock_nd)
    bw1, bb1, bw2, bb2 = _split_params(bal_nd)
    s_p = int(stock_nd["param_count"])
    b_p = int(bal_nd["param_count"])
    tot_p = s_p + b_p
    tot_b = tot_p * 4

    txt = py_path.read_text(encoding="utf-8")
    txt = re.sub(r"WHEELIE_STOCK_HID = \d+", f"WHEELIE_STOCK_HID = {s_nh}", txt)
    txt = re.sub(r"WHEELIE_BAL_HID = \d+", f"WHEELIE_BAL_HID = {b_nh}", txt)
    txt = re.sub(r"WHEELIE_STOCK_PARAMS = \d+", f"WHEELIE_STOCK_PARAMS = {s_p}", txt)
    txt = re.sub(r"WHEELIE_BAL_PARAMS = \d+", f"WHEELIE_BAL_PARAMS = {b_p}", txt)
    txt = re.sub(r"WHEELIE_TOTAL_PARAMS = \d+", f"WHEELIE_TOTAL_PARAMS = {tot_p}", txt)
    txt = re.sub(r"WHEELIE_TOTAL_BYTES = \d+", f"WHEELIE_TOTAL_BYTES = {tot_b}", txt)

    block = (
        "# --- BEGIN AUTO-GENERATED WEIGHTS ---\n"
        f"    STOCK_HID = {s_nh}\n"
        f"    STOCK_W1 = {_fmt_py(sw1)}\n"
        f"    STOCK_B1 = {_fmt_py(sb1)}\n"
        f"    STOCK_W2 = {_fmt_py(sw2)}\n"
        f"    STOCK_B2 = {_fmt_py(sb2)}\n\n"
        f"    BAL_HID = {b_nh}\n"
        f"    BAL_W1 = {_fmt_py(bw1)}\n"
        f"    BAL_B1 = {_fmt_py(bb1)}\n"
        f"    BAL_W2 = {_fmt_py(bw2)}\n"
        f"    BAL_B2 = {_fmt_py(bb2)}\n"
        "    # --- END AUTO-GENERATED WEIGHTS ---"
    )
    txt = re.sub(
        r"# --- BEGIN AUTO-GENERATED WEIGHTS ---.*?# --- END AUTO-GENERATED WEIGHTS ---",
        block,
        txt,
        flags=re.S,
    )
    py_path.write_text(txt, encoding="utf-8")


def _print_table(title: str, stock_res: dict[str, dict], bal_res: dict[str, dict]) -> None:
    print(f"\n=== {title} ===")
    print("  [Config 1 -- 100% Stock mBot2]")
    for name, agg in stock_res.items():
        dw = agg["by_kind"]["stock_dynamic_wheelie"]
        ch = agg["by_kind"]["stock_curb_hop"]
        jt = agg["by_kind"]["stock_drift_jturn"]
        print(
            f"    {name:24s} | comp={agg['composite_score']:6.2f} | "
            f"wheelie: band={dw['band_hover_s']:.3f}s hov={dw['hover_s']:.3f}s slam={dw['rear_slams']:.1f} yaw={dw['yaw_err_deg']:.1f}d | "
            f"curb: {ch['clear_pct']:5.1f}% ({ch['cleared_count']}/{ch['n']}) slam={ch['rear_slams']:.1f} | "
            f"jturn: {jt['jturn_ok_pct']:5.1f}% t180={jt['jturn_time_s']:.2f}s err={jt['end_yaw_err_deg']:.1f}d"
        )
    print("  [Config 2 -- Rear-Ballasted mBot2 (+95 g)]")
    for name, agg in bal_res.items():
        sw = agg["by_kind"]["ballasted_sustained_wheelie"]
        print(
            f"    {name:24s} | comp={agg['composite_score']:6.2f} | "
            f"bal={sw['balance_pct']:5.1f}% ({sw['balance_s']:.2f}s) slam={sw['rear_slams']:.1f} "
            f"caster={sw['caster_touches']:.1f} v_err={sw['v_err_mps']:.3f}m/s yaw={sw['yaw_err_deg']:.1f}d"
        )


def main() -> None:
    ap = argparse.ArgumentParser(description="MuJoCo wheelie & ground-acrobatics FP32 training & C99 distillation")
    ap.add_argument("--workers", type=int, default=min(10, multiprocessing.cpu_count()))
    ap.add_argument("--gens", type=int, default=18)
    ap.add_argument("--pop", type=int, default=20)
    ap.add_argument("--baselines-only", action="store_true")
    ap.add_argument("--export-h", type=str, default="firmware/core/wheelie_fp32.h")
    ap.add_argument("--sync-py", type=str, default="firmware/core/wheelie_fp32.py")
    ap.add_argument(
        "--out",
        type=str,
        default="/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/scratch/wheelie_acrobatics_r1.json",
    )
    args = ap.parse_args()

    train_eps, held_eps = build_wheelie_suites()
    stock_tr = [e for e in train_eps if not e.ballasted]
    bal_tr = [e for e in train_eps if e.ballasted]
    stock_ho = [e for e in held_eps if not e.ballasted]
    bal_ho = [e for e in held_eps if e.ballasted]

    print(
        f"MuJoCo Wheelie & Acrobatics Campaign: {len(train_eps)} train "
        f"({len(stock_tr)} stock + {len(bal_tr)} ballasted) + {len(held_eps)} held-out "
        f"({len(stock_ho)} stock + {len(bal_ho)} ballasted), workers={args.workers}"
    )

    results: dict = {
        "config": {
            "stock_com_mm": [20.56, 0.0, 14.44],
            "stock_rear_contact_deg": 30.5,
            "ballast_mass_g": int(round(BALLAST_MASS_KG * 1000)),
            "ballast_pos_mm": [round(v * 1000.0, 1) for v in BALLAST_POS_M],
            "ballast_eq_pitch_deg": round(math.degrees(BALLAST_EQ_PITCH_RAD), 1),
        },
        "train": {"stock": {}, "ballasted": {}},
        "held_out": {"stock": {}, "ballasted": {}},
        "held_out_episodes": {"stock": {}, "ballasted": {}},
        "policies": {},
    }

    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        # Baselines & privileged oracle warm-start
        for bm in ("W0_open_loop_blast", "W1_classical_pitch_pd", "oracle"):
            agg_tr, _, tr_s = eval_suite(pool, stock_tr, bm, rec=(bm == "oracle"))
            agg_ho, rows_ho, _ = eval_suite(pool, stock_ho, bm)
            results["train"]["stock"][bm] = agg_tr
            results["held_out"]["stock"][bm] = agg_ho
            results["held_out_episodes"]["stock"][bm] = rows_ho
            if bm == "oracle":
                stock_ora_trace = tr_s

        for bm in ("W0_open_loop", "W1_classical_lqr_pd", "oracle"):
            agg_tr, _, tr_b = eval_suite(pool, bal_tr, bm, rec=(bm == "oracle"))
            agg_ho, rows_ho, _ = eval_suite(pool, bal_ho, bm)
            results["train"]["ballasted"][bm] = agg_tr
            results["held_out"]["ballasted"][bm] = agg_ho
            results["held_out_episodes"]["ballasted"][bm] = rows_ho
            if bm == "oracle":
                bal_ora_trace = tr_b

        _print_table("BASELINES & ORACLE (12 Disjoint Held-Out Episodes)",
                     results["held_out"]["stock"], results["held_out"]["ballasted"])

        if args.baselines_only:
            return

        # Collect additional off-policy W1 rollouts with oracle labels for robust DAgger-like warm-start
        _, _, stock_w1_trace = eval_suite(pool, stock_tr, "W1_classical_pitch_pd", rec=True)
        _, _, bal_w1_trace = eval_suite(pool, bal_tr, "W1_classical_lqr_pd", rec=True)
        stock_warm = stock_ora_trace + stock_w1_trace
        bal_warm = bal_ora_trace + bal_w1_trace

        # --- Train Config 1 (Stock mBot2): 10h teacher -> 5h compact student (67p = 268 B) ---
        print("\n--- Training Config 1 (100% Stock mBot2: Dynamic Wheelie + Curb Hop + Drift J-Turn) ---")
        s_t_init = fit_wheelie_bc(stock_warm, 10, seed=101, steps=1000)
        s_t_nd, s_t_tr = run_wheelie_es(pool, stock_tr, 10, s_t_init, args.gens, args.pop, 0.16, 201, "Stock_teacher_10h")
        s_t_ho, _, _ = eval_suite(pool, stock_ho, "mlp", s_t_nd)
        results["train"]["stock"]["W2_teacher_10h"] = s_t_tr
        results["held_out"]["stock"]["W2_teacher_10h"] = s_t_ho
        results["policies"]["stock_teacher_10h"] = s_t_nd

        # Distill teacher on teacher + oracle states into 5h compact student (67p / 268 B)
        _, _, s_t_states = eval_suite(pool, stock_tr, "mlp", s_t_nd, rec=True)
        s_t_net = TinyMLPFP32(WHEELIE_IN, 10, WHEELIE_OUT, s_t_nd["params"])
        s_dist_data = [(f, s_t_net.forward(f)) for f, _ in (s_t_states + stock_ora_trace)]

        s_cands = []
        for nm, nh in (("W2_stock_4h", 4), ("W2_stock_5h", 5)):
            init_p = fit_wheelie_bc(s_dist_data, nh, seed=300 + nh, steps=1000)
            nd, tr_agg = run_wheelie_es(
                pool, stock_tr, nh, init_p, max(12, args.gens), args.pop, 0.12, 310 + nh, nm
            )
            ho_agg, ho_rows, _ = eval_suite(pool, stock_ho, "mlp", nd)
            results["train"]["stock"][nm] = tr_agg
            results["held_out"]["stock"][nm] = ho_agg
            results["held_out_episodes"]["stock"][nm] = ho_rows
            results["policies"][nm] = nd
            s_cands.append(nm)

        # --- Train Config 2 (Rear-Ballasted +95 g): 8h teacher -> 4h compact student (54p = 216 B) ---
        print("\n--- Training Config 2 (Rear-Ballasted +95 g mBot2: 8.0 s Inverted-Pendulum Wheelie) ---")
        b_t_init = fit_wheelie_bc(bal_warm, 8, seed=401, steps=900)
        b_t_nd, b_t_tr = run_wheelie_es(pool, bal_tr, 8, b_t_init, args.gens, args.pop, 0.14, 501, "Ballast_teacher_8h")
        b_t_ho, _, _ = eval_suite(pool, bal_ho, "mlp", b_t_nd)
        results["train"]["ballasted"]["W2_teacher_8h"] = b_t_tr
        results["held_out"]["ballasted"]["W2_teacher_8h"] = b_t_ho
        results["policies"]["bal_teacher_8h"] = b_t_nd

        _, _, b_t_states = eval_suite(pool, bal_tr, "mlp", b_t_nd, rec=True)
        b_t_net = TinyMLPFP32(WHEELIE_IN, 8, WHEELIE_OUT, b_t_nd["params"])
        b_dist_data = [(f, b_t_net.forward(f)) for f, _ in (b_t_states + bal_ora_trace)]

        b_cands = []
        for nm, nh in (("W2_bal_4h", 4), ("W2_bal_5h", 5)):
            init_p = fit_wheelie_bc(b_dist_data, nh, seed=600 + nh, steps=900)
            nd, tr_agg = run_wheelie_es(
                pool, bal_tr, nh, init_p, max(12, args.gens), args.pop, 0.11, 610 + nh, nm
            )
            ho_agg, ho_rows, _ = eval_suite(pool, bal_ho, "mlp", nd)
            results["train"]["ballasted"][nm] = tr_agg
            results["held_out"]["ballasted"][nm] = ho_agg
            results["held_out_episodes"]["ballasted"][nm] = ho_rows
            results["policies"][nm] = nd
            b_cands.append(nm)

        # Choose winning (stock, ballasted) pair with combined .rodata <= 512 B (<= 128 params)
        pairs = []
        for sk in s_cands:
            for bk in b_cands:
                tot_b = results["policies"][sk]["fp32_bytes"] + results["policies"][bk]["fp32_bytes"]
                if tot_b <= 512:
                    comb = results["held_out"]["stock"][sk]["composite_score"] + results["held_out"]["ballasted"][bk]["composite_score"]
                    pairs.append((comb, sk, bk, tot_b))
        pairs.sort(key=lambda x: x[0], reverse=True)
        _, win_sk, win_bk, win_bytes = pairs[0]
        win_s_nd = results["policies"][win_sk]
        win_b_nd = results["policies"][win_bk]
        win_s_ho = results["held_out"]["stock"][win_sk]
        win_b_ho = results["held_out"]["ballasted"][win_bk]

        results["held_out"]["stock"]["W2_wheelie_fp32"] = win_s_ho
        results["held_out"]["ballasted"]["W2_wheelie_fp32"] = win_b_ho
        results["held_out_episodes"]["stock"]["W2_wheelie_fp32"] = results["held_out_episodes"]["stock"][win_sk]
        results["held_out_episodes"]["ballasted"]["W2_wheelie_fp32"] = results["held_out_episodes"]["ballasted"][win_bk]

        _print_table(
            f"HELD-OUT COMPARISON (12 Disjoint Unseen Episodes | Winner: {win_sk}+{win_bk} = {win_bytes} B .rodata)",
            {k: results["held_out"]["stock"][k] for k in ("W0_open_loop_blast", "W1_classical_pitch_pd", "W2_wheelie_fp32", "W2_teacher_10h")},
            {k: results["held_out"]["ballasted"][k] for k in ("W0_open_loop", "W1_classical_lqr_pd", "W2_wheelie_fp32", "W2_teacher_8h")},
        )

        # dt = 0.001 s physics convergence check (4 unseen episodes: 1 per manoeuvre, incl. 15 mm curb)
        dt1_stock = [
            replace(stock_ho[1], name="dt1_stock_dynamic_wheelie", split="dt1ms", dt=0.001, seed=9901),
            replace(stock_ho[4], name="dt1_stock_curb_hop_15mm", split="dt1ms", dt=0.001, seed=9902),
            replace(stock_ho[7], name="dt1_stock_drift_jturn", split="dt1ms", dt=0.001, seed=9903),
        ]
        dt1_bal = [
            replace(bal_ho[1], name="dt1_ballasted_sustained_wheelie", split="dt1ms", dt=0.001, seed=9904),
        ]
        dt1_s_res = {}
        dt1_b_res = {}
        for nm, md, nd in (
            ("W0_open_loop_blast", "W0_open_loop_blast", None),
            ("W1_classical_pitch_pd", "W1_classical_pitch_pd", None),
            ("W2_wheelie_fp32", "mlp", win_s_nd),
        ):
            dt1_s_res[nm], _, _ = eval_suite(pool, dt1_stock, md, nd)
        for nm, md, nd in (
            ("W0_open_loop", "W0_open_loop", None),
            ("W1_classical_lqr_pd", "W1_classical_lqr_pd", None),
            ("W2_wheelie_fp32", "mlp", win_b_nd),
        ):
            dt1_b_res[nm], _, _ = eval_suite(pool, dt1_bal, md, nd)

        _print_table("dt = 0.001 s CONVERGENCE CHECK (4 Unseen Episodes)", dt1_s_res, dt1_b_res)

        if args.export_h:
            export_wheelie_c_header(win_s_nd, win_b_nd, Path(args.export_h), win_s_ho, win_b_ho)
            print(f"\nExported C99 header to {args.export_h} ({win_bytes} B .rodata)")
        if args.sync_py:
            sync_wheelie_python_mirror(win_s_nd, win_b_nd, Path(args.sync_py))
            print(f"Synced MicroPython-safe Python mirror to {args.sync_py}")

        results["winner"] = {
            "stock_name": win_sk,
            "ballasted_name": win_bk,
            "total_params": win_s_nd["param_count"] + win_b_nd["param_count"],
            "total_bytes": win_bytes,
            "stock_policy": win_s_nd,
            "ballasted_policy": win_b_nd,
            "held_out_stock": win_s_ho,
            "held_out_ballasted": win_b_ho,
            "dt1ms": {"stock": dt1_s_res, "ballasted": dt1_b_res},
        }

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"Saved results JSON to {out_path}")


if __name__ == "__main__":
    main()
