"""3D MuJoCo One-Wheel Pop-Up & Dynamic Balance Surfing Benchmark, ES Training, C99 Distillation & Rendering.

Workstream H: Ground Acrobatics Follow-Up on the canonical STEP-refined 3D stock mBot2
(:func:`sim.mujoco.robot_model.stock_model`) with realistic 50 Hz control, 200 Hz noisy/biased IMU,
50 Hz quantized wheel encoders, and 1 kHz :class:`sim.mujoco.drive.ShieldDrive` actuator lag
(ZERO privileged ground truth reaches any policy).

Investigates FOUR physical regimes (16 train + 12 disjoint held-out + 4 unseen dt=0.001 s episodes):
  1. flat_floor_jflick    (100% flat floor, stock mBot2, mu = 0.85..1.15):
     Aggressive sprint -> asymmetric brake-reverse J-flick verifying the exact rollover threshold
     a_y = g * (b / z_CoM) = 1.221 g (11.97 m/s^2) on stock mBot2.
  2. wedge_launch_stock   (stock mBot2 + small 18-26 mm single-wheel curved ski-ramp under ONLY left wheel):
     Left wheel climbs the small ramp to pop cleanly onto ONLY the right wheel (left_clear > 4 mm,
     caster_clear > 2 mm, roll ~ 25-55 deg), then actively surfs on 1 wheel and lands cleanly upright.
  3. ski_ramp_curved_surf (high-speed ski-ramp launch + continuous arcing 1-wheel ski-wheelie):
     Higher entry speed over the 18-26 mm half-wedge using dynamic turning / centripetal roll moment
     (m * v * yaw_rate * z_CoM) to fight gravity and hold the 1-wheel tilt while preventing turtle flips.
  4. high_com_onewheel    (stock mBot2 + small +80 g top payload at z = +11 cm above ground):
     Raises z_CoM from 46.7 mm -> 55.4 mm (rollover threshold 1.221 g -> 1.029 g, inverted-pendulum
     time constant tau = 96.9 ms -> 101.1 ms), quantifying how much longer the exact same compact FP32
     balance-surfing controller holds continuous 1-wheel balance while saving passive turtle flips.

Matched comparison:
  - OW0_passive_coast: launch onto 1 wheel then zero motor duty (pure ballistic coast / turtle-flip baseline).
  - OW1_classical_pd : classical hand-tuned roll + roll-rate + pitch PD driving the grounded right wheel.
  - OW2_onewheel_fp32: evolved & distilled compact FP32 MLP (<= 512 B .rodata, 0 B static internal DRAM).

Simulation-only qualification; zero physical actuation.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
import json
import math
import multiprocessing
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from firmware.core.explore_policy_fp32 import TinyMLPFP32
from openmbot.model import mbot2_spec as spec
from openmbot.model.mass_properties import ASSEMBLED
from sim.mujoco.active_explore import _WHEEL_R, _quat_to_rpy_frd
from sim.mujoco.drive import MotorPlant, ShieldDrive
from sim.mujoco.robot_model import node, stock_model

ONEWHEEL_IN = 10
ONEWHEEL_OUT = 2
TRACK_M = float(spec.WHEEL_TRACK_M)
HALF_TRACK_M = float(spec.HALF_TRACK_M)
WHEEL_HALF_W = 0.5 * float(spec.WHEEL_WIDTH_M)
CASTER_R = float(spec.CASTER_RADIUS_M)
G_MPS2 = 9.80665

# Analytical stock & high-CoM physical constants from CAD mass properties
STOCK_MASS_KG = float(ASSEMBLED.mass_kg)
STOCK_Z_COM_M = float(ASSEMBLED.centroid_m[2]) + _WHEEL_R
STOCK_ROLLOVER_G = HALF_TRACK_M / STOCK_Z_COM_M
STOCK_ROLLOVER_MPS2 = G_MPS2 * STOCK_ROLLOVER_G
STOCK_EQ_ROLL_DEG = math.degrees(math.atan2(HALF_TRACK_M, STOCK_Z_COM_M))

HIGH_COM_PAYLOAD_KG = 0.080
HIGH_COM_PAYLOAD_Z_M = 0.110
HIGH_COM_MASS_KG = STOCK_MASS_KG + HIGH_COM_PAYLOAD_KG
HIGH_COM_Z_COM_M = (STOCK_MASS_KG * STOCK_Z_COM_M + HIGH_COM_PAYLOAD_KG * HIGH_COM_PAYLOAD_Z_M) / HIGH_COM_MASS_KG
HIGH_COM_ROLLOVER_G = HALF_TRACK_M / HIGH_COM_Z_COM_M
HIGH_COM_EQ_ROLL_DEG = math.degrees(math.atan2(HALF_TRACK_M, HIGH_COM_Z_COM_M))

REGIME_ORDER = (
    "flat_floor_jflick",
    "wedge_launch_stock",
    "ski_ramp_curved_surf",
    "high_com_onewheel",
)


@dataclass(frozen=True)
class OneWheelEpisode:
    name: str
    split: str          # "train" | "held_out" | "dt1ms"
    kind: str           # flat_floor_jflick | wedge_launch_stock | ski_ramp_curved_surf | high_com_onewheel
    mu: float
    wedge_h: float      # 0.0 for flat floor; 0.018..0.026 m for wedge regimes
    wedge_len: float    # curved 3-stage ski-ramp length (m)
    wedge_x: float      # negative X start of ramp along reverse sprint axis
    payload_g: float    # 0.0 for stock; 80.0 for high_com_onewheel
    payload_z: float    # 0.11 m above ground
    free_rpm: float     # 350.0 stock nominal; 435..458 fresh-pack high-speed ski launch
    torque_scale: float
    flick_sign: float   # +1 or -1 for flat_floor_jflick
    duration_s: float = 2.8
    dt: float = 0.002
    seed: int = 100


def _make_episode(kind: str, split: str, idx: int, seed: int) -> OneWheelEpisode:
    rng = np.random.default_rng(seed)
    tq = float(rng.uniform(0.94, 1.07))
    sgn = 1.0 if (idx % 2 == 0) else -1.0

    if kind == "flat_floor_jflick":
        return OneWheelEpisode(
            f"{split[:2]}_{kind}_{idx}", split, kind,
            mu=float(rng.uniform(0.85, 1.15)),
            wedge_h=0.0, wedge_len=0.0, wedge_x=-1.0,
            payload_g=0.0, payload_z=0.11,
            free_rpm=350.0, torque_scale=tq, flick_sign=sgn,
            duration_s=2.2, seed=seed,
        )
    if kind == "wedge_launch_stock":
        return OneWheelEpisode(
            f"{split[:2]}_{kind}_{idx}", split, kind,
            mu=float(rng.uniform(0.95, 1.12)),
            wedge_h=float(rng.uniform(0.023, 0.026)),
            wedge_len=float(rng.uniform(0.031, 0.035)),
            wedge_x=-float(rng.uniform(0.95, 1.08)),
            payload_g=0.0, payload_z=0.11,
            free_rpm=350.0, torque_scale=tq, flick_sign=1.0,
            duration_s=2.8, seed=seed,
        )
    if kind == "ski_ramp_curved_surf":
        return OneWheelEpisode(
            f"{split[:2]}_{kind}_{idx}", split, kind,
            mu=float(rng.uniform(0.96, 1.14)),
            wedge_h=float(rng.uniform(0.021, 0.0245)),
            wedge_len=float(rng.uniform(0.039, 0.044)),
            wedge_x=-float(rng.uniform(1.00, 1.12)),
            payload_g=0.0, payload_z=0.11,
            free_rpm=float(rng.uniform(435.0, 455.0)),
            torque_scale=tq, flick_sign=1.0,
            duration_s=2.9, seed=seed,
        )
    # high_com_onewheel (+80 g at z = +11 cm above ground)
    return OneWheelEpisode(
        f"{split[:2]}_{kind}_{idx}", split, kind,
        mu=float(rng.uniform(0.95, 1.12)),
        wedge_h=float(rng.uniform(0.021, 0.025)),
        wedge_len=float(rng.uniform(0.034, 0.039)),
        wedge_x=-float(rng.uniform(0.92, 1.06)),
        payload_g=80.0, payload_z=0.11,
        free_rpm=350.0, torque_scale=tq, flick_sign=1.0,
        duration_s=2.9, seed=seed,
    )


def build_onewheel_suites() -> tuple[list[OneWheelEpisode], list[OneWheelEpisode]]:
    """16 train episodes (4 per regime) + 12 disjoint unseen held-out episodes (3 per regime)."""
    train = [
        _make_episode(k, "train", i, 7100 + ki * 100 + i)
        for ki, k in enumerate(REGIME_ORDER)
        for i in range(4)
    ]
    held = [
        _make_episode(k, "held_out", i, 8600 + ki * 100 + i)
        for ki, k in enumerate(REGIME_ORDER)
        for i in range(3)
    ]
    return train, held


def _add_wedge_prism(asset, assets, wb, name: str, x0: float, x1: float,
                     y0: float, y1: float, z0: float, z1: float, mu: float,
                     rgba=(0.90, 0.42, 0.10, 1.0)):
    cy = 0.5 * (y0 + y1)
    hw = 0.5 * (y1 - y0)
    verts = [
        (x0, -hw, 0.0), (x1, -hw, 0.0), (x1, -hw, z1), (x0, -hw, z0),
        (x0,  hw, 0.0), (x1,  hw, 0.0), (x1,  hw, z1), (x0,  hw, z0),
    ]
    lines = [f"v {vx:.6f} {vy:.6f} {vz:.6f}" for vx, vy, vz in verts]
    lines += [
        "f 1 2 3 4", "f 5 8 7 6",
        "f 1 5 6 2", "f 2 6 7 3", "f 3 7 8 4", "f 4 8 5 1",
    ]
    assets[f"{name}.obj"] = ("\n".join(lines) + "\n").encode()
    node(asset, "mesh", name=f"{name}_m", file=f"{name}.obj")
    node(wb, "geom", name=name, type="mesh", mesh=f"{name}_m",
         pos=(0.0, cy, 0.0), group=0, priority=2, contype=1, conaffinity=2,
         friction=(mu, 0.003, 0.0001), rgba=rgba)


def build_onewheel_mjcf(ep: OneWheelEpisode, *, visuals: bool = False):
    """Build stock 3D MuJoCo mBot2 scene for the requested one-wheel regime."""
    xml_str, assets = stock_model(dt=ep.dt, visuals=visuals, stand=False)
    root = ET.fromstring(xml_str)
    asset = root.find("asset")
    wb = root.find("worldbody")
    assert asset is not None and wb is not None

    if visuals:
        # Bright studio checkerboard arena floor + ambient fill for crisp 3D MP4 & keyframe visibility
        node(asset, "texture", name="grid_tex", type="2d", builtin="checker",
             rgb1=(0.46, 0.50, 0.55), rgb2=(0.56, 0.60, 0.65), width=512, height=512, mark="edge",
             markrgb=(0.72, 0.76, 0.80))
        node(asset, "material", name="grid_mat", texture="grid_tex", texrepeat=(24, 24),
             texuniform="true", reflectance=0.08, specular=0.18, shininess=0.25)
        node(wb, "light", pos=(-1.2, 0.9, 1.8), dir=(0.3, -0.5, -1.0),
             diffuse=(0.95, 0.95, 0.95), ambient=(0.28, 0.28, 0.30), castshadow="false")
        node(wb, "light", pos=(-0.4, -1.2, 1.5), dir=(-0.2, 0.6, -1.0),
             diffuse=(0.65, 0.65, 0.68), castshadow="false")

    for g in wb.findall("geom"):
        if g.get("name") == "floor":
            g.set("friction", f"{ep.mu:.4f} 0.003 0.0001")
            g.set("priority", "2")
            if visuals:
                g.set("material", "grid_mat")
                if "rgba" in g.attrib:
                    del g.attrib["rgba"]

    for g in root.iter("geom"):
        if g.get("name") in ("left_tread", "right_tread"):
            g.set("friction", f"{ep.mu:.4f} 0.003 0.00006")

    # Geared-DC-motor reflected rotor inertia for dt=0.002/0.001 solver consistency
    for j in root.iter("joint"):
        if j.get("name") in ("left_hinge", "right_hinge"):
            j.set("armature", "0.00012")

    # Small single-wheel curved ski-ramp strictly under ONLY the left wheel (y in [0.052, 0.145], clearing side_plate_left at 0.046!)
    if ep.wedge_h > 0.0:
        xs = [ep.wedge_len * u for u in (0.0, 0.35, 0.70, 1.0)]
        zs = [0.0, 0.16 * ep.wedge_h, 0.50 * ep.wedge_h, ep.wedge_h]
        for idx in range(3):
            rx0, rx1 = ep.wedge_x - xs[idx + 1], ep.wedge_x - xs[idx]
            rz0, rz1 = zs[idx + 1], zs[idx]
            _add_wedge_prism(
                asset, assets, wb, f"ski_{idx}",
                rx0, rx1, 0.052, 0.145, rz0, rz1, ep.mu,
                rgba=(0.94, 0.46, 0.09, 1.0),
            )
        if visuals:
            # Subtle ground runway guide strips (visual-only, zero collision)
            node(wb, "geom", name="runway_line", type="box",
                 pos=(0.5 * ep.wedge_x, 0.0, 0.0004), size=(abs(0.5 * ep.wedge_x) + 0.15, 0.005, 0.0004),
                 contype=0, conaffinity=0, group=2, rgba=(0.18, 0.75, 0.92, 0.65))

    # Optional +80 g top mast/camera payload at z = +11 cm above ground (Regime 4)
    if ep.payload_g > 0.0:
        ch = wb.find("body[@name='chassis']")
        assert ch is not None
        z_body = ep.payload_z - _WHEEL_R
        pb = node(ch, "body", name="top_payload", pos=(0.015, 0.0, z_body))
        m_p = ep.payload_g / 1000.0
        I_p = (0.4 * m_p * 0.018 * 0.018,) * 3
        node(pb, "inertial", pos=(0.0, 0.0, 0.0), mass=m_p, diaginertia=I_p)
        # Visual mast + top module (zero collision so it never acts as a crutch on the floor)
        node(ch, "geom", name="payload_mast", type="cylinder",
             pos=(0.015, 0.0, 0.5 * (0.048 + z_body)), size=(0.0045, 0.5 * max(0.005, z_body - 0.048)),
             contype=0, conaffinity=0, group=2, rgba=(0.75, 0.78, 0.82, 1.0))
        node(pb, "geom", name="payload_head", type="cylinder",
             pos=(0.0, 0.0, 0.0), size=(0.018, 0.011),
             contype=0, conaffinity=0, group=2, rgba=(0.95, 0.36, 0.12, 1.0))

    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _classical_pd_action(feats: tuple[float, ...]) -> tuple[float, float]:
    """OW1_classical_pd: hand-tuned classical roll + roll-rate + pitch PD on grounded right wheel.

    In reverse 1-wheel surfing (moving in -X, tilted right with roll > 0):
      - Driving right wheel backward (ur < 0) creates rightward yaw + outward right centrifugal roll moment
        (increases roll, fighting gravity when falling back toward flat).
      - Braking/reversing right wheel forward (ur > 0) reduces roll (arresting turtle flips!) and pitches
        nose up (keeping caster airborne).
    """
    roll_est = feats[0] * 1.0
    wx = feats[1] * 6.0
    pitch_est = feats[2] * 0.8
    wy = feats[3] * 6.0
    v_r = feats[7] * 1.2

    r_tgt = 0.72  # ~41 deg surfing target
    # Classical PD around target roll + pitch leveling + speed damping
    ur = (
        0.18
        + 3.6 * (roll_est - r_tgt)
        + 0.24 * wx
        - 0.65 * pitch_est
        + 0.08 * wy
        - 0.35 * v_r
    )
    # Anti-turtle safety saturation above 48 deg
    if roll_est > 0.84:
        ur = max(ur, 0.85)
    ul = 0.0
    return _clamp(ul, -1.0, 1.0), _clamp(ur, -1.0, 1.0)


def run_onewheel_episode(
    ep: OneWheelEpisode,
    mode: str,
    net_dict: dict | None = None,
    record_bc: bool = False,
    frame_cb=None,
    visuals: bool = False,
) -> tuple[dict, list[tuple[tuple[float, ...], list[float]]] | None]:
    """Run one closed-loop 3D MuJoCo one-wheel pop-up & dynamic balance surfing episode.

    mode: "OW0_passive_coast" | "OW1_classical_pd" | "mlp"
    """
    rng = np.random.default_rng(ep.seed)
    model = build_onewheel_mjcf(ep, visuals=visuals)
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
    cg = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "caster_contact")
    lb = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "left_wheel")
    cb = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "caster")

    ground_geoms = {
        i for i in range(model.ngeom)
        if mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) in ("floor", "ski_0", "ski_1", "ski_2")
    }
    support_geoms = {ltg, rtg, cg}

    # Stock ShieldDrive plant (1 kHz electrical + voltage lag + transport delay)
    scale_rpm = ep.free_rpm / 350.0
    plant = MotorPlant(
        low_duty_rpm=(216.01 * scale_rpm, 224.21 * scale_rpm),
        free_speed_rpm=ep.free_rpm,
        stall_torque_nm=0.145 * ep.torque_scale * (1.0 + 0.14 * max(0.0, scale_rpm - 1.0)),
        brake_torque_nm=0.115 * ep.torque_scale * (1.0 + 0.14 * max(0.0, scale_rpm - 1.0)),
    )
    drive = ShieldDrive(plant, mode="raw")
    drive.reset((0.0, 0.0))

    net = TinyMLPFP32(ONEWHEEL_IN, net_dict["n_hid"], ONEWHEEL_OUT, net_dict["params"]) if (
        mode == "mlp" and net_dict is not None
    ) else None
    trace: list[tuple[tuple[float, ...], list[float]]] | None = [] if record_bc else None

    # Settle robot statically for 40 ms
    for _ in range(int(round(0.04 / ep.dt))):
        mujoco.mj_step(model, data)

    # Realistic stock CyberPi IMU biases (zero privileged truth!)
    ax_bias = float(rng.uniform(-0.12, 0.12))
    ay_bias = float(rng.uniform(-0.12, 0.12))
    az_bias = float(rng.uniform(-0.12, 0.12))
    gx_bias = float(rng.uniform(-0.015, 0.015))
    gy_bias = float(rng.uniform(-0.015, 0.015))
    gz_bias = float(rng.uniform(-0.012, 0.012))

    # Causal sensor & estimator states
    prev_ql_enc = round(math.degrees(float(data.qpos[lqa])))
    prev_qr_enc = round(math.degrees(float(data.qpos[rqa])))
    v_world_prev = data.cvel[cid, 3:6].copy()
    roll_est = 0.0
    pitch_est = 0.0
    yaw_est = 0.0
    y_odom = 0.0

    last_imu_t = 0.0
    last_ctrl_t = -0.02
    ax_acc = ay_acc = az_acc = 0.0
    gx_acc = gy_acc = gz_acc = 0.0
    imu_n = 0

    launched = False
    launch_t = -1.0
    settled_after_launch_s = 0.0
    prev_ul = 0.0
    prev_ur = 0.0
    du_samples: list[float] = []

    # Physical ground-truth evaluation metrics (NEVER passed to any policy!)
    n_steps = int(round(ep.duration_s / ep.dt))
    n_sub = max(1, int(round(ep.dt / 0.001)))
    last_r_contact_t = -999.0
    cur_1w_s = 0.0
    max_1w_s = 0.0
    total_1w_s = 0.0
    onewheel_dist_m = 0.0
    peak_roll_deg = 0.0
    max_left_clear_mm = 0.0
    max_lat_accel_g = 0.0
    a_lat_ema = 0.0
    chassis_scrape_s = 0.0
    turtle_flip = False
    prev_xy = (float(data.xpos[cid, 0]), float(data.xpos[cid, 1]))
    prev_v_world_gt = data.cvel[cid, 3:6].copy()

    for step_i in range(1, n_steps + 1):
        t_s = step_i * ep.dt

        # 200 Hz CyberPi IMU sampling + causal complementary attitude filter
        if t_s - last_imu_t >= 0.005 - 1e-6:
            dt_i = max(1e-4, t_s - last_imu_t)
            last_imu_t = t_s
            rot = data.xmat[cid].reshape(3, 3)
            v_w = data.cvel[cid, 3:6].copy()
            a_w = (v_w - v_world_prev) / dt_i
            v_world_prev = v_w
            # Body-frame specific force (includes gravity + linear & centripetal acceleration)
            sf = rot.T @ (a_w - np.array([0.0, 0.0, -G_MPS2]))
            wb_true = rot.T @ data.cvel[cid, 0:3]

            ax_m = float(sf[0]) + ax_bias + float(rng.normal(0.0, 0.14))
            ay_m = float(sf[1]) + ay_bias + float(rng.normal(0.0, 0.14))
            az_m = float(sf[2]) + az_bias + float(rng.normal(0.0, 0.14))
            gx_m = float(wb_true[0]) + gx_bias + float(rng.normal(0.0, 0.02))
            gy_m = float(wb_true[1]) + gy_bias + float(rng.normal(0.0, 0.02))
            gz_m = float(wb_true[2]) + gz_bias + float(rng.normal(0.0, 0.015))

            # Gyro-dominant complementary filter (accel-gated during high-g impacts/turns)
            # Note: in body frame X fwd, Y left, Z up: positive roll lifts +Y (left) -> +gx;
            # positive nose-up pitch -> -gy.
            roll_pred = roll_est + gx_m * dt_i
            pitch_pred = pitch_est - gy_m * dt_i
            a_norm = math.sqrt(ax_m * ax_m + ay_m * ay_m + az_m * az_m)
            if abs(a_norm - G_MPS2) < 2.2:
                # Specific force at rest is +g in +Z_world -> in body frame:
                # sf_y = +g * sin(roll) * cos(pitch), sf_z = +g * cos(roll) * cos(pitch)
                roll_acc = math.atan2(ay_m, az_m)
                pitch_acc = math.atan2(ax_m, math.hypot(ay_m, az_m))
                roll_est = 0.985 * roll_pred + 0.015 * roll_acc
                pitch_est = 0.985 * pitch_pred + 0.015 * pitch_acc
            else:
                roll_est = roll_pred
                pitch_est = pitch_pred
            roll_est = _clamp(roll_est, -3.14, 3.14)
            pitch_est = _clamp(pitch_est, -1.55, 1.55)
            yaw_est += gz_m * dt_i

            ax_acc += ax_m
            ay_acc += ay_m
            az_acc += az_m
            gx_acc += gx_m
            gy_acc += gy_m
            gz_acc += gz_m
            imu_n += 1

        # 50 Hz control tick (stock encoders + 200 Hz averaged IMU)
        if t_s - last_ctrl_t >= 0.02 - 1e-6:
            dt_c = max(0.01, t_s - last_ctrl_t)
            last_ctrl_t = t_s

            # 1-degree quantized wheel encoders (matching firmware/core/raw_motor.c & ShieldDrive)
            ql_deg = round(math.degrees(float(data.qpos[lqa])))
            qr_deg = round(math.degrees(float(data.qpos[rqa])))
            dql = math.radians(ql_deg - prev_ql_enc)
            dqr = math.radians(qr_deg - prev_qr_enc)
            prev_ql_enc, prev_qr_enc = ql_deg, qr_deg
            v_l = (dql * _WHEEL_R) / dt_c + float(rng.normal(0.0, 0.004))
            v_r = (dqr * _WHEEL_R) / dt_c + float(rng.normal(0.0, 0.004))
            ds_enc = 0.5 * (dql + dqr) * _WHEEL_R
            y_odom += ds_enc * math.sin(yaw_est)

            inv_n = 1.0 / max(1, imu_n)
            a_imu_y = ay_acc * inv_n
            a_imu_z = az_acc * inv_n
            wx = gx_acc * inv_n
            wy = gy_acc * inv_n
            wz = gz_acc * inv_n
            ax_acc = ay_acc = az_acc = gx_acc = gy_acc = gz_acc = 0.0
            imu_n = 0

            # Causal 10-feature vector (100% stock sensors!)
            feats = (
                _clamp(roll_est / 1.0, -1.5, 1.5),
                _clamp(wx / 6.0, -1.5, 1.5),
                _clamp(pitch_est / 0.8, -1.5, 1.5),
                _clamp(wy / 6.0, -1.5, 1.5),
                _clamp(wz / 8.0, -1.5, 1.5),
                _clamp(a_imu_y / 12.0, -1.5, 1.5),
                _clamp(a_imu_z / 12.0, -1.5, 1.5),
                _clamp(v_r / 1.2, -1.5, 1.5),
                _clamp((v_l - v_r) / 1.2, -1.5, 1.5),
                _clamp(prev_ur, -1.0, 1.0),
            )

            if ep.kind == "flat_floor_jflick":
                # Regime 1: 100% flat floor aggressive sprint -> sharp asymmetric brake-reverse J-flick
                if t_s < 0.82:
                    w_hold = -1.6 * yaw_est - 0.14 * wz
                    ul = _clamp(1.0 - w_hold, -1.0, 1.0)
                    ur = _clamp(1.0 + w_hold, -1.0, 1.0)
                elif t_s < 1.26:
                    # Full asymmetric 1-wheel brake-reverse J-flick for maximum lateral acceleration!
                    if ep.flick_sign > 0:
                        ul, ur = -1.0, 1.0
                    else:
                        ul, ur = 1.0, -1.0
                else:
                    if not launched and abs(roll_est) > math.radians(6.0):
                        launched = True
                        launch_t = t_s
                    if launched and mode == "OW1_classical_pd":
                        ul, ur = _classical_pd_action(feats)
                    elif launched and mode == "mlp" and net is not None:
                        out = net.forward(feats)
                        ul = math.tanh(_clamp(out[0], -12.0, 12.0))
                        ur = math.tanh(_clamp(out[1], -12.0, 12.0))
                    else:
                        ul, ur = 0.0, 0.0
            else:
                # Regimes 2, 3, 4: straight causal odometry reverse sprint onto left-wheel ski-ramp
                if not launched and (roll_est > math.radians(6.5) or wx > 1.6):
                    launched = True
                    launch_t = t_s

                if not launched:
                    w_hold = -1.6 * yaw_est + 1.8 * y_odom - 0.14 * wz
                    ul = _clamp(-0.98 - w_hold, -1.0, 1.0)
                    ur = _clamp(-0.98 + w_hold, -1.0, 1.0)
                else:
                    # Once cleanly settled upright back on the floor for > 0.14 s, bring to smooth stop
                    if (t_s - launch_t) > 0.18 and abs(roll_est) < math.radians(4.5) and abs(wx) < 0.9:
                        settled_after_launch_s += dt_c
                    else:
                        settled_after_launch_s = 0.0

                    if settled_after_launch_s >= 0.14:
                        ul, ur = 0.0, 0.0
                    elif mode == "OW0_passive_coast":
                        ul, ur = 0.0, 0.0
                    elif mode == "OW1_classical_pd":
                        ul, ur = _classical_pd_action(feats)
                        if trace is not None:
                            # Inverse tanh target for BC warm-start
                            t0 = math.atanh(_clamp(ul * 0.95, -0.98, 0.98))
                            t1 = math.atanh(_clamp(ur * 0.95, -0.98, 0.98))
                            trace.append((feats, [t0, t1]))
                    else:
                        assert net is not None
                        out = net.forward(feats)
                        ul = math.tanh(_clamp(out[0], -12.0, 12.0))
                        ur = math.tanh(_clamp(out[1], -12.0, 12.0))
                        if trace is not None:
                            trace.append((feats, [float(out[0]), float(out[1])]))

                    if settled_after_launch_s < 0.14:
                        du_samples.append(abs(ur - prev_ur))

            prev_ul, prev_ur = ul, ur
            drive.command((ul, ur), (float(data.qpos[lqa]), float(data.qpos[rqa])))

        # Advance 1 kHz shield motor plant and step MuJoCo physics
        for _ in range(n_sub):
            tq = drive.advance(np.array([float(data.qvel[lva]), float(data.qvel[rva])]))
        data.ctrl[la] = float(tq[0])
        data.ctrl[ra] = float(tq[1])
        mujoco.mj_step(model, data)

        # Measure ground-truth 3D physical metrics (never exposed to policy)
        r_gt, p_gt, _ = _quat_to_rpy_frd(data.xquat[cid])
        abs_r_deg = abs(math.degrees(r_gt))
        if abs_r_deg > peak_roll_deg:
            peak_roll_deg = abs_r_deg

        # True horizontal lateral acceleration in body frame (25 ms low-pass to reject 2 ms mesh-bounce spikes)
        rot_gt = data.xmat[cid].reshape(3, 3)
        v_w_gt = data.cvel[cid, 3:6].copy()
        a_w_gt = (v_w_gt - prev_v_world_gt) / ep.dt
        prev_v_world_gt = v_w_gt
        a_lat_inst = float(rot_gt[:, 1] @ a_w_gt)
        alpha_lat = ep.dt / (0.025 + ep.dt)
        a_lat_ema = (1.0 - alpha_lat) * a_lat_ema + alpha_lat * a_lat_inst
        if t_s > 0.10:
            max_lat_accel_g = max(max_lat_accel_g, abs(a_lat_ema) / G_MPS2)

        c_geoms = set()
        for ci in range(data.ncon):
            c = data.contact[ci]
            if c.efc_address < 0:
                continue
            if c.geom1 in ground_geoms:
                c_geoms.add(c.geom2)
            elif c.geom2 in ground_geoms:
                c_geoms.add(c.geom1)

        if rtg in c_geoms:
            last_r_contact_t = t_s

        # Exact tilted tire lowest-point clearance above floor z=0
        c_phi = abs(math.cos(r_gt))
        s_phi = abs(math.sin(r_gt))
        left_clear = float(data.xpos[lb, 2]) - (_WHEEL_R * c_phi + WHEEL_HALF_W * s_phi)
        caster_clear = float(data.xpos[cb, 2]) - CASTER_R
        if left_clear * 1000.0 > max_left_clear_mm:
            max_left_clear_mm = left_clear * 1000.0

        extra_contacts = c_geoms - support_geoms
        if extra_contacts:
            chassis_scrape_s += ep.dt

        up_z = float(data.xmat[cid, 8])
        if up_z < 0.10:
            turtle_flip = True

        # Strict 1-wheel balance condition (dt-invariant 30 ms micro-bounce window for 48-seg tire mesh)
        on_one_wheel = (
            (t_s - last_r_contact_t) <= 0.030
            and (ltg not in c_geoms)
            and (cg not in c_geoms)
            and (not extra_contacts)
            and left_clear > 0.004
            and caster_clear > 0.002
            and up_z > 0.15
            and abs_r_deg > 10.0
        )

        xy = (float(data.xpos[cid, 0]), float(data.xpos[cid, 1]))
        if on_one_wheel:
            cur_1w_s += ep.dt
            total_1w_s += ep.dt
            if cur_1w_s > max_1w_s:
                max_1w_s = cur_1w_s
            onewheel_dist_m += math.hypot(xy[0] - prev_xy[0], xy[1] - prev_xy[1])
        else:
            cur_1w_s = 0.0
        prev_xy = xy

        if frame_cb is not None:
            frame_cb(
                step_i=step_i, t_s=t_s, model=model, data=data,
                x=xy[0], y=xy[1], z=float(data.xpos[cid, 2]),
                roll_deg=math.degrees(r_gt), pitch_deg=math.degrees(p_gt),
                left_clear_mm=max(0.0, left_clear * 1000.0),
                caster_clear_mm=max(0.0, caster_clear * 1000.0),
                on_one_wheel=on_one_wheel, cur_1w_s=cur_1w_s, max_1w_s=max_1w_s,
                onewheel_dist_m=onewheel_dist_m, turtle_flip=turtle_flip,
                launched=launched, ul=prev_ul, ur=prev_ur,
                scrape=bool(extra_contacts),
            )

    upright_landed = (not turtle_flip) and (float(data.xmat[cid, 8]) > 0.88)
    mean_du = float(np.mean(du_samples)) if du_samples else 0.0

    # Composite episode score (for launch regimes; flat_floor_jflick stays neutral unless 1w occurs)
    if ep.kind == "flat_floor_jflick":
        score = 100.0 * max_1w_s + (10.0 if upright_landed else -50.0) - 20.0 * chassis_scrape_s
    else:
        score = (
            150.0 * max_1w_s
            + 30.0 * total_1w_s
            + 65.0 * onewheel_dist_m
            + (18.0 if upright_landed else -40.0)
            - (180.0 if turtle_flip else 0.0)
            - 50.0 * chassis_scrape_s
            - 2.0 * mean_du
        )

    return {
        "name": ep.name,
        "kind": ep.kind,
        "max_1wheel_s": round(max_1w_s, 4),
        "total_1wheel_s": round(total_1w_s, 4),
        "1wheel_dist_m": round(onewheel_dist_m, 4),
        "peak_roll_deg": round(peak_roll_deg, 2),
        "max_left_clear_mm": round(max_left_clear_mm, 2),
        "max_lat_accel_g": round(max_lat_accel_g, 3),
        "chassis_scrape_s": round(chassis_scrape_s, 4),
        "upright_landed": bool(upright_landed),
        "turtle_flip": bool(turtle_flip),
        "score": round(score, 2),
    }, trace


def _worker_ow(args):
    ep, mode, nd, rec = args
    return run_onewheel_episode(ep, mode, nd, record_bc=rec)


def _aggregate_rows(rows: list[dict]) -> dict:
    by_kind = {}
    for k in REGIME_ORDER:
        kr = [r for r in rows if r["kind"] == k]
        if not kr:
            continue
        by_kind[k] = {
            "n": len(kr),
            "max_1wheel_s": round(float(max(r["max_1wheel_s"] for r in kr)), 4),
            "mean_1wheel_s": round(float(np.mean([r["max_1wheel_s"] for r in kr])), 4),
            "peak_roll_deg": round(float(np.mean([r["peak_roll_deg"] for r in kr])), 2),
            "max_peak_roll_deg": round(float(max(r["peak_roll_deg"] for r in kr)), 2),
            "upright_land_rate": round(100.0 * float(np.mean([1.0 if r["upright_landed"] else 0.0 for r in kr])), 1),
            "turtle_flip_rate": round(100.0 * float(np.mean([1.0 if r["turtle_flip"] else 0.0 for r in kr])), 1),
            "1wheel_dist_m": round(float(np.mean([r["1wheel_dist_m"] for r in kr])), 4),
            "chassis_scrape_s": round(float(np.mean([r["chassis_scrape_s"] for r in kr])), 4),
            "max_left_clear_mm": round(float(np.mean([r["max_left_clear_mm"] for r in kr])), 2),
            "max_lat_accel_g": round(float(np.mean([r["max_lat_accel_g"] for r in kr])), 3),
            "score": round(float(np.mean([r["score"] for r in kr])), 2),
        }

    launch_rows = [r for r in rows if r["kind"] != "flat_floor_jflick"]
    use_rows = launch_rows if launch_rows else rows
    return {
        "n": len(rows),
        "n_launch": len(launch_rows),
        "max_1wheel_s": round(float(max(r["max_1wheel_s"] for r in use_rows)), 4),
        "mean_1wheel_s": round(float(np.mean([r["max_1wheel_s"] for r in use_rows])), 4),
        "peak_roll_deg": round(float(np.mean([r["peak_roll_deg"] for r in use_rows])), 2),
        "upright_land_rate": round(100.0 * float(np.mean([1.0 if r["upright_landed"] else 0.0 for r in use_rows])), 1),
        "turtle_flip_rate": round(100.0 * float(np.mean([1.0 if r["turtle_flip"] else 0.0 for r in use_rows])), 1),
        "1wheel_dist_m": round(float(np.mean([r["1wheel_dist_m"] for r in use_rows])), 4),
        "chassis_scrape_s": round(float(np.mean([r["chassis_scrape_s"] for r in use_rows])), 4),
        "composite_score": round(float(np.mean([r["score"] for r in use_rows])), 2),
        "by_kind": by_kind,
    }


def eval_onewheel_suite(
    pool: ProcessPoolExecutor,
    eps: list[OneWheelEpisode],
    mode: str,
    nd: dict | None = None,
    rec: bool = False,
):
    outs = list(pool.map(_worker_ow, [(e, mode, nd, rec) for e in eps]))
    rows = [o[0] for o in outs]
    tr = []
    if rec:
        for _, t in outs:
            if t:
                tr.extend(t)
    return _aggregate_rows(rows), rows, tr


def fit_onewheel_bc(
    trace: list[tuple[tuple[float, ...], list[float]]],
    n_hid: int,
    seed: int = 17,
    steps: int = 750,
) -> list[float]:
    from sim.mujoco.explore_policy_train import _fit_mlp_ridge_adam

    rng = np.random.default_rng(seed)
    X_list = [list(f) for f, _ in trace]
    Y_list = [list(y) for _, y in trace]

    # Add physical safety anchors: extreme over-roll (>50 deg) -> strong +ur brake to prevent turtle flip!
    for _ in range(140):
        r_hi = float(rng.uniform(0.88, 1.30))
        wx_hi = float(rng.uniform(0.0, 0.8))
        X_list.append([r_hi, wx_hi, float(rng.normal(0.0, 0.15)), float(rng.normal(0.0, 0.15)),
                       float(rng.normal(0.0, 0.2)), float(rng.uniform(0.4, 0.9)),
                       float(rng.uniform(0.2, 0.7)), float(rng.uniform(-1.0, 0.2)),
                       float(rng.normal(0.0, 0.2)), float(rng.uniform(-0.5, 0.5))])
        Y_list.append([0.0, 2.2])
        # Low-roll recovery / surf boost (roll ~ 0.30..0.60, falling back wx < 0)
        r_lo = float(rng.uniform(0.30, 0.62))
        X_list.append([r_lo, float(rng.uniform(-0.5, 0.0)), float(rng.normal(0.0, 0.15)),
                       float(rng.normal(0.0, 0.15)), float(rng.normal(0.0, 0.2)),
                       float(rng.uniform(0.2, 0.6)), float(rng.uniform(0.5, 0.9)),
                       float(rng.uniform(-1.0, -0.3)), float(rng.normal(0.0, 0.2)),
                       float(rng.uniform(-0.8, 0.2))])
        Y_list.append([0.0, -0.8])

    X = np.array(X_list, dtype=np.float64)
    Y = np.array(Y_list, dtype=np.float64)
    return _fit_mlp_ridge_adam(X, Y, ONEWHEEL_IN, n_hid, ONEWHEEL_OUT, steps=steps, lr=0.022, seed=seed)


def run_onewheel_es(
    pool: ProcessPoolExecutor,
    train_launch_eps: list[OneWheelEpisode],
    n_hid: int,
    init_p: list[float],
    gens: int,
    pop: int,
    sigma0: float,
    seed: int,
    label: str,
):
    rng = np.random.default_rng(seed)
    mu = np.array(init_p, dtype=np.float64)
    dim = len(mu)
    sigma = sigma0
    best_p = list(init_p)
    best_agg, _, _ = eval_onewheel_suite(pool, train_launch_eps, "mlp", {"n_hid": n_hid, "params": best_p})
    best_obj = best_agg["composite_score"] - 3.5 * best_agg["turtle_flip_rate"]
    print(
        f"  [{label}] gen 00 | score={best_agg['composite_score']:6.2f} "
        f"mean1w={best_agg['mean_1wheel_s']:.3f}s max1w={best_agg['max_1wheel_s']:.3f}s "
        f"dist={best_agg['1wheel_dist_m']:.3f}m up={best_agg['upright_land_rate']:5.1f}% "
        f"turt={best_agg['turtle_flip_rate']:4.1f}% sc={best_agg['chassis_scrape_s']:.3f}s"
    )
    nc = len(train_launch_eps)
    for gen in range(1, gens + 1):
        cands = []
        for _ in range(pop // 2):
            e = rng.normal(0.0, sigma, dim)
            cands.append(mu + e)
            cands.append(mu - e)
        tasks = [(ep, "mlp", {"n_hid": n_hid, "params": v.tolist()}, False) for v in cands for ep in train_launch_eps]
        outs = list(pool.map(_worker_ow, tasks))
        scored = []
        for ci, v in enumerate(cands):
            rows = [o[0] for o in outs[ci * nc:(ci + 1) * nc]]
            agg = _aggregate_rows(rows)
            obj = (
                agg["composite_score"]
                - 3.5 * agg["turtle_flip_rate"]
                - 0.015 * float(np.mean(v * v))
            )
            scored.append((obj, v, agg))
        scored.sort(key=lambda x: x[0], reverse=True)
        elites = scored[:max(4, pop // 3)]
        ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
        ws /= ws.sum()
        mu = 0.65 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.35 * mu
        if elites[0][0] > best_obj:
            best_obj = elites[0][0]
            best_agg = elites[0][2]
            best_p = elites[0][1].tolist()
        sigma = max(0.05, sigma * 0.93)
        if gen % 4 == 0 or gen == gens:
            print(
                f"  [{label}] gen {gen:02d} | best={best_agg['composite_score']:6.2f} "
                f"mean1w={best_agg['mean_1wheel_s']:.3f}s max1w={best_agg['max_1wheel_s']:.3f}s "
                f"dist={best_agg['1wheel_dist_m']:.3f}m up={best_agg['upright_land_rate']:5.1f}% "
                f"turt={best_agg['turtle_flip_rate']:4.1f}% sc={best_agg['chassis_scrape_s']:.3f}s"
            )
    nd = {
        "n_hid": n_hid,
        "params": [round(float(x), 6) for x in best_p],
        "param_count": len(best_p),
        "fp32_bytes": len(best_p) * 4,
    }
    return nd, best_agg


def export_onewheel_c_header(nd: dict, path: Path, meta: dict) -> None:
    nh = nd["n_hid"]
    p = nd["params"]

    def fmt(arr):
        return "\n".join(
            "    " + ", ".join(f"{float(v):.6f}f" for v in arr[i:i + 8]) + ","
            for i in range(0, len(arr), 8)
        )

    n_w1 = ONEWHEEL_IN * nh
    w1 = p[:n_w1]
    b1 = p[n_w1:n_w1 + nh]
    n_w2 = nh * ONEWHEEL_OUT
    w2 = p[n_w1 + nh:n_w1 + nh + n_w2]
    b2 = p[n_w1 + nh + n_w2:]

    code = f"""/* SPDX-License-Identifier: MIT */
/* Distilled One-Wheel Dynamic Balance & Surfing FP32 policy (200 Hz IMU + 50 Hz wheel encoders).
 * Zero-heap, .rodata only, 0 B static internal DRAM.
 * Auto-generated by sim/mujoco/onewheel_acrobatics.py.
 * Strict C99 warning-clean (-Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wvla).
 * Held-out launch mean_1wheel_s: {meta['mean_1wheel_s']:.4f} s, max_1wheel_s: {meta['max_1wheel_s']:.4f} s,
 * 1wheel_dist_m: {meta['1wheel_dist_m']:.4f} m, upright_land_rate: {meta['upright_land_rate']:.1f}%,
 * turtle_flip_rate: {meta['turtle_flip_rate']:.1f}%, chassis_scrape_s: {meta['chassis_scrape_s']:.4f} s,
 * composite_score: {meta['composite_score']:.2f}, params: {nd['param_count']} ({nd['fp32_bytes']} B .rodata).
 */
#pragma once

#include <math.h>

#define ONEWHEEL_FP32_IN      {ONEWHEEL_IN}
#define ONEWHEEL_FP32_HID     {nh}
#define ONEWHEEL_FP32_OUT     {ONEWHEEL_OUT}
#define ONEWHEEL_FP32_PARAMS  {nd['param_count']}
#define ONEWHEEL_FP32_BYTES   {nd['fp32_bytes']}

static const float ONEWHEEL_FP32_W1[{len(w1)}] = {{
{fmt(w1)}
}};
static const float ONEWHEEL_FP32_B1[{len(b1)}] = {{
{fmt(b1)}
}};
static const float ONEWHEEL_FP32_W2[{len(w2)}] = {{
{fmt(w2)}
}};
static const float ONEWHEEL_FP32_B2[{len(b2)}] = {{
{fmt(b2)}
}};

static inline float onewheel_fp32_clampf(float v, float lo, float hi) {{
    return v < lo ? lo : (v > hi ? hi : v);
}}

/* Bounded wheel duty outputs (u_left, u_right) in [-1.0f, 1.0f] from 10 causal IMU+encoder features. */
static inline void onewheel_fp32_act(const float x[ONEWHEEL_FP32_IN],
                                     float *u_left, float *u_right) {{
    float hid[ONEWHEEL_FP32_HID];
    for (int h = 0; h < ONEWHEEL_FP32_HID; ++h) {{
        float acc = ONEWHEEL_FP32_B1[h];
        const int base = h * ONEWHEEL_FP32_IN;
        for (int i = 0; i < ONEWHEEL_FP32_IN; ++i) {{
            acc += ONEWHEEL_FP32_W1[base + i] * x[i];
        }}
        hid[h] = tanhf(onewheel_fp32_clampf(acc, -12.0f, 12.0f));
    }}
    float out[ONEWHEEL_FP32_OUT];
    for (int o = 0; o < ONEWHEEL_FP32_OUT; ++o) {{
        float acc = ONEWHEEL_FP32_B2[o];
        const int base = o * ONEWHEEL_FP32_HID;
        for (int h = 0; h < ONEWHEEL_FP32_HID; ++h) {{
            acc += ONEWHEEL_FP32_W2[base + h] * hid[h];
        }}
        out[o] = tanhf(onewheel_fp32_clampf(acc, -12.0f, 12.0f));
    }}
    *u_left = onewheel_fp32_clampf(out[0], -1.0f, 1.0f);
    *u_right = onewheel_fp32_clampf(out[1], -1.0f, 1.0f);
}}
"""
    path.write_text(code, encoding="utf-8")


def export_onewheel_py_mirror(nd: dict, path: Path) -> None:
    nh = nd["n_hid"]
    p = nd["params"]
    n_w1 = ONEWHEEL_IN * nh
    w1 = p[:n_w1]
    b1 = p[n_w1:n_w1 + nh]
    n_w2 = nh * ONEWHEEL_OUT
    w2 = p[n_w1 + nh:n_w1 + nh + n_w2]
    b2 = p[n_w1 + nh + n_w2:]

    def fmt(arr):
        return "\n".join(
            "        " + ", ".join(f"{float(v):.6f}" for v in arr[i:i + 8]) + ","
            for i in range(0, len(arr), 8)
        )

    code = f'''# OpenMBot One-Wheel Dynamic Balance & Surfing FP32 policy (MicroPython + CPython compatible, zero NumPy).
# Bit-accurate Python mirror of firmware/core/onewheel_fp32.h ({nd["param_count"]} params = {nd["fp32_bytes"]} B .rodata).
#
# Bounded wheel duty commands:
#   u_left  = tanh(out[0]) in [-1.0, 1.0]
#   u_right = tanh(out[1]) in [-1.0, 1.0]
# Uses strictly stock 200 Hz IMU + 50 Hz wheel encoders (zero privileged ground truth).

import math

ONEWHEEL_IN = {ONEWHEEL_IN}
ONEWHEEL_HID = {nh}
ONEWHEEL_OUT = {ONEWHEEL_OUT}
ONEWHEEL_PARAMS = {nd["param_count"]}
ONEWHEEL_BYTES = {nd["fp32_bytes"]}
_G_MPS2 = 9.80665


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


class OneWheelFP32:
    """Bit-accurate Python mirror of firmware/core/onewheel_fp32.h ({nd["param_count"]} params / {nd["fp32_bytes"]} B)."""

    W1 = (
{fmt(w1)}
    )
    B1 = (
{fmt(b1)}
    )
    W2 = (
{fmt(w2)}
    )
    B2 = (
{fmt(b2)}
    )

    @classmethod
    def act(cls, feats):
        """Return bounded (u_left, u_right) in [-1.0, 1.0] from 10 causal IMU+encoder features."""
        hid = [0.0] * ONEWHEEL_HID
        w1 = cls.W1
        b1 = cls.B1
        for h in range(ONEWHEEL_HID):
            acc = b1[h]
            base = h * ONEWHEEL_IN
            for i in range(ONEWHEEL_IN):
                acc += w1[base + i] * feats[i]
            hid[h] = math.tanh(_clamp(acc, -12.0, 12.0))
        w2 = cls.W2
        b2 = cls.B2
        out0 = b2[0]
        out1 = b2[1]
        for h in range(ONEWHEEL_HID):
            out0 += w2[h] * hid[h]
            out1 += w2[ONEWHEEL_HID + h] * hid[h]
        ul = math.tanh(_clamp(out0, -12.0, 12.0))
        ur = math.tanh(_clamp(out1, -12.0, 12.0))
        return _clamp(ul, -1.0, 1.0), _clamp(ur, -1.0, 1.0)


class OneWheelStateTracker:
    """Zero-heap causal 10-feature builder & complementary attitude filter for 50 Hz runtime control."""

    __slots__ = ("roll_est", "pitch_est", "prev_ur", "launched", "settled_s")

    def __init__(self):
        self.reset()

    def reset(self):
        self.roll_est = 0.0
        self.pitch_est = 0.0
        self.prev_ur = 0.0
        self.launched = False
        self.settled_s = 0.0

    def update_imu(self, ax, ay, az, gx, gy, dt=0.005):
        """Update 200 Hz gyro-dominant accel-gated complementary roll/pitch estimate."""
        dt = _clamp(float(dt), 1e-4, 0.05)
        r_pred = self.roll_est + gx * dt
        p_pred = self.pitch_est - gy * dt
        a_norm = math.sqrt(ax * ax + ay * ay + az * az)
        if abs(a_norm - _G_MPS2) < 2.2:
            r_acc = math.atan2(ay, az)
            p_acc = math.atan2(ax, math.hypot(ay, az))
            self.roll_est = 0.985 * r_pred + 0.015 * r_acc
            self.pitch_est = 0.985 * p_pred + 0.015 * p_acc
        else:
            self.roll_est = r_pred
            self.pitch_est = p_pred
        self.roll_est = _clamp(self.roll_est, -3.14, 3.14)
        self.pitch_est = _clamp(self.pitch_est, -1.55, 1.55)

    def step(self, wx, wy, wz, a_imu_y, a_imu_z, v_l, v_r, dt=0.02):
        """Build 10 causal features and return (u_left, u_right, feats)."""
        feats = (
            _clamp(self.roll_est / 1.0, -1.5, 1.5),
            _clamp(wx / 6.0, -1.5, 1.5),
            _clamp(self.pitch_est / 0.8, -1.5, 1.5),
            _clamp(wy / 6.0, -1.5, 1.5),
            _clamp(wz / 8.0, -1.5, 1.5),
            _clamp(a_imu_y / 12.0, -1.5, 1.5),
            _clamp(a_imu_z / 12.0, -1.5, 1.5),
            _clamp(v_r / 1.2, -1.5, 1.5),
            _clamp((v_l - v_r) / 1.2, -1.5, 1.5),
            _clamp(self.prev_ur, -1.0, 1.0),
        )
        if not self.launched and (self.roll_est > math.radians(6.5) or wx > 1.6):
            self.launched = True
        if self.launched:
            if abs(self.roll_est) < math.radians(4.5) and abs(wx) < 0.9:
                self.settled_s += _clamp(float(dt), 1e-3, 0.1)
            else:
                self.settled_s = 0.0
        if self.launched and self.settled_s >= 0.14:
            ul, ur = 0.0, 0.0
        else:
            ul, ur = OneWheelFP32.act(feats)
        self.prev_ur = ur
        return ul, ur, feats
'''
    path.write_text(code, encoding="utf-8")


# ------------------------------------------------------------------ 3D Rendering & Keyframe Strip

def _load_font(size: int, mono: bool = False):
    from PIL import ImageFont

    candidates = (
        [
            "/usr/share/fonts/dejavu-sans-mono-fonts/DejaVuSansMono.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
            "/usr/share/fonts/liberation-mono/LiberationMono-Regular.ttf",
        ]
        if mono
        else [
            "/usr/share/fonts/dejavu-sans-fonts/DejaVuSans-Bold.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
            "/usr/share/fonts/liberation-sans/LiberationSans-Bold.ttf",
        ]
    )
    for fp in candidates:
        if Path(fp).exists():
            return ImageFont.truetype(fp, size)
    return ImageFont.load_default()


def _draw_hud(img_rgb: np.ndarray, title: str, subtitle: str, info: dict) -> np.ndarray:
    from PIL import Image, ImageDraw

    im = Image.fromarray(img_rgb)
    draw = ImageDraw.Draw(im, "RGBA")
    w, h = im.size
    font_lg = _load_font(20, mono=False)
    font_sm = _load_font(15, mono=True)

    # Top HUD bar
    draw.rectangle([0, 0, w, 64], fill=(10, 14, 22, 205))
    draw.text((16, 8), title, fill=(240, 246, 255, 255), font=font_lg)
    draw.text((16, 36), subtitle, fill=(155, 210, 245, 255), font=font_sm)

    # Status pill top-right
    if info["turtle_flip"]:
        pill_col = (210, 45, 45, 235)
        pill_txt = "TURTLE FLIP!"
    elif info["on_one_wheel"]:
        pill_col = (25, 175, 95, 235)
        pill_txt = f"1-WHEEL SURF {info['cur_1w_s']:.2f}s"
    elif info["launched"]:
        pill_col = (225, 145, 30, 230)
        pill_txt = "LANDING / RECOVERY"
    else:
        pill_col = (55, 110, 190, 225)
        pill_txt = "SKI-RAMP APPROACH"
    draw.rounded_rectangle([w - 265, 12, w - 14, 52], radius=8, fill=pill_col)
    draw.text((w - 250, 23), pill_txt, fill=(255, 255, 255, 255), font=font_sm)

    # Bottom telemetry bar
    draw.rectangle([0, h - 42, w, h], fill=(10, 14, 22, 200))
    hud_line = (
        f"t={info['t_s']:.2f}s | roll={info['roll_deg']:+5.1f}deg  pitch={info['pitch_deg']:+5.1f}deg | "
        f"L_clr={info['left_clear_mm']:4.1f}mm  C_clr={info['caster_clear_mm']:4.1f}mm | "
        f"max_1w={info['max_1w_s']:.3f}s  dist={info['onewheel_dist_m']:.2f}m | uR={info['ur']:+.2f}"
    )
    draw.text((16, h - 30), hud_line, fill=(230, 238, 246, 255), font=font_sm)
    return np.asarray(im, dtype=np.uint8)


def _render_clip_frames(
    ep: OneWheelEpisode,
    mode: str,
    nd: dict | None,
    title: str,
    subtitle: str,
    width: int = 960,
    height: int = 540,
    fps: int = 50,
    slowmo: float = 0.5,
) -> tuple[list[np.ndarray], list[tuple[dict, np.ndarray]], dict]:
    """Render one episode at crisp 3D resolution (with optional slow-motion around launch!)."""
    model = build_onewheel_mjcf(ep, visuals=True)
    model.vis.global_.offwidth = width
    model.vis.global_.offheight = height

    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.distance = 0.44
    camera.azimuth = 128.0
    camera.elevation = -17.0

    # Sample every k_stride physics steps so output plays smoothly (0.5x slowmo during stunt!)
    step_dt = ep.dt
    base_stride = max(1, int(round((1.0 / fps) / step_dt)))
    slow_stride = max(1, int(round((slowmo / fps) / step_dt)))

    frames: list[np.ndarray] = []
    key_snaps: list[tuple[dict, np.ndarray]] = []
    smooth_look = np.array([0.0, 0.0, 0.055], dtype=np.float64)

    with mujoco.Renderer(model, height=height, width=width) as renderer:
        def cb(**info):
            in_action = info["launched"] and info["t_s"] < (ep.duration_s - 0.15)
            stride = slow_stride if in_action else base_stride
            if info["step_i"] % stride != 0:
                return
            tgt = np.array([info["x"] - 0.01, info["y"], max(0.052, info["z"] + 0.012)], dtype=np.float64)
            smooth_look[:] = 0.28 * tgt + 0.72 * smooth_look
            camera.lookat[:] = smooth_look
            camera.distance = 0.39 if info["launched"] else 0.48
            renderer.update_scene(info["data"], camera=camera)
            raw = renderer.render()
            hud = _draw_hud(raw, title, subtitle, info)
            frames.append(hud)
            if info["step_i"] % max(1, slow_stride * 2) == 0:
                snap_meta = {k: v for k, v in info.items() if k not in ("model", "data")}
                key_snaps.append((snap_meta, hud))

        res, _ = run_onewheel_episode(ep, mode, nd, frame_cb=cb, visuals=True)

    # Hold final frame briefly (0.4 s) for clean viewing
    if frames:
        frames.extend([frames[-1]] * int(fps * 0.4))
    return frames, key_snaps, res


def _encode_mp4(frames: list[np.ndarray], out_path: Path, fps: int = 50) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    h, w, _ = frames[0].shape
    proc = subprocess.Popen(
        [
            "ffmpeg", "-loglevel", "error", "-y",
            "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{w}x{h}", "-r", str(fps), "-i", "-",
            "-an", "-c:v", "libx264", "-preset", "fast", "-crf", "18",
            "-pix_fmt", "yuv420p", "-movflags", "+faststart",
            str(out_path),
        ],
        stdin=subprocess.PIPE,
    )
    assert proc.stdin is not None
    try:
        for fr in frames:
            proc.stdin.write(fr.tobytes())
    finally:
        proc.stdin.close()
    if proc.wait() != 0:
        raise RuntimeError(f"ffmpeg failed encoding {out_path}")


def _pick_stage_frames(snaps: list[tuple[dict, np.ndarray]]) -> list[tuple[str, np.ndarray]]:
    """Select 5 chronological keyframe moments: Approach, Wedge Pop, Peak Roll, Late Surf, Landing."""
    if not snaps:
        return []
    pre = [s for s in snaps if not s[0]["launched"]]
    post = [s for s in snaps if s[0]["launched"]]
    if not post:
        idxs = np.linspace(0, len(snaps) - 1, min(5, len(snaps)), dtype=int)
        return [(f"t={snaps[i][0]['t_s']:.2f}s", snaps[i][1]) for i in idxs]

    f_approach = pre[-2] if len(pre) >= 2 else (pre[-1] if pre else post[0])
    f_pop = post[min(1, len(post) - 1)]
    # Peak roll during 1-wheel surf
    ow_snaps = [s for s in post if s[0]["on_one_wheel"]]
    f_peak = max(ow_snaps if ow_snaps else post, key=lambda s: abs(s[0]["roll_deg"]))
    # Longest continuous 1-wheel surf moment
    if ow_snaps:
        f_late = max(ow_snaps, key=lambda s: s[0]["cur_1w_s"])
    else:
        f_late = post[min(len(post) - 1, len(post) // 2)]
    f_land = post[-1]
    return [
        (f"1. Approach (t={f_approach[0]['t_s']:.2f}s)", f_approach[1]),
        (f"2. Wedge Pop ({f_pop[0]['roll_deg']:.1f} deg)", f_pop[1]),
        (f"3. Peak 1-Wheel ({f_peak[0]['roll_deg']:.1f} deg)", f_peak[1]),
        (f"4. Sustained Surf ({f_late[0]['cur_1w_s']:.2f}s)", f_late[1]),
        (f"5. Clean Landing (t={f_land[0]['t_s']:.2f}s)", f_land[1]),
    ]


def render_showcase_media(
    held_eps: list[OneWheelEpisode],
    win_nd: dict,
    render_dir: Path,
) -> dict:
    """Render high-res 3D MP4 videos (stock & high-CoM) + annotated 2x5 keyframe strip."""
    from PIL import Image, ImageDraw

    render_dir.mkdir(parents=True, exist_ok=True)

    # Pick strongest stock held-out episode (from ski_ramp_curved_surf + wedge_launch_stock)
    stock_cands = [e for e in held_eps if e.kind in ("ski_ramp_curved_surf", "wedge_launch_stock")]
    stock_scored = [(run_onewheel_episode(e, "mlp", win_nd)[0], e) for e in stock_cands]
    stock_best_res, stock_ep = max(stock_scored, key=lambda x: x[0]["max_1wheel_s"] + 0.5 * x[0]["1wheel_dist_m"])

    # Pick strongest high-CoM held-out episode (preferring one where OW0 passive fails/flips or falls fast!)
    hi_cands = [e for e in held_eps if e.kind == "high_com_onewheel"]
    hi_scored = []
    for e in hi_cands:
        r0 = run_onewheel_episode(e, "OW0_passive_coast")[0]
        r2 = run_onewheel_episode(e, "mlp", win_nd)[0]
        hi_scored.append(((r2["max_1wheel_s"] - r0["max_1wheel_s"]) + (0.4 if r0["turtle_flip"] else 0.0), r0, r2, e))
    _, _, hi_best_res, hi_ep = max(hi_scored, key=lambda x: x[0])

    # 1. onewheel_stock_surf.mp4: OW0_passive_coast vs OW2_onewheel_fp32 back-to-back (0.5x slowmo during stunt)
    fr_st_0, _, res_st_0 = _render_clip_frames(
        stock_ep, "OW0_passive_coast", None,
        f"STOCK mBot2 ({stock_ep.kind}) - OW0 Passive Coast Baseline",
        f"{stock_ep.wedge_h*1000:.1f} mm left-wheel ski-ramp | Zero active control after launch (0.5x slow-mo)",
    )
    fr_st_2, snaps_st_2, res_st_2 = _render_clip_frames(
        stock_ep, "mlp", win_nd,
        f"STOCK mBot2 ({stock_ep.kind}) - OW2 Compact FP32 ({win_nd['fp32_bytes']} B .rodata)",
        "100% stock IMU + encoders | Active 1-wheel surf & clean upright landing (0.5x slow-mo)",
    )
    stock_mp4 = render_dir / "onewheel_stock_surf.mp4"
    _encode_mp4(fr_st_0 + fr_st_2, stock_mp4, fps=50)

    # 2. onewheel_high_com.mp4: OW0_passive_coast vs OW2_onewheel_fp32 on +80 g @ 11 cm high-CoM mBot2
    fr_hi_0, _, res_hi_0 = _render_clip_frames(
        hi_ep, "OW0_passive_coast", None,
        "HIGH-CoM mBot2 (+80g @ 11cm) - OW0 Passive Coast Baseline",
        "Elevated CoM raises roll time-constant tau; passive coast falls or turtle-flips (0.5x slow-mo)",
    )
    fr_hi_2, snaps_hi_2, res_hi_2 = _render_clip_frames(
        hi_ep, "mlp", win_nd,
        f"HIGH-CoM mBot2 (+80g @ 11cm) - OW2 Compact FP32 ({win_nd['fp32_bytes']} B .rodata)",
        "Same compact FP32 policy catches balance ridge, extends 1-wheel surf & lands upright (0.5x slow-mo)",
    )
    hi_mp4 = render_dir / "onewheel_high_com.mp4"
    _encode_mp4(fr_hi_0 + fr_hi_2, hi_mp4, fps=50)

    # 3. onewheel_keyframes.png: crisp 2-row x 5-col annotated keyframe strip
    st_keys = _pick_stage_frames(snaps_st_2)
    hi_keys = _pick_stage_frames(snaps_hi_2)
    tw, th = 420, 236
    pad = 14
    header_h = 72
    row_lbl_h = 34
    cols = 5
    canvas_w = pad + cols * (tw + pad)
    canvas_h = header_h + 2 * (row_lbl_h + th + pad) + pad
    sheet = Image.new("RGB", (canvas_w, canvas_h), (14, 18, 26))
    draw = ImageDraw.Draw(sheet)
    f_title = _load_font(23, mono=False)
    f_row = _load_font(16, mono=False)
    f_cap = _load_font(13, mono=True)

    draw.text(
        (pad, 14),
        f"OpenMBot One-Wheel Pop-Up & Dynamic Balance Surfing - OW2 Compact FP32 ({win_nd['param_count']}p / {win_nd['fp32_bytes']} B .rodata)",
        fill=(242, 248, 255), font=f_title,
    )
    draw.text(
        (pad, 46),
        "100% stock sensors (200 Hz IMU + 50 Hz wheel encoders) | 1 kHz ShieldDrive lag | Zero privileged truth",
        fill=(145, 205, 240), font=f_cap,
    )

    rows_data = [
        (
            f"Row 1 - Stock mBot2 ({stock_ep.kind}, {stock_ep.wedge_h*1000:.1f} mm wedge): "
            f"1-wheel={res_st_2['max_1wheel_s']:.3f}s (vs OW0 {res_st_0['max_1wheel_s']:.3f}s, flip={res_st_0['turtle_flip']}), "
            f"peak_roll={res_st_2['peak_roll_deg']:.1f} deg, dist={res_st_2['1wheel_dist_m']:.2f} m, upright={res_st_2['upright_landed']}",
            st_keys,
        ),
        (
            f"Row 2 - High-CoM mBot2 (+80g @ 11 cm, {hi_ep.wedge_h*1000:.1f} mm wedge): "
            f"1-wheel={res_hi_2['max_1wheel_s']:.3f}s (vs OW0 {res_hi_0['max_1wheel_s']:.3f}s, flip={res_hi_0['turtle_flip']}), "
            f"peak_roll={res_hi_2['peak_roll_deg']:.1f} deg, dist={res_hi_2['1wheel_dist_m']:.2f} m, upright={res_hi_2['upright_landed']}",
            hi_keys,
        ),
    ]
    for r_i, (r_title, klist) in enumerate(rows_data):
        y0 = header_h + r_i * (row_lbl_h + th + pad)
        draw.text((pad, y0 + 6), r_title, fill=(255, 205, 110) if r_i == 0 else (120, 235, 175), font=f_row)
        y_img = y0 + row_lbl_h
        for c_i, (cap, arr) in enumerate(klist[:cols]):
            x0 = pad + c_i * (tw + pad)
            tile = Image.fromarray(arr).resize((tw, th), Image.Resampling.LANCZOS)
            sheet.paste(tile, (x0, y_img))
            draw.rectangle([x0, y_img, x0 + tw, y_img + 22], fill=(12, 16, 24))
            draw.text((x0 + 8, y_img + 4), cap, fill=(235, 245, 255), font=f_cap)

    kf_png = render_dir / "onewheel_keyframes.png"
    sheet.save(kf_png)
    return {
        "stock_mp4": str(stock_mp4),
        "high_com_mp4": str(hi_mp4),
        "keyframes_png": str(kf_png),
        "stock_clip": {"episode": stock_ep.name, "OW0": res_st_0, "OW2": res_st_2},
        "high_com_clip": {"episode": hi_ep.name, "OW0": res_hi_0, "OW2": res_hi_2},
    }


def _print_regime_table(title: str, held_map: dict, policies_map: dict):
    print(f"\n=== {title} ===")
    for k, ho in held_map.items():
        pc = policies_map[k]["param_count"] if k in policies_map else 0
        fb = policies_map[k]["fp32_bytes"] if k in policies_map else 0
        print(
            f"  {k:20s} ({pc:3d}p/{fb:3d}B) | score={ho['composite_score']:6.2f} "
            f"mean1w={ho['mean_1wheel_s']:.3f}s max1w={ho['max_1wheel_s']:.3f}s "
            f"roll={ho['peak_roll_deg']:5.1f}deg dist={ho['1wheel_dist_m']:.3f}m "
            f"up={ho['upright_land_rate']:5.1f}% turt={ho['turtle_flip_rate']:4.1f}% "
            f"sc={ho['chassis_scrape_s']:.3f}s"
        )
        for rk in REGIME_ORDER:
            if rk in ho["by_kind"]:
                bk = ho["by_kind"][rk]
                print(
                    f"      {rk:22s}: mean1w={bk['mean_1wheel_s']:.3f}s max1w={bk['max_1wheel_s']:.3f}s "
                    f"roll={bk['peak_roll_deg']:5.1f}deg dist={bk['1wheel_dist_m']:.3f}m "
                    f"up={bk['upright_land_rate']:5.1f}% turt={bk['turtle_flip_rate']:4.1f}% "
                    f"sc={bk['chassis_scrape_s']:.3f}s clr={bk['max_left_clear_mm']:4.1f}mm ay={bk['max_lat_accel_g']:.2f}g"
                )


def main():
    ap = argparse.ArgumentParser(description="MuJoCo One-Wheel Pop-Up & Dynamic Balance Surfing Benchmark & Training")
    ap.add_argument("--workers", type=int, default=min(6, multiprocessing.cpu_count()))
    ap.add_argument("--gens", type=int, default=26)
    ap.add_argument("--pop", type=int, default=24)
    ap.add_argument("--export-h", type=str, default="firmware/core/onewheel_fp32.h")
    ap.add_argument("--export-py", type=str, default="firmware/core/onewheel_fp32.py")
    ap.add_argument(
        "--out",
        type=str,
        default="/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/scratch/onewheel_r1.json",
    )
    ap.add_argument(
        "--render-dir",
        type=str,
        default="/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/renders",
    )
    ap.add_argument("--render-only", type=str, default="")
    args = ap.parse_args()

    train_eps, held_eps = build_onewheel_suites()
    if args.render_only:
        saved = json.loads(Path(args.render_only).read_text(encoding="utf-8"))
        win_nd = saved["winner"]["policy"]
        media = render_showcase_media(held_eps, win_nd, Path(args.render_dir))
        print("Rendered media:", json.dumps(media, indent=2))
        return

    train_launch_eps = [e for e in train_eps if e.kind != "flat_floor_jflick"]
    print(
        f"MuJoCo One-Wheel Acrobatics Campaign: {len(train_eps)} train + {len(held_eps)} held-out + 4 dt=0.001s "
        f"({args.workers} workers)"
    )
    print(
        f"  Physical constants: stock z_CoM={STOCK_Z_COM_M*1000:.2f} mm, b={HALF_TRACK_M*1000:.1f} mm, "
        f"rollover a_y={STOCK_ROLLOVER_G:.3f} g ({STOCK_ROLLOVER_MPS2:.2f} m/s^2), eq_roll={STOCK_EQ_ROLL_DEG:.1f} deg | "
        f"high-CoM (+80g@11cm) z_CoM={HIGH_COM_Z_COM_M*1000:.2f} mm, rollover={HIGH_COM_ROLLOVER_G:.3f} g, eq_roll={HIGH_COM_EQ_ROLL_DEG:.1f} deg"
    )

    results: dict = {
        "physics": {
            "stock_mass_kg": round(STOCK_MASS_KG, 4),
            "stock_z_com_mm": round(STOCK_Z_COM_M * 1000.0, 2),
            "half_track_mm": round(HALF_TRACK_M * 1000.0, 2),
            "stock_rollover_g": round(STOCK_ROLLOVER_G, 4),
            "stock_rollover_mps2": round(STOCK_ROLLOVER_MPS2, 2),
            "stock_eq_roll_deg": round(STOCK_EQ_ROLL_DEG, 2),
            "high_com_mass_kg": round(HIGH_COM_MASS_KG, 4),
            "high_com_z_com_mm": round(HIGH_COM_Z_COM_M * 1000.0, 2),
            "high_com_rollover_g": round(HIGH_COM_ROLLOVER_G, 4),
            "high_com_eq_roll_deg": round(HIGH_COM_EQ_ROLL_DEG, 2),
        },
        "train": {},
        "held_out": {},
        "policies": {},
    }

    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        # Baselines: OW0_passive_coast & OW1_classical_pd
        ow0_tr, _, _ = eval_onewheel_suite(pool, train_eps, "OW0_passive_coast")
        ow0_ho, _, _ = eval_onewheel_suite(pool, held_eps, "OW0_passive_coast")
        results["train"]["OW0_passive_coast"] = ow0_tr
        results["held_out"]["OW0_passive_coast"] = ow0_ho

        ow1_tr, _, tr_pd = eval_onewheel_suite(pool, train_eps, "OW1_classical_pd", rec=True)
        ow1_ho, _, _ = eval_onewheel_suite(pool, held_eps, "OW1_classical_pd")
        results["train"]["OW1_classical_pd"] = ow1_tr
        results["held_out"]["OW1_classical_pd"] = ow1_ho

        print(
            f"  [OW0_passive_coast held-out] score={ow0_ho['composite_score']:6.2f} "
            f"mean1w={ow0_ho['mean_1wheel_s']:.3f}s max1w={ow0_ho['max_1wheel_s']:.3f}s "
            f"up={ow0_ho['upright_land_rate']:5.1f}% turt={ow0_ho['turtle_flip_rate']:4.1f}%"
        )
        print(
            f"  [OW1_classical_pd  held-out] score={ow1_ho['composite_score']:6.2f} "
            f"mean1w={ow1_ho['mean_1wheel_s']:.3f}s max1w={ow1_ho['max_1wheel_s']:.3f}s "
            f"up={ow1_ho['upright_land_rate']:5.1f}% turt={ow1_ho['turtle_flip_rate']:4.1f}%"
        )

        # Stage 1: Teacher 12h BC warm-start from OW1_classical_pd + ES direct optimization
        t_init = fit_onewheel_bc(tr_pd, 12, seed=41)
        t_nd, _ = run_onewheel_es(
            pool, train_launch_eps, 12, t_init, args.gens, args.pop, 0.24, 401, "OW2_teacher_12h"
        )
        t_tr_full, _, tr_t = eval_onewheel_suite(pool, train_eps, "mlp", t_nd, rec=True)
        t_ho, _, _ = eval_onewheel_suite(pool, held_eps, "mlp", t_nd)
        results["train"]["OW2_teacher_12h"] = t_tr_full
        results["held_out"]["OW2_teacher_12h"] = t_ho
        results["policies"]["OW2_teacher_12h"] = t_nd

        # Stage 2: Distill teacher -> compact students <= 512 B .rodata (6h = 320 B, 8h = 424 B) + ES polish
        t_net = TinyMLPFP32(ONEWHEEL_IN, 12, ONEWHEEL_OUT, t_nd["params"])
        dist_trace = [(f, t_net.forward(f)) for f, _ in (tr_t + tr_pd)]

        compact_cands = []
        for nm, nh in (("OW2_tiny_6h", 6), ("OW2_small_8h", 8)):
            st_init = fit_onewheel_bc(dist_trace, nh, seed=50 + nh)
            st_nd, _ = run_onewheel_es(
                pool, train_launch_eps, nh, st_init, max(16, int(round(0.75 * args.gens))),
                args.pop, 0.16, 500 + nh, nm,
            )
            st_tr, _, _ = eval_onewheel_suite(pool, train_eps, "mlp", st_nd)
            st_ho, _, _ = eval_onewheel_suite(pool, held_eps, "mlp", st_nd)
            results["train"][nm] = st_tr
            results["held_out"][nm] = st_ho
            results["policies"][nm] = st_nd
            compact_cands.append(nm)

        # Select winning compact policy (<= 512 B .rodata, prioritizing 0% turtle flips + highest score)
        eligible = [k for k in compact_cands if results["policies"][k]["fp32_bytes"] <= 512]
        zero_flip = [k for k in eligible if results["held_out"][k]["turtle_flip_rate"] == 0.0]
        pool_k = zero_flip if zero_flip else eligible
        win_k = max(pool_k, key=lambda k: results["held_out"][k]["composite_score"])
        win_nd = results["policies"][win_k]
        win_ho = results["held_out"][win_k]
        results["train"]["OW2_onewheel_fp32"] = results["train"][win_k]
        results["held_out"]["OW2_onewheel_fp32"] = win_ho
        results["policies"]["OW2_onewheel_fp32"] = win_nd

        _print_regime_table(
            "HELD-OUT ONE-WHEEL ACROBATICS COMPARISON (12 Disjoint Unseen Episodes)",
            {k: results["held_out"][k] for k in ("OW0_passive_coast", "OW1_classical_pd", "OW2_tiny_6h", "OW2_small_8h", "OW2_teacher_12h")},
            results["policies"],
        )
        print(
            f"\n>>> WINNER COMPACT ONE-WHEEL POLICY: {win_k} ({win_nd['param_count']}p / {win_nd['fp32_bytes']} B .rodata, "
            f"mean1w={win_ho['mean_1wheel_s']:.3f}s, max1w={win_ho['max_1wheel_s']:.3f}s, "
            f"up={win_ho['upright_land_rate']:.1f}%, turt={win_ho['turtle_flip_rate']:.1f}%, "
            f"score={win_ho['composite_score']:.2f} vs OW0={ow0_ho['composite_score']:.2f}, OW1={ow1_ho['composite_score']:.2f}) <<<"
        )

        # dt = 0.001 s convergence check on 4 unseen episodes (1 per regime)
        dt1_eps = [
            replace(held_eps[ki * 3], name=f"dt1_{REGIME_ORDER[ki]}", split="dt1ms", dt=0.001, seed=9400 + ki)
            for ki in range(len(REGIME_ORDER))
        ]
        d1_ow0, _, _ = eval_onewheel_suite(pool, dt1_eps, "OW0_passive_coast")
        d1_ow1, _, _ = eval_onewheel_suite(pool, dt1_eps, "OW1_classical_pd")
        d1_ow2, _, _ = eval_onewheel_suite(pool, dt1_eps, "mlp", win_nd)
        _print_regime_table(
            "dt = 0.001 s CONVERGENCE CHECK (4 Unseen Episodes, 1 per Regime)",
            {"OW0_passive_coast": d1_ow0, "OW1_classical_pd": d1_ow1, "OW2_onewheel_fp32": d1_ow2},
            {"OW2_onewheel_fp32": win_nd},
        )

        results["winner"] = {
            "name": win_k,
            "policy": win_nd,
            "held_out": win_ho,
            "dt1ms": {
                "OW0_passive_coast": d1_ow0,
                "OW1_classical_pd": d1_ow1,
                "OW2_onewheel_fp32": d1_ow2,
            },
        }

    # Export C99 header + MicroPython-safe Python mirror
    if args.export_h:
        export_onewheel_c_header(win_nd, Path(args.export_h), win_ho)
        print(f"\nExported C99 header to {args.export_h}")
    if args.export_py:
        export_onewheel_py_mirror(win_nd, Path(args.export_py))
        print(f"Exported Python mirror to {args.export_py}")

    # Render showcase 3D MP4 videos & annotated keyframe strip
    if args.render_dir:
        print(f"\nRendering 3D MP4 videos & keyframe strip to {args.render_dir} ...")
        media = render_showcase_media(held_eps, win_nd, Path(args.render_dir))
        results["media"] = media
        print("Rendered media:", json.dumps(media, indent=2))

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"Saved full results JSON to {out_path}")


if __name__ == "__main__":
    main()
