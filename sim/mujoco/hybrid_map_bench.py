"""3D MuJoCo multi-scale mapping benchmark & hyperparameter sweep for AdaptiveHybridMap.

Evaluates 4-layer adaptive hybrid mapping (vector wall lines + sparse 16x16 coarse tiles +
evidence/uncertainty-gated 2 cm detail patches + exact tactile/cliff primitives) against:
  - B0_coarse_6cm:     coarse 6 cm sparse grid only
  - B1_fine_uniform:   uniform 2 cm grid everywhere (accuracy upper bound, high RAM)
  - B2_naive_quadtree: subdivides every occupied patch (including flat walls & far blurred sonar)
  - H1..H8:            adaptive hybrid sweep across range, pose-std, multi-view, and wall-pruning gates

Every world simulates the full 3D rigid-body stock mBot2 (calibrated drivetrain, 160 ms shield lag,
±13° 5-ray wide-cone sonar, 40 Hz downward quad-color, low-curb tactile bumper contacts, and real
45 cm overhang drop-offs). All mapping variants are compared on identical MuJoCo sensor streams across
training and disjoint held-out worlds, followed by a dt=0.001 s convergence check.
"""
from __future__ import annotations

import argparse
import json
import math
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass, replace
from pathlib import Path

import mujoco
import numpy as np

from firmware.core.explore import ExploreConfig, SafeActiveExplorer
from firmware.core.hybrid_map import (
    AdaptiveHybridMap,
    CELL_FREE,
    CELL_HAZARD,
    CELL_OCC,
    HybridMapConfig,
)
from sim.mujoco.active_explore import RectBox, _SLAB_THICK, _WALL_H, _WALL_T, _WHEEL_R, _wall_seg
from sim.mujoco.robot_model import node, stock_model


@dataclass(frozen=True)
class CylinderObs:
    x: float
    y: float
    radius: float
    height: float = 0.24  # >= 0.09 m visible to sonar; < 0.05 m tactile-only!


@dataclass(frozen=True)
class LowCurb:
    """Low 3 cm curb invisible to the 7.5 cm high sonar — only detectable via virtual bumper!"""
    x0: float
    y0: float
    x1: float
    y1: float
    thick: float = 0.03
    height: float = 0.032


@dataclass(frozen=True)
class HybridWorld:
    name: str
    split: str  # "train" | "held_out"
    floor_slabs: tuple[RectBox, ...]
    walls: tuple[tuple[float, float, float, float], ...]  # (cx, cy, hx, hy)
    cylinders: tuple[CylinderObs, ...] = ()               # chair/table legs & small posts
    low_curbs: tuple[LowCurb, ...] = ()                   # tactile-only low curbs
    cliff_edges: tuple[tuple[float, float, float, float], ...] = ()  # (x0, y0, x1, y1) ground-truth cliffs
    doorway_centers: tuple[tuple[float, float, float, float], ...] = ()  # (cx, cy, half_w, half_h) open gap
    start_xyyaw: tuple[float, float, float] = (0.0, 0.0, 0.0)
    drift_window_s: tuple[float, float] = (-1.0, -1.0)    # optional high-uncertainty slip window
    wheel_scale_err: float = 1.01
    gyro_bias_rps: float = 0.002
    duration_s: float = 55.0
    dt: float = 0.002
    seed: int = 301


def default_hybrid_worlds() -> tuple[list[HybridWorld], list[HybridWorld]]:
    """Return (train_worlds, held_out_worlds) with walls, chair legs, low curbs, doorways & cliffs."""
    # Train 1: 2-room living space with long straight walls, narrow 0.50 m doorway,
    # 4 chair legs (3 cm radius), 1 low tactile curb, and south overhang cliff.
    t1 = HybridWorld(
        name="train_living_clutter_cliff",
        split="train",
        floor_slabs=(
            RectBox(-0.85, 0.65, -0.58, 0.85),
            RectBox(0.65, 2.00, -0.80, 0.85),
        ),
        walls=(
            _wall_seg(-0.85, -0.58, -0.85, 0.85),
            _wall_seg(-0.85, 0.85, 2.00, 0.85),
            _wall_seg(2.00, -0.80, 2.00, 0.85),
            _wall_seg(0.65, -0.80, 2.00, -0.80),
            # Narrow 0.50 m doorway at x=0.65, y in [-0.25, +0.25]
            _wall_seg(0.65, -0.80, 0.65, -0.25),
            _wall_seg(0.65, 0.25, 0.65, 0.85),
        ),
        cylinders=(
            CylinderObs(-0.35, 0.35, 0.032, 0.25),
            CylinderObs(-0.05, 0.42, 0.032, 0.25),
            CylinderObs(1.25, 0.35, 0.035, 0.25),
            CylinderObs(1.40, -0.35, 0.035, 0.25),
        ),
        low_curbs=(
            LowCurb(-0.45, -0.15, -0.15, -0.15),
        ),
        cliff_edges=(
            (-0.85, -0.58, 0.65, -0.58),
        ),
        doorway_centers=(
            (0.65, 0.0, 0.08, 0.16),
        ),
        start_xyyaw=(-0.20, 0.05, 0.0),
        duration_s=58.0,
        seed=301,
    )

    # Train 2: L-room corridor with staggered small posts, low curb, east overhang, and temporary wheel-slip drift window!
    t2 = HybridWorld(
        name="train_corridor_posts_drift",
        split="train",
        floor_slabs=(
            RectBox(-0.80, 0.60, -0.75, 0.75),
            RectBox(0.60, 1.85, -0.75, 0.75),
        ),
        walls=(
            _wall_seg(-0.80, -0.75, -0.80, 0.75),
            _wall_seg(-0.80, -0.75, 1.85, -0.75),
            _wall_seg(-0.80, 0.75, 1.85, 0.75),
            # Doorway at x=0.60, y in [-0.24, +0.28] (0.52 m)
            _wall_seg(0.60, -0.75, 0.60, -0.24),
            _wall_seg(0.60, 0.28, 0.60, 0.75),
        ),
        cylinders=(
            CylinderObs(-0.28, -0.28, 0.035, 0.24),
            CylinderObs(0.15, 0.38, 0.030, 0.24),
            CylinderObs(1.15, -0.22, 0.035, 0.24),
        ),
        low_curbs=(
            LowCurb(0.10, -0.45, 0.35, -0.45),
        ),
        cliff_edges=(
            (1.85, -0.75, 1.85, 0.75),
        ),
        doorway_centers=(
            (0.60, 0.02, 0.08, 0.16),
        ),
        start_xyyaw=(-0.25, 0.10, 0.6),
        drift_window_s=(18.0, 28.0),  # 10 s of elevated odometry uncertainty (pose_std = 0.06 m)
        duration_s=58.0,
        seed=302,
    )

    # Train 3: Stairwell cutout + dense table legs + north cliff
    t3 = HybridWorld(
        name="train_stairwell_legs",
        split="train",
        floor_slabs=(
            RectBox(-0.80, 0.65, -0.75, 0.58),
            RectBox(0.65, 1.95, -0.75, 0.80),
        ),
        walls=(
            _wall_seg(-0.80, -0.75, -0.80, 0.58),
            _wall_seg(-0.80, -0.75, 1.95, -0.75),
            _wall_seg(1.95, -0.75, 1.95, 0.80),
            _wall_seg(0.65, 0.80, 1.95, 0.80),
            _wall_seg(0.65, -0.75, 0.65, -0.26),
            _wall_seg(0.65, 0.24, 0.65, 0.80),
        ),
        cylinders=(
            CylinderObs(-0.30, -0.20, 0.032, 0.24),
            CylinderObs(0.12, -0.32, 0.032, 0.24),
            CylinderObs(1.22, 0.25, 0.035, 0.24),
        ),
        low_curbs=(
            LowCurb(-0.15, 0.15, 0.15, 0.15),
        ),
        cliff_edges=(
            (-0.80, 0.58, 0.65, 0.58),
        ),
        doorway_centers=(
            (0.65, -0.01, 0.08, 0.15),
        ),
        start_xyyaw=(-0.20, -0.05, -0.8),
        duration_s=58.0,
        seed=303,
    )

    # Held-out 1: Asymmetric studio with thin 2.8 cm posts, 2 low curbs, south cliff, and slip drift
    h1 = HybridWorld(
        name="heldout_studio_posts_curbs",
        split="held_out",
        floor_slabs=(
            RectBox(-0.85, 0.60, -0.55, 0.82),
            RectBox(0.60, 1.95, -0.78, 0.82),
        ),
        walls=(
            _wall_seg(-0.85, -0.55, -0.85, 0.82),
            _wall_seg(-0.85, 0.82, 1.95, 0.82),
            _wall_seg(1.95, -0.78, 1.95, 0.82),
            _wall_seg(0.60, -0.78, 1.95, -0.78),
            # Asymmetric 0.48 m doorway at x=0.60, y in [0.08, 0.56]
            _wall_seg(0.60, -0.78, 0.60, 0.08),
            _wall_seg(0.60, 0.56, 0.60, 0.82),
        ),
        cylinders=(
            CylinderObs(-0.35, 0.25, 0.028, 0.25),
            CylinderObs(0.08, -0.18, 0.028, 0.25),
            CylinderObs(1.20, -0.20, 0.032, 0.25),
            CylinderObs(1.45, 0.32, 0.032, 0.25),
        ),
        low_curbs=(
            LowCurb(-0.40, -0.22, -0.12, -0.22),
            LowCurb(0.95, 0.15, 0.95, 0.40),
        ),
        cliff_edges=(
            (-0.85, -0.55, 0.60, -0.55),
        ),
        doorway_centers=(
            (0.60, 0.32, 0.08, 0.15),
        ),
        start_xyyaw=(-0.20, 0.15, -1.1),
        drift_window_s=(22.0, 30.0),
        wheel_scale_err=1.02,
        gyro_bias_rps=-0.003,
        duration_s=60.0,
        seed=401,
    )

    # Held-out 2: Dual-overhang 2-room workshop with central cluster + tight doorway
    h2 = HybridWorld(
        name="heldout_workshop_dual_cliff",
        split="held_out",
        floor_slabs=(
            RectBox(-0.78, 0.60, -0.72, 0.68),
            RectBox(0.60, 1.90, -0.55, 0.68),
        ),
        walls=(
            _wall_seg(-0.78, -0.72, 0.60, -0.72),
            _wall_seg(-0.78, 0.68, 1.90, 0.68),
            _wall_seg(1.90, -0.55, 1.90, 0.68),
            # Tight 0.48 m doorway at x=0.60, y in [-0.22, +0.26]
            _wall_seg(0.60, -0.72, 0.60, -0.22),
            _wall_seg(0.60, 0.26, 0.60, 0.68),
        ),
        cylinders=(
            CylinderObs(-0.22, 0.22, 0.032, 0.25),
            CylinderObs(-0.22, -0.25, 0.032, 0.25),
            CylinderObs(1.18, 0.15, 0.030, 0.25),
        ),
        low_curbs=(
            LowCurb(0.10, 0.32, 0.36, 0.32),
        ),
        cliff_edges=(
            (-0.78, -0.72, -0.78, 0.68),
            (0.60, -0.55, 1.90, -0.55),
        ),
        doorway_centers=(
            (0.60, 0.02, 0.08, 0.15),
        ),
        start_xyyaw=(-0.05, 0.0, 2.4),
        wheel_scale_err=0.985,
        gyro_bias_rps=0.003,
        duration_s=60.0,
        seed=402,
    )

    return ([t1, t2, t3], [h1, h2])


def _build_hybrid_mjcf(world: HybridWorld) -> mujoco.MjModel:
    """Compile stock mBot2 on elevated slabs with walls, thin cylinders, and low tactile curbs."""
    xml_str, assets = stock_model(dt=world.dt, visuals=False, stand=False)
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None

    for geom in list(wb.findall("geom")):
        if geom.get("name") == "floor":
            wb.remove(geom)

    node(
        wb, "geom", name="catch_floor", type="plane", pos=(0, 0, -0.45), size=(12, 12, 0.1),
        group=0, priority=0, contype=1, conaffinity=2, friction=(0.86, 0.003, 0.0001),
        rgba=(0.15, 0.12, 0.14, 1),
    )

    for idx, slab in enumerate(world.floor_slabs):
        cx = 0.5 * (slab.x0 + slab.x1)
        cy = 0.5 * (slab.y0 + slab.y1)
        hx = 0.5 * (slab.x1 - slab.x0)
        hy = 0.5 * (slab.y1 - slab.y0)
        node(
            wb, "geom", name=f"slab_{idx}", type="box",
            pos=(cx, cy, -0.5 * _SLAB_THICK), size=(hx, hy, 0.5 * _SLAB_THICK),
            group=0, priority=0, contype=1, conaffinity=2,
            friction=(0.86, 0.003, 0.0001), rgba=(0.30, 0.34, 0.38, 1),
        )

    for idx, (cx, cy, hx, hy) in enumerate(world.walls):
        node(
            wb, "geom", name=f"wall_{idx}", type="box",
            pos=(cx, cy, 0.5 * _WALL_H), size=(hx, hy, 0.5 * _WALL_H),
            group=0, priority=0, contype=1, conaffinity=2,
            friction=(0.55, 0.002, 0.00005), rgba=(0.55, 0.45, 0.38, 1),
        )

    for idx, cyl in enumerate(world.cylinders):
        hz = 0.5 * cyl.height
        node(
            wb, "geom", name=f"cyl_{idx}", type="cylinder",
            pos=(cyl.x, cyl.y, hz), size=(cyl.radius, hz),
            group=0, priority=0, contype=1, conaffinity=2,
            friction=(0.50, 0.002, 0.00005), rgba=(0.72, 0.48, 0.28, 1),
        )

    for idx, curb in enumerate(world.low_curbs):
        cx = 0.5 * (curb.x0 + curb.x1)
        cy = 0.5 * (curb.y0 + curb.y1)
        hx = max(0.5 * curb.thick, 0.5 * abs(curb.x1 - curb.x0))
        hy = max(0.5 * curb.thick, 0.5 * abs(curb.y1 - curb.y0))
        hz = 0.5 * curb.height
        node(
            wb, "geom", name=f"curb_{idx}", type="box",
            pos=(cx, cy, hz), size=(hx, hy, hz),
            group=0, priority=0, contype=1, conaffinity=2,
            friction=(0.55, 0.002, 0.00005), rgba=(0.80, 0.30, 0.25, 1),
        )

    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    x0, y0, yaw0 = world.start_xyyaw
    chassis.set("pos", f"{x0} {y0} {_WHEEL_R + 0.0002}")
    chassis.set("quat", f"{math.cos(0.5 * yaw0)} 0 0 {math.sin(0.5 * yaw0)}")

    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)


def _quat_to_rpy(q: np.ndarray) -> tuple[float, float, float]:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def _raycast_sonar(model: mujoco.MjModel, data: mujoco.MjData, chassis_id: int,
                   pos: np.ndarray, yaw: float, rng: np.random.Generator) -> float | None:
    """5-ray ±13° wide-cone ultrasonic fan at stock 0.075 m height (sees walls & tall legs, misses 3 cm curbs!)."""
    ca, sa = math.cos(yaw), math.sin(yaw)
    origin = np.array([pos[0] + 0.070 * ca, pos[1] + 0.070 * sa, pos[2] + 0.044], dtype=np.float64)
    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    best = 999.0
    for off_deg in (-13.0, -6.5, 0.0, 6.5, 13.0):
        ang = yaw + math.radians(off_deg)
        direction = np.array([math.cos(ang), math.sin(ang), 0.0], dtype=np.float64)
        gid = np.array([-1], dtype=np.int32)
        d = float(mujoco.mj_ray(model, data, origin, direction, geomgroup, 1, chassis_id, gid))
        if 0.025 <= d <= 3.0 and d < best:
            best = d
    if best > 3.0:
        return None
    return max(0.03, best + float(rng.normal(0.0, 0.008)))


def _quad_color_void(world: HybridWorld, pos: np.ndarray, yaw: float) -> bool:
    ca, sa = math.cos(yaw), math.sin(yaw)
    for lat in (-0.015, -0.005, 0.005, 0.015):
        wx = float(pos[0]) + 0.0776 * ca - lat * sa
        wy = float(pos[1]) + 0.0776 * sa + lat * ca
        if not any(s.contains(wx, wy, margin=0.002) for s in world.floor_slabs):
            return True
    return False


def _detect_tactile_contact(model: mujoco.MjModel, data: mujoco.MjData, robot_body_ids: set[int]) -> tuple[float, float, float, float, int] | None:
    """Return simulated virtual-bumper world contact (x, y, nx, ny, height_band) on ANY robot body collision."""
    for ci in range(data.ncon):
        con = data.contact[ci]
        g1, g2 = int(con.geom1), int(con.geom2)
        b1, b2 = int(model.geom_bodyid[g1]), int(model.geom_bodyid[g2])
        in1, in2 = (b1 in robot_body_ids), (b2 in robot_body_ids)
        if in1 == in2:
            continue
        other_g = g2 if in1 else g1
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, other_g) or ""
        if name.startswith(("slab_", "catch_", "floor")):
            continue
        cx, cy, cz = float(con.pos[0]), float(con.pos[1]), float(con.pos[2])
        sgn = -1.0 if in1 else 1.0
        nx = sgn * float(con.frame[0])
        ny = sgn * float(con.frame[1])
        nl = math.hypot(nx, ny)
        if nl > 1e-5:
            nx /= nl
            ny /= nl
        else:
            nx, ny = 1.0, 0.0
        hband = 0 if cz < 0.045 else 1
        return (cx, cy, nx, ny, hband)
    return None


@dataclass
class RecordedTick:
    t_s: float
    rx: float
    ry: float
    yaw: float
    true_x: float
    true_y: float
    pose_std_m: float
    sonar_m: float | None
    edge_blocked: bool
    tactile: tuple[float, float, float, float, int] | None  # (x, y, nx, ny, hband)


def record_world_trace(world: HybridWorld) -> tuple[list[RecordedTick], dict]:
    """Run one real 3D MuJoCo exploration episode and record synchronized sensor stream for matched comparison."""
    rng = np.random.default_rng(world.seed)
    model = _build_hybrid_mjcf(world)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    chassis_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    robot_body_ids = {i for i in range(1, model.nbody)}  # chassis + wheels + caster
    l_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_hinge")
    r_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_hinge")
    l_qadr, r_qadr = int(model.jnt_qposadr[l_joint]), int(model.jnt_qposadr[r_joint])
    l_vadr, r_vadr = int(model.jnt_dofadr[l_joint]), int(model.jnt_dofadr[r_joint])
    l_act = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_motor")
    r_act = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_motor")

    wheel_r = 0.03225
    track_m = 0.114
    sx, sy, syaw = world.start_xyyaw
    explorer = SafeActiveExplorer(cfg=ExploreConfig(), origin_xy=(sx, sy))

    odom_x, odom_y, odom_yaw = sx, sy, syaw
    prev_ql, prev_qr = float(data.qpos[l_qadr]), float(data.qpos[r_qadr])
    sonar_m: float | None = None
    last_sonar_t = -1.0
    last_quad_t = -1.0
    last_ctrl_t = -1.0
    last_tactile_t = -1.0
    quad_void = False
    cmd_v, cmd_w = 0.0, 0.0
    lag_steps = max(1, int(round(0.16 / world.dt)))
    cmd_queue = [(0.0, 0.0)] * lag_steps
    bump_seq = 0
    fell = False

    trace: list[RecordedTick] = []
    n_steps = int(round(world.duration_s / world.dt))

    for step_i in range(n_steps):
        t_s = step_i * world.dt
        pos = data.xpos[chassis_id]
        roll, pitch, yaw = _quat_to_rpy(data.xquat[chassis_id])
        pitch_deg = -math.degrees(pitch)
        roll_deg = math.degrees(roll)
        pitch_rate_dps = -math.degrees(float(data.cvel[chassis_id][1]))
        if float(pos[2]) < -0.10:
            fell = True
            break

        # Odometry integration
        ql, qr = float(data.qpos[l_qadr]), float(data.qpos[r_qadr])
        d_l = (ql - prev_ql) * wheel_r * world.wheel_scale_err
        d_r = (qr - prev_qr) * wheel_r * world.wheel_scale_err
        prev_ql, prev_qr = ql, qr
        ds = 0.5 * (d_l + d_r)
        yaw_rate = float(data.cvel[chassis_id][2]) + world.gyro_bias_rps + float(rng.normal(0.0, 0.004))
        odom_yaw += yaw_rate * world.dt
        odom_x += ds * math.cos(odom_yaw)
        odom_y += ds * math.sin(odom_yaw)

        # Simulated localization uncertainty (low normally; elevated during wheel-slip drift window!)
        in_drift = world.drift_window_s[0] <= t_s <= world.drift_window_s[1]
        pose_std_m = 0.062 if in_drift else min(0.028, 0.010 + 0.00025 * t_s)
        # During high drift, inject temporary 4.5 cm odom jitter to test Gate 2 protection!
        obs_x = odom_x + (float(rng.normal(0.0, 0.045)) if in_drift else 0.0)
        obs_y = odom_y + (float(rng.normal(0.0, 0.045)) if in_drift else 0.0)

        if t_s - last_sonar_t >= 1.0 / 32.0 - 1e-6:
            sonar_m = _raycast_sonar(model, data, chassis_id, pos, yaw, rng)
            last_sonar_t = t_s
        if t_s - last_quad_t >= 0.025 - 1e-6:
            quad_void = _quad_color_void(world, pos, yaw)
            last_quad_t = t_s

        tactile = None
        if t_s - last_tactile_t >= 0.15:
            tc = _detect_tactile_contact(model, data, robot_body_ids)
            if tc is not None:
                # Add realistic ~1.8 cm H0 virtual-bumper localization noise
                tx = tc[0] + float(rng.normal(0.0, 0.015))
                ty = tc[1] + float(rng.normal(0.0, 0.015))
                tactile = (tx, ty, tc[2], tc[3], tc[4])
                bump_seq += 1
                last_tactile_t = t_s

        edge_blocked = quad_void or (pitch_deg <= -3.2)

        if t_s - last_ctrl_t >= 0.05 - 1e-6:
            last_ctrl_t = t_s
            cmd_v, cmd_w, _ = explorer.step(
                t_s, odom_x, odom_y, odom_yaw,
                sonar_m=sonar_m, pitch_deg=pitch_deg, roll_deg=roll_deg,
                pitch_rate_dps=pitch_rate_dps, edge_blocked=edge_blocked,
                stop_reason=(14 if edge_blocked else 0),
                bump_seq=bump_seq, bump_kind=("STATIC" if tactile else ""),
            )
            trace.append(RecordedTick(
                t_s=t_s, rx=obs_x, ry=obs_y, yaw=odom_yaw,
                true_x=float(pos[0]), true_y=float(pos[1]),
                pose_std_m=pose_std_m, sonar_m=sonar_m,
                edge_blocked=edge_blocked, tactile=tactile,
            ))

        # Apply shield-lagged drivetrain command with calibrated torque limits
        cmd_queue.append((cmd_v, cmd_w))
        v_eff, w_eff = cmd_queue.pop(0)
        if edge_blocked and v_eff > 0.0:
            v_eff = 0.0
        wl_des = (v_eff - 0.5 * w_eff * track_m) / wheel_r
        wr_des = (v_eff + 0.5 * w_eff * track_m) / wheel_r
        kp = 0.035 if (abs(wl_des) < 0.05 and abs(wr_des) < 0.05) else 0.015
        data.ctrl[l_act] = max(-0.08, min(0.08, kp * (wl_des - float(data.qvel[l_vadr]))))
        data.ctrl[r_act] = max(-0.08, min(0.08, kp * (wr_des - float(data.qvel[r_vadr]))))
        mujoco.mj_step(model, data)

    meta = {
        "world": world.name,
        "split": world.split,
        "ticks": len(trace),
        "fell": fell,
        "tactile_events": sum(1 for tk in trace if tk.tactile is not None),
        "overhang_ticks": sum(1 for tk in trace if tk.edge_blocked),
    }
    return trace, meta


def _eval_map_against_ground_truth(world: HybridWorld, hmap: AdaptiveHybridMap,
                                   trace: list[RecordedTick], wall_time_ms: float) -> dict:
    """Measure multi-scale geometric accuracy, doorway clarity, cliff accuracy, and RAM efficiency."""
    # Sample world bounds at 2 cm resolution for ground truth
    xs = [s.x0 for s in world.floor_slabs] + [s.x1 for s in world.floor_slabs]
    ys = [s.y0 for s in world.floor_slabs] + [s.y1 for s in world.floor_slabs]
    xmin, xmax = min(xs) - 0.12, max(xs) + 0.12
    ymin, ymax = min(ys) - 0.12, max(ys) + 0.12

    # 1. Wall surface accuracy: sample ONLY interior observable wall faces seen within 1.25 m of path
    wall_errs = []
    for cx, cy, hx, hy in world.walls:
        if hx >= hy:
            n_s = max(3, int(round((2.0 * hx) / 0.08)))
            for k in range(n_s):
                wx = (cx - hx) + (k + 0.5) * (2.0 * hx / n_s)
                for wy, sgn in ((cy - hy, -1.0), (cy + hy, 1.0)):
                    # Only count the interior face adjacent to a floor slab
                    if not any(s.contains(wx, wy + sgn * 0.06) for s in world.floor_slabs):
                        continue
                    if any(math.hypot(tk.true_x - wx, tk.true_y - wy) < 1.25 for tk in trace[::6]):
                        d = hmap.local_clearance_m(wx, wy, max_r=0.25)
                        wall_errs.append(d)
        else:
            n_s = max(3, int(round((2.0 * hy) / 0.08)))
            for k in range(n_s):
                wy = (cy - hy) + (k + 0.5) * (2.0 * hy / n_s)
                for wx, sgn in ((cx - hx, -1.0), (cx + hx, 1.0)):
                    if not any(s.contains(wx + sgn * 0.06, wy) for s in world.floor_slabs):
                        continue
                    if any(math.hypot(tk.true_x - wx, tk.true_y - wy) < 1.25 for tk in trace[::6]):
                        d = hmap.local_clearance_m(wx, wy, max_r=0.25)
                        wall_errs.append(d)
    wall_err_cm = 100.0 * float(np.median(wall_errs)) if wall_errs else 25.0

    # 2. Small clutter accuracy (thin chair legs + low curbs seen/touched within 0.85 m of path)
    clutter_errs = []
    clutter_hits = 0
    clutter_total = 0
    for cyl in world.cylinders:
        if any(math.hypot(tk.true_x - cyl.x, tk.true_y - cyl.y) < 0.85 for tk in trace[::4]):
            clutter_total += 1
            d = hmap.local_clearance_m(cyl.x, cyl.y, max_r=0.25)
            clutter_errs.append(max(0.0, d - cyl.radius))
            if d <= cyl.radius + 0.045:
                clutter_hits += 1
    for curb in world.low_curbs:
        mx, my = 0.5 * (curb.x0 + curb.x1), 0.5 * (curb.y0 + curb.y1)
        if any(tk.tactile is not None and math.hypot(tk.tactile[0] - mx, tk.tactile[1] - my) < 0.25 for tk in trace):
            clutter_total += 1
            d = hmap.local_clearance_m(mx, my, max_r=0.25)
            clutter_errs.append(d)
            if d <= 0.045:
                clutter_hits += 1
    clutter_recall = (clutter_hits / float(clutter_total)) if clutter_total > 0 else 1.0
    clutter_err_cm = 100.0 * float(np.mean(clutter_errs)) if clutter_errs else 0.0

    # 3. Doorway & open-floor false-occupied rate (sample true free points >= 0.08 m from walls/cylinders/curbs)
    free_checked = 0
    free_false_occ = 0
    door_checked = 0
    door_clear = 0
    for dcx, dcy, dhw, dhh in world.doorway_centers:
        for dy in (-dhh, 0.0, dhh):
            for dx in (-dhw, 0.0, dhw):
                qx, qy = dcx + dx, dcy + dy
                st, _ = hmap.query_point(qx, qy)
                door_checked += 1
                if st == CELL_FREE:
                    door_clear += 1
    for slab in world.floor_slabs:
        y = slab.y0 + 0.14
        while y <= slab.y1 - 0.14:
            x = slab.x0 + 0.14
            while x <= slab.x1 - 0.14:
                # Skip points near any true wall, cylinder, or curb
                near_obs = False
                for cx, cy, hx, hy in world.walls:
                    if abs(x - cx) <= hx + 0.09 and abs(y - cy) <= hy + 0.09:
                        near_obs = True
                        break
                if not near_obs:
                    for cyl in world.cylinders:
                        if math.hypot(x - cyl.x, y - cyl.y) <= cyl.radius + 0.09:
                            near_obs = True
                            break
                if not near_obs:
                    for curb in world.low_curbs:
                        if min(curb.x0, curb.x1) - 0.08 <= x <= max(curb.x0, curb.x1) + 0.08 and min(curb.y0, curb.y1) - 0.08 <= y <= max(curb.y0, curb.y1) + 0.08:
                            near_obs = True
                            break
                if not near_obs:
                    st, _ = hmap.query_point(x, y)
                    if st != 0:
                        free_checked += 1
                        if st == CELL_OCC:
                            free_false_occ += 1
                x += 0.10
            y += 0.10

    false_occ_pct = 100.0 * (free_false_occ / float(max(1, free_checked)))
    door_clear_pct = 100.0 * (door_clear / float(max(1, door_checked)))

    # 4. Cliff / overhang boundary accuracy (check overhang points encountered along cliffs)
    cliff_errs = []
    for tk in trace:
        if tk.edge_blocked:
            # Find true nearest cliff edge distance to mapped hazard
            best_h = 0.25
            for h in hmap.hazards:
                d = h.dist_to_point(tk.true_x + 0.08 * math.cos(tk.yaw), tk.true_y + 0.08 * math.sin(tk.yaw))
                if d < best_h:
                    best_h = d
            # Also check grid hazard if vector hazard list is empty (e.g. baselines without Layer 4)
            gx, gy = hmap.world_to_coarse(tk.true_x + 0.08 * math.cos(tk.yaw), tk.true_y + 0.08 * math.sin(tk.yaw))
            if hmap.get_coarse(gx, gy) == CELL_HAZARD:
                best_h = min(best_h, 0.03)
            cliff_errs.append(best_h)
    cliff_err_cm = 100.0 * float(np.mean(cliff_errs)) if cliff_errs else 0.0

    # 5. Memory & speed
    summ = hmap.summary()
    total_kib = summ["total_bytes"] / 1024.0
    us_per_tick = (wall_time_ms * 1000.0) / float(max(1, len(trace)))

    # Composite multi-scale objective:
    # Rewards accurate clutter + walls + clear doorways + low false-occ + compact memory & pruning!
    score = (
        65.0 * clutter_recall
        - 3.5 * clutter_err_cm
        - 3.0 * wall_err_cm
        + 0.35 * door_clear_pct
        - 2.2 * false_occ_pct
        - 1.8 * cliff_err_cm
        - 1.6 * total_kib
    )

    return {
        "world": world.name,
        "split": world.split,
        "wall_err_cm": round(wall_err_cm, 2),
        "clutter_recall": round(clutter_recall, 3),
        "clutter_err_cm": round(clutter_err_cm, 2),
        "door_clear_pct": round(door_clear_pct, 1),
        "false_occ_pct": round(false_occ_pct, 2),
        "cliff_err_cm": round(cliff_err_cm, 2),
        "total_kib": round(total_kib, 2),
        "coarse_tiles": summ["coarse_tiles"],
        "fine_patches": summ["fine_patches"],
        "wall_count": summ["wall_count"],
        "tactile_count": summ["tactile_count"],
        "hazard_count": summ["hazard_count"],
        "patches_pruned": summ["patches_pruned"],
        "fake_detail_blocked": summ["fake_detail_blocked"],
        "us_per_tick": round(us_per_tick, 1),
        "score": round(score, 2),
    }


def evaluate_variant_on_trace(world: HybridWorld, trace: list[RecordedTick], cfg_kwargs: dict) -> dict:
    """Replay one MuJoCo sensor trace into an AdaptiveHybridMap variant and score against ground truth."""
    hmap = AdaptiveHybridMap(HybridMapConfig(**cfg_kwargs))
    t0 = time.monotonic()
    for tk in trace:
        if not tk.edge_blocked:
            hmap.mark_robot_safe(tk.rx, tk.ry)
        else:
            hmap.observe_hazard_edge(tk.rx, tk.ry, tk.yaw, pose_std_m=tk.pose_std_m)
        if tk.tactile is not None:
            tx, ty, nx, ny, hb = tk.tactile
            hmap.observe_tactile(tx, ty, nx, ny, height_band=hb, pose_std_m=tk.pose_std_m)
        hmap.observe_sonar(tk.rx, tk.ry, tk.yaw, tk.sonar_m, pose_std_m=tk.pose_std_m)
    hmap.extract_walls_and_prune()
    dt_ms = (time.monotonic() - t0) * 1000.0
    return _eval_map_against_ground_truth(world, hmap, trace, dt_ms)


def candidate_configs() -> list[tuple[str, dict]]:
    return [
        ("B0_coarse_6cm", dict(mode="coarse_only", enable_walls=False)),
        ("B1_fine_uniform_2cm", dict(mode="fine_uniform", enable_walls=False, max_fine_patches=2048)),
        ("B2_naive_quadtree", dict(mode="naive_quadtree", enable_walls=False, max_fine_patches=2048)),
        ("H1_strict_close", dict(mode="hybrid", fine_max_range_m=0.45, fine_max_pose_std_m=0.030, fine_min_views=2, wall_explain_tol_m=0.055, promote_wall_frac=0.80)),
        ("H2_balanced_065", dict(mode="hybrid", fine_max_range_m=0.65, fine_max_pose_std_m=0.035, fine_min_views=2, wall_explain_tol_m=0.055, promote_wall_frac=0.85)),
        ("H4_single_view_065", dict(mode="hybrid", fine_max_range_m=0.65, fine_max_pose_std_m=0.035, fine_min_views=1, wall_explain_tol_m=0.055, promote_wall_frac=0.85)),
        ("H5_tight_wall_040", dict(mode="hybrid", fine_max_range_m=0.65, fine_max_pose_std_m=0.035, fine_min_views=2, wall_explain_tol_m=0.040, promote_wall_frac=0.80)),
        ("H8_tight_040_1view", dict(mode="hybrid", fine_max_range_m=0.60, fine_max_pose_std_m=0.035, fine_min_views=1, wall_explain_tol_m=0.040, wall_end_keep_m=0.14, promote_wall_frac=0.80)),
        ("H9_tight_040_end12", dict(mode="hybrid", fine_max_range_m=0.60, fine_max_pose_std_m=0.035, fine_min_views=2, wall_explain_tol_m=0.040, wall_end_keep_m=0.12, promote_wall_frac=0.75)),
        ("H10_tight_035_r55", dict(mode="hybrid", fine_max_range_m=0.55, fine_max_pose_std_m=0.032, fine_min_views=2, wall_explain_tol_m=0.035, wall_end_keep_m=0.14, promote_wall_frac=0.78)),
    ]


def _aggregate(rows: list[dict]) -> dict:
    def avg(k):
        return round(float(np.mean([r[k] for r in rows])), 2)
    return {
        "worlds": len(rows),
        "wall_err_cm": avg("wall_err_cm"),
        "clutter_recall": round(float(np.mean([r["clutter_recall"] for r in rows])), 3),
        "clutter_err_cm": avg("clutter_err_cm"),
        "door_clear_pct": avg("door_clear_pct"),
        "false_occ_pct": avg("false_occ_pct"),
        "cliff_err_cm": avg("cliff_err_cm"),
        "total_kib": avg("total_kib"),
        "fine_patches": avg("fine_patches"),
        "wall_count": avg("wall_count"),
        "patches_pruned": avg("patches_pruned"),
        "fake_detail_blocked": avg("fake_detail_blocked"),
        "us_per_tick": avg("us_per_tick"),
        "score": avg("score"),
    }


def main():
    ap = argparse.ArgumentParser(description="MuJoCo benchmark & tuning for AdaptiveHybridMap")
    ap.add_argument("--duration", type=float, default=55.0)
    ap.add_argument("--out", type=str, default="")
    args = ap.parse_args()

    train_worlds, held_worlds = default_hybrid_worlds()
    train_worlds = [replace(w, duration_s=args.duration) for w in train_worlds]
    held_worlds = [replace(w, duration_s=args.duration) for w in held_worlds]

    print(f"Recording 3D MuJoCo sensor traces ({len(train_worlds)} train + {len(held_worlds)} held-out)...")
    train_traces = []
    for w in train_worlds:
        tr, meta = record_world_trace(w)
        train_traces.append((w, tr, meta))
        print(f"  [train] {w.name}: ticks={meta['ticks']} fell={meta['fell']} tactile={meta['tactile_events']} overhangs={meta['overhang_ticks']}")
    held_traces = []
    for w in held_worlds:
        tr, meta = record_world_trace(w)
        held_traces.append((w, tr, meta))
        print(f"  [held ] {w.name}: ticks={meta['ticks']} fell={meta['fell']} tactile={meta['tactile_events']} overhangs={meta['overhang_ticks']}")

    print("\n=== TRAINING SWEEP (3 MuJoCo Multi-Scale Worlds) ===")
    train_summary = {}
    configs = candidate_configs()
    for name, cfg in configs:
        rows = [evaluate_variant_on_trace(w, tr, cfg) for w, tr, _ in train_traces]
        agg = _aggregate(rows)
        train_summary[name] = agg
        print(
            f"  {name:20s} | wall={agg['wall_err_cm']:4.2f}cm clut={agg['clutter_recall']:.2f}({agg['clutter_err_cm']:4.2f}cm) "
            f"door={agg['door_clear_pct']:5.1f}% focc={agg['false_occ_pct']:4.2f}% cliff={agg['cliff_err_cm']:4.2f}cm "
            f"RAM={agg['total_kib']:5.2f}KiB fine={agg['fine_patches']:5.1f}(pruned={agg['patches_pruned']:3.1f}) "
            f"walls={agg['wall_count']:4.1f} us={agg['us_per_tick']:5.1f} score={agg['score']:6.2f}"
        )

    # Select best hybrid candidate on training worlds
    hybrid_only = [(n, cfg) for n, cfg in configs if n.startswith("H")]
    best_name, best_cfg = max(hybrid_only, key=lambda nc: train_summary[nc[0]]["score"])
    print(f"\n>>> Best Hybrid on Train: {best_name} (score={train_summary[best_name]['score']}) <<<")

    print("\n=== DISJOINT HELD-OUT EVALUATION (2 Unseen Multi-Scale Worlds) ===")
    held_summary = {}
    for name, cfg in [("B0_coarse_6cm", configs[0][1]), ("B1_fine_uniform_2cm", configs[1][1]),
                      ("B2_naive_quadtree", configs[2][1]), (best_name, best_cfg)]:
        rows = [evaluate_variant_on_trace(w, tr, cfg) for w, tr, _ in held_traces]
        agg = _aggregate(rows)
        held_summary[name] = agg
        print(
            f"  {name:20s} | wall={agg['wall_err_cm']:4.2f}cm clut={agg['clutter_recall']:.2f}({agg['clutter_err_cm']:4.2f}cm) "
            f"door={agg['door_clear_pct']:5.1f}% focc={agg['false_occ_pct']:4.2f}% cliff={agg['cliff_err_cm']:4.2f}cm "
            f"RAM={agg['total_kib']:5.2f}KiB fine={agg['fine_patches']:5.1f}(pruned={agg['patches_pruned']:3.1f}) "
            f"walls={agg['wall_count']:4.1f} score={agg['score']:6.2f}"
        )

    # dt = 0.001 s physics convergence check on held-out world 1
    print("\n=== dt = 0.001 s CONVERGENCE CHECK ===")
    w_dt1 = replace(held_worlds[0], name=held_worlds[0].name + "_dt1ms", dt=0.001, duration_s=40.0)
    tr_dt1, meta_dt1 = record_world_trace(w_dt1)
    dt1_res = evaluate_variant_on_trace(w_dt1, tr_dt1, best_cfg)
    print(f"  {w_dt1.name}: fell={meta_dt1['fell']} wall={dt1_res['wall_err_cm']}cm clut={dt1_res['clutter_recall']} "
          f"focc={dt1_res['false_occ_pct']}% RAM={dt1_res['total_kib']}KiB fine={dt1_res['fine_patches']} walls={dt1_res['wall_count']}")

    out_payload = {
        "winner": {"name": best_name, "config": best_cfg},
        "train_summary": train_summary,
        "held_out_summary": held_summary,
        "dt_1ms_convergence": {**dt1_res, "fell": meta_dt1["fell"]},
    }
    if args.out:
        Path(args.out).write_text(json.dumps(out_payload, indent=2), encoding="utf-8")
        print(f"\nSaved full results to {args.out}")


if __name__ == "__main__":
    main()
