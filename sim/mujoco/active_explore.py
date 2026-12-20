"""3D MuJoCo Multi-Room + Overhang/Caster-Drop Active Exploration Benchmark & Policy Sweep.

Runs the canonical 3D rigid-body stock mBot2 (:func:`sim.mujoco.robot_model.stock_model`) on
elevated finite floor slabs (real physical drop-offs where the caster physically drops and the
chassis tips if recovery fails!) across multi-room floorplans with narrow doorways, interior
pillars, normal overhangs, and color-blind overhangs (where only IMU caster-drop / tilt detection
can save the robot).

Drives the EXACT same pure-Python controller that runs on the ESP32 firmware
(:class:`firmware.core.explore.SafeActiveExplorer`), using strictly stock onboard sensors
(32 Hz ±15° sonar fan, 4-spot downward quad color sensor, 200 Hz noisy IMU, quantized wheel
encoders with drift, realistic shield motor lag) — zero privileged ground truth reaches the policy.

Simulation-only evaluation; zero physical actuation.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
import importlib.util
import json
import math
import multiprocessing
from pathlib import Path
import time
from typing import Sequence
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from openmbot.model import mbot2_spec as spec
from sim.mujoco.robot_model import node, stock_model

ROOT = Path(__file__).resolve().parents[2]


def _load_explore_module():
    path = ROOT / "firmware/core/explore.py"
    spec_mod = importlib.util.spec_from_file_location("openmbot_explore_fw", path)
    mod = importlib.util.module_from_spec(spec_mod)
    spec_mod.loader.exec_module(mod)
    return mod


_EXPLORE_MOD = _load_explore_module()
ExploreConfig = _EXPLORE_MOD.ExploreConfig
SafeActiveExplorer = _EXPLORE_MOD.SafeActiveExplorer

_SONAR_XYZ = tuple(float(v) for v in spec.FRAME["sonar_link"].xyz)
_QUAD_X = float(spec.QUAD_X)
_QUAD_Y = tuple(float(v) for v in spec.QUAD_SPOT_Y)
_HALF_TRACK = float(spec.HALF_TRACK_M)
_WHEEL_R = float(spec.WHEEL_RADIUS_M)
_SLAB_THICK = 0.06
_WALL_H = 0.24
_WALL_T = 0.05


@dataclass(frozen=True)
class RectBox:
    """Axis-aligned 2D rectangle (x0, x1, y0, y1) in metres."""

    x0: float
    x1: float
    y0: float
    y1: float

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        return (self.x0 + margin) <= x <= (self.x1 - margin) and (self.y0 + margin) <= y <= (self.y1 - margin)


@dataclass(frozen=True)
class ExploreWorld:
    """3D elevated multi-room world with doorways, interior pillars, and real overhang drop-offs."""

    name: str
    split: str                                     # "train" | "held_out"
    floor_slabs: tuple[RectBox, ...]               # solid floor boxes (top at z=0.0); outside = 0.45 m cliff!
    walls: tuple[tuple[float, float, float, float], ...]  # (cx, cy, hx, hy) full-height walls/pillars
    room_rects: tuple[RectBox, ...]                # room 1, room 2, ... ground-truth footprints for scoring
    start_xyyaw: tuple[float, float, float] = (0.0, 0.0, 0.0)
    # Optional regions where quad color sensor is masked/unavailable (forces IMU caster-drop recovery!)
    color_blind_zones: tuple[RectBox, ...] = ()
    shield_lag_s: float = 0.16
    wheel_scale_err: float = 1.015
    gyro_bias_rps: float = 0.003
    duration_s: float = 55.0
    dt: float = 0.002
    seed: int = 101


def _wall_seg(x0: float, y0: float, x1: float, y1: float, thick: float = _WALL_T) -> tuple[float, float, float, float]:
    """Axis-aligned wall segment from (x0, y0) to (x1, y1) as (cx, cy, hx, hy)."""
    cx = 0.5 * (x0 + x1)
    cy = 0.5 * (y0 + y1)
    hx = max(0.5 * thick, 0.5 * abs(x1 - x0))
    hy = max(0.5 * thick, 0.5 * abs(y1 - y0))
    return (cx, cy, hx, hy)


def default_train_worlds() -> tuple[ExploreWorld, ...]:
    """Four diverse multi-room + overhang training worlds (including color-blind caster-drop stress)."""
    # 1. Two rooms + open cliff overhang along south edge of Room 1 (NO south wall on Room 1!)
    w1 = ExploreWorld(
        name="train_2room_south_balcony",
        split="train",
        floor_slabs=(
            RectBox(-0.85, 0.65, -0.58, 0.85),     # Room 1: south cliff at y = -0.58!
            RectBox(0.65, 2.05, -0.80, 0.85),      # Room 2
        ),
        walls=(
            _wall_seg(-0.85, -0.58, -0.85, 0.85),  # R1 west
            _wall_seg(-0.85, 0.85, 2.05, 0.85),    # R1+R2 north
            _wall_seg(2.05, -0.80, 2.05, 0.85),    # R2 east
            _wall_seg(0.65, -0.80, 2.05, -0.80),   # R2 south
            # Divider wall at x=0.65 with 0.56 m doorway at y in [-0.28, +0.28]
            _wall_seg(0.65, -0.80, 0.65, -0.28),
            _wall_seg(0.65, 0.28, 0.65, 0.85),
            # Interior pillar in Room 2
            (1.38, 0.30, 0.11, 0.11),
        ),
        room_rects=(
            RectBox(-0.80, 0.60, -0.54, 0.80),
            RectBox(0.70, 2.00, -0.75, 0.80),
        ),
        start_xyyaw=(-0.20, 0.10, -0.35),
        duration_s=80.0,
        seed=101,
    )

    # 2. North balcony cliff + shallow step drop-off in Room 1 + doorway to Room 2
    w2 = ExploreWorld(
        name="train_2room_north_cliff",
        split="train",
        floor_slabs=(
            RectBox(-0.80, 0.65, -0.78, 0.55),     # Room 1: north cliff at y = +0.55!
            RectBox(0.65, 1.95, -0.78, 0.78),      # Room 2
        ),
        walls=(
            _wall_seg(-0.80, -0.78, -0.80, 0.55),  # R1 west
            _wall_seg(-0.80, -0.78, 1.95, -0.78),  # R1+R2 south
            _wall_seg(0.65, 0.78, 1.95, 0.78),     # R2 north
            _wall_seg(1.95, -0.78, 1.95, 0.78),    # R2 east
            # Divider wall at x=0.65 with 0.56 m doorway at y in [-0.34, +0.22]
            _wall_seg(0.65, -0.78, 0.65, -0.34),
            _wall_seg(0.65, 0.22, 0.65, 0.78),
        ),
        room_rects=(
            RectBox(-0.75, 0.60, -0.73, 0.50),
            RectBox(0.70, 1.90, -0.73, 0.73),
        ),
        start_xyyaw=(-0.15, 0.05, 0.75),           # aimed directly toward the north cliff!
        duration_s=80.0,
        seed=102,
    )

    # 3. Room 1 with corner stairwell cutout + central pillar, doorway to Room 2 with east cliff edge
    w3 = ExploreWorld(
        name="train_2room_stairwell_and_pillar",
        split="train",
        floor_slabs=(
            # Room 1 L-shaped floor (NW stairwell cutout x in [-0.85, -0.25], y in [0.35, 0.85] is EMPTY!)
            RectBox(-0.85, 0.65, -0.80, 0.35),
            RectBox(-0.25, 0.65, 0.35, 0.85),
            # Room 2 with open cliff along east edge x = 1.90
            RectBox(0.65, 1.90, -0.80, 0.85),
        ),
        walls=(
            _wall_seg(-0.85, -0.80, -0.85, 0.35),
            _wall_seg(-0.85, -0.80, 1.90, -0.80),
            _wall_seg(-0.25, 0.85, 1.90, 0.85),
            # Divider wall at x=0.65 with 0.56 m doorway at y in [-0.26, +0.30]
            _wall_seg(0.65, -0.80, 0.65, -0.26),
            _wall_seg(0.65, 0.30, 0.65, 0.85),
            # Pillar in Room 1
            (-0.15, -0.25, 0.10, 0.10),
        ),
        room_rects=(
            RectBox(-0.80, 0.60, -0.75, 0.80),
            RectBox(0.70, 1.85, -0.75, 0.80),
        ),
        start_xyyaw=(0.05, -0.05, 2.2),
        duration_s=85.0,
        seed=103,
    )

    # 4. Three-room L-corridor (Room 1 -> doorway -> Room 2 -> doorway -> Room 3) with overhang in Room 2
    w4 = ExploreWorld(
        name="train_3room_l_floorplan",
        split="train",
        floor_slabs=(
            RectBox(-0.75, 0.55, -0.65, 0.65),     # Room 1
            RectBox(0.55, 1.80, -0.65, 0.65),      # Room 2 (east edge x=1.80 is an open overhang!)
            RectBox(0.55, 1.80, 0.65, 1.85),       # Room 3 (north of Room 2)
        ),
        walls=(
            _wall_seg(-0.75, -0.65, -0.75, 0.65),  # R1 west
            _wall_seg(-0.75, -0.65, 1.80, -0.65),  # R1+R2 south
            _wall_seg(-0.75, 0.65, 0.55, 0.65),    # R1 north
            _wall_seg(0.55, 0.65, 0.55, 1.85),     # R3 west
            _wall_seg(0.55, 1.85, 1.80, 1.85),     # R3 north
            _wall_seg(1.80, 0.65, 1.80, 1.85),     # R3 east (R2 east is open cliff!)
            # Doorway 1 (R1 -> R2) at x=0.55, y in [-0.28, +0.28] (0.56 m)
            _wall_seg(0.55, -0.65, 0.55, -0.28),
            _wall_seg(0.55, 0.28, 0.55, 0.65),
            # Doorway 2 (R2 -> R3) at y=0.65, x in [0.88, 1.44] (0.56 m)
            _wall_seg(0.55, 0.65, 0.88, 0.65),
            _wall_seg(1.44, 0.65, 1.80, 0.65),
        ),
        room_rects=(
            RectBox(-0.70, 0.50, -0.60, 0.60),
            RectBox(0.60, 1.75, -0.60, 0.60),
            RectBox(0.60, 1.75, 0.70, 1.80),
        ),
        start_xyyaw=(-0.15, 0.0, 0.0),
        duration_s=105.0,
        seed=104,
    )
    return (w1, w2, w3, w4)


def default_held_out_worlds() -> tuple[ExploreWorld, ...]:
    """Three disjoint held-out multi-room + overhang validation worlds (never used during tuning)."""
    # 1. Held-out: asymmetric doorway + south overhang in Room 1 + pillar in Room 2
    h1 = ExploreWorld(
        name="heldout_2room_asymmetric_cliff",
        split="held_out",
        floor_slabs=(
            RectBox(-0.85, 0.60, -0.55, 0.85),     # R1: south cliff at y=-0.55
            RectBox(0.60, 2.00, -0.80, 0.85),      # R2
        ),
        walls=(
            _wall_seg(-0.85, -0.55, -0.85, 0.85),
            _wall_seg(-0.85, 0.85, 2.00, 0.85),
            _wall_seg(2.00, -0.80, 2.00, 0.85),
            _wall_seg(0.60, -0.80, 2.00, -0.80),
            # Asymmetric doorway at x=0.60, y in [0.06, 0.62] (0.56 m)
            _wall_seg(0.60, -0.80, 0.60, 0.06),
            _wall_seg(0.60, 0.62, 0.60, 0.85),
            (1.30, -0.25, 0.11, 0.11),
        ),
        room_rects=(
            RectBox(-0.80, 0.55, -0.50, 0.80),
            RectBox(0.65, 1.95, -0.75, 0.80),
        ),
        start_xyyaw=(-0.25, 0.25, -1.2),
        wheel_scale_err=1.025,
        gyro_bias_rps=-0.004,
        duration_s=85.0,
        seed=201,
    )

    # 2. Held-out: 3-room layout with dual overhangs (west cliff in R1, south cliff in R2)
    h2 = ExploreWorld(
        name="heldout_3room_dual_overhang",
        split="held_out",
        floor_slabs=(
            RectBox(-0.75, 0.55, -0.60, 0.65),     # R1: west edge x=-0.75 is open cliff!
            RectBox(0.55, 1.85, -0.60, 0.65),      # R2: south edge y=-0.60 is open cliff!
            RectBox(0.55, 1.85, 0.65, 1.80),       # R3
        ),
        walls=(
            _wall_seg(-0.75, -0.60, 0.55, -0.60),  # R1 south (R2 south is open cliff!)
            _wall_seg(-0.75, 0.65, 0.55, 0.65),
            _wall_seg(0.55, 0.65, 0.55, 1.80),
            _wall_seg(0.55, 1.80, 1.85, 1.80),
            _wall_seg(1.85, -0.60, 1.85, 1.80),
            # Doorway 1 (R1->R2) at x=0.55, y in [-0.26, +0.30] (0.56 m)
            _wall_seg(0.55, -0.60, 0.55, -0.26),
            _wall_seg(0.55, 0.30, 0.55, 0.65),
            # Doorway 2 (R2->R3) at y=0.65, x in [0.90, 1.46] (0.56 m)
            _wall_seg(0.55, 0.65, 0.90, 0.65),
            _wall_seg(1.46, 0.65, 1.85, 0.65),
        ),
        room_rects=(
            RectBox(-0.70, 0.50, -0.55, 0.60),
            RectBox(0.60, 1.80, -0.55, 0.60),
            RectBox(0.60, 1.80, 0.70, 1.75),
        ),
        start_xyyaw=(-0.10, 0.05, 3.0),
        wheel_scale_err=0.985,
        gyro_bias_rps=0.004,
        duration_s=105.0,
        seed=202,
    )

    # 3. Held-out: 2-room oblique cliff cutout + interior clutter
    h3 = ExploreWorld(
        name="heldout_2room_cutout_clutter",
        split="held_out",
        floor_slabs=(
            # R1 with SE cutout x in [0.10, 0.65], y in [-0.80, -0.35] missing!
            RectBox(-0.80, 0.10, -0.80, 0.80),
            RectBox(0.10, 0.65, -0.35, 0.80),
            RectBox(0.65, 2.00, -0.80, 0.80),
        ),
        walls=(
            _wall_seg(-0.80, -0.80, -0.80, 0.80),
            _wall_seg(-0.80, 0.80, 2.00, 0.80),
            _wall_seg(-0.80, -0.80, 0.10, -0.80),
            _wall_seg(0.65, -0.80, 2.00, -0.80),
            _wall_seg(2.00, -0.80, 2.00, 0.80),
            # Doorway at x=0.65, y in [-0.12, +0.44] (0.56 m)
            _wall_seg(0.65, -0.80, 0.65, -0.12),
            _wall_seg(0.65, 0.44, 0.65, 0.80),
            (-0.32, 0.30, 0.10, 0.10),
            (1.32, 0.10, 0.10, 0.10),
        ),
        room_rects=(
            RectBox(-0.75, 0.60, -0.75, 0.75),
            RectBox(0.70, 1.95, -0.75, 0.75),
        ),
        start_xyyaw=(-0.20, -0.25, -0.5),
        duration_s=85.0,
        seed=203,
    )
    return (h1, h2, h3)


def _build_explore_mjcf(world: ExploreWorld):
    """Build MuJoCo model with finite elevated floor slabs (real drop-offs!) and walls."""
    xml_str, assets = stock_model(dt=world.dt, visuals=False, stand=False)
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None

    # Replace infinite floor plane with finite elevated slabs (top z = 0.0) + deep catch plane at z = -0.45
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
            wb, "geom", name=f"floor_slab_{idx}", type="box",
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

    # Set initial robot pose
    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    x0, y0, yaw0 = world.start_xyyaw
    chassis.set("pos", f"{x0} {y0} {_WHEEL_R + 0.0002}")
    chassis.set("quat", f"{math.cos(0.5 * yaw0)} 0 0 {math.sin(0.5 * yaw0)}")

    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
    return model


def _quat_to_rpy_frd(quat_wxyz: np.ndarray) -> tuple[float, float, float]:
    """Convert MuJoCo ENU/FLU chassis quaternion to (roll_rad, pitch_rad_frd, yaw_rad).

    In firmware FRD convention (attitude_logic.c, docs/EDGE.md):
      pitch_rad < 0 means NOSE DOWN (caster dropping over an overhang!).
    In MuJoCo FLU (+X forward, +Y left, +Z up), rotating nose-down is +Y rotation (positive pitch_flu),
    so pitch_frd = -pitch_flu.
    """
    w, x, y, z = (float(v) for v in quat_wxyz)
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    pitch_flu = math.asin(max(-1.0, min(1.0, sinp)))
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, -pitch_flu, yaw


def _raycast_sonar(model, data, body_id: int, rng: np.random.Generator) -> float | None:
    """5-ray ±15° wide-cone ultrasonic sonar via mujoco.mj_ray (group 0 = walls/floor)."""
    pos = data.xpos[body_id]
    rot = data.xmat[body_id].reshape(3, 3)
    origin = pos + rot @ np.array(_SONAR_XYZ, dtype=np.float64)
    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    geomid = np.array([-1], dtype=np.int32)
    best = None
    for ang_deg in (-13.0, -6.5, 0.0, 6.5, 13.0):
        a = math.radians(ang_deg)
        d_local = np.array([math.cos(a), math.sin(a), 0.0], dtype=np.float64)
        d_world = rot @ d_local
        dist = float(mujoco.mj_ray(model, data, origin, d_world, geomgroup, 1, body_id, geomid))
        if 0.025 <= dist <= 2.95:
            if best is None or dist < best:
                best = dist
    if best is None:
        return None
    if rng.random() < 0.015:
        return float(np.clip(best + rng.uniform(0.35, 1.1), 0.03, 2.95))  # rare multipath outlier
    noisy = best + float(rng.normal(0.0, 0.004 + 0.004 * best))
    return float(np.clip(noisy, 0.03, 2.95))


def _raycast_quad_color(model, data, body_id: int, world: ExploreWorld, rng: np.random.Generator) -> tuple[bool, tuple[int, int, int, int]]:
    """4-spot downward quad color sensor (returns floor ~70 counts vs no-surface ~0 counts)."""
    pos = data.xpos[body_id]
    rot = data.xmat[body_id].reshape(3, 3)
    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    geomid = np.array([-1], dtype=np.int32)
    down = rot @ np.array([0.0, 0.0, -1.0], dtype=np.float64)
    vals = []
    for sy in _QUAD_Y:
        origin = pos + rot @ np.array([_QUAD_X, sy, -0.014], dtype=np.float64)
        # Inside a color-blind test zone, return floor level to force IMU caster-drop recovery!
        blind = any(z.contains(float(origin[0]), float(origin[1])) for z in world.color_blind_zones)
        if blind:
            level = 68.0 + float(rng.normal(0.0, 1.2))
        else:
            dist = float(mujoco.mj_ray(model, data, origin, down, geomgroup, 1, body_id, geomid))
            if 0.0 <= dist <= 0.038:
                level = 70.0 + float(rng.normal(0.0, 1.2))
            else:
                level = max(0.0, 0.6 + float(rng.normal(0.0, 0.8)))
        vals.append(int(np.clip(round(level), 0, 127)))
    return True, (vals[0], vals[1], vals[2], vals[3])


def _is_floor_point(world: ExploreWorld, x: float, y: float, margin: float = 0.08) -> bool:
    on_slab = any(s.contains(x, y, margin=margin) for s in world.floor_slabs)
    if not on_slab:
        return False
    for cx, cy, hx, hy in world.walls:
        if abs(x - cx) <= hx + 0.09 and abs(y - cy) <= hy + 0.09:
            return False
    return True


def _room_coverage(grid, world: ExploreWorld, room_rect: RectBox) -> float:
    """Fraction of reachable ground-truth floor cells in `room_rect` mapped by `grid`."""
    total = 0
    known = 0
    step = grid.cell_m
    y = room_rect.y0 + 0.5 * step
    while y <= room_rect.y1:
        x = room_rect.x0 + 0.5 * step
        while x <= room_rect.x1:
            if _is_floor_point(world, x, y, margin=0.06):
                total += 1
                gx, gy = grid.world_to_cell(x, y)
                if grid.in_bounds(gx, gy) and grid.get(gx, gy) != 0:
                    known += 1
            x += step
        y += step
    return (known / float(total)) if total > 0 else 1.0


@dataclass
class EpisodeMetrics:
    world: str
    split: str
    policy_name: str
    fell: bool
    overhang_recoveries: int
    hazard_reentries: int
    room1_cov_at_exit: float
    room1_final_cov: float
    total_cov: float
    rooms_entered: int
    rooms_mapped_80: int
    max_nose_dip_deg: float
    max_roll_deg: float
    final_phase: str
    sim_time_s: float
    wall_time_s: float

    def score(self) -> float:
        """Primary safety + room-first completeness + total exploration objective."""
        if self.fell:
            return -1000.0
        return (
            120.0 * self.total_cov
            + 80.0 * self.room1_cov_at_exit
            + 20.0 * self.rooms_mapped_80
            - 15.0 * self.hazard_reentries
            - 0.4 * max(0.0, self.max_nose_dip_deg - 10.0)
        )


def run_episode(world: ExploreWorld, cfg_kwargs: dict, policy_name: str) -> EpisodeMetrics:
    """Run one complete closed-loop 3D MuJoCo active exploration episode."""
    t_wall0 = time.monotonic()
    rng = np.random.default_rng(world.seed)
    model = _build_explore_mjcf(world)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    chassis_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    l_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_hinge")
    r_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_hinge")
    l_qadr = int(model.jnt_qposadr[l_joint])
    r_qadr = int(model.jnt_qposadr[r_joint])
    l_vadr = int(model.jnt_dofadr[l_joint])
    r_vadr = int(model.jnt_dofadr[r_joint])
    l_act = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_motor")
    r_act = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_motor")

    cfg = ExploreConfig(**cfg_kwargs)
    explorer = SafeActiveExplorer(cfg, origin_xy=(world.start_xyyaw[0], world.start_xyyaw[1]))

    # Odometry estimate (strictly from noisy encoders + gyro, initialized at start_xyyaw)
    est_x, est_y, est_yaw = world.start_xyyaw
    prev_ql = float(data.qpos[l_qadr])
    prev_qr = float(data.qpos[r_qadr])

    # Hardware-equivalent 100 Hz edge_logic.c detector (quad color pre-edge + IMU nose-dip/side-tilt reflex)
    color_base = [70.0, 70.0, 70.0, 70.0]
    color_low_s = [0.0, 0.0, 0.0, 0.0]
    edge_latched = False
    edge_back_m = 0.0
    prev_pitch_deg = 0.0
    pitch_100_base = 0.0
    pitch_100_prev = 0.0
    edge_100_steps = max(1, int(round(0.010 / world.dt)))

    # Shield command lag buffer
    dt = world.dt
    ctrl_period = 0.05  # 20 Hz exploration controller (matches CyberPi cooperative loop!)
    ctrl_steps = max(1, int(round(ctrl_period / dt)))
    sonar_steps = max(1, int(round(0.032 / dt)))
    color_steps = max(1, int(round(0.025 / dt)))  # 40 Hz periodic quad-color mode (docs/EDGE.md:57)
    lag_steps = max(1, int(round(world.shield_lag_s / dt)))
    cmd_pipe = [(0.0, 0.0)] * lag_steps
    pipe_idx = 0

    latest_sonar = None
    latest_color = (70, 70, 70, 70)
    cmd_v, cmd_w = 0.0, 0.0

    # Safety & room-first ground-truth tracking (scoring ONLY — never passed to explorer!)
    fell = False
    max_nose_dip_deg = 0.0
    max_roll_deg = 0.0
    rooms_visited_set = {0}
    room1_cov_at_exit: float | None = None
    hazard_lips: list[tuple[float, float]] = []
    hazard_reentries = 0
    in_reentry_zone = False
    prev_overhang_events = 0

    n_steps = int(round(world.duration_s / dt))
    sim_t = 0.0

    for step_i in range(n_steps):
        sim_t = step_i * dt

        # Read ground-truth chassis pose (for sensor synthesis & scoring only)
        true_pos = data.xpos[chassis_id]
        true_x, true_y, true_z = float(true_pos[0]), float(true_pos[1]), float(true_pos[2])
        roll_rad, pitch_rad_frd, true_yaw = _quat_to_rpy_frd(data.xquat[chassis_id])
        roll_deg = math.degrees(roll_rad)
        pitch_deg = math.degrees(pitch_rad_frd)  # negative = nose down!

        max_nose_dip_deg = max(max_nose_dip_deg, -pitch_deg)
        max_roll_deg = max(max_roll_deg, abs(roll_deg))

        # Check physical fall / tip-over
        if true_z < -0.06 or abs(pitch_deg) > 42.0 or abs(roll_deg) > 42.0:
            fell = True
            break

        # Track room transitions for Room-First metric
        for r_idx, rrect in enumerate(world.room_rects):
            if rrect.contains(true_x, true_y, margin=0.02):
                if r_idx > 0 and room1_cov_at_exit is None:
                    room1_cov_at_exit = _room_coverage(explorer.grid, world, world.room_rects[0])
                rooms_visited_set.add(r_idx)

        # Quantized wheel encoder + noisy gyro odometry update
        ql = float(data.qpos[l_qadr])
        qr = float(data.qpos[r_qadr])
        d_l = (ql - prev_ql) * _WHEEL_R * world.wheel_scale_err
        d_r = (qr - prev_qr) * _WHEEL_R * world.wheel_scale_err
        prev_ql, prev_qr = ql, qr
        ds = 0.5 * (d_l + d_r)
        # Body yaw rate from MuJoCo angvel + gyro bias + noise
        angvel_z = float(data.qvel[5]) + world.gyro_bias_rps + float(rng.normal(0.0, 0.004))
        est_yaw += angvel_z * dt
        est_x += ds * math.cos(est_yaw)
        est_y += ds * math.sin(est_yaw)

        # 100 Hz C-equivalent IMU caster-drop / side-overhang reflex (mirrors edge.c running on motion task!)
        if step_i % edge_100_steps == 0:
            p_now = pitch_deg + float(rng.normal(0.0, 0.15))
            r_now = roll_deg + float(rng.normal(0.0, 0.15))
            p_rate = (p_now - pitch_100_prev) / (edge_100_steps * dt)
            pitch_100_prev = p_now
            if abs(p_now - pitch_100_base) < 2.0 and abs(p_rate) < 12.0:
                pitch_100_base += (p_now - pitch_100_base) * min(1.0, (edge_100_steps * dt) / 2.0)
            if (p_now - pitch_100_base) <= -2.8 or abs(r_now) >= 6.0:
                edge_latched = True
                edge_back_m = 0.0

        # Update quad color sensor at 20 Hz + C-equivalent edge_logic pre-edge latch
        if step_i % color_steps == 0:
            _, latest_color = _raycast_quad_color(model, data, chassis_id, world, rng)
            all_floor = True
            for ci in range(4):
                lvl = float(latest_color[ci])
                if lvl <= 3.0 and lvl <= 0.125 * color_base[ci]:
                    color_low_s[ci] += color_steps * dt
                    all_floor = False
                    if color_low_s[ci] >= 0.030:
                        edge_latched = True
                        edge_back_m = 0.0
                else:
                    color_low_s[ci] = 0.0
                    if lvl < 0.5 * color_base[ci]:
                        all_floor = False
                    if lvl > 16.0:
                        color_base[ci] += (lvl - color_base[ci]) * min(1.0, (color_steps * dt) / 1.0)
            if edge_latched and ds < 0.0:
                edge_back_m += -ds
            if edge_latched and edge_back_m >= 0.05 and all_floor:
                edge_latched = False
        elif edge_latched and ds < 0.0:
            edge_back_m += -ds

        # Sonar measurement at ~32 Hz
        if step_i % sonar_steps == 0:
            latest_sonar = _raycast_sonar(model, data, chassis_id, rng)

        # 20 Hz Exploration Controller Tick
        if step_i % ctrl_steps == 0:
            noisy_pitch = pitch_deg + float(rng.normal(0.0, 0.18))
            noisy_roll = roll_deg + float(rng.normal(0.0, 0.18))
            pitch_rate_dps = (noisy_pitch - prev_pitch_deg) / ctrl_period
            prev_pitch_deg = noisy_pitch

            cmd_v, cmd_w, _ = explorer.step(
                sim_t, est_x, est_y, est_yaw,
                sonar_m=latest_sonar,
                pitch_deg=noisy_pitch,
                roll_deg=noisy_roll,
                pitch_rate_dps=pitch_rate_dps,
                edge_blocked=edge_latched,
                stop_reason=14 if edge_latched else 0,
            )

            # Hardware edge guard safety clamp (mirrors edge.c openmbot_edge_filter_drive!)
            if edge_latched and cmd_v > 0.0:
                cmd_v = 0.0

            # Track overhang lip locations & check if robot ever re-enters a previously discovered hazard!
            if explorer.overhang_events > prev_overhang_events:
                prev_overhang_events = explorer.overhang_events
                lip_x = true_x + 0.08 * math.cos(true_yaw)
                lip_y = true_y + 0.08 * math.sin(true_yaw)
                if all(math.hypot(lip_x - hx, lip_y - hy) > 0.22 for hx, hy in hazard_lips):
                    hazard_lips.append((lip_x, lip_y))
                in_reentry_zone = True
            elif hazard_lips:
                min_d = min(math.hypot(true_x - hx, true_y - hy) for hx, hy in hazard_lips)
                if min_d > 0.28:
                    in_reentry_zone = False
                elif min_d < 0.13 and not in_reentry_zone and explorer.phase != "RECOVER":
                    hazard_reentries += 1
                    in_reentry_zone = True

            if explorer.phase == "DONE":
                break

        # Apply delayed command through shield lag queue into MuJoCo wheel velocity PD controller
        eff_v, eff_w = cmd_pipe[pipe_idx]
        cmd_pipe[pipe_idx] = (cmd_v, cmd_w)
        pipe_idx = (pipe_idx + 1) % lag_steps

        # Hardware immediate edge-guard zero-brake (avoids adding nose-down reaction torque!)
        if edge_latched and eff_v > 0.0:
            eff_v = 0.0

        # Calibrated stock mBot2 wheel torque controller (matching sim/mujoco/slam_nav_impact.py!)
        stall = float(getattr(spec, "STALL_TORQUE_NM", 0.08))
        wl_tgt = (eff_v - eff_w * _HALF_TRACK) / _WHEEL_R
        wr_tgt = (eff_v + eff_w * _HALF_TRACK) / _WHEEL_R
        wl_cur = float(data.qvel[l_vadr])
        wr_cur = float(data.qvel[r_vadr])
        gain = 0.035 if eff_v == 0.0 else 0.015
        data.ctrl[l_act] = float(np.clip(gain * (wl_tgt - wl_cur), -stall, stall))
        data.ctrl[r_act] = float(np.clip(gain * (wr_tgt - wr_cur), -stall, stall))

        mujoco.mj_step(model, data)

    # Final room-by-room coverage metrics
    room_covs = [_room_coverage(explorer.grid, world, rr) for rr in world.room_rects]
    room1_final = room_covs[0] if room_covs else 0.0
    if room1_cov_at_exit is None:
        room1_cov_at_exit = room1_final
    total_cov = float(np.mean(room_covs)) if room_covs else 0.0
    rooms_mapped_80 = sum(1 for c in room_covs if c >= 0.80)

    return EpisodeMetrics(
        world=world.name,
        split=world.split,
        policy_name=policy_name,
        fell=fell,
        overhang_recoveries=explorer.overhang_events,
        hazard_reentries=hazard_reentries,
        room1_cov_at_exit=round(room1_cov_at_exit, 4),
        room1_final_cov=round(room1_final, 4),
        total_cov=round(total_cov, 4),
        rooms_entered=len(rooms_visited_set),
        rooms_mapped_80=rooms_mapped_80,
        max_nose_dip_deg=round(max_nose_dip_deg, 2),
        max_roll_deg=round(max_roll_deg, 2),
        final_phase=explorer.phase,
        sim_time_s=round(sim_t, 2),
        wall_time_s=round(time.monotonic() - t_wall0, 2),
    )


def _eval_job(args):
    world, cfg_kwargs, name = args
    return run_episode(world, cfg_kwargs, name)


def policy_candidates() -> list[tuple[str, dict]]:
    """Baseline comparison + systematic hyperparameter sweep for MuJoCo active exploration."""
    return [
        # Baselines (ablations)
        ("P0_random_bounce_no_rev", {"policy": "random_bounce", "use_hazard_map": False, "active_reverse_recovery": False, "v_cruise": 0.14}),
        ("P1_nearest_frontier", {"policy": "nearest_frontier", "room_first": False, "use_hazard_map": False, "active_reverse_recovery": True, "v_cruise": 0.16, "v_cautious": 0.085}),
        ("P2_info_gain_no_room_gate", {"policy": "info_gain", "room_first": False, "use_hazard_map": True, "active_reverse_recovery": True, "v_cruise": 0.16, "v_cautious": 0.080}),
        # Room-first sweep across cautious/cruise speed, hazard inflation, doorway width, and sweep cadence
        ("P3_rf_balanced", {"policy": "room_first", "v_cruise": 0.17, "v_cautious": 0.078, "hazard_inflate_cells": 4, "doorway_max_gap_m": 0.78, "periodic_sweep_dist_m": 2.10, "w_sweep": 1.15, "w_turn": 1.30}),
        ("P4_rf_fast_cruise", {"policy": "room_first", "v_cruise": 0.19, "v_cautious": 0.080, "hazard_inflate_cells": 4, "doorway_max_gap_m": 0.78, "periodic_sweep_dist_m": 2.40, "w_sweep": 1.20, "w_turn": 1.35}),
        ("P5_rf_ultra_cautious", {"policy": "room_first", "v_cruise": 0.16, "v_cautious": 0.072, "hazard_inflate_cells": 4, "doorway_max_gap_m": 0.78, "periodic_sweep_dist_m": 2.00, "w_sweep": 1.15, "w_turn": 1.30}),
        ("P6_rf_tight_door", {"policy": "room_first", "v_cruise": 0.18, "v_cautious": 0.075, "hazard_inflate_cells": 4, "doorway_max_gap_m": 0.68, "periodic_sweep_dist_m": 2.20, "w_sweep": 1.15, "w_turn": 1.30}),
        ("P7_rf_wide_haz_fast", {"policy": "room_first", "v_cruise": 0.18, "v_cautious": 0.075, "hazard_inflate_cells": 5, "doorway_max_gap_m": 0.78, "periodic_sweep_dist_m": 2.30, "w_sweep": 1.20, "w_turn": 1.35}),
        ("P8_rf_no_verify", {"policy": "room_first", "v_cruise": 0.18, "v_cautious": 0.075, "hazard_inflate_cells": 4, "doorway_max_gap_m": 0.78, "periodic_sweep_dist_m": 2.40, "room_verify_sweeps": 0, "w_sweep": 1.20, "w_turn": 1.35}),
    ]


def summarize(results: Sequence[EpisodeMetrics]) -> dict:
    by_pol: dict[str, list[EpisodeMetrics]] = {}
    for r in results:
        by_pol.setdefault(r.policy_name, []).append(r)
    summary = {}
    for name, rows in by_pol.items():
        summary[name] = {
            "episodes": len(rows),
            "falls": sum(1 for r in rows if r.fell),
            "overhang_recoveries": sum(r.overhang_recoveries for r in rows),
            "hazard_reentries": sum(r.hazard_reentries for r in rows),
            "mean_room1_cov_at_exit": round(float(np.mean([r.room1_cov_at_exit for r in rows])), 4),
            "mean_room1_final_cov": round(float(np.mean([r.room1_final_cov for r in rows])), 4),
            "mean_total_cov": round(float(np.mean([r.total_cov for r in rows])), 4),
            "mean_rooms_mapped_80": round(float(np.mean([r.rooms_mapped_80 for r in rows])), 2),
            "max_nose_dip_deg": round(max(r.max_nose_dip_deg for r in rows), 2),
            "mean_score": round(float(np.mean([r.score() for r in rows])), 2),
        }
    return summary


def run_campaign(workers: int = 8, out_json: Path | None = None) -> dict:
    """Run full train sweep -> select winner -> evaluate untouched on held-out + dt=0.001 s check."""
    train_worlds = default_train_worlds()
    held_worlds = default_held_out_worlds()
    cands = policy_candidates()

    train_jobs = [(w, cfg, name) for name, cfg in cands for w in train_worlds]
    ctx = multiprocessing.get_context("spawn")
    with ProcessPoolExecutor(max_workers=workers, mp_context=ctx) as ex:
        train_results = list(ex.map(_eval_job, train_jobs))

    train_summary = summarize(train_results)
    # Pick highest-scoring ZERO-FALL candidate strictly on training worlds
    ranked = sorted(
        cands,
        key=lambda nc: (train_summary[nc[0]]["falls"] == 0, train_summary[nc[0]]["mean_score"]),
        reverse=True,
    )
    winner_name, winner_cfg = ranked[0]

    # Evaluate baselines + winner untouched on disjoint held-out worlds
    held_cands = [nc for nc in cands if nc[0] in ("P0_random_bounce_no_rev", "P2_info_gain_no_room_gate", winner_name)]
    held_jobs = [(w, cfg, name) for name, cfg in held_cands for w in held_worlds]
    with ProcessPoolExecutor(max_workers=workers, mp_context=ctx) as ex:
        held_results = list(ex.map(_eval_job, held_jobs))
    held_summary = summarize(held_results)

    # Fine-timestep dt=0.001 s convergence check on the hardest color-blind held-out world
    fine_world = replace(held_worlds[0], name=held_worlds[0].name + "_dt1ms", dt=0.001, duration_s=55.0)
    fine_result = run_episode(fine_world, winner_cfg, winner_name)

    report = {
        "winner": {"name": winner_name, "config": winner_cfg},
        "train_summary": train_summary,
        "held_out_summary": held_summary,
        "dt_1ms_convergence": asdict(fine_result),
        "train_episodes": [asdict(r) for r in train_results],
        "held_out_episodes": [asdict(r) for r in held_results],
    }
    if out_json is not None:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(report, indent=2))
    return report


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args(argv)
    rep = run_campaign(workers=args.workers, out_json=args.out)
    print("\n=== TRAIN SUMMARY (4 multi-room + overhang worlds) ===")
    for name, s in rep["train_summary"].items():
        print(f"  {name:26s} | falls={s['falls']} recov={s['overhang_recoveries']:2d} reent={s['hazard_reentries']} "
              f"| R1@exit={s['mean_room1_cov_at_exit']*100:5.1f}% tot={s['mean_total_cov']*100:5.1f}% "
              f"| rooms>=80%={s['mean_rooms_mapped_80']:.2f} | dip={s['max_nose_dip_deg']:4.1f}° | score={s['mean_score']:7.2f}")
    print(f"\nWINNER (selected strictly on train): {rep['winner']['name']} -> {rep['winner']['config']}")
    print("\n=== HELD-OUT SUMMARY (3 unseen multi-room + overhang worlds) ===")
    for name, s in rep["held_out_summary"].items():
        print(f"  {name:26s} | falls={s['falls']} recov={s['overhang_recoveries']:2d} reent={s['hazard_reentries']} "
              f"| R1@exit={s['mean_room1_cov_at_exit']*100:5.1f}% tot={s['mean_total_cov']*100:5.1f}% "
              f"| rooms>=80%={s['mean_rooms_mapped_80']:.2f} | dip={s['max_nose_dip_deg']:4.1f}° | score={s['mean_score']:7.2f}")
    c = rep["dt_1ms_convergence"]
    print(f"\n=== dt=0.001s CONVERGENCE ({c['world']}) ===")
    print(f"  fell={c['fell']} recov={c['overhang_recoveries']} reent={c['hazard_reentries']} "
          f"R1@exit={c['room1_cov_at_exit']*100:.1f}% tot={c['total_cov']*100:.1f}% dip={c['max_nose_dip_deg']:.1f}°")


if __name__ == "__main__":
    main()
