"""Parallel 3D MuJoCo training, MAP-Elites/ES search, and FP32 distillation for SafeActiveExplorer.

Trains and compares compact FP32 exploration policies strictly INSIDE the deterministic overhang/caster-drop
safety shield and room-first doorway gate of firmware/core/explore.py:
  - E0: Classical tuned SafeActiveExplorer + AdaptiveHybridMap baseline
  - E1: Learned NBV frontier scorer + active partial/full sweep trigger (linear 25p & MLP 181p)
  - E2: E1 + learned local tight-doorway & clutter maneuvering controller inside v_cap safety shield
  - Distilled FP32 students (Linear / Tiny / Small) validated on 5 disjoint unseen held-out worlds
    + dt=0.001 s physics convergence + high-lag/drift stress.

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
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from firmware.core.explore import ExploreConfig, PHASE_SWEEP, SafeActiveExplorer
from firmware.core.explore_policy_fp32 import (
    ExplorePolicyFP32,
    LOCAL_IN,
    NBV_IN,
    SWEEP_IN,
    classical_warm_start_linear,
    e1_linear_25p_policy,
)
from sim.mujoco.active_explore import (
    RectBox,
    _QUAD_X,
    _QUAD_Y,
    _SLAB_THICK,
    _WALL_H,
    _WHEEL_R,
    _quat_to_rpy_frd,
    _wall_seg,
)
from sim.mujoco.robot_model import node, stock_model


@dataclass(frozen=True)
class CylPost:
    x: float
    y: float
    radius: float = 0.035
    height: float = 0.25


@dataclass(frozen=True)
class PolicyWorld:
    name: str
    split: str
    floor_slabs: tuple[RectBox, ...]
    walls: tuple[tuple[float, float, float, float], ...]
    room_rects: tuple[RectBox, ...]
    cylinders: tuple[CylPost, ...] = ()
    start_xyyaw: tuple[float, float, float] = (0.0, 0.0, 0.0)
    shield_lag_s: float = 0.16
    wheel_scale_err: float = 1.015
    gyro_bias_rps: float = 0.003
    duration_s: float = 80.0
    dt: float = 0.002
    seed: int = 501


def build_training_suite() -> tuple[PolicyWorld, ...]:
    """8 diverse multi-room + clutter + tight-doorway + overhang training worlds."""
    t1 = PolicyWorld(
        name="T1_2room_south_balcony_clutter",
        split="train",
        floor_slabs=(RectBox(-0.85, 0.65, -0.58, 0.85), RectBox(0.65, 2.05, -0.80, 0.85)),
        walls=(
            _wall_seg(-0.85, -0.58, -0.85, 0.85),
            _wall_seg(-0.85, 0.85, 2.05, 0.85),
            _wall_seg(2.05, -0.80, 2.05, 0.85),
            _wall_seg(0.65, -0.80, 2.05, -0.80),
            _wall_seg(0.65, -0.80, 0.65, -0.26),
            _wall_seg(0.65, 0.26, 0.65, 0.85),
        ),
        room_rects=(RectBox(-0.80, 0.60, -0.53, 0.80), RectBox(0.70, 2.00, -0.75, 0.80)),
        cylinders=(CylPost(-0.35, 0.35, 0.035), CylPost(1.30, 0.32, 0.035), CylPost(1.35, -0.30, 0.035)),
        start_xyyaw=(-0.20, 0.15, 0.0),
        duration_s=80.0, seed=501,
    )
    t2 = PolicyWorld(
        name="T2_2room_north_cliff_posts",
        split="train",
        floor_slabs=(RectBox(-0.80, 0.65, -0.80, 0.55), RectBox(0.65, 2.00, -0.80, 0.80)),
        walls=(
            _wall_seg(-0.80, -0.80, -0.80, 0.55),
            _wall_seg(-0.80, -0.80, 2.00, -0.80),
            _wall_seg(2.00, -0.80, 2.00, 0.80),
            _wall_seg(0.65, 0.80, 2.00, 0.80),
            _wall_seg(0.65, -0.80, 0.65, -0.28),
            _wall_seg(0.65, 0.24, 0.65, 0.80),
        ),
        room_rects=(RectBox(-0.75, 0.60, -0.75, 0.50), RectBox(0.70, 1.95, -0.75, 0.75)),
        cylinders=(CylPost(-0.28, -0.28, 0.035), CylPost(0.15, -0.35, 0.035), CylPost(1.25, 0.22, 0.035)),
        start_xyyaw=(-0.15, -0.15, 1.4),
        duration_s=80.0, seed=502,
    )
    t3 = PolicyWorld(
        name="T3_2room_stairwell_pillar",
        split="train",
        floor_slabs=(
            RectBox(-0.85, 0.65, -0.80, 0.35),
            RectBox(-0.25, 0.65, 0.35, 0.85),
            RectBox(0.65, 1.90, -0.80, 0.85),
        ),
        walls=(
            _wall_seg(-0.85, -0.80, -0.85, 0.35),
            _wall_seg(-0.85, -0.80, 1.90, -0.80),
            _wall_seg(-0.25, 0.85, 1.90, 0.85),
            _wall_seg(0.65, -0.80, 0.65, -0.26),
            _wall_seg(0.65, 0.28, 0.65, 0.85),
            (-0.15, -0.25, 0.10, 0.10),
        ),
        room_rects=(RectBox(-0.80, 0.60, -0.75, 0.80), RectBox(0.70, 1.85, -0.75, 0.80)),
        cylinders=(CylPost(1.22, -0.25, 0.035),),
        start_xyyaw=(0.05, -0.05, 2.2),
        duration_s=80.0, seed=503,
    )
    t4 = PolicyWorld(
        name="T4_3room_l_floorplan_cliff",
        split="train",
        floor_slabs=(
            RectBox(-0.75, 0.55, -0.65, 0.65),
            RectBox(0.55, 1.80, -0.65, 0.65),
            RectBox(0.55, 1.80, 0.65, 1.85),
        ),
        walls=(
            _wall_seg(-0.75, -0.65, -0.75, 0.65),
            _wall_seg(-0.75, -0.65, 1.80, -0.65),
            _wall_seg(-0.75, 0.65, 0.55, 0.65),
            _wall_seg(0.55, 0.65, 0.55, 1.85),
            _wall_seg(0.55, 1.85, 1.80, 1.85),
            _wall_seg(1.80, 0.65, 1.80, 1.85),
            _wall_seg(0.55, -0.65, 0.55, -0.26),
            _wall_seg(0.55, 0.28, 0.55, 0.65),
            _wall_seg(0.55, 0.65, 0.90, 0.65),
            _wall_seg(1.44, 0.65, 1.80, 0.65),
        ),
        room_rects=(
            RectBox(-0.70, 0.50, -0.60, 0.60),
            RectBox(0.60, 1.75, -0.60, 0.60),
            RectBox(0.60, 1.75, 0.70, 1.80),
        ),
        start_xyyaw=(-0.15, 0.0, 0.0),
        duration_s=95.0, seed=504,
    )
    t5 = PolicyWorld(
        name="T5_2room_tight_door_48cm",
        split="train",
        floor_slabs=(RectBox(-0.80, 0.60, -0.72, 0.72), RectBox(0.60, 1.95, -0.72, 0.72)),
        walls=(
            _wall_seg(-0.80, -0.72, -0.80, 0.72),
            _wall_seg(-0.80, -0.72, 1.95, -0.72),
            _wall_seg(-0.80, 0.72, 1.95, 0.72),
            # Tight 48 cm doorway at x=0.60, y in [-0.24, +0.24] + east overhang cliff!
            _wall_seg(0.60, -0.72, 0.60, -0.24),
            _wall_seg(0.60, 0.24, 0.60, 0.72),
        ),
        room_rects=(RectBox(-0.75, 0.55, -0.67, 0.67), RectBox(0.65, 1.90, -0.67, 0.67)),
        cylinders=(CylPost(-0.22, 0.28, 0.032), CylPost(0.08, -0.32, 0.032), CylPost(1.18, 0.25, 0.032)),
        start_xyyaw=(-0.25, -0.05, -0.6),
        duration_s=80.0, seed=505,
    )
    t6 = PolicyWorld(
        name="T6_3room_corridor_posts",
        split="train",
        floor_slabs=(
            RectBox(-0.75, 0.55, -0.62, 0.62),
            RectBox(0.55, 1.75, -0.62, 0.62),
            RectBox(0.55, 1.75, -1.78, -0.62),
        ),
        walls=(
            _wall_seg(-0.75, -0.62, -0.75, 0.62),
            _wall_seg(-0.75, 0.62, 1.75, 0.62),
            _wall_seg(-0.75, -0.62, 0.55, -0.62),
            _wall_seg(0.55, -1.78, 0.55, -0.62),
            _wall_seg(0.55, -1.78, 1.75, -1.78),
            _wall_seg(1.75, -1.78, 1.75, -0.62),  # R2 east is open cliff!
            _wall_seg(0.55, -0.62, 0.55, -0.26),
            _wall_seg(0.55, 0.28, 0.55, 0.62),
            _wall_seg(0.55, -0.62, 0.88, -0.62),
            _wall_seg(1.42, -0.62, 1.75, -0.62),
        ),
        room_rects=(
            RectBox(-0.70, 0.50, -0.57, 0.57),
            RectBox(0.60, 1.70, -0.57, 0.57),
            RectBox(0.60, 1.70, -1.73, -0.67),
        ),
        cylinders=(CylPost(-0.20, -0.22, 0.032), CylPost(1.12, 0.24, 0.032)),
        start_xyyaw=(-0.10, 0.12, 1.8),
        duration_s=95.0, seed=506,
    )
    t7 = PolicyWorld(
        name="T7_2room_asymmetric_balcony",
        split="train",
        floor_slabs=(RectBox(-0.80, 0.60, -0.60, 0.80), RectBox(0.60, 1.95, -0.75, 0.80)),
        walls=(
            _wall_seg(-0.80, -0.60, -0.80, 0.80),
            _wall_seg(-0.80, 0.80, 1.95, 0.80),
            _wall_seg(1.95, -0.75, 1.95, 0.80),
            _wall_seg(0.60, -0.75, 1.95, -0.75),
            # Asymmetric doorway shifted south: y in [-0.48, +0.06]
            _wall_seg(0.60, -0.75, 0.60, -0.48),
            _wall_seg(0.60, 0.06, 0.60, 0.80),
        ),
        room_rects=(RectBox(-0.75, 0.55, -0.55, 0.75), RectBox(0.65, 1.90, -0.70, 0.75)),
        cylinders=(CylPost(-0.45, 0.45, 0.038), CylPost(1.25, 0.35, 0.038)),
        start_xyyaw=(-0.15, 0.25, -2.1),
        duration_s=80.0, seed=507,
    )
    t8 = PolicyWorld(
        name="T8_2room_cutout_obstacles",
        split="train",
        floor_slabs=(
            RectBox(-0.80, 0.12, -0.78, 0.78),
            RectBox(0.12, 0.65, -0.35, 0.78),
            RectBox(0.65, 1.98, -0.78, 0.78),
        ),
        walls=(
            _wall_seg(-0.80, -0.78, -0.80, 0.78),
            _wall_seg(-0.80, 0.78, 1.98, 0.78),
            _wall_seg(-0.80, -0.78, 0.12, -0.78),
            _wall_seg(0.65, -0.78, 1.98, -0.78),
            _wall_seg(1.98, -0.78, 1.98, 0.78),
            _wall_seg(0.65, -0.78, 0.65, -0.14),
            _wall_seg(0.65, 0.40, 0.65, 0.78),
        ),
        room_rects=(RectBox(-0.75, 0.60, -0.73, 0.73), RectBox(0.70, 1.93, -0.73, 0.73)),
        cylinders=(CylPost(-0.35, 0.30, 0.035), CylPost(1.30, 0.12, 0.035), CylPost(1.30, -0.36, 0.035)),
        start_xyyaw=(-0.22, -0.22, 0.7),
        duration_s=80.0, seed=508,
    )
    return (t1, t2, t3, t4, t5, t6, t7, t8)


def build_heldout_suite() -> tuple[PolicyWorld, ...]:
    """5 disjoint unseen multi-room + clutter + tight-doorway + stress held-out worlds."""
    h1 = PolicyWorld(
        name="H1_asymmetric_cliff_pillar",
        split="held_out",
        floor_slabs=(RectBox(-0.85, 0.60, -0.55, 0.85), RectBox(0.60, 2.00, -0.80, 0.85)),
        walls=(
            _wall_seg(-0.85, -0.55, -0.85, 0.85),
            _wall_seg(-0.85, 0.85, 2.00, 0.85),
            _wall_seg(2.00, -0.80, 2.00, 0.85),
            _wall_seg(0.60, -0.80, 2.00, -0.80),
            _wall_seg(0.60, -0.80, 0.60, 0.06),
            _wall_seg(0.60, 0.60, 0.60, 0.85),
            (1.30, -0.25, 0.10, 0.10),
        ),
        room_rects=(RectBox(-0.80, 0.55, -0.50, 0.80), RectBox(0.65, 1.95, -0.75, 0.80)),
        cylinders=(CylPost(-0.45, 0.48, 0.030),),
        start_xyyaw=(-0.25, 0.25, -1.2),
        wheel_scale_err=1.025, gyro_bias_rps=-0.004,
        duration_s=85.0, seed=601,
    )
    h2 = PolicyWorld(
        name="H2_3room_dual_overhang",
        split="held_out",
        floor_slabs=(
            RectBox(-0.75, 0.55, -0.60, 0.65),
            RectBox(0.55, 1.85, -0.60, 0.65),
            RectBox(0.55, 1.85, 0.65, 1.80),
        ),
        walls=(
            _wall_seg(-0.75, -0.60, 0.55, -0.60),
            _wall_seg(-0.75, 0.65, 0.55, 0.65),
            _wall_seg(0.55, 0.65, 0.55, 1.80),
            _wall_seg(0.55, 1.80, 1.85, 1.80),
            _wall_seg(1.85, -0.60, 1.85, 1.80),
            _wall_seg(0.55, -0.60, 0.55, -0.26),
            _wall_seg(0.55, 0.28, 0.55, 0.65),
            _wall_seg(0.55, 0.65, 0.90, 0.65),
            _wall_seg(1.44, 0.65, 1.85, 0.65),
        ),
        room_rects=(
            RectBox(-0.70, 0.50, -0.55, 0.60),
            RectBox(0.60, 1.80, -0.55, 0.60),
            RectBox(0.60, 1.80, 0.70, 1.75),
        ),
        cylinders=(CylPost(1.20, 1.25, 0.032),),
        start_xyyaw=(-0.10, 0.05, 3.0),
        wheel_scale_err=0.985, gyro_bias_rps=0.004,
        duration_s=95.0, seed=602,
    )
    h3 = PolicyWorld(
        name="H3_cutout_clutter_posts",
        split="held_out",
        floor_slabs=(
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
            _wall_seg(0.65, -0.80, 0.65, -0.12),
            _wall_seg(0.65, 0.42, 0.65, 0.80),
            (-0.32, 0.30, 0.10, 0.10),
        ),
        room_rects=(RectBox(-0.75, 0.60, -0.75, 0.75), RectBox(0.70, 1.95, -0.75, 0.75)),
        cylinders=(CylPost(1.32, 0.12, 0.032), CylPost(1.25, -0.35, 0.032)),
        start_xyyaw=(-0.20, -0.25, -0.5),
        duration_s=85.0, seed=603,
    )
    h4 = PolicyWorld(
        name="H4_tight_46cm_dual_door_3room",
        split="held_out",
        floor_slabs=(
            RectBox(-0.75, 0.55, -0.62, 0.62),
            RectBox(0.55, 1.78, -0.62, 0.62),
            RectBox(0.55, 1.78, 0.62, 1.78),
        ),
        walls=(
            _wall_seg(-0.75, -0.62, -0.75, 0.62),
            _wall_seg(-0.75, -0.62, 1.78, -0.62),
            _wall_seg(-0.75, 0.62, 0.55, 0.62),
            _wall_seg(0.55, 0.62, 0.55, 1.78),
            _wall_seg(0.55, 1.78, 1.78, 1.78),
            _wall_seg(1.78, 0.62, 1.78, 1.78),  # R2 east open cliff!
            # Tight 46 cm doorways!
            _wall_seg(0.55, -0.62, 0.55, -0.23),
            _wall_seg(0.55, 0.23, 0.55, 0.62),
            _wall_seg(0.55, 0.62, 0.92, 0.62),
            _wall_seg(1.38, 0.62, 1.78, 0.62),
        ),
        room_rects=(
            RectBox(-0.70, 0.50, -0.57, 0.57),
            RectBox(0.60, 1.73, -0.57, 0.57),
            RectBox(0.60, 1.73, 0.67, 1.73),
        ),
        cylinders=(CylPost(-0.22, -0.22, 0.032), CylPost(1.18, 1.20, 0.032)),
        start_xyyaw=(-0.15, 0.10, -1.8),
        duration_s=95.0, seed=604,
    )
    h5 = PolicyWorld(
        name="H5_stress_lag210ms_high_drift",
        split="held_out",
        floor_slabs=(RectBox(-0.82, 0.62, -0.56, 0.80), RectBox(0.62, 1.98, -0.78, 0.80)),
        walls=(
            _wall_seg(-0.82, -0.56, -0.82, 0.80),
            _wall_seg(-0.82, 0.80, 1.98, 0.80),
            _wall_seg(1.98, -0.78, 1.98, 0.80),
            _wall_seg(0.62, -0.78, 1.98, -0.78),
            _wall_seg(0.62, -0.78, 0.62, -0.25),
            _wall_seg(0.62, 0.25, 0.62, 0.80),
        ),
        room_rects=(RectBox(-0.77, 0.57, -0.51, 0.75), RectBox(0.67, 1.93, -0.73, 0.75)),
        cylinders=(CylPost(-0.28, 0.30, 0.034), CylPost(1.28, -0.24, 0.034)),
        start_xyyaw=(-0.18, 0.12, 0.9),
        shield_lag_s=0.21, wheel_scale_err=1.032, gyro_bias_rps=-0.007,
        duration_s=85.0, seed=605,
    )
    return (h1, h2, h3, h4, h5)


def _build_policy_mjcf(world: PolicyWorld):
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
        cx, cy = 0.5 * (slab.x0 + slab.x1), 0.5 * (slab.y0 + slab.y1)
        hx, hy = 0.5 * (slab.x1 - slab.x0), 0.5 * (slab.y1 - slab.y0)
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
    for idx, cyl in enumerate(world.cylinders):
        hz = 0.5 * cyl.height
        node(
            wb, "geom", name=f"cyl_{idx}", type="cylinder",
            pos=(cyl.x, cyl.y, hz), size=(cyl.radius, hz),
            group=0, priority=0, contype=1, conaffinity=2,
            friction=(0.50, 0.002, 0.00005), rgba=(0.72, 0.48, 0.28, 1),
        )
    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    x0, y0, yaw0 = world.start_xyyaw
    for cyl in world.cylinders:
        assert math.hypot(cyl.x - x0, cyl.y - y0) >= cyl.radius + 0.14, f"{world.name}: cylinder overlaps robot spawn!"
    chassis.set("pos", f"{x0} {y0} {_WHEEL_R + 0.0002}")
    chassis.set("quat", f"{math.cos(0.5 * yaw0)} 0 0 {math.sin(0.5 * yaw0)}")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)


def _precompute_room_points(world: PolicyWorld, step: float = 0.06) -> list[list[tuple[float, float]]]:
    rooms_pts = []
    for rect in world.room_rects:
        pts = []
        y = rect.y0 + 0.5 * step
        while y <= rect.y1:
            x = rect.x0 + 0.5 * step
            while x <= rect.x1:
                if any(s.contains(x, y, margin=0.07) for s in world.floor_slabs):
                    in_obs = any(abs(x - cx) <= hx + 0.08 and abs(y - cy) <= hy + 0.08 for cx, cy, hx, hy in world.walls)
                    if not in_obs:
                        in_obs = any(math.hypot(x - c.x, y - c.y) <= c.radius + 0.07 for c in world.cylinders)
                    if not in_obs:
                        pts.append((x, y))
                x += step
            y += step
        rooms_pts.append(pts)
    return rooms_pts


def _room_cov_pts(grid, pts: list[tuple[float, float]]) -> float:
    if not pts:
        return 1.0
    known = 0
    for x, y in pts:
        if grid.get(*grid.world_to_cell(x, y)) != 0:
            known += 1
    return known / float(len(pts))


def run_policy_episode(world: PolicyWorld, policy_dict: dict | None,
                       record_trace: bool = False) -> tuple[dict, dict | None]:
    """Run one complete closed-loop 3D MuJoCo episode for E0 (policy_dict=None) or an ExplorePolicyFP32."""
    rng = np.random.default_rng(world.seed)
    model = _build_policy_mjcf(world)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    chassis_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    l_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_hinge")
    r_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_hinge")
    l_qadr, r_qadr = int(model.jnt_qposadr[l_joint]), int(model.jnt_qposadr[r_joint])
    l_vadr, r_vadr = int(model.jnt_dofadr[l_joint]), int(model.jnt_dofadr[r_joint])
    l_act = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_motor")
    r_act = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_motor")
    robot_bodies = {i for i in range(1, model.nbody)}

    pol = ExplorePolicyFP32.from_dict(policy_dict) if policy_dict is not None else None
    trace = {"nbv": [], "sweep": [], "local": []} if record_trace else None
    explorer = SafeActiveExplorer(
        ExploreConfig(use_hybrid_map=True, use_learned_policy=(policy_dict is not None)),
        origin_xy=(world.start_xyyaw[0], world.start_xyyaw[1]),
        policy_model=pol,
        teacher_trace=trace,
    )

    wheel_r = _WHEEL_R
    track_m = 0.114
    est_x, est_y, est_yaw = world.start_xyyaw
    prev_ql, prev_qr = float(data.qpos[l_qadr]), float(data.qpos[r_qadr])
    sonar_m: float | None = None
    last_sonar_t = -1.0
    last_quad_t = -1.0
    last_ctrl_t = -1.0
    last_bump_t = -1.0
    quad_void = False
    cmd_v, cmd_w = 0.0, 0.0
    lag_steps = max(1, int(round(world.shield_lag_s / world.dt)))
    cmd_queue = [(0.0, 0.0)] * lag_steps

    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    gid = np.array([-1], dtype=np.int32)
    room_pts = _precompute_room_points(world, step=explorer.grid.cell_m)

    fell = False
    max_dip_deg = 0.0
    hazard_spots: list[tuple[float, float]] = []
    hazard_reentries = 0
    in_overhang = False
    r1_cov_at_exit: float | None = None
    time_to_r1_85: float = world.duration_s
    r1_hit_85 = False
    rooms_entered: set[int] = {0}
    bump_seq = 0
    ctrl_ticks = 0
    sweep_ticks = 0

    n_steps = int(round(world.duration_s / world.dt))
    for step_i in range(n_steps):
        t_s = step_i * world.dt
        pos = data.xpos[chassis_id]
        roll, pitch_frd, yaw = _quat_to_rpy_frd(data.xquat[chassis_id])
        pitch_deg = math.degrees(pitch_frd)
        roll_deg = math.degrees(roll)
        pitch_rate_dps = -math.degrees(float(data.cvel[chassis_id][1]))
        if -pitch_deg > max_dip_deg:
            max_dip_deg = -pitch_deg
        if float(pos[2]) < -0.10:
            fell = True
            break

        ql, qr = float(data.qpos[l_qadr]), float(data.qpos[r_qadr])
        d_l = (ql - prev_ql) * wheel_r * world.wheel_scale_err
        d_r = (qr - prev_qr) * wheel_r * world.wheel_scale_err
        prev_ql, prev_qr = ql, qr
        ds = 0.5 * (d_l + d_r)
        est_yaw += (float(data.cvel[chassis_id][2]) + world.gyro_bias_rps + float(rng.normal(0.0, 0.004))) * world.dt
        est_x += ds * math.cos(est_yaw)
        est_y += ds * math.sin(est_yaw)

        # Track room entry & Room-1 completion at first exit
        tx, ty = float(pos[0]), float(pos[1])
        for ridx, rrect in enumerate(world.room_rects):
            if rrect.contains(tx, ty, margin=0.04):
                if ridx > 0 and r1_cov_at_exit is None:
                    r1_cov_at_exit = _room_cov_pts(explorer.grid, room_pts[0])
                rooms_entered.add(ridx)

        if t_s - last_sonar_t >= 1.0 / 32.0 - 1e-6:
            ca, sa = math.cos(yaw), math.sin(yaw)
            orig = np.array([tx + 0.070 * ca, ty + 0.070 * sa, float(pos[2]) + 0.044], dtype=np.float64)
            best = 999.0
            for off_deg in (-13.0, -6.5, 0.0, 6.5, 13.0):
                a = yaw + math.radians(off_deg)
                d = float(mujoco.mj_ray(model, data, orig, np.array([math.cos(a), math.sin(a), 0.0]), geomgroup, 1, chassis_id, gid))
                if 0.025 <= d <= 3.0 and d < best:
                    best = d
            sonar_m = None if best > 3.0 else max(0.03, best + float(rng.normal(0.0, 0.004 + 0.004 * best)))
            last_sonar_t = t_s

        if t_s - last_quad_t >= 0.025 - 1e-6:
            ca, sa = math.cos(yaw), math.sin(yaw)
            quad_void = False
            for sy_off in _QUAD_Y:
                qx = tx + _QUAD_X * ca - sy_off * sa
                qy = ty + _QUAD_X * sa + sy_off * ca
                if not any(s.contains(qx, qy, margin=0.002) for s in world.floor_slabs):
                    quad_void = True
                    break
            last_quad_t = t_s

        # Detect physical obstacle bump
        bumped = False
        if t_s - last_bump_t >= 0.35:
            for ci in range(data.ncon):
                con = data.contact[ci]
                b1, b2 = int(model.geom_bodyid[con.geom1]), int(model.geom_bodyid[con.geom2])
                if (b1 in robot_bodies) != (b2 in robot_bodies):
                    og = int(con.geom2) if (b1 in robot_bodies) else int(con.geom1)
                    nm = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, og) or ""
                    if not nm.startswith(("floor_slab_", "catch_")):
                        bumped = True
                        bump_seq += 1
                        last_bump_t = t_s
                        break

        edge_blocked = quad_void or (pitch_deg <= -3.2)
        if edge_blocked and not in_overhang:
            in_overhang = True
            if any(math.hypot(tx - hx, ty - hy) < 0.24 for hx, hy in hazard_spots):
                hazard_reentries += 1
            else:
                hazard_spots.append((tx, ty))
        elif not edge_blocked and in_overhang and pitch_deg > -1.5:
            in_overhang = False

        if t_s - last_ctrl_t >= 0.05 - 1e-6:
            last_ctrl_t = t_s
            ctrl_ticks += 1
            pose_std = min(0.028, 0.010 + 0.0002 * t_s)
            cmd_v, cmd_w, st = explorer.step(
                t_s, est_x, est_y, est_yaw,
                sonar_m=sonar_m, pitch_deg=pitch_deg, roll_deg=roll_deg,
                pitch_rate_dps=pitch_rate_dps, edge_blocked=edge_blocked,
                stop_reason=(14 if edge_blocked else 0),
                bump_seq=bump_seq, bump_kind=("STATIC" if bumped else ""),
                pose_std_m=pose_std,
            )
            if st["phase"] == PHASE_SWEEP:
                sweep_ticks += 1
            # Check time to Room 1 >= 85% every 2 s
            if not r1_hit_85 and ctrl_ticks % 40 == 0:
                if _room_cov_pts(explorer.grid, room_pts[0]) >= 0.85:
                    time_to_r1_85 = t_s
                    r1_hit_85 = True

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

    room_covs = [_room_cov_pts(explorer.grid, pts) for pts in room_pts]
    r1_final = room_covs[0]
    if r1_cov_at_exit is None:
        r1_cov_at_exit = r1_final
    total_cov = float(np.mean(room_covs))
    rooms_80 = sum(1 for c in room_covs if c >= 0.80)
    rooms_90 = sum(1 for c in room_covs if c >= 0.90)
    sweep_frac = sweep_ticks / float(max(1, ctrl_ticks))

    if fell:
        score = -1000.0
    else:
        score = (
            150.0 * total_cov
            + 90.0 * r1_cov_at_exit
            + 28.0 * rooms_80
            + 15.0 * rooms_90
            + 18.0 * max(0.0, 1.0 - time_to_r1_85 / world.duration_s)
            - 2.2 * explorer.bump_events
            - 25.0 * hazard_reentries
            - 1.0 * max(0.0, max_dip_deg - 4.0)
        )

    metrics = {
        "world": world.name,
        "split": world.split,
        "fell": fell,
        "overhang_recoveries": explorer.overhang_events,
        "hazard_reentries": hazard_reentries,
        "room1_cov_at_exit": round(r1_cov_at_exit, 4),
        "room1_final_cov": round(r1_final, 4),
        "total_cov": round(total_cov, 4),
        "rooms_mapped_80": rooms_80,
        "rooms_mapped_90": rooms_90,
        "rooms_entered": len(rooms_entered),
        "time_to_r1_85_s": round(time_to_r1_85, 2),
        "bump_events": explorer.bump_events,
        "sweep_frac": round(sweep_frac, 3),
        "max_nose_dip_deg": round(max_dip_deg, 2),
        "score": round(score, 2),
    }
    return metrics, trace


def _worker_eval(args):
    world, pol_dict, rec = args
    return run_policy_episode(world, pol_dict, record_trace=rec)


def eval_policy_suite(pool: ProcessPoolExecutor, worlds: tuple[PolicyWorld, ...],
                      pol_dict: dict | None, record_trace: bool = False) -> tuple[dict, list[dict], dict | None]:
    tasks = [(w, pol_dict, record_trace) for w in worlds]
    outs = list(pool.map(_worker_eval, tasks))
    rows = [o[0] for o in outs]
    merged_trace = None
    if record_trace:
        merged_trace = {"nbv": [], "sweep": [], "local": []}
        for _, tr in outs:
            if tr:
                for k in merged_trace:
                    merged_trace[k].extend(tr[k])
    agg = {
        "episodes": len(rows),
        "falls": sum(1 for r in rows if r["fell"]),
        "hazard_reentries": sum(r["hazard_reentries"] for r in rows),
        "mean_r1_exit": round(float(np.mean([r["room1_cov_at_exit"] for r in rows])), 4),
        "mean_total_cov": round(float(np.mean([r["total_cov"] for r in rows])), 4),
        "mean_rooms_80": round(float(np.mean([r["rooms_mapped_80"] for r in rows])), 2),
        "mean_rooms_90": round(float(np.mean([r["rooms_mapped_90"] for r in rows])), 2),
        "mean_t_r1_85": round(float(np.mean([r["time_to_r1_85_s"] for r in rows])), 2),
        "mean_bumps": round(float(np.mean([r["bump_events"] for r in rows])), 2),
        "mean_sweep_frac": round(float(np.mean([r["sweep_frac"] for r in rows])), 3),
        "max_dip_deg": round(max(r["max_nose_dip_deg"] for r in rows), 2),
        "mean_score": round(float(np.mean([r["score"] for r in rows])), 2),
    }
    return agg, rows, merged_trace


def _fit_mlp_ridge_adam(X: np.ndarray, Y: np.ndarray, n_in: int, n_hid: int, n_out: int,
                        steps: int = 600, lr: float = 0.03, seed: int = 7) -> list[float]:
    """Pure-NumPy supervised behavioral cloning / distillation trainer for TinyMLPFP32."""
    rng = np.random.default_rng(seed)
    X = np.asarray(X, dtype=np.float64)
    Y = np.asarray(Y, dtype=np.float64)
    if Y.ndim == 1:
        Y = Y[:, None]
    n = len(X)
    if n == 0:
        return [0.0] * (n_in * n_out + n_out if n_hid <= 0 else n_in * n_hid + n_hid + n_hid * n_out + n_out)

    if n_hid <= 0:
        # Exact Ridge regression closed form!
        Xb = np.hstack([X, np.ones((n, 1))])
        reg = 1e-3 * np.eye(n_in + 1)
        reg[-1, -1] = 0.0
        W = np.linalg.solve(Xb.T @ Xb + reg, Xb.T @ Y)  # (n_in+1, n_out)
        w1 = W[:-1, :].T.reshape(-1)
        b1 = W[-1, :].reshape(-1)
        return np.concatenate([w1, b1]).tolist()

    W1 = rng.normal(0.0, 0.35 / math.sqrt(n_in), (n_hid, n_in))
    b1 = np.zeros(n_hid)
    W2 = rng.normal(0.0, 0.25 / math.sqrt(n_hid), (n_out, n_hid))
    b2 = np.zeros(n_out)
    params = [W1, b1, W2, b2]
    m_st = [np.zeros_like(p) for p in params]
    v_st = [np.zeros_like(p) for p in params]

    for t in range(1, steps + 1):
        z1 = X @ W1.T + b1
        h1 = np.tanh(z1)
        pred = h1 @ W2.T + b2
        err = (pred - Y) * (2.0 / n)
        gW2 = err.T @ h1 + 2e-4 * W2
        gb2 = err.sum(axis=0)
        dh = (err @ W2) * (1.0 - h1 * h1)
        gW1 = dh.T @ X + 2e-4 * W1
        gb1 = dh.sum(axis=0)
        grads = [gW1, gb1, gW2, gb2]
        for idx, (p, g) in enumerate(zip(params, grads)):
            m_st[idx] = 0.9 * m_st[idx] + 0.1 * g
            v_st[idx] = 0.999 * v_st[idx] + 0.001 * (g * g)
            mh = m_st[idx] / (1.0 - 0.9 ** t)
            vh = v_st[idx] / (1.0 - 0.999 ** t)
            p -= lr * mh / (np.sqrt(vh) + 1e-8)

    return np.concatenate([W1.reshape(-1), b1.reshape(-1), W2.reshape(-1), b2.reshape(-1)]).tolist()


def warm_start_local_from_classical(local_hid: int = 8) -> list[float]:
    """Fit LocalManeuverFP32 to imitate classical steering + left/right clearance avoidance (instant safe start!)."""
    rng = np.random.default_rng(42)
    N = 2500
    dist_wp = rng.uniform(0.05, 1.0, N)
    herr = rng.uniform(-math.pi, math.pi, N)
    nherr = np.clip(herr + rng.normal(0.0, 0.35, N), -math.pi, math.pi)
    sonar = rng.uniform(0.15, 1.0, N)
    l_clr = rng.uniform(0.10, 1.0, N)
    r_clr = rng.uniform(0.10, 1.0, N)
    f_clr = rng.uniform(0.10, 1.0, N)
    caut = rng.binomial(1, 0.4, N).astype(np.float64)
    door = rng.binomial(1, 0.25, N).astype(np.float64)
    prev_w = rng.uniform(-1.0, 1.0, N)
    bump = rng.uniform(0.0, 1.0, N)
    X = np.stack([dist_wp, np.sin(herr), np.cos(herr), np.sin(nherr), sonar, l_clr, r_clr, f_clr, caut, door, prev_w, bump], axis=1)

    # Target: smooth pursuit + gentle lateral centering away from closer flank in tight doorways/clutter!
    v_frac = np.where(np.abs(herr) > 0.55, 0.05, np.clip(0.92 * np.maximum(0.25, np.cos(herr)), 0.08, 0.96))
    v_logit = np.log(v_frac / (1.0 - v_frac))
    w_raw = np.clip(1.65 * np.sin(herr) + 0.35 * np.sin(nherr) + 0.45 * (l_clr - r_clr), -0.96, 0.96)
    w_logit = np.arctanh(w_raw)
    Y = np.stack([v_logit, w_logit], axis=1)
    return _fit_mlp_ridge_adam(X, Y, LOCAL_IN, local_hid, 2, steps=700, lr=0.025, seed=42)


def warm_start_local_accurate(local_hid: int = 8) -> list[float]:
    """Fit LocalManeuverFP32 closely to SafeActiveExplorer pure pursuit + tight-doorway centering."""
    rng = np.random.default_rng(142)
    N = 3200
    dist_wp = rng.uniform(0.05, 1.0, N)
    herr = rng.uniform(-math.pi, math.pi, N)
    nherr = np.clip(herr + rng.normal(0.0, 0.30, N), -math.pi, math.pi)
    sonar = rng.uniform(0.15, 1.0, N)
    l_clr = rng.uniform(0.08, 1.0, N)
    r_clr = rng.uniform(0.08, 1.0, N)
    f_clr = rng.uniform(0.08, 1.0, N)
    caut = rng.binomial(1, 0.45, N).astype(np.float64)
    door = rng.binomial(1, 0.30, N).astype(np.float64)
    prev_w = rng.uniform(-1.0, 1.0, N)
    bump = rng.uniform(0.0, 1.0, N)
    X = np.stack([dist_wp, np.sin(herr), np.cos(herr), np.sin(nherr), sonar, l_clr, r_clr, f_clr, caut, door, prev_w, bump], axis=1)

    # Close imitation of classical pure pursuit (turn in place for |herr|>0.42) + flank centering in doorways/clutter
    v_frac = np.where(
        np.abs(herr) > 0.44,
        0.015,
        np.clip((0.35 + 0.62 * dist_wp) * np.maximum(0.20, np.cos(herr)), 0.05, 0.96),
    )
    v_logit = np.log(v_frac / (1.0 - v_frac))
    # Amplify turning torque when heading error is large (cos(herr) < 0) so robot never stalls near +-pi
    turn_gain = 1.55 * np.sin(herr) * (1.45 - 0.55 * np.cos(herr))
    flank_bias = (0.28 + 0.22 * door) * (l_clr - r_clr)
    w_raw = np.clip(turn_gain + 0.22 * np.sin(nherr) + flank_bias, -0.96, 0.96)
    w_logit = np.arctanh(w_raw)
    Y = np.stack([v_logit, w_logit], axis=1)
    return _fit_mlp_ridge_adam(X, Y, LOCAL_IN, local_hid, 2, steps=800, lr=0.025, seed=142)


def run_es_map_elites(pool: ProcessPoolExecutor, worlds: tuple[PolicyWorld, ...],
                      init_pol: ExplorePolicyFP32, gens: int, pop_size: int,
                      sigma0: float, seed: int, label: str,
                      batch_size: int | None = None) -> tuple[ExplorePolicyFP32, dict, list[dict]]:
    """Parallel elite-weighted ES + MAP-Elites diversity archive over 3D MuJoCo rollouts."""
    rng = np.random.default_rng(seed)
    mu = np.array(init_pol.get_flat_params(), dtype=np.float64)
    dim = len(mu)
    sigma = float(sigma0)
    use_batches = batch_size is not None and 0 < batch_size < len(worlds)

    # Evaluate initial seed on full suite
    best_pol = ExplorePolicyFP32.from_dict(init_pol.to_dict())
    best_agg, best_rows, _ = eval_policy_suite(pool, worlds, best_pol.to_dict())
    best_rob = 0.80 * best_agg["mean_score"] + 0.20 * float(np.min([r["score"] for r in best_rows])) - 0.015 * float(np.mean(mu * mu))
    best_agg["robust_score"] = round(best_rob, 2)
    archive: dict[tuple[int, int], tuple[float, list[float], dict]] = {}
    top_batch_cands: list[tuple[float, list[float]]] = [(best_rob, mu.tolist())]
    history = [{"gen": 0, **best_agg}]
    print(f"  [{label}] gen 00 | score={best_agg['mean_score']:6.2f} cov={best_agg['mean_total_cov']:.3f} "
          f"R1@ex={best_agg['mean_r1_exit']:.3f} r80={best_agg['mean_rooms_80']:.2f} "
          f"t85={best_agg['mean_t_r1_85']:4.1f}s bmp={best_agg['mean_bumps']:.1f} swp={best_agg['mean_sweep_frac']:.2f} "
          f"falls={best_agg['falls']}")

    for gen in range(1, gens + 1):
        if use_batches:
            offset = ((gen - 1) * batch_size) % len(worlds)
            gen_worlds = tuple(worlds[(offset + i) % len(worlds)] for i in range(batch_size))
        else:
            gen_worlds = worlds

        # Antithetic perturbations + 2 archive-recombination elites
        cands: list[np.ndarray] = []
        n_half = max(2, (pop_size - 2) // 2)
        for _ in range(n_half):
            eps = rng.normal(0.0, sigma, dim)
            cands.append(mu + eps)
            cands.append(mu - eps)
        # Archive diversity injection
        if archive:
            keys = list(archive.keys())
            for _ in range(min(2, len(keys))):
                ak = keys[int(rng.integers(0, len(keys)))]
                base_p = np.array(archive[ak][1], dtype=np.float64)
                cands.append(base_p + rng.normal(0.0, 0.7 * sigma, dim))

        # Batch ALL (candidate × world) episodes across all CPU workers simultaneously!
        cand_dicts = []
        for vec in cands:
            p = ExplorePolicyFP32.from_dict(init_pol.to_dict())
            p.set_flat_params(vec.tolist())
            cand_dicts.append(p.to_dict())

        all_tasks = []
        for ci, pd in enumerate(cand_dicts):
            for w in gen_worlds:
                all_tasks.append((w, pd, False))
        all_outs = list(pool.map(_worker_eval, all_tasks))

        n_w = len(gen_worlds)
        scored = []
        for ci, vec in enumerate(cands):
            rows = [o[0] for o in all_outs[ci * n_w:(ci + 1) * n_w]]
            mean_sc = float(np.mean([r["score"] for r in rows]))
            min_sc = float(np.min([r["score"] for r in rows]))
            rob_sc = 0.80 * mean_sc + 0.20 * min_sc - 0.015 * float(np.mean(vec * vec))
            agg = {
                "episodes": n_w,
                "falls": sum(1 for r in rows if r["fell"]),
                "hazard_reentries": sum(r["hazard_reentries"] for r in rows),
                "mean_r1_exit": round(float(np.mean([r["room1_cov_at_exit"] for r in rows])), 4),
                "mean_total_cov": round(float(np.mean([r["total_cov"] for r in rows])), 4),
                "mean_rooms_80": round(float(np.mean([r["rooms_mapped_80"] for r in rows])), 2),
                "mean_rooms_90": round(float(np.mean([r["rooms_mapped_90"] for r in rows])), 2),
                "mean_t_r1_85": round(float(np.mean([r["time_to_r1_85_s"] for r in rows])), 2),
                "mean_bumps": round(float(np.mean([r["bump_events"] for r in rows])), 2),
                "mean_sweep_frac": round(float(np.mean([r["sweep_frac"] for r in rows])), 3),
                "max_dip_deg": round(max(r["max_nose_dip_deg"] for r in rows), 2),
                "mean_score": round(mean_sc, 2),
                "robust_score": round(rob_sc, 2),
            }
            scored.append((rob_sc, vec, agg))

            # Update MAP-Elites archive: descriptors = (sweep_bin, bump_bin)
            if agg["falls"] == 0:
                sw_bin = min(4, int(agg["mean_sweep_frac"] / 0.08))
                bp_bin = min(4, int(agg["mean_bumps"] / 1.5))
                cell = (sw_bin, bp_bin)
                if cell not in archive or agg["mean_score"] > archive[cell][0]:
                    archive[cell] = (agg["mean_score"], vec.tolist(), agg)

        scored.sort(key=lambda x: x[0], reverse=True)
        # Update mean toward top-K elites (CMA-style log-rank weights)
        k_elite = max(3, len(scored) // 3)
        elites = [s for s in scored[:k_elite] if s[2]["falls"] == 0]
        if elites:
            ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
            ws /= ws.sum()
            new_mu = sum(w_i * s[1] for w_i, s in zip(ws, elites))
            mu = 0.65 * new_mu + 0.35 * mu
            if use_batches:
                top_batch_cands.append((elites[0][0], elites[0][1].tolist()))
                top_batch_cands.append((elites[0][0] - 0.01, mu.tolist()))
            elif elites[0][0] > best_rob:
                best_rob = elites[0][0]
                best_agg = elites[0][2]
                best_pol = ExplorePolicyFP32.from_dict(init_pol.to_dict())
                best_pol.set_flat_params(elites[0][1].tolist())

        sigma = max(0.05, sigma * 0.90)
        disp = elites[0][2] if (use_batches and elites) else best_agg
        history.append({"gen": gen, **disp, "archive_cells": len(archive), "gen_top": scored[0][0]})
        print(f"  [{label}] gen {gen:02d} | score={disp['mean_score']:6.2f} (gen_top={scored[0][0]:6.2f}) "
              f"cov={disp['mean_total_cov']:.3f} R1@ex={disp['mean_r1_exit']:.3f} "
              f"r80={disp['mean_rooms_80']:.2f} t85={disp['mean_t_r1_85']:4.1f}s "
              f"bmp={disp['mean_bumps']:.1f} swp={disp['mean_sweep_frac']:.2f} arch={len(archive)}")

    # When using mini-batches, verify top finalists + final mean on ALL training worlds!
    if use_batches:
        finalist_vecs: list[list[float]] = [mu.tolist()]
        for _, vec_list in sorted(top_batch_cands, key=lambda x: x[0], reverse=True)[:3]:
            finalist_vecs.append(vec_list)
        # Deduplicate near-identical vectors
        uniq_vecs: list[list[float]] = []
        for v in finalist_vecs:
            if not any(float(np.linalg.norm(np.array(v) - np.array(u))) < 1e-5 for u in uniq_vecs):
                uniq_vecs.append(v)
        for v in uniq_vecs:
            cand_p = ExplorePolicyFP32.from_dict(init_pol.to_dict())
            cand_p.set_flat_params(v)
            agg_f, rows_f, _ = eval_policy_suite(pool, worlds, cand_p.to_dict())
            if agg_f["falls"] > 0:
                continue
            va = np.array(v, dtype=np.float64)
            rob_f = 0.80 * agg_f["mean_score"] + 0.20 * float(np.min([r["score"] for r in rows_f])) - 0.015 * float(np.mean(va * va))
            agg_f["robust_score"] = round(rob_f, 2)
            if rob_f > best_rob:
                best_rob = rob_f
                best_agg = agg_f
                best_pol = cand_p
        print(f"  [{label}] full-suite verified ({len(worlds)}w) | score={best_agg['mean_score']:6.2f} "
              f"cov={best_agg['mean_total_cov']:.3f} R1@ex={best_agg['mean_r1_exit']:.3f} "
              f"falls={best_agg['falls']} reent={best_agg['hazard_reentries']}")

    return best_pol, best_agg, history


def distill_student(teacher_pol: ExplorePolicyFP32, trace: dict,
                    nbv_hid: int, sweep_hid: int, local_hid: int, name: str) -> ExplorePolicyFP32:
    """Distill a trained teacher policy into a compact FP32 student from on-policy MuJoCo traces."""
    en_nbv = teacher_pol.enable_nbv and len(trace["nbv"]) > 0
    en_swp = teacher_pol.enable_sweep and len(trace["sweep"]) > 0
    en_loc = teacher_pol.enable_local and len(trace["local"]) > 0

    nbv_p = None
    if en_nbv:
        X = np.array([f for f, _ in trace["nbv"]], dtype=np.float64)
        Y = np.array([y for _, y in trace["nbv"]], dtype=np.float64)
        nbv_p = _fit_mlp_ridge_adam(X, Y, NBV_IN, nbv_hid, 1, steps=650, lr=0.025, seed=11)
    swp_p = None
    if en_swp:
        X = np.array([f for f, _ in trace["sweep"]], dtype=np.float64)
        Y = np.array([y for _, y in trace["sweep"]], dtype=np.float64)
        swp_p = _fit_mlp_ridge_adam(X, Y, SWEEP_IN, sweep_hid, 2, steps=650, lr=0.025, seed=13)
    loc_p = None
    if en_loc:
        X = np.array([f for f, _ in trace["local"]], dtype=np.float64)
        Y = np.array([y for _, y in trace["local"]], dtype=np.float64)
        loc_p = _fit_mlp_ridge_adam(X, Y, LOCAL_IN, local_hid, 2, steps=700, lr=0.025, seed=17)

    return ExplorePolicyFP32(
        nbv_hid=nbv_hid, sweep_hid=sweep_hid, local_hid=local_hid,
        enable_nbv=en_nbv, enable_sweep=en_swp, enable_local=en_loc,
        nbv_params=nbv_p, sweep_params=swp_p, local_params=loc_p, name=name,
    )


def run_procedural_campaign(args) -> dict:
    """Procedural multi-room (32 train + 15 unseen held-out) E1/E2 campaign + dt=0.001 s check."""
    from sim.mujoco.procedural_worlds import build_procedural_suites

    t0 = time.monotonic()
    train_worlds, held_worlds = build_procedural_suites(
        n_train=args.n_train,
        n_held_out=args.n_held_out,
        seed_train=args.seed_train,
        seed_held=args.seed_held,
        train_duration_s=args.train_duration_s,
        held_duration_s=args.held_duration_s,
    )
    batch_size = min(args.batch_worlds, len(train_worlds))
    print(
        f"MuJoCo Procedural E2 Exploration Campaign: {len(train_worlds)} train ({args.train_duration_s:.0f}s, "
        f"ES batch={batch_size}) + {len(held_worlds)} unseen held-out ({args.held_duration_s:.0f}s) "
        f"({args.workers} workers)"
    )

    results: dict = {
        "mode": "procedural",
        "config": {
            "n_train": len(train_worlds),
            "n_held_out": len(held_worlds),
            "seed_train": args.seed_train,
            "seed_held": args.seed_held,
            "train_duration_s": args.train_duration_s,
            "held_duration_s": args.held_duration_s,
            "gens_e1": args.gens_e1,
            "gens_e2": args.gens_e2,
            "pop": args.pop,
            "batch_worlds": batch_size,
        },
        "train_worlds": [w.name for w in train_worlds],
        "held_out_worlds": [w.name for w in held_worlds],
        "train": {},
        "held_out": {},
        "held_out_per_world": {},
        "policies": {},
        "histories": {},
    }

    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        # ---- Stage 1: Baselines (E0_classical & default E1_linear_25p) ----
        print("\n=== STAGE 1: BASELINES ON PROCEDURAL SUITE ===")
        e0_tr, _, _ = eval_policy_suite(pool, train_worlds, None)
        e0_ho, e0_rows, _ = eval_policy_suite(pool, held_worlds, None)
        results["train"]["E0_classical"] = e0_tr
        results["held_out"]["E0_classical"] = e0_ho
        results["held_out_per_world"]["E0_classical"] = e0_rows
        print(
            f"  E0_classical   | train={e0_tr['mean_score']:6.2f} | held={e0_ho['mean_score']:6.2f} "
            f"cov={e0_ho['mean_total_cov']:.3f} R1@ex={e0_ho['mean_r1_exit']:.3f} r80={e0_ho['mean_rooms_80']:.2f} "
            f"t85={e0_ho['mean_t_r1_85']:4.1f}s bmp={e0_ho['mean_bumps']:.1f} falls={e0_ho['falls']} reent={e0_ho['hazard_reentries']}"
        )

        e1_def = e1_linear_25p_policy()
        e1_tr, _, _ = eval_policy_suite(pool, train_worlds, e1_def.to_dict())
        e1_ho, e1_rows, _ = eval_policy_suite(pool, held_worlds, e1_def.to_dict())
        results["train"]["E1_linear_25p"] = e1_tr
        results["held_out"]["E1_linear_25p"] = e1_ho
        results["held_out_per_world"]["E1_linear_25p"] = e1_rows
        results["policies"]["E1_linear_25p"] = e1_def.to_dict()
        print(
            f"  E1_linear_25p  | train={e1_tr['mean_score']:6.2f} | held={e1_ho['mean_score']:6.2f} "
            f"cov={e1_ho['mean_total_cov']:.3f} R1@ex={e1_ho['mean_r1_exit']:.3f} r80={e1_ho['mean_rooms_80']:.2f} "
            f"t85={e1_ho['mean_t_r1_85']:4.1f}s bmp={e1_ho['mean_bumps']:.1f} falls={e1_ho['falls']} reent={e1_ho['hazard_reentries']}"
        )

        # ---- Stage 2: Procedural E1_proc (NBV + Sweep) ----
        print("\n=== STAGE 2: PROCEDURAL E1_proc (NBV + Active Sweep, 25p / 100 B) ===")
        e1_proc_seed = ExplorePolicyFP32.from_dict({**e1_def.to_dict(), "name": "E1_proc_linear_25p"})
        e1_proc_pol, e1_proc_tr, h_e1p = run_es_map_elites(
            pool, train_worlds, e1_proc_seed, gens=args.gens_e1, pop_size=args.pop,
            sigma0=0.25, seed=7101, label="E1_proc_25p", batch_size=batch_size,
        )
        e1_proc_ho, e1p_rows, _ = eval_policy_suite(pool, held_worlds, e1_proc_pol.to_dict())
        results["train"]["E1_proc_linear_25p"] = e1_proc_tr
        results["held_out"]["E1_proc_linear_25p"] = e1_proc_ho
        results["held_out_per_world"]["E1_proc_linear_25p"] = e1p_rows
        results["policies"]["E1_proc_linear_25p"] = e1_proc_pol.to_dict()
        results["histories"]["E1_proc_linear_25p"] = h_e1p

        # ---- Stage 3: Procedural E2_proc Joint Teacher (NBV + Sweep + Local Doorway/Clutter) ----
        print("\n=== STAGE 3: PROCEDURAL E2_proc JOINT TEACHER (NBV + Sweep + Local, 233p) ===")
        best_e1_pol = e1_proc_pol if e1_proc_tr["mean_score"] >= e1_tr["mean_score"] else e1_def
        _, _, tr_e1 = eval_policy_suite(pool, train_worlds, best_e1_pol.to_dict(), record_trace=True)
        e1_mlp_warm = distill_student(best_e1_pol, tr_e1, nbv_hid=6, sweep_hid=4, local_hid=0, name="E1_proc_warm_mlp")
        loc_warm = warm_start_local_accurate(local_hid=8)
        e2_seed = ExplorePolicyFP32(
            nbv_hid=6, sweep_hid=4, local_hid=8,
            enable_nbv=True, enable_sweep=True, enable_local=True,
            nbv_params=e1_mlp_warm.nbv.get_params(),
            sweep_params=e1_mlp_warm.sweep.get_params(),
            local_params=loc_warm,
            name="E2_proc_teacher_233p",
        )
        e2_pol, e2_tr, h_e2p = run_es_map_elites(
            pool, train_worlds, e2_seed, gens=args.gens_e2, pop_size=args.pop,
            sigma0=0.15, seed=7303, label="E2_proc_teacher", batch_size=batch_size,
        )
        e2_ho, e2_rows, _ = eval_policy_suite(pool, held_worlds, e2_pol.to_dict())
        results["train"]["E2_proc_teacher_233p"] = e2_tr
        results["held_out"]["E2_proc_teacher_233p"] = e2_ho
        results["held_out_per_world"]["E2_proc_teacher_233p"] = e2_rows
        results["policies"]["E2_proc_teacher_233p"] = e2_pol.to_dict()
        results["histories"]["E2_proc_teacher_233p"] = h_e2p

        # ---- Stage 4: Compact FP32 Student Distillation (<= 220 params / 880 B) ----
        print("\n=== STAGE 4: COMPACT FP32 DISTILLATION (<= 220 params / 880 B) ===")
        _, _, teacher_trace = eval_policy_suite(pool, train_worlds, e2_pol.to_dict(), record_trace=True)
        print(
            f"  Collected E2 teacher trace across {len(train_worlds)} worlds: "
            f"nbv={len(teacher_trace['nbv'])}, sweep={len(teacher_trace['sweep'])}, local={len(teacher_trace['local'])}"
        )

        # All compact students strictly <= 220 params (880 B):
        #   E2_proc_hybrid_117p: nbv=0 (11p), sweep=0 (14p), local=6 (92p) -> 117 params (468 B)
        #   E2_proc_tiny_140p:   nbv=4 (49p), sweep=3 (29p), local=4 (62p) -> 140 params (560 B)
        #   E2_proc_small_203p:  nbv=6 (73p), sweep=4 (38p), local=6 (92p) -> 203 params (812 B)
        student_specs = [
            ("E2_proc_hybrid_117p", 0, 0, 6),
            ("E2_proc_tiny_140p", 4, 3, 4),
            ("E2_proc_small_203p", 6, 4, 6),
        ]
        for s_name, nh, sh, lh in student_specs:
            stud = distill_student(e2_pol, teacher_trace, nbv_hid=nh, sweep_hid=sh, local_hid=lh, name=s_name)
            assert stud.param_count() <= 220, f"{s_name} exceeds 220 param budget ({stud.param_count()})"
            stud_pol, stud_tr, _ = run_es_map_elites(
                pool, train_worlds, stud, gens=args.polish_gens, pop_size=max(8, args.pop - 2),
                sigma0=0.09, seed=7500 + nh * 10 + lh, label=s_name, batch_size=batch_size,
            )
            stud_ho, stud_rows, _ = eval_policy_suite(pool, held_worlds, stud_pol.to_dict())
            results["train"][s_name] = stud_tr
            results["held_out"][s_name] = stud_ho
            results["held_out_per_world"][s_name] = stud_rows
            results["policies"][s_name] = stud_pol.to_dict()

        # ---- Stage 5: Beat-or-Reject Gate & Summary Table ----
        print(f"\n=== FINAL PROCEDURAL HELD-OUT TABLE ({len(held_worlds)} Unseen Worlds, {args.held_duration_s:.0f}s) ===")
        for k, ho in results["held_out"].items():
            pc = results["policies"][k]["param_count"] if k in results["policies"] else 0
            fb = results["policies"][k]["fp32_bytes"] if k in results["policies"] else 0
            print(
                f"  {k:22s} ({pc:3d}p / {fb:4d}B) | score={ho['mean_score']:6.2f} cov={ho['mean_total_cov']:.3f} "
                f"R1@ex={ho['mean_r1_exit']:.3f} r80={ho['mean_rooms_80']:.2f} r90={ho['mean_rooms_90']:.2f} "
                f"t85={ho['mean_t_r1_85']:4.1f}s bmp={ho['mean_bumps']:.1f} swp={ho['mean_sweep_frac']:.2f} "
                f"falls={ho['falls']} reent={ho['hazard_reentries']} dip={ho['max_dip_deg']:.1f}deg"
            )

        proc_compact_keys = [
            k for k, pd in results["policies"].items()
            if k != "E1_linear_25p" and pd["param_count"] <= 220
        ]
        e1_ho_score = results["held_out"]["E1_linear_25p"]["mean_score"]
        e1_ho_r1 = results["held_out"]["E1_linear_25p"]["mean_r1_exit"]

        gate_passing = [
            (k, results["held_out"][k])
            for k in proc_compact_keys
            if results["held_out"][k]["falls"] == 0
            and results["held_out"][k]["hazard_reentries"] == 0
            and (results["held_out"][k]["mean_r1_exit"] >= 0.93 or results["held_out"][k]["mean_r1_exit"] > e1_ho_r1)
        ]
        best_proc_name = None
        if gate_passing:
            best_proc_name, best_proc_ho = max(gate_passing, key=lambda x: x[1]["mean_score"])
            promote = best_proc_ho["mean_score"] > e1_ho_score
        else:
            # Pick highest-scoring zero-fall compact procedural candidate for dt=0.001s diagnostic
            zero_fall_proc = [
                (k, results["held_out"][k]) for k in proc_compact_keys if results["held_out"][k]["falls"] == 0
            ]
            pool_cands = zero_fall_proc if zero_fall_proc else [(k, results["held_out"][k]) for k in proc_compact_keys]
            best_proc_name, best_proc_ho = max(pool_cands, key=lambda x: x[1]["mean_score"])
            promote = False

        results["beat_or_reject"] = {
            "baseline_name": "E1_linear_25p",
            "baseline_held_score": e1_ho_score,
            "baseline_held_r1_exit": e1_ho_r1,
            "best_procedural_name": best_proc_name,
            "best_procedural_params": results["policies"][best_proc_name]["param_count"],
            "best_procedural_bytes": results["policies"][best_proc_name]["fp32_bytes"],
            "best_procedural_held_score": best_proc_ho["mean_score"],
            "best_procedural_held_r1_exit": best_proc_ho["mean_r1_exit"],
            "best_procedural_falls": best_proc_ho["falls"],
            "best_procedural_hazard_reentries": best_proc_ho["hazard_reentries"],
            "gate_passed": best_proc_name in {k for k, _ in gate_passing},
            "promote_new_default": promote,
        }
        verdict = "PROMOTE" if promote else "KEEP E1_linear_25p (REJECT)"
        print(
            f"\n>>> BEAT-OR-REJECT VERDICT: {verdict} | best_proc={best_proc_name} "
            f"({best_proc_ho['mean_score']:.2f}, falls={best_proc_ho['falls']}, reent={best_proc_ho['hazard_reentries']}, "
            f"R1@ex={best_proc_ho['mean_r1_exit']:.3f}) vs E1_linear_25p ({e1_ho_score:.2f}, R1@ex={e1_ho_r1:.3f}) <<<"
        )

        # ---- Stage 6: dt = 0.001 s Physics Convergence Check on 3 Unseen Procedural Worlds ----
        print("\n=== STAGE 6: dt = 0.001 s PHYSICS CONVERGENCE CHECK (3 Unseen Procedural Worlds) ===")
        # Select 3 diverse unseen held-out worlds (e.g., linear_2, L_3, T_3 when n_held_out >= 4)
        dt1_indices = [0, 2, 3] if len(held_worlds) >= 4 else list(range(min(3, len(held_worlds))))
        dt1_worlds = tuple(
            replace(held_worlds[i], name=held_worlds[i].name + "_dt1ms", dt=0.001, duration_s=65.0)
            for i in dt1_indices
        )
        dt1_models = [
            ("E0_classical", None),
            ("E1_linear_25p", e1_def.to_dict()),
            (best_proc_name, results["policies"][best_proc_name]),
        ]
        dt1_tasks = [(w, pd, False) for _, pd in dt1_models for w in dt1_worlds]
        dt1_outs = list(pool.map(_worker_eval, dt1_tasks))
        dt1_summary: dict = {"worlds": [w.name for w in dt1_worlds], "models": {}}
        nw_dt1 = len(dt1_worlds)
        for mi, (mname, _) in enumerate(dt1_models):
            rows = [o[0] for o in dt1_outs[mi * nw_dt1:(mi + 1) * nw_dt1]]
            agg = {
                "episodes": len(rows),
                "falls": sum(1 for r in rows if r["fell"]),
                "hazard_reentries": sum(r["hazard_reentries"] for r in rows),
                "mean_r1_exit": round(float(np.mean([r["room1_cov_at_exit"] for r in rows])), 4),
                "mean_total_cov": round(float(np.mean([r["total_cov"] for r in rows])), 4),
                "mean_score": round(float(np.mean([r["score"] for r in rows])), 2),
                "max_dip_deg": round(max(r["max_nose_dip_deg"] for r in rows), 2),
                "rows": rows,
            }
            dt1_summary["models"][mname] = agg
            print(
                f"  dt=0.001s {mname:22s} | score={agg['mean_score']:6.2f} cov={agg['mean_total_cov']:.3f} "
                f"R1@ex={agg['mean_r1_exit']:.3f} falls={agg['falls']}/{agg['episodes']} "
                f"reent={agg['hazard_reentries']} dip={agg['max_dip_deg']:.2f}deg"
            )
        results["dt_1ms_convergence"] = dt1_summary

    results["wall_time_s"] = round(time.monotonic() - t0, 1)
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\nProcedural campaign finished in {results['wall_time_s']}s. Saved to {args.out}")
    return results


def main():
    ap = argparse.ArgumentParser(description="MuJoCo exploration policy search & FP32 distillation")
    ap.add_argument("--workers", type=int, default=min(24, multiprocessing.cpu_count()))
    ap.add_argument("--gens-e1", type=int, default=14)
    ap.add_argument("--gens-e2", type=int, default=14)
    ap.add_argument("--pop", type=int, default=16)
    ap.add_argument("--out", type=str, default="/tmp/explore_policy_campaign.json")
    ap.add_argument("--procedural", action="store_true", help="Run procedural multi-room E1/E2 campaign")
    ap.add_argument("--n-train", type=int, default=32)
    ap.add_argument("--n-held-out", type=int, default=15)
    ap.add_argument("--seed-train", type=int, default=7000)
    ap.add_argument("--seed-held", type=int, default=9800)
    ap.add_argument("--train-duration-s", type=float, default=65.0)
    ap.add_argument("--held-duration-s", type=float, default=80.0)
    ap.add_argument("--batch-worlds", type=int, default=12)
    ap.add_argument("--polish-gens", type=int, default=2)
    args = ap.parse_args()

    if args.procedural:
        run_procedural_campaign(args)
        return

    t0 = time.monotonic()
    train_worlds = build_training_suite()
    held_worlds = build_heldout_suite()
    print(f"MuJoCo Exploration Policy Campaign: {len(train_worlds)} train + {len(held_worlds)} held-out worlds ({args.workers} workers)")

    results: dict = {"train": {}, "held_out": {}, "policies": {}, "histories": {}}

    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        # ---- Stage 1: E0 Classical Baseline ----
        print("\n=== STAGE 1: E0 CLASSICAL BASELINE ===")
        e0_tr, _, _ = eval_policy_suite(pool, train_worlds, None)
        e0_ho, _, _ = eval_policy_suite(pool, held_worlds, None)
        results["train"]["E0_classical"] = e0_tr
        results["held_out"]["E0_classical"] = e0_ho
        print(f"  E0 Train   | score={e0_tr['mean_score']:6.2f} cov={e0_tr['mean_total_cov']:.3f} R1@ex={e0_tr['mean_r1_exit']:.3f} r80={e0_tr['mean_rooms_80']:.2f} t85={e0_tr['mean_t_r1_85']:4.1f}s bmp={e0_tr['mean_bumps']:.1f} falls={e0_tr['falls']}")
        print(f"  E0 HeldOut | score={e0_ho['mean_score']:6.2f} cov={e0_ho['mean_total_cov']:.3f} R1@ex={e0_ho['mean_r1_exit']:.3f} r80={e0_ho['mean_rooms_80']:.2f} t85={e0_ho['mean_t_r1_85']:4.1f}s bmp={e0_ho['mean_bumps']:.1f} falls={e0_ho['falls']}")

        # ---- Stage 2A: E1 Linear (25 FP32 params = 100 B) ----
        print("\n=== STAGE 2A: E1 LINEAR NBV + ACTIVE SWEEP (25 params, 100 B) ===")
        e1_lin_seed = classical_warm_start_linear()
        e1_lin_pol, e1_lin_tr, h_e1_lin = run_es_map_elites(
            pool, train_worlds, e1_lin_seed, gens=args.gens_e1, pop_size=args.pop,
            sigma0=0.38, seed=101, label="E1_linear",
        )
        e1_lin_ho, _, _ = eval_policy_suite(pool, held_worlds, e1_lin_pol.to_dict())
        results["train"]["E1_linear_25p"] = e1_lin_tr
        results["held_out"]["E1_linear_25p"] = e1_lin_ho
        results["policies"]["E1_linear_25p"] = e1_lin_pol.to_dict()
        results["histories"]["E1_linear_25p"] = h_e1_lin

        # ---- Stage 2B: E1 MLP Teacher (nbv_hid=10, sweep_hid=6 = 181 params, 724 B) ----
        print("\n=== STAGE 2B: E1 MLP TEACHER NBV + ACTIVE SWEEP (181 params, 724 B) ===")
        # Collect trace from E1_linear to warm-start E1_mlp smoothly!
        _, _, tr_e1_lin = eval_policy_suite(pool, train_worlds, e1_lin_pol.to_dict(), record_trace=True)
        e1_mlp_seed = distill_student(e1_lin_pol, tr_e1_lin, nbv_hid=10, sweep_hid=6, local_hid=0, name="E1_mlp_teacher")
        e1_mlp_pol, e1_mlp_tr, h_e1_mlp = run_es_map_elites(
            pool, train_worlds, e1_mlp_seed, gens=args.gens_e1, pop_size=args.pop,
            sigma0=0.22, seed=202, label="E1_mlp",
        )
        e1_mlp_ho, _, _ = eval_policy_suite(pool, held_worlds, e1_mlp_pol.to_dict())
        results["train"]["E1_mlp_181p"] = e1_mlp_tr
        results["held_out"]["E1_mlp_181p"] = e1_mlp_ho
        results["policies"]["E1_mlp_181p"] = e1_mlp_pol.to_dict()
        results["histories"]["E1_mlp_181p"] = h_e1_mlp

        # ---- Stage 3: E2 Joint NBV + Sweep + Local Tight-Doorway/Clutter Controller ----
        print("\n=== STAGE 3: E2 JOINT NBV + SWEEP + LOCAL CONTROLLER (inside safety shield) ===")
        best_e1 = e1_mlp_pol if e1_mlp_tr["mean_score"] >= e1_lin_tr["mean_score"] else e1_lin_pol
        loc_warm = warm_start_local_from_classical(local_hid=10)
        e2_seed = ExplorePolicyFP32(
            nbv_hid=best_e1.nbv.n_hid, sweep_hid=best_e1.sweep.n_hid, local_hid=10,
            enable_nbv=True, enable_sweep=True, enable_local=True,
            nbv_params=best_e1.nbv.get_params(),
            sweep_params=best_e1.sweep.get_params(),
            local_params=loc_warm,
            name="E2_joint_teacher",
        )
        e2_pol, e2_tr, h_e2 = run_es_map_elites(
            pool, train_worlds, e2_seed, gens=args.gens_e2, pop_size=args.pop,
            sigma0=0.18, seed=303, label="E2_joint",
        )
        e2_ho, _, _ = eval_policy_suite(pool, held_worlds, e2_pol.to_dict())
        results["train"]["E2_joint_teacher"] = e2_tr
        results["held_out"]["E2_joint_teacher"] = e2_ho
        results["policies"]["E2_joint_teacher"] = e2_pol.to_dict()
        results["histories"]["E2_joint_teacher"] = h_e2

        # ---- Stage 4: FP32 Distillation (Compact Students from Best Teacher + Fine-Tune) ----
        print("\n=== STAGE 4: FP32 DISTILLATION & COMPACT STUDENT ABLATIONS ===")
        cand_teachers = [
            ("E1_linear_25p", e1_lin_pol, e1_lin_tr["mean_score"]),
            ("E1_mlp_181p", e1_mlp_pol, e1_mlp_tr["mean_score"]),
            ("E2_joint_teacher", e2_pol, e2_tr["mean_score"]),
        ]
        t_name, teacher_pol, _ = max(cand_teachers, key=lambda x: x[2])
        print(f"  Selected teacher on train: {t_name} ({teacher_pol.param_count()} params, {teacher_pol.memory_bytes()} B)")
        _, _, teacher_trace = eval_policy_suite(pool, train_worlds, teacher_pol.to_dict(), record_trace=True)
        print(f"  Collected teacher trace: nbv={len(teacher_trace['nbv'])}, sweep={len(teacher_trace['sweep'])}, local={len(teacher_trace['local'])}")

        student_specs = [
            ("S0_distill_linear", 0, 0, 0),
            ("S1_distill_tiny", 4, 3, 4 if teacher_pol.enable_local else 0),
            ("S2_distill_small", 6, 4, 6 if teacher_pol.enable_local else 0),
        ]
        for s_name, nh, sh, lh in student_specs:
            stud = distill_student(teacher_pol, teacher_trace, nbv_hid=nh, sweep_hid=sh, local_hid=lh, name=s_name)
            # Short 4-gen on-policy ES polish to eliminate BC compounding shift!
            stud_pol, stud_tr, _ = run_es_map_elites(
                pool, train_worlds, stud, gens=4, pop_size=12, sigma0=0.10, seed=404 + nh, label=s_name,
            )
            stud_ho, _, _ = eval_policy_suite(pool, held_worlds, stud_pol.to_dict())
            results["train"][s_name] = stud_tr
            results["held_out"][s_name] = stud_ho
            results["policies"][s_name] = stud_pol.to_dict()

        # ---- Stage 5: Pick Overall Winner & Run dt = 0.001 s Convergence Check ----
        print("\n=== FINAL HELD-OUT COMPARISON TABLE (5 Disjoint Unseen Worlds) ===")
        for k, ho in results["held_out"].items():
            pc = results["policies"][k]["param_count"] if k in results["policies"] else 0
            fb = results["policies"][k]["fp32_bytes"] if k in results["policies"] else 0
            print(f"  {k:20s} ({pc:3d}p / {fb:4d}B) | score={ho['mean_score']:6.2f} cov={ho['mean_total_cov']:.3f} "
                  f"R1@ex={ho['mean_r1_exit']:.3f} r80={ho['mean_rooms_80']:.2f} r90={ho['mean_rooms_90']:.2f} "
                  f"t85={ho['mean_t_r1_85']:4.1f}s bmp={ho['mean_bumps']:.1f} swp={ho['mean_sweep_frac']:.2f} "
                  f"falls={ho['falls']} reent={ho['hazard_reentries']} dip={ho['max_dip_deg']:.1f}deg")

        safe_learned = [
            (k, results["held_out"][k])
            for k in results["policies"]
            if results["held_out"][k]["falls"] == 0
            and results["held_out"][k]["hazard_reentries"] == 0
            and results["held_out"][k]["mean_r1_exit"] >= 0.90
        ]
        if safe_learned:
            win_name, win_ho = max(safe_learned, key=lambda x: x[1]["mean_score"])
            win_pol = results["policies"][win_name]
            print(f"\n>>> OVERALL SAFE WINNER ON HELD-OUT: {win_name} ({win_pol['param_count']}p / {win_pol['fp32_bytes']}B, score={win_ho['mean_score']} vs E0={e0_ho['mean_score']}) <<<")
            # dt=0.001 s convergence on unseen held-out H1 + stress H5
            w_dt1 = replace(held_worlds[0], name=held_worlds[0].name + "_dt1ms", dt=0.001, duration_s=65.0)
            dt1_m, _ = run_policy_episode(w_dt1, win_pol, record_trace=False)
            results["winner"] = {"name": win_name, "held_out": win_ho, "train": results["train"][win_name], "policy": win_pol}
            results["dt_1ms_convergence"] = dt1_m
            print(f"  dt=0.001s check ({w_dt1.name}): fell={dt1_m['fell']} reent={dt1_m['hazard_reentries']} "
                  f"R1@ex={dt1_m['room1_cov_at_exit']:.3f} tot={dt1_m['total_cov']:.3f} dip={dt1_m['max_nose_dip_deg']:.2f}deg")

    results["wall_time_s"] = round(time.monotonic() - t0, 1)
    Path(args.out).write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\nCampaign finished in {results['wall_time_s']}s. Saved to {args.out}")


if __name__ == "__main__":
    main()
