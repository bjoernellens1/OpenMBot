"""Tests for deterministic procedural multi-room 3D MuJoCo worlds and exploration smoke run."""
from __future__ import annotations

from dataclasses import replace
import math

import pytest

pytest.importorskip("mujoco")

from firmware.core.explore_policy_fp32 import default_distilled_explore_policy
from sim.mujoco.explore_policy_train import CylPost
from sim.mujoco.procedural_worlds import (
    LAYOUT_TYPES,
    MAX_DOOR_WIDTH_M,
    MIN_DOOR_WIDTH_M,
    MIN_START_OBSTACLE_CLEARANCE_M,
    MIN_START_SLAB_MARGIN_M,
    build_procedural_suites,
    generate_procedural_world,
    generate_procedural_world_with_meta,
    validate_procedural_world,
)


def test_procedural_world_generation_is_deterministic():
    w1 = generate_procedural_world(seed=7123, split="train")
    w2 = generate_procedural_world(seed=7123, split="train")
    w3 = generate_procedural_world(seed=7124, split="train")
    assert w1 == w2
    assert w1 != w3


def test_procedural_worlds_invariants_across_50_seeds():
    layouts_seen: set[str] = set()
    cutout_seen = False
    two_cliff_seen = False

    for seed in range(8000, 8050):
        meta = generate_procedural_world_with_meta(seed=seed, split="train")
        w = meta.world
        layouts_seen.add(meta.layout)
        cutout_seen = cutout_seen or meta.has_cutout
        two_cliff_seen = two_cliff_seen or (meta.cliff_count == 2)

        assert 2 <= len(w.room_rects) <= 3
        assert 1 <= meta.cliff_count <= 2
        assert 2 <= len(w.cylinders) <= 5
        assert 0.12 <= w.shield_lag_s <= 0.22
        assert 0.98 <= w.wheel_scale_err <= 1.03
        assert -0.005 <= w.gyro_bias_rps <= 0.005
        for cyl in w.cylinders:
            assert 0.025 <= cyl.radius <= 0.042
        for door in meta.doorways:
            assert MIN_DOOR_WIDTH_M - 1e-3 <= door.width <= MAX_DOOR_WIDTH_M + 1e-3

        # Validate both with explicit doorways and with wall-inferred doorways
        validate_procedural_world(w, doorways=meta.doorways)
        validate_procedural_world(w, doorways=None)

        # Explicitly verify start pose slab margin >= 0.24 m & cylinder clearance >= 0.22 m
        sx, sy, _ = w.start_xyyaw
        assert any(s.contains(sx, sy, margin=MIN_START_SLAB_MARGIN_M) for s in w.floor_slabs)
        for cyl in w.cylinders:
            assert math.hypot(sx - cyl.x, sy - cyl.y) - cyl.radius >= MIN_START_OBSTACLE_CLEARANCE_M - 1e-6

    assert layouts_seen == set(LAYOUT_TYPES)
    assert cutout_seen
    assert two_cliff_seen


def test_procedural_validator_rejects_bad_spawn_and_doorway_cylinder():
    meta = generate_procedural_world_with_meta(seed=9801, split="held_out")
    w = meta.world

    # Start pose right at slab edge (< 0.24 m margin) must fail
    slab0 = w.floor_slabs[0]
    bad_edge = replace(w, start_xyyaw=(slab0.x0 + 0.05, 0.5 * (slab0.y0 + slab0.y1), 0.0))
    with pytest.raises(ValueError, match="floor slab"):
        validate_procedural_world(bad_edge, doorways=meta.doorways)

    # Cylinder placed directly inside a doorway opening must fail
    door0 = meta.doorways[0]
    dx, dy = door0.center
    bad_door_cyl = replace(w, cylinders=w.cylinders + (CylPost(dx, dy, 0.03),))
    with pytest.raises(ValueError, match="doorway"):
        validate_procedural_world(bad_door_cyl, doorways=meta.doorways)


def test_build_procedural_suites_disjoint_and_sized():
    train_worlds, held_worlds = build_procedural_suites(
        n_train=32, n_held_out=15, seed_train=7000, seed_held=9800
    )
    assert len(train_worlds) == 32
    assert len(held_worlds) == 15
    assert all(w.split == "train" for w in train_worlds)
    assert all(w.split == "held_out" for w in held_worlds)
    assert {w.seed for w in train_worlds}.isdisjoint({w.seed for w in held_worlds})
    assert {w.name for w in train_worlds}.isdisjoint({w.name for w in held_worlds})

    with pytest.raises(ValueError, match="disjoint"):
        build_procedural_suites(n_train=10, n_held_out=5, seed_train=7000, seed_held=7005)


def test_procedural_world_mujoco_zero_fall_smoke():
    pytest.importorskip("mujoco")
    from sim.mujoco.explore_policy_train import run_policy_episode

    world = generate_procedural_world(seed=9800, split="held_out", duration_s=24.0, dt=0.002)
    pol = default_distilled_explore_policy().to_dict()
    m, _ = run_policy_episode(world, pol)
    assert m["fell"] is False
    assert m["hazard_reentries"] == 0
    assert m["max_nose_dip_deg"] < 3.0
    assert m["room1_final_cov"] > 0.35
