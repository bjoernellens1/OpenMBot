"""Unit and MuJoCo integration tests for the 4-layer adaptive hybrid map."""
from __future__ import annotations

import ast
import math
from pathlib import Path

import pytest

from firmware.core.explore import SafeActiveExplorer
from firmware.core.hybrid_map import (
    AdaptiveHybridMap,
    CELL_FREE,
    CELL_HAZARD,
    CELL_OCC,
    HybridMapConfig,
)

REPO_ROOT = Path(__file__).resolve().parents[1]


def test_hybrid_map_is_micropython_safe():
    src = (REPO_ROOT / "firmware" / "core" / "hybrid_map.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    forbidden = {"numpy", "scipy", "mujoco", "_thread", "threading", "multiprocessing"}
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                imported.add(alias.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported.add(node.module.split(".")[0])
    assert imported.isdisjoint(forbidden), f"Forbidden MicroPython imports: {imported & forbidden}"


def test_three_gate_split_blocks_far_sonar_and_high_pose_uncertainty():
    hmap = AdaptiveHybridMap(HybridMapConfig(enable_walls=False))

    # Gate 1: Far sonar (> 0.65 m) must NOT create fake 2 cm fine detail patches
    for yaw in (0.0, 0.4, -0.4, 0.8):
        hmap.observe_sonar(0.0, 0.0, yaw, 1.40, pose_std_m=0.012)
    assert len(hmap.fine_patches) == 0
    assert hmap.fake_detail_blocked >= 4

    # Gate 2: High pose uncertainty (> 0.035 m) must NOT write 2 cm fine detail even at close range
    blocked_before = hmap.fake_detail_blocked
    for yaw in (0.0, 0.7, 1.4, 2.1):
        hmap.observe_sonar(0.0, 0.0, yaw, 0.35, pose_std_m=0.060)
    assert len(hmap.fine_patches) == 0
    assert hmap.fake_detail_blocked >= blocked_before + 4

    # Close range + low pose_std + multi-view non-wall clutter -> allocates compact 144 B fine patch!
    hmap.observe_sonar(0.0, 0.0, 0.0, 0.38, pose_std_m=0.015)      # hits (0.45, 0.0) from west
    hmap.observe_sonar(0.45, -0.38, math.pi / 2, 0.31, pose_std_m=0.015)  # hits (0.45, 0.0) from south
    assert len(hmap.fine_patches) >= 1
    assert hmap.memory_bytes()["fine_bytes"] == len(hmap.fine_patches) * 144
    st, src = hmap.query_point(0.45, 0.0)
    assert st == CELL_OCC and src == "fine"


def test_straight_wall_promotes_to_vector_line_and_prunes_midwall_fine_patches():
    hmap = AdaptiveHybridMap(HybridMapConfig())

    # Scan a 1.8 m straight wall at y = 0.50 m from close range across multiple viewpoints
    for k in range(24):
        rx = -0.80 + k * 0.075
        hmap.observe_sonar(rx, 0.12, math.pi / 2, 0.31, pose_std_m=0.012)
        hmap.observe_sonar(rx, 0.12, math.pi / 2 - 0.12, 0.315, pose_std_m=0.012)
    hmap.extract_walls_and_prune()

    assert len(hmap.walls) >= 1
    # Verify vector wall sits accurately on y = 0.50 m
    assert hmap.wall_residual_m(0.0, 0.50) < 0.02
    st, src = hmap.query_point(0.0, 0.50)
    assert st == CELL_OCC and src in ("wall_vec", "fine")
    # Flat mid-wall fine patches should be pruned or never kept over straight spans
    assert hmap.patches_pruned >= 1 or len(hmap.fine_patches) <= 6


def test_wall_extractor_never_bridges_across_visited_doorway():
    hmap = AdaptiveHybridMap(HybridMapConfig())

    # Robot physically drove through doorway at x = 0.60, y in [-0.20, +0.20]
    for dx in (-0.12, 0.0, 0.12):
        hmap.mark_robot_safe(0.60 + dx, 0.0, radius_m=0.14)

    # Two collinear wall halves at x = 0.60: y in [-0.85..-0.28] and y in [+0.28..+0.85]
    for k in range(10):
        y_lo = -0.82 + k * 0.055
        y_hi = 0.30 + k * 0.055
        hmap.observe_sonar(0.18, y_lo, 0.0, 0.35, pose_std_m=0.012)
        hmap.observe_sonar(0.18, y_hi, 0.0, 0.35, pose_std_m=0.012)
    hmap.extract_walls_and_prune()

    # Neither wall may bridge across the visited doorway center (0.60, 0.0)
    assert hmap.wall_residual_m(0.60, 0.0) > 0.18
    st, _ = hmap.query_point(0.60, 0.0)
    assert st == CELL_FREE


def test_exact_vector_tactile_and_permanent_hazard_layers():
    hmap = AdaptiveHybridMap(HybridMapConfig())

    # Layer 4 tactile contact (deduplicated + creates fine patch protected from wall pruning)
    hmap.observe_tactile(0.32, -0.14, -1.0, 0.0, height_band=0, pose_std_m=0.015)
    hmap.observe_tactile(0.33, -0.15, -1.0, 0.0, height_band=0, pose_std_m=0.015)
    assert len(hmap.tactile) == 1
    assert hmap.tactile[0].hits == 2
    st, src = hmap.query_point(0.325, -0.145)
    assert st == CELL_OCC and src == "tactile_vec"

    # Layer 4 cliff/overhang segment + permanent CELL_HAZARD survives repeated free sonar rays
    hmap.observe_hazard_edge(0.0, -0.45, -math.pi / 2, depth_m=0.16, half_w_m=0.16)
    assert len(hmap.hazards) == 1
    for _ in range(8):
        hmap.observe_sonar(0.0, -0.10, -math.pi / 2, 1.80, pose_std_m=0.012)
    sth, srch = hmap.query_point(0.0, -0.53)
    assert sth == CELL_HAZARD and srch == "hazard_vec"


def test_explore_integrates_hybrid_map_telemetry():
    exp = SafeActiveExplorer(origin_xy=(0.0, 0.0))
    assert exp.hybrid is not None
    _, _, st = exp.step(0.05, 0.0, 0.0, 0.0, sonar_m=0.42, pitch_deg=0.0, roll_deg=0.0)
    assert "wall_count" in st and "fine_patches" in st and "hybrid_bytes" in st
    assert st["hybrid_bytes"] > 0


def test_mujoco_hybrid_map_memory_and_accuracy_smoke():
    pytest.importorskip("mujoco")
    from dataclasses import replace
    from sim.mujoco.hybrid_map_bench import (
        default_hybrid_worlds,
        evaluate_variant_on_trace,
        record_world_trace,
    )

    world = replace(default_hybrid_worlds()[0][0], duration_s=24.0, dt=0.002)
    trace, meta = record_world_trace(world)
    assert meta["fell"] is False

    res_coarse = evaluate_variant_on_trace(world, trace, dict(mode="coarse_only", enable_walls=False))
    res_unif = evaluate_variant_on_trace(world, trace, dict(mode="fine_uniform", enable_walls=False, max_fine_patches=2048))
    res_hyb = evaluate_variant_on_trace(world, trace, dict(mode="hybrid"))

    assert res_hyb["total_kib"] < res_unif["total_kib"]
    assert res_hyb["fine_patches"] < res_unif["fine_patches"]
    assert res_hyb["clutter_recall"] >= 0.9
    assert res_hyb["false_occ_pct"] <= res_coarse["false_occ_pct"] + 0.5
