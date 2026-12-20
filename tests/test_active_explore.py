"""Unit and MuJoCo integration tests for safe room-first active exploration."""
from __future__ import annotations

import ast
import math
from pathlib import Path

import pytest

from firmware.core.explore import (
    CELL_FREE,
    CELL_HAZARD,
    CELL_OCC,
    CELL_UNKNOWN,
    ExploreConfig,
    ExploreGrid,
    PHASE_DOORWAY,
    PHASE_FAULT,
    PHASE_FRONTIER,
    PHASE_RECOVER,
    SafeActiveExplorer,
)

REPO_ROOT = Path(__file__).resolve().parents[1]


def test_explore_module_is_micropython_safe_and_ram_bounded():
    src = (REPO_ROOT / "firmware" / "core" / "explore.py").read_text(encoding="utf-8")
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

    cfg = ExploreConfig()
    grid = ExploreGrid(cfg.grid_n, cfg.cell_m)
    byte_footprint = len(grid.cells) + len(grid.hits) + len(grid.visited)
    assert byte_footprint <= 32 * 1024  # 96x96x3 = 27,648 bytes (< 32 KiB)


def test_hazard_cells_are_permanent_and_survive_sonar_rays():
    cfg = ExploreConfig()
    grid = ExploreGrid(cfg.grid_n, cfg.cell_m, origin_xy=(0.0, 0.0))
    stamped = grid.stamp_hazard_arc(0.0, 0.0, 0.0, depth_m=0.18, half_w_m=0.18)
    assert stamped > 0
    initial_haz = grid.hazard_count

    # Sonar free rays and mark_robot_safe must NEVER downgrade or erase CELL_HAZARD
    for _ in range(10):
        grid.observe_sonar(-0.20, 0.0, 0.0, 1.50, cfg)
    grid.mark_robot_safe(0.10, 0.0, radius_m=0.14)

    assert grid.hazard_count == initial_haz
    gx, gy = grid.world_to_cell(0.12, 0.0)
    assert grid.get(gx, gy) == CELL_HAZARD


def test_wide_cone_sonar_doorway_unsmearing():
    cfg = ExploreConfig()
    grid = ExploreGrid(cfg.grid_n, cfg.cell_m, origin_xy=(0.0, 0.0))

    # Simulate a false wall smear right in the middle of a doorway at x = 0.60 m
    gx, gy = grid.world_to_cell(0.60, 0.0)
    grid._set_cell(gx, gy, CELL_OCC)
    grid.hits[grid.idx(gx, gy)] = 3
    assert grid.get(gx, gy) == CELL_OCC

    # Direct central rays reading far past the doorway (1.60 m) must cleanly clear the false smear
    for _ in range(3):
        grid.observe_sonar(0.0, 0.0, 0.0, 1.60, cfg)
    assert grid.get(gx, gy) == CELL_FREE

    # Genuine wall hits at the endpoint must still accumulate into CELL_OCC
    for _ in range(2):
        grid.observe_sonar(0.0, 0.0, 0.0, 0.80, cfg)
    wx, wy = grid.world_to_cell(cfg.sonar_offset_x + 0.80, 0.0)
    assert grid.get(wx, wy) == CELL_OCC


def test_doorway_chokepoint_detection_and_room_first_frontier_ordering():
    cfg = ExploreConfig(room_first=True, doorway_max_gap_m=0.78, min_frontier_cells=2, room_verify_sweeps=0)
    exp = SafeActiveExplorer(cfg=cfg, origin_xy=(0.0, 0.0))
    g = exp.grid

    # Carve Room 1: x in [-0.72, 0.00], y in [-0.72, 0.72]
    # Partition wall at x = 0.06 with a 0.42 m doorway centered at y = 0.0 (y in [-0.21, +0.21])
    # Carve partial Room 2 doorway entrance: x in [0.06, 0.66], y in [-0.24, +0.24]
    for gy in range(g.n):
        for gx in range(g.n):
            wx, wy = g.cell_to_world(gx, gy)
            if -0.78 <= wx <= 0.78 and -0.78 <= wy <= 0.78:
                # Outer walls
                if abs(wx) > 0.70 or abs(wy) > 0.70:
                    g._set_cell(gx, gy, CELL_OCC)
                # Partition wall at x near 0.06 with doorway gap |wy| < 0.24
                elif 0.00 <= wx <= 0.12 and abs(wy) >= 0.24:
                    g._set_cell(gx, gy, CELL_OCC)
                # Room 1 interior: leave one corner [-0.66..-0.36, 0.36..0.66] UNKNOWN as in-room frontier!
                elif wx < 0.00:
                    if not (wx < -0.36 and wy > 0.36):
                        g._set_cell(gx, gy, CELL_FREE)
                # Doorway & Room 2 throat: free up to x = 0.42, unknown beyond x > 0.42
                elif wx <= 0.42 and abs(wy) < 0.24:
                    g._set_cell(gx, gy, CELL_FREE)

    in_room, portals, _blocked, door = g.find_frontiers((-0.30, 0.0), cfg)
    assert any(door), "Expected doorway chokepoint cells to be detected"
    assert len(in_room) >= 1, "Expected Room 1 frontier to be classified as in-room"
    assert len(portals) >= 1, "Expected Room 2 frontier to be classified as portal"

    # Room-first planner MUST choose the in-room frontier BEFORE crossing the doorway!
    ok = exp._select_frontier(1.0, -0.30, 0.0, 0.0)
    assert ok is True
    assert exp.phase == PHASE_FRONTIER
    assert exp._target_is_portal is False
    assert exp.doorways_crossed == 0

    # Once Room 1's remaining corner is mapped FREE, planner unlocks the doorway portal!
    for gy in range(g.n):
        for gx in range(g.n):
            wx, wy = g.cell_to_world(gx, gy)
            if -0.70 <= wx < 0.00 and -0.70 <= wy <= 0.70 and g.get(gx, gy) == CELL_UNKNOWN:
                g._set_cell(gx, gy, CELL_FREE)

    ok2 = exp._select_frontier(2.0, -0.30, 0.0, 0.0)
    assert ok2 is True
    assert exp.phase == PHASE_DOORWAY
    assert exp._target_is_portal is True
    assert exp.doorways_crossed == 1
    assert exp.rooms_completed == 1
    assert exp.room_id == 2


def test_overhang_caster_drop_brake_then_reverse_side_tilt_and_fault():
    cfg = ExploreConfig(recover_brake_s=0.12, recover_speed_mps=0.10, recover_backoff_m=0.20)
    exp = SafeActiveExplorer(cfg=cfg, origin_xy=(0.0, 0.0))

    # Establish flat attitude baseline
    exp.step(0.00, 0.0, 0.0, 0.0, sonar_m=1.2, pitch_deg=0.0, roll_deg=0.0)
    assert exp.overhang_events == 0

    # 1. Caster drop (-4.0 deg nose-down) -> immediate PHASE_RECOVER + hazard stamp + crisp zero-brake
    v0, w0, st0 = exp.step(0.05, 0.10, 0.0, 0.0, sonar_m=1.2, pitch_deg=-4.0, roll_deg=0.0, pitch_rate_dps=-30.0)
    assert st0["phase"] == PHASE_RECOVER
    assert st0["overhang_events"] == 1
    assert st0["hazard_cells"] > 0
    assert v0 == 0.0 and w0 == 0.0  # brake-first avoids nose-down reverse reaction torque

    # 2. After recover_brake_s (0.12 s), gentle reverse engages
    v1, w1, st1 = exp.step(0.25, 0.10, 0.0, 0.0, sonar_m=1.2, pitch_deg=-3.5, roll_deg=0.0)
    assert st1["phase"] == PHASE_RECOVER
    assert v1 < 0.0

    # 3. Once backed off >= recover_backoff_m and level, robot transitions to turning away from hazard
    v2, w2, st2 = exp.step(1.10, -0.14, 0.0, 0.0, sonar_m=1.2, pitch_deg=0.0, roll_deg=0.0)
    assert st2["phase"] == PHASE_RECOVER
    assert v2 == 0.0 and abs(w2) > 0.5

    # 4. Side-tilt overhang detection (independent roll threshold)
    exp2 = SafeActiveExplorer(cfg=cfg, origin_xy=(0.0, 0.0))
    exp2.step(0.00, 0.0, 0.0, 0.0, sonar_m=1.2, pitch_deg=0.0, roll_deg=0.0)
    v_s, w_s, st_s = exp2.step(0.05, 0.0, 0.0, 0.0, sonar_m=1.2, pitch_deg=0.0, roll_deg=8.0)
    assert st_s["phase"] == PHASE_RECOVER
    assert st_s["overhang_events"] == 1
    assert st_s["hazard_cells"] > 0
    assert v_s == 0.0 and w_s == 0.0

    # 5. Deeply hooked caster fail-safe -> PHASE_FAULT stop after > 1.5 s with zero reverse progress
    exp3 = SafeActiveExplorer(cfg=cfg, origin_xy=(0.0, 0.0))
    exp3.step(0.00, 0.0, 0.0, 0.0, sonar_m=1.2, pitch_deg=0.0, roll_deg=0.0)
    exp3.step(0.05, 0.10, 0.0, 0.0, sonar_m=1.2, pitch_deg=-15.0, roll_deg=0.0)
    vf, wf, stf = exp3.step(1.75, 0.10, 0.0, 0.0, sonar_m=1.2, pitch_deg=-15.0, roll_deg=0.0)
    assert stf["phase"] == PHASE_FAULT
    assert vf == 0.0 and wf == 0.0


def test_mujoco_overhang_recovery_and_room_mapping_smoke():
    pytest.importorskip("mujoco")
    from dataclasses import replace
    from sim.mujoco.active_explore import default_train_worlds, run_episode

    world = replace(default_train_worlds()[0], duration_s=24.0, dt=0.002)
    res = run_episode(world, {}, "default_room_first")
    assert res.fell is False
    assert res.hazard_reentries == 0
    assert res.max_nose_dip_deg < 3.0
    assert res.room1_final_cov > 0.35
