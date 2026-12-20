"""Unit and MuJoCo tests for compact FP32 active-exploration policies."""
from __future__ import annotations

import ast
import math
import struct
from pathlib import Path

import pytest

from firmware.core.explore import ExploreConfig, PHASE_RECOVER, SafeActiveExplorer
from firmware.core.explore_policy_fp32 import (
    ExplorePolicyFP32,
    LOCAL_IN,
    NBV_IN,
    SWEEP_IN,
    default_distilled_explore_policy,
)

REPO_ROOT = Path(__file__).resolve().parents[1]


def test_explore_policy_module_is_micropython_safe():
    src = (REPO_ROOT / "firmware" / "core" / "explore_policy_fp32.py").read_text(encoding="utf-8")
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


def test_default_distilled_policy_footprint_and_fp32_roundtrip():
    pol = default_distilled_explore_policy()
    assert pol.name == "E2_proc_tiny_140p"
    assert pol.param_count() == 140
    assert pol.memory_bytes() == 560
    assert pol.enable_nbv and pol.enable_sweep and pol.enable_local

    # Serialization round-trip + IEEE-754 FP32 quantization stability
    d = pol.to_dict()
    pol2 = ExplorePolicyFP32.from_dict(d)
    fp32_params = [struct.unpack("<f", struct.pack("<f", v))[0] for v in pol.get_flat_params()]
    pol_fp32 = ExplorePolicyFP32.from_dict({**d, "params": fp32_params})

    nbv_x = (0.3, 0.2, 0.7, 0.5, 0.0, 0.5, 0.4, 0.0, 0.8, 0.3)
    swp_x = (0.6, 0.7, 0.5, 1.0, 0.5, 0.4)
    loc_x = (0.5, 0.1, 0.99, 0.1, 0.8, 0.7, 0.7, 0.8, 0.0, 1.0, 0.0, 0.0)
    assert math.isclose(pol.score_frontier(nbv_x), pol2.score_frontier(nbv_x), rel_tol=1e-6)
    assert math.isclose(pol.score_frontier(nbv_x), pol_fp32.score_frontier(nbv_x), rel_tol=1e-5)
    assert pol.decide_sweep(swp_x)[0] == pol_fp32.decide_sweep(swp_x)[0]
    assert math.isclose(pol.decide_sweep(swp_x)[1], pol_fp32.decide_sweep(swp_x)[1], rel_tol=1e-5)
    v1, w1 = pol.compute_local_cmd(loc_x, v_cap=0.075, w_turn=1.35)
    v2, w2 = pol_fp32.compute_local_cmd(loc_x, v_cap=0.075, w_turn=1.35)
    assert 0.0 <= v1 <= 0.075 and -1.35 <= w1 <= 1.35
    assert math.isclose(v1, v2, rel_tol=1e-5) and math.isclose(w1, w2, rel_tol=1e-5)


def test_default_policy_prefers_safe_large_frontiers_and_scales_sweep_arc():
    pol = default_distilled_explore_policy()
    # Safe large frontier vs hazard-adjacent frontier at same distance
    safe_big = (0.30, 0.10, 0.80, 0.60, 0.00, 0.20, 0.30, 0.0, 0.90, 0.30)
    near_haz = (0.30, 0.10, 0.80, 0.60, 1.00, 0.20, 0.30, 0.0, 0.90, 0.30)
    assert pol.score_frontier(safe_big) > pol.score_frontier(near_haz)

    # Just crossed doorway into unknown room -> wider sweep arc than open already-seen corridor
    do_door, arc_door = pol.decide_sweep((0.5, 0.8, 0.5, 1.0, 0.3, 0.5))
    do_open, arc_open = pol.decide_sweep((0.1, 0.05, 0.2, 0.0, 1.0, 0.2))
    assert do_door is True
    assert do_open is False
    assert arc_door > arc_open
    assert 2.10 <= arc_open <= 2.0 * math.pi + 0.15
    assert 2.10 <= arc_door <= 2.0 * math.pi + 0.15


def test_safety_shield_strictly_bounds_adversarial_local_policy():
    # Adversarial local policy trying to command huge speeds (+100, +100)
    adv = ExplorePolicyFP32(nbv_hid=0, sweep_hid=0, local_hid=0, enable_nbv=True, enable_sweep=True, enable_local=True)
    adv.set_flat_params([100.0] * adv.param_count())
    v_cap = 0.075
    w_turn = 1.35
    v, w = adv.compute_local_cmd([1.0] * LOCAL_IN, v_cap=v_cap, w_turn=w_turn)
    assert 0.0 <= v <= v_cap
    assert -w_turn <= w <= w_turn

    # Overhang reflex MUST override any learned policy immediately (brake first -> 0.0, 0.0)
    exp = SafeActiveExplorer(ExploreConfig(), origin_xy=(0.0, 0.0), policy_model=adv)
    exp.step(0.00, 0.0, 0.0, 0.0, sonar_m=1.2, pitch_deg=0.0, roll_deg=0.0)
    v0, w0, st0 = exp.step(0.05, 0.10, 0.0, 0.0, sonar_m=1.2, pitch_deg=-4.5, roll_deg=0.0, edge_blocked=True)
    assert st0["phase"] == PHASE_RECOVER
    assert v0 == 0.0 and w0 == 0.0


def test_explore_auto_loads_default_distilled_policy():
    exp = SafeActiveExplorer(origin_xy=(0.0, 0.0))
    st = exp.status_dict()
    assert st["policy_name"] == "E2_proc_tiny_140p"
    assert st["policy_bytes"] == 560

    # Classical E0 opt-out remains available for ablations
    exp_e0 = SafeActiveExplorer(ExploreConfig(use_learned_policy=False), origin_xy=(0.0, 0.0))
    assert exp_e0.policy_model is None
    assert "policy_name" not in exp_e0.status_dict()


def test_mujoco_distilled_policy_heldout_smoke():
    pytest.importorskip("mujoco")
    from dataclasses import replace
    from sim.mujoco.explore_policy_train import build_heldout_suite, run_policy_episode

    world = replace(build_heldout_suite()[0], duration_s=24.0, dt=0.002)  # H1_asymmetric_cliff_pillar
    pol = default_distilled_explore_policy().to_dict()
    m, _ = run_policy_episode(world, pol)
    assert m["fell"] is False
    assert m["hazard_reentries"] == 0
    assert m["max_nose_dip_deg"] < 3.0
    assert m["room1_final_cov"] > 0.45
