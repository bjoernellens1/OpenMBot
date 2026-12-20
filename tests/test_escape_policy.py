"""Unit and MuJoCo tests for the distilled FP32 closed-loop tight-trap escape policy (Tier 1 #3)."""
from __future__ import annotations

import math
import pytest

from firmware.core.explore import ExploreConfig, PHASE_AVOID, PHASE_RECOVER, SafeActiveExplorer
from firmware.core.explore_policy_fp32 import (
    ESCAPE_IN,
    EscapePolicyFP32,
    default_distilled_escape_policy,
)


def test_default_escape_policy_footprint_and_safety_bounds():
    esc = default_distilled_escape_policy()
    assert esc.name == "S1_escape_tiny_6h"
    assert esc.param_count() == 80
    assert esc.memory_bytes() == 320

    # Round-trip serialization
    esc2 = EscapePolicyFP32.from_dict(esc.to_dict())
    f = (0.2, 0.1, 0.1, 0.08, 0.8, 0.2, 0.9, 1.0, 0.0, 0.1)
    assert esc.compute_cmd(f) == esc2.compute_cmd(f)

    # Adversarial extreme weights MUST stay strictly inside [-v_rev_max, +v_fwd_max] and [-w_max, +w_max]
    adv = EscapePolicyFP32(n_hid=0, params=[100.0] * (ESCAPE_IN * 2 + 2))
    v, w = adv.compute_cmd([1.0] * ESCAPE_IN, v_rev_max=0.14, v_fwd_max=0.075, w_max=1.35)
    assert -0.14 <= v <= 0.075
    assert -1.35 <= w <= 1.35


def test_explore_uses_escape_policy_in_phase_avoid_and_yields_to_overhang_shield():
    exp = SafeActiveExplorer(ExploreConfig(), origin_xy=(0.0, 0.0))
    assert exp.escape_model is not None

    # Static bump triggers PHASE_AVOID driven by EscapePolicyFP32 within safe bounds
    exp.step(0.00, 0.0, 0.0, 0.0, sonar_m=1.2)
    exp.step(0.05, 0.0, 0.0, 0.0, sonar_m=0.15, bump_seq=1, bump_kind="STATIC")
    assert exp.phase == PHASE_AVOID
    v_esc, w_esc, st = exp.step(0.15, 0.0, 0.0, 0.0, sonar_m=0.15)
    assert st["phase"] == PHASE_AVOID
    assert -0.14 <= v_esc <= exp.cfg.v_cautious
    assert -exp.cfg.w_turn <= w_esc <= exp.cfg.w_turn

    # Any overhang event during PHASE_AVOID MUST immediately pre-empt to PHASE_RECOVER (0.0 brake first!)
    v_h, w_h, st_h = exp.step(0.20, 0.0, 0.0, 0.0, sonar_m=0.15, pitch_deg=-4.5, edge_blocked=True)
    assert st_h["phase"] == PHASE_RECOVER
    assert v_h == 0.0 and w_h == 0.0


def test_mujoco_distilled_escape_policy_beats_fixed_avoid_smoke():
    pytest.importorskip("mujoco")
    from sim.mujoco.escape_trap_train import build_trap_suites, run_trap_episode

    _, held = build_trap_suites()
    # Test across 3 distinct held-out trap types including cliff-adjacent corner_cliff!
    sample = [held[0], held[3], held[9]]  # u_alcove, chair_cluster, corner_cliff
    pol = default_distilled_escape_policy().to_dict()
    esc_e0 = sum(1 for sc in sample if run_trap_episode(sc, None)[0]["escaped"])
    res_fp = [run_trap_episode(sc, pol)[0] for sc in sample]
    assert all(not r["fell"] for r in res_fp)
    assert sum(1 for r in res_fp if r["escaped"]) > esc_e0
