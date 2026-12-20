"""Closed-loop MuJoCo SLAM + Navigation + 6D Impact Arena tests (Refs #127)."""
from __future__ import annotations

import pytest

pytest.importorskip("mujoco")
pytest.importorskip("scipy")
pytest.importorskip("trimesh")

from dataclasses import replace

from sim.mujoco.slam_nav_impact import (
    SlamNavTuningConfig,
    default_hard_held_out_scenarios,
    default_hard_train_scenarios,
    default_held_out_scenarios,
    default_train_scenarios,
    evaluate_configs_parallel,
    generate_procedural_hard_scenarios,
    run_slam_nav_episode,
    score_episode_suite,
    tuned_h7_config,
)


def test_tuned_h7_discovers_blind_spot_curb_and_reaches_goal():
    """Low 3.0 cm curb is invisible to sonar; tuned H0.4+H7 maps it with zero phantom walls and reaches goal."""
    sc = default_held_out_scenarios()[0]  # heldout_low_curb_offset
    res = run_slam_nav_episode(sc, tuned_h7_config())
    assert res["physical_static_hits"] >= 1
    assert res["tactile_true_positive_obstacles"] >= 1
    assert res["phantom_obstacles_written"] == 0
    assert res["goal_reached_true"] is True
    assert res["slam_xy_rmse_cm"] < 15.0
    assert res["slam_neff"] >= 4.0


def test_tuned_h7_external_strike_relocalizes_without_phantom_wall():
    """Dynamic lateral external strike triggers relocalization with zero phantom walls and reaches goal."""
    sc = default_held_out_scenarios()[2]  # heldout_external_strike_right
    res = run_slam_nav_episode(sc, tuned_h7_config())
    assert res["physical_external_hits"] >= 1
    assert res["phantom_obstacles_written"] == 0
    assert res["relocalization_sweeps"] >= 1
    assert res["goal_reached_true"] is True
    assert res["slam_neff"] >= 4.0


def test_tuned_h7_hard_brake_distractor_has_zero_false_obstacles():
    """Hard braking + acoustic distractor course produces zero collisions and zero phantom walls."""
    sc = default_held_out_scenarios()[3]  # heldout_hard_brake_distractor
    res = run_slam_nav_episode(sc, tuned_h7_config())
    assert res["physical_static_hits"] == 0
    assert res["physical_external_hits"] == 0
    assert res["phantom_obstacles_written"] == 0
    assert res["goal_reached_true"] is True


def test_parallel_workers_deterministic_parity():
    """workers=1 and workers=2 produce identical closed-loop episode metrics."""
    sc = (
        replace(default_train_scenarios()[0], duration_s=5.0),
        replace(default_train_scenarios()[3], duration_s=5.0),
    )
    cfgs = (
        SlamNavTuningConfig(name="base", mode="baseline_no_impact", particles=20),
        tuned_h7_config(particles=20),
    )
    g1 = evaluate_configs_parallel(sc, cfgs, workers=1)
    g2 = evaluate_configs_parallel(sc, cfgs, workers=2)
    for cfg in cfgs:
        assert score_episode_suite(g1[cfg.name]) == score_episode_suite(g2[cfg.name])
        for e1, e2 in zip(g1[cfg.name], g2[cfg.name]):
            assert e1["true_goal_dist_m"] == e2["true_goal_dist_m"]
            assert e1["slam_xy_rmse_cm"] == e2["slam_xy_rmse_cm"]
            assert e1["tactile_obstacles_written"] == e2["tactile_obstacles_written"]
            assert e1["phantom_obstacles_written"] == e2["phantom_obstacles_written"]


def test_normal_guided_escape_and_look_where_you_bumped_run_cleanly():
    """6-room suite includes rear-bump alcove & sustained push; nav upgrades run deterministically."""
    train_sc = default_train_scenarios()
    held_sc = default_held_out_scenarios()
    assert len(train_sc) == 6
    assert len(held_sc) == 6
    cfg = replace(
        tuned_h7_config(particles=24),
        normal_guided_escape=True,
        prob_weighted_stamping=True,
        look_where_you_bumped=True,
    )
    res = run_slam_nav_episode(replace(held_sc[4], duration_s=8.0), cfg)
    assert res["slam_neff"] >= 2.0
    assert res["physical_static_hits"] >= 1


def test_tuned_h7_sustained_push_produces_zero_phantom_walls():
    """Heavy slow lateral sustained push triggers uncertainty inflation with 0 phantom walls."""
    sc = default_held_out_scenarios()[5]  # heldout_sustained_push_right
    res = run_slam_nav_episode(sc, tuned_h7_config())
    assert res["physical_external_hits"] >= 1
    assert res["phantom_obstacles_written"] == 0
    assert res["goal_reached_true"] is True


def test_procedural_hard_maze_generator_and_zero_phantom_attack():
    """Seeded procedural hard mazes have disjoint splits and 0 phantom walls under combined maze+attack stress."""
    tr = default_hard_train_scenarios()
    ho = default_hard_held_out_scenarios()
    assert len(tr) == 12
    assert len(ho) == 12
    assert {s.seed for s in tr}.isdisjoint({s.seed for s in ho})
    assert {s.name for s in tr}.isdisjoint({s.name for s in ho})
    # Determinism check
    assert generate_procedural_hard_scenarios((401,), split="hard_held_out") == ho[:4]
    # Run one held-out procedural maze under attack (curb + baffle + external strike/push + brake/audio distractors)
    attack_sc = ho[1]
    res = run_slam_nav_episode(attack_sc, tuned_h7_config(particles=32))
    assert res["phantom_obstacles_written"] == 0
    assert res["slam_neff"] >= 2.0


def test_forward_em_probabilistic_mapper_in_closed_loop_mujoco():
    """ForwardModelEMMap (M3) runs cleanly inside closed-loop MuJoCo with 0 phantom walls."""
    sc = default_held_out_scenarios()[0]  # heldout_low_curb_offset
    cfg = replace(tuned_h7_config(), mapper_mode="forward_em")
    res = run_slam_nav_episode(sc, cfg)
    assert res["phantom_obstacles_written"] == 0
    assert res["tactile_true_positive_obstacles"] >= 1
    assert res["goal_reached_true"] is True
