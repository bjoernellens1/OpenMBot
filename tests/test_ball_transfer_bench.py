"""Tests for the factorial 250 mm <-> 600 mm Ball-Control Transfer Boundary Benchmark."""
from __future__ import annotations

import pytest


def test_transfer_cell_and_factorial_grid():
    bench = pytest.importorskip("sim.gazebo.ball_transfer_bench")
    grid = bench.build_mujoco_factorial_grid("legacy_ball")
    assert len(grid) == 32
    tags = {c.tag for c in grid}
    assert len(tags) == 32
    # Verify exact inertia factor calculation for thin-shell 600 mm sphere
    c600 = bench.TransferCell(600, 0.078, True, 0.80, 1.0, "pom25_ball")
    assert abs(c600.inertia_factor - (2.0 / 3.0)) < 1e-6


def test_compute_main_effects_exact_linear_decomposition():
    bench = pytest.importorskip("sim.gazebo.ball_transfer_bench")
    grid = bench.build_mujoco_factorial_grid("legacy_ball")
    rows = []
    for c in grid:
        # Synthetic exact additive response + diameter*gain interaction
        val = (
            40.0
            + (20.0 if c.diameter_mm == 600 else 0.0)
            + (6.0 if c.inertia_kgm2 == 0.012 else 0.0)
            + (4.0 if c.stiff_contact else 0.0)
            + (-2.0 if c.friction_mu == 0.85 else 0.0)
            + (10.0 if c.low_pwm_gain == 1.0 else 0.0)
            + (12.0 if (c.diameter_mm == 600 and c.low_pwm_gain == 1.0) else 0.0)
        )
        rows.append({"cell": c.__dict__, "mean_surv_pct": val})
    eff = bench.compute_main_effects(rows)
    assert eff["diameter_mm"] == pytest.approx(26.0, abs=1e-6)
    assert eff["inertia_kgm2"] == pytest.approx(6.0, abs=1e-6)
    assert eff["stiff_contact"] == pytest.approx(4.0, abs=1e-6)
    assert eff["friction_mu"] == pytest.approx(-2.0, abs=1e-6)
    assert eff["low_pwm_gain"] == pytest.approx(16.0, abs=1e-6)
    assert eff["gain_effect_on_600mm_pp"] == pytest.approx(22.0, abs=1e-6)
    assert eff["gain_effect_on_250mm_pp"] == pytest.approx(10.0, abs=1e-6)
    assert eff["diameter_x_gain_interaction_pp"] == pytest.approx(12.0, abs=1e-6)


def test_gazebo_sdf_accepts_explicit_inertia_mu_and_caster():
    ball_sim = pytest.importorskip("sim.gazebo.ball_sim2sim")
    for prof in ("legacy_ball", "stock_axle", "pom25_ball"):
        tree = ball_sim.build_ball_world_sdf(
            ball_radius=0.300,
            ball_mass=1.30,
            ball_mu=0.55,
            ball_inertia=0.012,
            caster_profile=prof,
        )
        root = tree.getroot()
        ball_model = root.find(".//model[@name='ball']")
        assert ball_model is not None
        ixx = float(ball_model.findtext(".//inertial/inertia/ixx"))
        assert ixx == pytest.approx(0.012, rel=1e-6)
        mu = float(ball_model.findtext(".//collision[@name='shell']/surface/friction/ode/mu"))
        assert mu == pytest.approx(0.55, rel=1e-6)


def test_mujoco_single_transfer_cell_smoke():
    pytest.importorskip("mujoco")
    bench = pytest.importorskip("sim.gazebo.ball_transfer_bench")
    cell = bench.TransferCell(600, 0.078, False, 0.80, 1.0, "pom25_ball", "ptfe_lubed")
    res = bench._eval_mujoco_cell((cell, "m2_fp32", None, 0.4, 0.002, 0.16))
    assert res["n_episodes"] == 4
    assert 0.0 <= res["mean_surv_pct"] <= 100.0
    assert len(res["per_course_surv_pct"]) == 4
