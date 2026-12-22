"""Tests for Multi-Diameter + POM25 Ball-Control Dual-Engine Co-Training (M3)."""
from __future__ import annotations

import pytest


def test_multiregime_cells_and_scoring():
    mod = pytest.importorskip("sim.gazebo.train_multidiameter_ball")
    cells = mod.build_multiregime_train_cells()
    assert len(cells) == 12
    assert len({c.name for c in cells}) == 12
    diameters = {c.diameter_mm for c in cells}
    assert {250, 350, 600, 650}.issubset(diameters)
    casters = {c.caster_profile for c in cells}
    assert casters == {"legacy_ball", "stock_axle", "pom25_ball"}
    gains = {c.low_pwm_gain for c in cells}
    assert 0.629 in gains and 1.0 in gains

    sample_rows = [{"weight": 1.0, "score": 80.0, "surv_pct": 90.0}, {"weight": 2.0, "score": 65.0, "surv_pct": 70.0}]
    obj, ms, mns = mod.score_multiregime_rows(sample_rows)
    assert ms == pytest.approx(80.0)
    assert mns == pytest.approx(70.0)
    assert obj == pytest.approx(70.0 + 0.18 * 70.0)


def test_gazebo_multiregime_objective_penalizes_600mm_regression():
    mod = pytest.importorskip("sim.gazebo.train_multidiameter_ball")
    good = {
        "regimes": {
            "gz_250_0p35kg_legacy": {"mean_score": 60.0, "mean_surv_pct": 80.0},
            "gz_600_1p30kg_legacy": {"mean_score": 70.0, "mean_surv_pct": 100.0},
            "gz_600_1p30kg_pom25": {"mean_score": 65.0, "mean_surv_pct": 90.0},
            "gz_600_1p30kg_stock_axle": {"mean_score": 62.0, "mean_surv_pct": 85.0},
            "gz_600_1p30kg_g0629": {"mean_score": 64.0, "mean_surv_pct": 88.0},
        }
    }
    bad_600 = {
        "regimes": {
            **good["regimes"],
            "gz_600_1p30kg_legacy": {"mean_score": 70.0, "mean_surv_pct": 85.0},
        }
    }
    assert mod.score_gazebo_multiregime(good) > mod.score_gazebo_multiregime(bad_600) + 30.0


def test_multiregime_single_cell_mujoco_smoke():
    pytest.importorskip("mujoco")
    mod = pytest.importorskip("sim.gazebo.train_multidiameter_ball")
    from sim.gazebo.cotrain_control import current_ball_steer_net

    cell = mod.build_multiregime_train_cells()[7]  # 600 mm pom25_ball
    net = current_ball_steer_net()
    res = mod._eval_multiregime_cell((cell, net["params"], 0.4, 0.002, 200))
    assert res["name"] == cell.name
    assert 0.0 <= res["surv_pct"] <= 100.0
    assert res["n"] == 4
