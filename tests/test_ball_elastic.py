"""Unit tests for P1a coupled elastic ball dynamics in MuJoCo."""

from dataclasses import replace
import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from sim.mujoco.ball_balance import Ball, Trial
from sim.mujoco.ball_compliance import measure_elastic
from sim.mujoco.ball_elastic import (
    ElasticBallConfig,
    ElasticTrial,
    ball_from_profile,
    build_modal_matrices,
)
from sim.mujoco.ball_profiles import ModalParameters, provisional_profiles


def test_negative_solref_validation_and_pair_override():
    with pytest.raises(ValueError):
        Ball(floor_solref=(-1000.0, 10.0))
    ball = Ball(
        diameter_mm=600,
        mass_kg=1.45,
        inertia_factor=2.0 / 3.0,
        floor_solref=(-1250.0, -14.0),
        tire_solref=(-1150.0, -13.0),
        caster_solref=(-900.0, -10.5),
    )
    trial = Trial(ball)
    pair_by_geom = {}
    for idx in range(trial.model.npair):
        g1, g2 = map(int, (trial.model.pair_geom1[idx], trial.model.pair_geom2[idx]))
        other = g2 if g1 == trial.ball_geom else g1
        pair_by_geom[trial.model.geom(other).name] = trial.model.pair_solref[idx]
    np.testing.assert_allclose(pair_by_geom["left_tread"], (-1150.0, -13.0))
    np.testing.assert_allclose(pair_by_geom["right_tread"], (-1150.0, -13.0))
    np.testing.assert_allclose(pair_by_geom["caster_contact"], (-900.0, -10.5))
    np.testing.assert_allclose(pair_by_geom["floor"], (-1250.0, -14.0))


def test_modal_matrices_reject_non_positive_definite_stiffness():
    bad = ModalParameters(
        masses=(0.12, 0.0035, 0.004, 0.25, 0.06),
        stiffness_diag=(100.0, 10.0, 10.0, 100.0, 100.0),
        damping_diag=(5.0, 0.2, 0.2, 5.0, 5.0),
        heave_roll_coupling=500.0,  # breaks K > 0
    )
    with pytest.raises(ValueError):
        build_modal_matrices(bad)


def test_elastic_ball_is_passive_and_conserves_action_reaction():
    profile = provisional_profiles()["nominal"]
    ball = ball_from_profile(profile)
    cfg = ElasticBallConfig.from_profile(profile)

    with ElasticTrial(ball, cfg, dt=0.0005) as trial:
        trial.reset(modal_q=(0.004, 0.001, -0.001, 0.003, 0.002))
        e0 = trial.elastic_energy_j()["total_mechanical_j"]
        for _ in range(1000):  # 0.5 s motors-off passive evolution
            mujoco.mj_step(trial.model, trial.data)
        e1 = trial.elastic_energy_j()["total_mechanical_j"]
        assert e1 <= e0 + 1e-4

        # Check callback produces finite modal telemetry and cleans up on context exit.
        row = trial.trace(np.zeros(2))
        assert len(row["modal"]["q"]) == 5
        assert np.all(np.isfinite(row["modal"]["q"]))

    # After context exit, passive callback must be detached so ordinary Trials run cleanly.
    plain = Trial(Ball())
    mujoco.mj_step(plain.model, plain.data)
    assert np.all(np.isfinite(plain.data.qpos))


def test_unilateral_wheel_load_couples_through_membrane_and_inflation_scales_stiffness():
    soft = measure_elastic("soft", dt=0.001)
    firm = measure_elastic("firm", dt=0.001)

    # Softer inflation compresses more under the same robot weight.
    assert soft["static_floor_compression_m"] > firm["static_floor_compression_m"]
    assert soft["static_heave_mode_m"] > firm["static_heave_mode_m"]

    # Net energy must decrease passively during depress-and-release.
    assert soft["energy_net_change_j"] <= 1e-4
    assert firm["energy_net_change_j"] <= 1e-4

    # Depressing left wheel shifts both heave and lateral tilt membrane modes.
    modal_shift = np.asarray(soft["unilateral_modal_shift_m"])
    assert abs(modal_shift[0]) > 1e-5  # heave shifts
    assert abs(modal_shift[1]) + abs(modal_shift[2]) > 1e-5  # lateral/pitch coupling shifts


def test_elastic_model_timestep_convergence():
    coarse = measure_elastic("nominal", dt=0.001)
    fine = measure_elastic("nominal", dt=0.0005)

    assert coarse["static_floor_compression_m"] == pytest.approx(
        fine["static_floor_compression_m"], rel=0.03
    )
    assert coarse["static_heave_mode_m"] == pytest.approx(
        fine["static_heave_mode_m"], rel=0.03
    )
    assert coarse["effective_restitution"] == pytest.approx(
        fine["effective_restitution"], rel=0.05
    )
