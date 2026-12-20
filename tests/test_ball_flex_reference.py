"""Unit tests for P2b MuJoCo Flex pressurized shell reference."""

import math
import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

import trimesh

from sim.mujoco.ball_flex_reference import (
    FlexBallConfig,
    P_ATM_PA,
    PressurizedFlexBall,
    calibrate_profile_from_flex,
    enclosed_volume_and_area_vectors,
    polytropic_pressure_forces,
)


def test_polytropic_pressure_forces_conserve_momentum_and_track_volume():
    mesh = trimesh.creation.icosphere(subdivisions=2, radius=0.30)
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    faces = np.asarray(mesh.faces, dtype=np.int32)
    vol0, _ = enclosed_volume_and_area_vectors(verts, faces)
    if vol0 < 0.0:
        faces = faces[:, [0, 2, 1]]
        vol0 = -vol0

    # Icosphere volume should approximate 4/3 * pi * R^3 within ~3%.
    analytic_vol = (4.0 / 3.0) * math.pi * (0.30**3)
    assert vol0 == pytest.approx(analytic_vol, rel=0.04)

    # Compress ball vertically by 5% -> volume drops, gauge pressure rises, net force still identically zero.
    deformed = verts.copy()
    deformed[:, 2] *= 0.95
    forces, vol1, p_gauge = polytropic_pressure_forces(
        deformed,
        faces,
        v0_m3=vol0,
        p_abs_0_pa=P_ATM_PA + 3200.0,
        gamma=1.22,
    )
    assert vol1 < vol0
    assert p_gauge > 3200.0
    np.testing.assert_allclose(forces.sum(axis=0), np.zeros(3), atol=1e-10)


def test_higher_internal_pressure_reduces_indentation_and_exhibits_unilateral_coupling():
    low_cfg = FlexBallConfig(subdivisions=1, pressure_gauge_pa=1500.0, dt=0.0005)
    high_cfg = FlexBallConfig(subdivisions=1, pressure_gauge_pa=6500.0, dt=0.0005)

    with PressurizedFlexBall(low_cfg) as low_ball:
        r_low = low_ball.measure_top_indentation(load_n=6.0, settle_s=0.10, load_s=0.10)
        coupling = low_ball.measure_unilateral_coupling(load_n=3.5, settle_s=0.08, load_s=0.08)

    with PressurizedFlexBall(high_cfg) as high_ball:
        r_high = high_ball.measure_top_indentation(load_n=6.0, settle_s=0.10, load_s=0.10)

    assert r_low["top_indentation_m"] > r_high["top_indentation_m"]
    assert r_high["effective_stiffness_n_m"] > r_low["effective_stiffness_n_m"]
    assert coupling["left_drop_m"] > 1e-4
    # Unilateral pressure on left side couples across the pressurized shell to the right crown.
    assert abs(coupling["right_drop_m"]) > 1e-5


def test_flex_shell_with_robot_and_reduced_model_calibration():
    cfg_robot = FlexBallConfig(subdivisions=1, pressure_gauge_pa=3500.0, dt=0.0005, include_robot=True)
    with PressurizedFlexBall(cfg_robot) as flex_robot:
        flex_robot.reset()
        flex_robot.step(120)
        assert np.all(np.isfinite(flex_robot.data.qpos))
        assert flex_robot.shell_metrics()["volume_ratio"] > 0.5

    cfg_cal = FlexBallConfig(subdivisions=1, pressure_gauge_pa=3200.0, dt=0.0005)
    calibrated, metrics = calibrate_profile_from_flex(cfg_cal)
    assert calibrated.k1_floor_n_m.provenance == "fitted"
    assert calibrated.k1_floor_n_m.value >= 100.0
    assert metrics["high_load"]["top_indentation_m"] > metrics["low_load"]["top_indentation_m"]
