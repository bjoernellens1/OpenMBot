"""MuJoCo procedural impact playground & MAP-Elites coverage-search tests (Refs #127).

Skips cleanly in Linux Host tests CI where optional MuJoCo/trimesh/scipy packages
are not installed.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from openmbot.impact_6d import estimate_impact_6d
from openmbot.impact_estimators import ClassicalBayesianEstimator
from openmbot.impact_sensor_model import ContactTrace, MeasurementConditionedSensorModel
from sim.mujoco.impact_playground import (
    FLAT_FLOOR_CONTROL_KINDS,
    PlaygroundScenario,
    check_timestep_convergence,
    evaluate_flat_floor_control,
    flat_floor_control_scenarios,
    run_coverage_search,
    run_mujoco_episode,
)


EVIDENCE_DIR = Path(__file__).resolve().parents[1] / "docs/evidence/2026-12-16"


def test_inclined_ramp_and_dynamic_external_object_produce_valid_contact_traces():
    sensor_model = MeasurementConditionedSensorModel.from_evidence(EVIDENCE_DIR)

    inclined = PlaygroundScenario(
        name="test_inclined_wall",
        env_kind="inclined_obstacle",
        inclination_deg=15.0,
        robot_yaw_deg=10.0,
        motor_mode="released",
        obstacle_shape="wall",
        obstacle_dist_m=0.22,
        duration_s=0.55,
    )
    ep_inc = run_mujoco_episode(inclined, sensor_model=sensor_model, sensor_seed=1)
    assert ep_inc["finite_ok"] is True
    assert ep_inc["is_contact"] is True
    assert ep_inc["impact_origin"] == "self_induced"
    assert isinstance(ep_inc["contact_trace"], ContactTrace)
    assert ep_inc["contact_trace"].source_engine == "mujoco"
    assert len(ep_inc["contact_trace"].contacts) >= 1
    assert float(np.linalg.norm(ep_inc["impulse_6d"][:3])) > 0.05
    assert ep_inc["conditioned_on"] == "docs/evidence/2026-12-16"
    assert ep_inc["audio"].dtype == np.float32

    # Dynamic external falling/rolling sphere striking stationary robot on the side
    external = PlaygroundScenario(
        name="test_ext_side",
        env_kind="inclined_external_object",
        inclination_deg=0.0,
        motor_mode="released",
        obstacle_shape="none",
        external_object=True,
        ext_shape="sphere",
        ext_mass_kg=0.24,
        ext_radius_m=0.028,
        ext_pos_rel_m=(0.02, 0.22, 0.055),
        ext_vel_m_s=(0.0, -1.8, 0.0),
        duration_s=0.50,
    )
    ep_ext = run_mujoco_episode(external, sensor_model=sensor_model, sensor_seed=2)
    assert ep_ext["finite_ok"] is True
    assert ep_ext["is_contact"] is True
    assert ep_ext["impact_origin"] == "externally_induced"
    assert float(np.linalg.norm(ep_ext["impulse_6d"][:3])) > 0.04

    # Feed conditioned MuJoCo observation straight into openmbot.impact_6d estimator
    est = estimate_impact_6d(
        ep_inc["t_s"], ep_inc["accel_imu"], ep_inc["gyro"],
        cmd_v_m_s=ep_inc["cmd_v_m_s"], cmd_w_rad_s=ep_inc["cmd_w_rad_s"],
        wheel_v_m_s=ep_inc["wheel_v_m_s"], wheel_w_rad_s=ep_inc["wheel_w_rad_s"],
        up=ep_inc["up"], audio=ep_inc["audio"], audio_rate_hz=ep_inc["audio_rate_hz"],
        mode="A4",
    )
    assert est.is_contact is True
    assert est.impact_origin == "self_induced"


def test_flat_floor_held_out_controls_enforce_zero_slope_and_run_end_to_end():
    # Reject any sloped configuration claiming to be a flat-floor control
    with pytest.raises(ValueError, match="zero slope"):
        PlaygroundScenario(name="bad_ff", env_kind="flat_floor_driving", inclination_deg=10.0)

    scenarios = flat_floor_control_scenarios()
    kinds = {sc.env_kind for sc in scenarios}
    for required in FLAT_FLOOR_CONTROL_KINDS:
        assert required in kinds
    for sc in scenarios:
        assert sc.inclination_deg == 0.0 and sc.bank_deg == 0.0

    sensor_model = MeasurementConditionedSensorModel.from_evidence(EVIDENCE_DIR)
    report = evaluate_flat_floor_control(sensor_model=sensor_model)
    assert report["schema_version"] == "openmbot.mujoco.flat_floor_control.v1"
    assert report["scenario_count"] == len(scenarios)
    assert report["contact_detection_rate"] >= 0.70
    assert report["loc_median_cm"] is not None and report["loc_median_cm"] < 5.0
    # Verify simultaneous_contacts control actually produces >=2 simultaneous contacts in MuJoCo
    dual_row = next(r for r in report["scenarios"] if r["env_kind"] == "simultaneous_contacts")
    assert dual_row["max_simultaneous_contacts"] >= 2


def test_coverage_driven_map_elites_archive_and_estimator_bridge():
    sensor_model = MeasurementConditionedSensorModel.from_evidence(EVIDENCE_DIR)
    res = run_coverage_search(budget=16, seed=127, sensor_model=sensor_model)
    assert res["schema_version"] == "openmbot.mujoco.impact_coverage_search.v1"

    me = res["map_elites"]
    rand = res["random_baseline"]
    assert me["total_rollouts"] == 16 and rand["total_rollouts"] == 16
    assert me["unique_archive_cells"] >= 6
    assert me["sector_coverage_count"] >= 4
    assert me["valid_contacts"] >= 8
    assert len(res["map_elites_episodes"]) == me["unique_archive_cells"]

    # Feed discovered archive episodes directly into openmbot.impact_estimators
    c3 = ClassicalBayesianEstimator(mode="A4")
    ep0 = res["map_elites_episodes"][0]
    pred = c3.predict(ep0)
    assert "top_hypothesis" in pred and "slam_action" in pred


def test_timestep_convergence_check_finite_and_consistent():
    report = check_timestep_convergence(dts=(0.001, 0.0005))
    assert report["schema_version"] == "openmbot.mujoco.timestep_convergence.v1"
    for key in ("0.001", "0.0005"):
        assert report["runs"][key]["finite_ok"] is True
        assert report["runs"][key]["is_contact"] is True
    assert report["runs"]["0.001"]["impact_sector"] == report["runs"]["0.0005"]["impact_sector"]
    assert report["contact_point_diff_cm"] is not None and report["contact_point_diff_cm"] < 1.0
    assert report["linear_impulse_rel_diff"] is not None and report["linear_impulse_rel_diff"] < 0.20
