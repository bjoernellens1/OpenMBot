"""Targeted host tests for 6D impact sensing, measurement-conditioned sensors, and Gazebo SDF/logs."""
from __future__ import annotations

import json
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from openmbot.impact import ImpactDetector
from openmbot.impact_6d import (
    ABLATION_MODES,
    ACCEL_SCALE_8G,
    GRAVITY_M_S2,
    HYPOTHESES,
    SLAM_ACTIONS,
    MBot2RigidBody,
    WindowConfig,
    build_cad_surface_grid,
    build_coarse_surface_grid,
    convolve_measured_ir,
    estimate_impact_6d,
    evaluate_ablation_suite,
    reconstruct_impact_impulse,
    reconstruct_wrench_trace,
    synthesize_location_ir,
)
from openmbot.impact_estimators import (
    PRIORITY_MODEL_IDS,
    CompactTCNFP32Estimator,
    EventTriggeredImpactPipeline,
    HybridPhysicsLearnedEstimator,
    buffer_ram_budget_report,
    compare_three_estimator_families,
    esp32_size_tier,
)
from openmbot.impact_sensor_model import (
    DEFAULT_EVIDENCE_DIR,
    ContactForceChannel,
    ContactTrace,
    MeasurementConditionedSensorModel,
    extract_mujoco_contact_trace,
    inventory_physical_recordings,
)
from openmbot.model import mbot2_spec as spec
from openmbot.model.mass_properties import ASSEMBLED
from sim.gazebo.generate import CHASSIS_COLLISIONS
from sim.gazebo.impact_6d import (
    DYNAMIC_EXPERIMENT_TEMPLATES,
    SOURCE_GAZEBO_LOG,
    SOURCE_RIGID_SYNTHETIC,
    ImpactScenario,
    build_impact_world_sdf,
    default_gazebo_scenarios,
    evaluate_noise_sensitivity,
    export_gazebo_scenarios,
    gazebo_log_to_contact_trace,
    generate_benchmark_dataset,
    generate_synthetic_trial,
    load_trial_npz,
    parse_gazebo_contact_log,
    save_trial_npz,
)


def test_rigid_body_parity_and_cad_ray_visibility():
    body = MBot2RigidBody.stock()
    assert body.mass_kg == pytest.approx(ASSEMBLED.mass_kg, rel=0, abs=1e-9)
    np.testing.assert_allclose(body.com_vec, ASSEMBLED.centroid_m, atol=1e-9)
    np.testing.assert_allclose(body.imu_vec, spec.IMU_XYZ, atol=1e-9)
    np.testing.assert_allclose(body.mic_vec, spec.MIC_PORT_XYZ, atol=1e-9)
    # IMU lever arm is ~5.9 cm from CoM; ignoring it biases off-center shocks.
    assert np.linalg.norm(body.imu_lever_arm_vec) == pytest.approx(0.0593, abs=0.003)

    cad = build_cad_surface_grid()
    coarse = build_coarse_surface_grid()
    assert cad.is_cad and not coarse.is_cad
    assert len(cad.points_m) > 150
    # Verify interior recessed faces (like sonar's back face facing -X at x=0.082) were culled.
    sonar_back = [
        i for i, (c, n) in enumerate(zip(cad.components, cad.normals))
        if c == "sonar" and n[0] < -0.5
    ]
    assert sonar_back == []
    # Verify inner wheel sidewalls facing inward toward the chassis were culled.
    left_inner = [
        i for i, (c, n) in enumerate(zip(cad.components, cad.normals))
        if c == "left_tire" and n[1] < -0.5
    ]
    assert left_inner == []


def test_newton_euler_wrench_and_impulse_require_imu_lever_arm():
    # Clean off-center strike with strong angular acceleration to stress lever-arm physics.
    trial = generate_synthetic_trial("front_oblique", seed=7, noise_profile="clean")
    body = MBot2RigidBody.stock()
    gt_imp = np.asarray(trial["impulse_6d"])

    with_lever = reconstruct_impact_impulse(
        trial["t_s"], trial["accel_imu"], trial["gyro"],
        trial["impact_time_s"], impact_window_ms=25.0, up=trial["up"], body=body, use_lever_arm=True,
    )
    without_lever = reconstruct_impact_impulse(
        trial["t_s"], trial["accel_imu"], trial["gyro"],
        trial["impact_time_s"], impact_window_ms=25.0, up=trial["up"], body=body, use_lever_arm=False,
    )

    err_with = float(np.linalg.norm(with_lever["linear_impulse_ns"] - gt_imp[:3]))
    err_without = float(np.linalg.norm(without_lever["linear_impulse_ns"] - gt_imp[:3]))
    assert err_with < 0.008
    assert err_without > 3.0 * err_with
    assert float(np.linalg.norm(with_lever["angular_impulse_nms"] - gt_imp[3:])) < 0.001

    # Also verify instantaneous wrench trace shape & finite values
    trace = reconstruct_wrench_trace(
        trial["t_s"], trial["accel_imu"], trial["gyro"], up=trial["up"], body=body, use_lever_arm=True
    )
    assert trace["wrench_6d"].shape == (len(trial["t_s"]), 6)
    assert np.all(np.isfinite(trace["wrench_6d"]))


@pytest.mark.parametrize(
    "kind,expected_origin,expected_hyp,expected_action",
    [
        ("front_collision", "self_induced", "stationary_obstacle", "update_static_map_and_uncertainty"),
        ("corner_rotation", "self_induced", "stationary_obstacle", "update_static_map_and_uncertainty"),
        ("rear_collision", "self_induced", "stationary_obstacle", "update_static_map_and_uncertainty"),
        ("stationary_struck", "externally_induced", "moving_external_object", "inflate_pose_uncertainty_only"),
        ("moving_struck_laterally", "externally_induced", "moving_external_object", "inflate_pose_uncertainty_only"),
        ("rotating_struck_externally", "externally_induced", "moving_external_object", "inflate_pose_uncertainty_only"),
        ("top_chassis_contact", "externally_induced", "moving_external_object", "inflate_pose_uncertainty_only"),
        ("sustained_external_push", "externally_induced", "sustained_external_push", "inflate_pose_uncertainty_only"),
        ("hard_brake", "no_contact", "internal_disturbance", "none"),
        ("motor_reversal", "no_contact", "internal_disturbance", "none"),
        ("wheel_slip", "no_contact", "internal_disturbance", "none"),
        ("ramp_floor", "no_contact", "ground_disturbance", "none"),
        ("loud_non_contact_sound", "no_contact", "unknown", "none"),
    ],
)
def test_six_hypothesis_posterior_origin_and_slam_action(kind, expected_origin, expected_hyp, expected_action):
    trial = generate_synthetic_trial(kind, seed=42, noise_profile="clean")
    est = estimate_impact_6d(
        trial["t_s"], trial["accel_imu"], trial["gyro"],
        cmd_v_m_s=trial["cmd_v_m_s"], cmd_w_rad_s=trial["cmd_w_rad_s"],
        wheel_v_m_s=trial["wheel_v_m_s"], wheel_w_rad_s=trial["wheel_w_rad_s"],
        up=trial["up"], audio=trial["audio"], slam_obstacles_body=trial["slam_obstacles_body"],
        mode="A4",
    )
    assert set(est.hypothesis_probabilities.keys()) == set(HYPOTHESES)
    assert sum(est.hypothesis_probabilities.values()) == pytest.approx(1.0, abs=1e-4)
    assert est.slam_action in SLAM_ACTIONS
    assert est.is_contact == trial["is_contact"]
    assert est.impact_origin == expected_origin
    assert est.top_hypothesis == expected_hyp
    assert est.slam_action == expected_action
    if trial["is_contact"]:
        assert sum(est.surface_probabilities) == pytest.approx(1.0, abs=1e-6)
        assert est.contact_point_map_m is not None
        assert est.contact_point_mean_m is not None
        err_cm = float(np.linalg.norm(np.array(est.contact_point_map_m) - np.array(trial["contact_point_body_m"])) * 100.0)
        assert err_cm < 3.5


def test_configurable_windows_and_multi_contact_limitation():
    with pytest.raises(ValueError):
        WindowConfig(pre_window_ms=-10.0)
    win = WindowConfig(pre_window_ms=150.0, impact_window_ms=25.0, post_window_ms=80.0)
    tr = generate_synthetic_trial("multi_rapid_contacts", seed=19, noise_profile="clean")
    est = estimate_impact_6d(
        tr["t_s"], tr["accel_imu"], tr["gyro"],
        cmd_v_m_s=tr["cmd_v_m_s"], cmd_w_rad_s=tr["cmd_w_rad_s"],
        wheel_v_m_s=tr["wheel_v_m_s"], wheel_w_rad_s=tr["wheel_w_rad_s"],
        up=tr["up"], audio=tr["audio"], mode="A4", windows=win,
    )
    assert est.is_contact
    assert est.surface_entropy_nats > 0.0


def test_level2_measured_ir_convolution_hook():
    # Exact impulse response recovery when convolving a unit delta force with a measured IR
    ir = synthesize_location_ir((0.09, 0.02, 0.02), material="metal")
    force_delta = np.zeros(len(ir), dtype=np.float64)
    force_delta[5] = 10.0
    out = convolve_measured_ir(force_delta, ir, force_rate_hz=16000.0, audio_rate_hz=16000.0)
    np.testing.assert_allclose(out[5:], (10.0 * ir[:-5]).astype(np.float32), atol=1e-5)


def test_h0_physical_evidence_inventory_and_measurement_conditioned_sensor_model():
    ev_dir = Path(__file__).resolve().parents[1] / "docs/evidence/2026-12-16"
    inv = inventory_physical_recordings(ev_dir)
    assert inv["schema_version"] == "openmbot.impact_evidence_inventory.v1"
    by_file = {row["file"]: row for row in inv["imu_recordings"]}
    assert by_file["rest.npz"]["present"] is True
    assert by_file["rest.npz"]["effective_rate_hz"] == pytest.approx(90.5, abs=2.0)
    assert by_file["front.npz"]["present"] is True
    assert by_file["front.npz"]["clock_sync_with_audio"] is False
    assert inv["auxiliary_json"]["contact-acoustic.json"]["contact_minus_brake_peak_db"] == pytest.approx(11.84, abs=0.1)
    assert len(inv["identifiable_from_existing_data"]) >= 4
    assert len(inv["not_identifiable_from_existing_data"]) >= 3

    # Fit conditioned model directly from docs/evidence/2026-12-16/ and run through shared ContactTrace (MuJoCo adapter)
    sensor_model = MeasurementConditionedSensorModel.from_evidence(ev_dir)
    assert sensor_model.acoustic.calibrated_force_gain is False
    assert sensor_model.acoustic.reproduces_cyberpi_mic is False
    assert sensor_model.imu.effective_rate_hz == pytest.approx(89.0, abs=5.0)

    # Synthesize a mock MuJoCo step record buffer (no mujoco binary needed) -> ContactTrace -> conditioned sensor -> 6D estimator
    body = MBot2RigidBody.stock()
    dt = 0.001
    t = np.arange(0.0, 0.60, dt)
    pt = np.array([0.108, 0.02, 0.015])
    nrm = np.array([1.0, 0.0, 0.0])
    u = (t - 0.30) / 0.016
    pulse = np.where((u >= 0.0) & (u <= 1.0), np.sin(math.pi * u), 0.0)
    f_trace = pulse[:, None] * np.array([-16.0, -2.0, 0.0])[None, :]
    tau_trace = np.cross(pt - body.com_vec, f_trace)
    inv_I = np.linalg.inv(body.inertia_mat)
    omega = np.zeros((len(t), 3))
    alpha = np.zeros((len(t), 3))
    for k in range(len(t)):
        alpha[k] = inv_I @ (tau_trace[k] - np.cross(omega[k], body.inertia_mat @ omega[k]))
        if k + 1 < len(t):
            omega[k + 1] = omega[k] + alpha[k] * dt

    records = [
        {
            "t_s": float(t[k]),
            "a_com_body_m_s2": (f_trace[k] / body.mass_kg).tolist(),
            "omega_body_rad_s": omega[k].tolist(),
            "alpha_body_rad_s2": alpha[k].tolist(),
            "up_body": [0.0, 0.0, 1.0],
            "cmd_v_m_s": 0.35,
            "cmd_w_rad_s": 0.0,
            "wheel_v_m_s": 0.35 if t[k] < 0.30 else 0.35 * math.exp(-(t[k] - 0.30) / 0.03),
            "wheel_w_rad_s": 0.0,
            "contacts": (
                [{"point_body_m": pt.tolist(), "normal_body": nrm.tolist(), "force_body_n": f_trace[k].tolist(), "material": "wood", "body_name": "chassis"}]
                if pulse[k] > 0.0 else []
            ),
        }
        for k in range(len(t))
    ]
    trace = extract_mujoco_contact_trace(records, body=body)
    assert trace.source_engine == "mujoco"
    assert len(trace.contacts) == 1

    obs = sensor_model.observe(trace, seed=11)
    assert obs["conditioned_on"] == "docs/evidence/2026-12-16"
    assert obs["ring"].dtype == build_ring_dtype_check()
    assert obs["audio"].dtype == np.float32
    est = estimate_impact_6d(
        obs["t_s"], obs["accel_imu"], obs["gyro"],
        cmd_v_m_s=obs["cmd_v_m_s"], cmd_w_rad_s=obs["cmd_w_rad_s"],
        wheel_v_m_s=obs["wheel_v_m_s"], wheel_w_rad_s=obs["wheel_w_rad_s"],
        up=obs["up"], audio=obs["audio"], audio_rate_hz=obs["audio_rate_hz"],
        mode="A4",
    )
    assert est.is_contact
    assert est.impact_origin == "self_induced"
    assert est.impact_sector in ("front", "front_left")


def build_ring_dtype_check():
    from openmbot.impact_6d import ring_dtype
    return ring_dtype()


def test_gazebo_sdf_generation_and_all_seven_dynamic_templates(tmp_path):
    scenarios = default_gazebo_scenarios()
    exported_kinds = {sc.scenario_kind for sc in scenarios}
    for template in DYNAMIC_EXPERIMENT_TEMPLATES:
        assert template in exported_kinds

    manifest_path = export_gazebo_scenarios(tmp_path, scenarios)
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert len(manifest["scenarios"]) == len(scenarios)

    # Inspect one static and one dynamic SDF XML in detail
    for name in ("front_straight_wood.sdf", "dyn4_top_chassis_drop.sdf"):
        root = ET.parse(tmp_path / name).getroot()
        assert root.tag == "sdf" and root.attrib["version"] == "1.10"
        world = root.find("world")
        assert world.find('plugin[@name="gz::sim::systems::Contact"]') is not None
        assert world.find('plugin[@name="gz::sim::systems::Imu"]') is not None
        base_link = world.find('model[@name="openmbot"]/link[@name="base_link"]')
        imu = base_link.find('sensor[@name="imu"]')
        imu_pose = np.fromstring(imu.findtext("pose"), sep=" ")
        np.testing.assert_allclose(imu_pose[:3], spec.IMU_XYZ, atol=1e-6)
        contact_names = {el.attrib["name"] for el in base_link.findall('sensor[@type="contact"]')}
        for ch_name, *_ in CHASSIS_COLLISIONS:
            assert f"{ch_name}_contact" in contact_names


def test_parse_gazebo_contact_log_world_to_body_and_shared_trace(tmp_path):
    # Robot rotated 90 deg yaw (+pi/2 around Z) at world (1.0, 2.0, 0.03225).
    # Body +X aligns with World +Y; Body +Y aligns with World -X.
    yaw = math.pi / 2.0
    qw, qz = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    pos_w = np.array([1.0, 2.0, spec.WHEEL_RADIUS_M])
    # Contact on body front bumper (0.108, 0.0, 0.020) -> world (1.0, 2.108, 0.05225)
    p_body_gt = np.array([0.108, 0.0, 0.020])
    p_world = pos_w + np.array([-p_body_gt[1], p_body_gt[0], p_body_gt[2]])
    # Wall pushes robot backward along body -X -> world -Y
    f_body_gt = np.array([-18.0, 0.0, 0.0])
    f_world = np.array([0.0, -18.0, 0.0])
    n_world = np.array([0.0, 1.0, 0.0])  # outward normal = body +X = world +Y

    log_path = tmp_path / "gz_front_hit.jsonl"
    with log_path.open("w", encoding="utf-8") as fh:
        fh.write(json.dumps({"t": 0.0, "kind": "command", "value": [0.35, 0.0]}) + "\n")
        for k in range(40):
            t = k * 0.005
            fh.write(json.dumps({"t": t, "kind": "truth", "value": [*pos_w.tolist(), qw, 0.0, 0.0, qz]}) + "\n")
            fh.write(json.dumps({"t": t, "kind": "wheels", "value": [[0.0, 10.0], [0.0, 10.0]]}) + "\n")
            ax = -35.0 if 20 <= k <= 22 else 0.0
            fh.write(json.dumps({"t": t, "kind": "imu", "value": [[ax, 0.0, GRAVITY_M_S2], [0.0, 0.0, 0.0]]}) + "\n")
            if 20 <= k <= 22:
                fh.write(json.dumps({
                    "t": t,
                    "kind": "contact_wrench",
                    "value": {
                        "frame": "world",
                        "position": p_world.tolist(),
                        "normal": n_world.tolist(),
                        "force": f_world.tolist(),
                        "collision": "front_sensors",
                    },
                }) + "\n")

    parsed = parse_gazebo_contact_log(log_path, scenario_kind="front_collision")
    assert parsed["source_backend"] == SOURCE_GAZEBO_LOG
    assert parsed["source_backend"] != SOURCE_RIGID_SYNTHETIC
    assert parsed["is_contact"] is True
    assert parsed["impact_sector"] == "front"
    np.testing.assert_allclose(parsed["contact_point_body_m"], p_body_gt, atol=1e-6)
    np.testing.assert_allclose(parsed["force_body_n"], f_body_gt, atol=1e-6)
    np.testing.assert_allclose(parsed["contact_normal_body"], [1.0, 0.0, 0.0], atol=1e-6)

    # Also bridge through engine-agnostic ContactTrace
    c_trace = gazebo_log_to_contact_trace(log_path)
    assert c_trace.source_engine == "gazebo"
    assert len(c_trace.contacts) == 1


def test_pickle_free_npz_roundtrip_and_impact_detector_compat(tmp_path):
    # Pick a bumper-height straight front hit where horizontal shock dominates vertical lever-arm pitch.
    trial = None
    for seed in range(20):
        cand = generate_synthetic_trial("front_collision", seed=seed, noise_profile="realistic_200hz")
        if cand["contact_point_body_m"][2] >= 0.005:
            trial = cand
            break
    assert trial is not None
    assert trial["source_backend"] == SOURCE_RIGID_SYNTHETIC
    npz_path, json_path = save_trial_npz(trial, tmp_path / trial["trial_id"])
    assert npz_path.exists() and json_path.exists()

    loaded = load_trial_npz(npz_path)
    assert loaded["source_backend"] == SOURCE_RIGID_SYNTHETIC
    assert loaded["impact_sector"] == trial["impact_sector"]
    np.testing.assert_array_equal(loaded["ring"], trial["ring"])
    np.testing.assert_allclose(loaded["wrench_6d"], trial["wrench_6d"], atol=1e-9)

    # Feed generated ring rows directly into OpenMBot's passive ImpactDetector
    detector = ImpactDetector(loaded["accel_counts_per_g"])
    events = []
    for row in loaded["ring"]:
        ev = detector.update(
            int(row["t_us"]), row["a"], up=row["up"], flags=int(row["flags"]), wheel_mm_s=int(row["wheel_v"])
        )
        if ev is not None:
            events.append(ev)
    assert len(events) == 1


def test_a0_to_a5_ablation_and_noise_sensitivity_suite():
    dataset = generate_benchmark_dataset(trials_per_kind=3, seed=127, noise_profile="realistic_200hz")
    report = evaluate_ablation_suite(dataset, modes=ABLATION_MODES)

    assert report["schema_version"] == "openmbot.impact_6d.ablation.v1"
    assert report["esp32_lx6_measured"] is False
    assert report["compute_platform"] == "host_python_numpy_fp64"
    assert report["source_backends"] == [SOURCE_RIGID_SYNTHETIC]
    assert len(report["observability_limits"]) >= 2

    modes = report["modes"]
    assert set(modes.keys()) == set(ABLATION_MODES)
    # CAD hull (A3) improves localization over coarse origin-centered cylinder (A2)
    assert modes["A3"]["contact_loc_mean_cm"] < modes["A2"]["contact_loc_mean_cm"]
    # Adding microphone + movement history + CAD (A4/A5) lowers FPR and raises origin/SLAM accuracy over A0
    assert modes["A4"]["fpr"] <= modes["A0"]["fpr"]
    assert modes["A4"]["origin_accuracy"] > modes["A0"]["origin_accuracy"] + 0.15
    assert modes["A4"]["slam_action_accuracy"] > modes["A0"]["slam_action_accuracy"] + 0.15
    assert modes["A4"]["fpr_by_negative_scenario"]["loud_non_contact_sound"] == 0.0
    assert modes["A4"]["fpr_by_negative_scenario"]["hard_brake"] == 0.0
    # SLAM map prior (A5) improves or matches A4 localization error
    assert modes["A5"]["contact_loc_mean_cm"] <= modes["A4"]["contact_loc_mean_cm"] + 0.05

    noise_rep = evaluate_noise_sensitivity(trials_per_kind=2, seed=127, mode="A4")
    profs = noise_rep["profiles"]
    assert profs["clean"]["direction_error_mean_deg"] <= profs["realistic_90hz"]["direction_error_mean_deg"]
    assert profs["clean"]["force_rmse_n"] <= profs["realistic_90hz"]["force_rmse_n"]


def test_three_family_priority_models_calibration_and_event_trigger():
    # Disjoint train and test seeds (anti-leakage)
    train_ds = generate_benchmark_dataset(trials_per_kind=4, seed=127, noise_profile="realistic_200hz")
    test_ds = generate_benchmark_dataset(trials_per_kind=3, seed=10127, noise_profile="realistic_200hz")
    report = compare_three_estimator_families(train_ds, test_ds)

    assert report["schema_version"] == "openmbot.impact_6d.family_comparison.v2"
    assert report["esp32_lx6_measured"] is False
    assert set(report["models"].keys()) == set(PRIORITY_MODEL_IDS)
    assert set(report["families"].keys()) == {"classical_bayesian", "learned_fp32", "hybrid_physics_learned"}

    m = report["models"]
    # Classical Bayesian C3 and Hybrid H0 fit in Tiny/Small FP32 tiers and outperform C0 threshold baseline
    assert m["C3"]["learned_param_bytes_fp32"] == 0
    assert m["H0"]["learned_param_bytes_fp32"] <= 1024
    assert m["H0"]["esp32_size_tier"] == "Tiny (<=1 KiB)"
    assert m["L1"]["esp32_size_tier"] in ("Small (<=4 KiB)", "Compact (<=16 KiB)")
    assert m["L2"]["esp32_size_tier"] in ("Small (<=4 KiB)", "Compact (<=16 KiB)")
    assert m["C3"]["fpr"] <= m["C0"]["fpr"]
    assert m["H0"]["contact_loc_mean_cm"] < m["L1"]["contact_loc_mean_cm"]
    assert m["H0"]["contact_loc_mean_cm"] < m["L2"]["contact_loc_mean_cm"]

    # Calibration metrics & false alarms per simulated hour are present and finite
    for mid in PRIORITY_MODEL_IDS:
        assert m[mid]["hypothesis_calibration"]["brier_score"] is not None
        assert m[mid]["hypothesis_calibration"]["ece"] is not None
        assert m[mid]["false_alarms_per_sim_hour"] >= 0.0

    # H1-H4 summary & RAM budget report
    h = report["h1_to_h4_summary"]
    assert set(h.keys()) == {
        "H1_multimodal_vs_single",
        "H2_movement_history_impact",
        "H3_hybrid_vs_learned",
        "H4_esp32_budget_readiness",
    }
    ram = buffer_ram_budget_report(window_ms=200.0)
    assert ram["raw_audio_kib"] == pytest.approx(6.25, abs=0.01)
    assert ram["raw_imu_kib"] == pytest.approx(0.47, abs=0.01)
    assert ram["raw_total_kib"] == pytest.approx(6.72, abs=0.01)
    assert ram["streaming_total_kib"] < 1.0
    assert esp32_size_tier(256) == "Tiny (<=1 KiB)"
    assert esp32_size_tier(4096) == "Small (<=4 KiB)"
    assert esp32_size_tier(16384) == "Compact (<=16 KiB)"

    # Verify L2 TCN handles modality validity masks cleanly (e.g. mic dropped)
    tcn = CompactTCNFP32Estimator().fit(train_ds)
    pred_no_mic = tcn.predict(test_ds[0], modality_mask=(1.0, 1.0, 0.0))
    assert sum(pred_no_mic["region_probabilities"].values()) == pytest.approx(1.0, abs=1e-5)

    # Verify EventTriggeredImpactPipeline skips quiet non-contact sound trials without invoking full localizer
    h0_est = HybridPhysicsLearnedEstimator().fit(train_ds)
    pipe = EventTriggeredImpactPipeline(h0_est)
    quiet = generate_synthetic_trial("loud_non_contact_sound", seed=99, noise_profile="realistic_200hz")
    hit = generate_synthetic_trial("front_collision", seed=99, noise_profile="realistic_200hz")
    res_quiet = pipe.process(quiet)
    res_hit = pipe.process(hit)
    assert res_quiet["triggered"] is False and res_quiet["is_contact"] is False
    assert res_hit["triggered"] is True and res_hit["is_contact"] is True
    assert pipe.total_checked == 2 and pipe.total_triggered == 1


@pytest.mark.skipif(shutil.which("gz") is None, reason="Gazebo 'gz' binary not installed in host CI")
def test_live_gazebo_sdf_syntax_check(tmp_path):
    import subprocess

    sdf_path = tmp_path / "front.sdf"
    build_impact_world_sdf(ImpactScenario("front_check", "front_collision")).write(
        sdf_path, encoding="utf-8", xml_declaration=True
    )
    proc = subprocess.run(["gz", "sdf", "-k", str(sdf_path)], capture_output=True, text=True, timeout=30)
    assert proc.returncode == 0, proc.stderr
