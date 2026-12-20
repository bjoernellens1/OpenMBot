"""Fail-closed tests for the bounded real-world validation & rollout gate harness (Refs #127, #151)."""
from __future__ import annotations

import json
import math
from pathlib import Path

from scripts.validate_rollout import (
    check_g0_preflight,
    check_g1_profile,
    check_g2_tap_bench,
    check_g3_sonar_bench,
    check_g4_tactile_crawl,
    check_g5_ball_passive,
    evaluate_promotion,
    init_rollout_ledger,
    main as rollout_main,
)


def _valid_g1():
    return {
        "motors_disarmed": True,
        "imu_accel_fs_g_readback": 8,
        "h04_p99_ms": 0.42,
        "h04_max_ms": 0.85,
        "ball_p99_ms": 0.14,
        "host_parity_max_err": 1.2e-6,
        "zero_heap_allocs": True,
        "slam_feed_drops": 0,
    }


def _valid_g2():
    taps = [
        {"region": f"r{i % 6}", "detected": True, "region_correct": True, "imu_clipped": False, "mic_snr_db": 12.5}
        for i in range(18)
    ]
    distractors = [
        {"kind": "audio_only" if i < 5 else "external_push", "false_static_contact": False, "phantom_tactile_written": False}
        for i in range(10)
    ]
    return {"motors_disarmed": True, "tap_trials": taps, "distractor_trials": distractors}


def _valid_g3():
    # Synthetic bounded doorway sweep + open corridor (true_corridor_horizon_m = 2.6 m)
    samples = []
    t = 0.0
    for i in range(45):
        yaw = math.radians(-65.0 + 130.0 * i / 44.0)
        # Doorway clear in |yaw| <= 16 deg, near jambs at 0.58 m outside
        r = 2.65 if abs(yaw) <= math.radians(16.0) else 0.58
        samples.append({"t": t, "sx": 0.0, "sy": 0.0, "yaw": yaw, "range_m": r, "pivot": [0.0, 0.0]})
        t += 0.05
    return {
        "max_linear_mps": 0.15,
        "total_travel_m": 0.85,
        "hard_brake_phantom_obstacles": 0,
        "true_corridor_horizon_m": 2.60,
        "bounds": [-0.6, 2.9, -1.2, 1.2],
        "eval_pose_xyyaw": [0.0, 0.0, 0.0],
        "samples": samples,
    }


def _valid_g4():
    return {
        "max_linear_mps": 0.12,
        "max_trial_travel_m": 0.55,
        "max_lease_stop_ms": 132.0,
        "low_curb_trials": [
            {"stamped": True, "stamp_error_cm": 5.2, "jolt_gate_active": True},
            {"stamped": True, "stamp_error_cm": 6.8, "jolt_gate_active": True},
            {"stamped": True, "stamp_error_cm": 4.5, "jolt_gate_active": True},
        ],
        "external_nudge_trials": [
            {"phantom_stamped": False, "slam_flag_wanted": True},
            {"phantom_stamped": False, "slam_flag_wanted": True},
            {"phantom_stamped": False, "slam_flag_wanted": True},
        ],
    }


def _valid_g5():
    return {
        "motors_disarmed": True,
        "parameter_provenance": {
            "rib_geometry_friction_anisotropy": "measured",
            "ball_viscoelastic_damping": "fitted",
            "ball_inflation_stiffness": "measured",
        },
        "ringdown_freq_err_pct": 6.4,
        "damping_rel_err": 0.14,
        "passive_fallout_compared": True,
    }


def test_g0_live_repo_preflight_and_fail_closed_device_checks():
    res = check_g0_preflight()
    assert res.passed is True, res.reasons
    assert res.metrics["esp32_lx6_runtime_cycles_measured"] is False

    # Device preflight fails closed if backup or rollback missing or low battery
    bad = check_g0_preflight(backup_verified=False, ota_rollback_verified=True, battery_v=4.0)
    assert bad.passed is False
    assert "failed:local_flash_backup_verified" in bad.reasons

    low_batt = check_g0_preflight(backup_verified=True, ota_rollback_verified=True, battery_v=3.4)
    assert low_batt.passed is False
    assert "failed:battery_voltage_ge_3_6v" in low_batt.reasons

    good_dev = check_g0_preflight(backup_verified=True, ota_rollback_verified=True, battery_v=4.05)
    assert good_dev.passed is True


def test_g1_through_g5_pass_valid_and_fail_closed_on_safety_violations():
    assert check_g1_profile(_valid_g1()).passed is True
    g1_armed = _valid_g1()
    g1_armed["motors_disarmed"] = False
    assert check_g1_profile(g1_armed).passed is False
    g1_slow = _valid_g1()
    g1_slow["h04_p99_ms"] = 1.4
    assert check_g1_profile(g1_slow).passed is False

    assert check_g2_tap_bench(_valid_g2()).passed is True
    g2_phantom = _valid_g2()
    g2_phantom["distractor_trials"][0]["phantom_tactile_written"] = True
    assert check_g2_tap_bench(g2_phantom).passed is False

    assert check_g3_sonar_bench(_valid_g3()).passed is True
    g3_fast = _valid_g3()
    g3_fast["max_linear_mps"] = 0.30
    assert check_g3_sonar_bench(g3_fast).passed is False
    g3_brake_ph = _valid_g3()
    g3_brake_ph["hard_brake_phantom_obstacles"] = 1
    assert check_g3_sonar_bench(g3_brake_ph).passed is False

    assert check_g4_tactile_crawl(_valid_g4()).passed is True
    g4_ph = _valid_g4()
    g4_ph["external_nudge_trials"][1]["phantom_stamped"] = True
    assert check_g4_tactile_crawl(g4_ph).passed is False

    assert check_g5_ball_passive(_valid_g5()).passed is True
    g5_assumed = _valid_g5()
    g5_assumed["parameter_provenance"]["rib_geometry_friction_anisotropy"] = "assumed"
    assert check_g5_ball_passive(g5_assumed).passed is False


def test_independent_track_promotion_and_cli_roundtrip(tmp_path: Path):
    ledger_p = tmp_path / "ledger.json"
    assert rollout_main(["init-ledger", "--out", str(ledger_p)]) == 0
    ledger = json.loads(ledger_p.read_text(encoding="utf-8"))
    # Fresh ledger blocks every track until device preflight + bench gates pass
    prom0 = evaluate_promotion(ledger)
    assert prom0["all_tracks_ready"] is False
    assert prom0["tracks"]["track1_host_probabilistic_sonar"]["ready_for_production_integration"] is False
    assert prom0["tracks"]["track2_firmware_virtual_bumper_slam"]["ready_for_production_integration"] is False
    assert prom0["tracks"]["track3_ball_passive_qualification"]["ready_for_production_integration"] is False

    # Complete G0 (device) + G3 -> Track 1 becomes ready while Track 2 & 3 remain cleanly gated!
    assert rollout_main([
        "preflight", "--backup-verified", "--ota-rollback-verified", "--battery-v", "4.05", "--ledger", str(ledger_p)
    ]) == 0
    g3_p = tmp_path / "g3.json"
    g3_p.write_text(json.dumps(_valid_g3()), encoding="utf-8")
    assert rollout_main(["sonar-bench", "--in", str(g3_p), "--ledger", str(ledger_p)]) == 0

    ledger1 = json.loads(ledger_p.read_text(encoding="utf-8"))
    prom1 = evaluate_promotion(ledger1)
    assert prom1["tracks"]["track1_host_probabilistic_sonar"]["ready_for_production_integration"] is True
    assert prom1["tracks"]["track2_firmware_virtual_bumper_slam"]["ready_for_production_integration"] is False
    assert prom1["tracks"]["track3_ball_passive_qualification"]["ready_for_production_integration"] is False

    # Complete G1 + G2 + G4 -> Track 2 becomes ready while Track 3 (ball) stays independently gated until G5!
    for cmd, payload in (("profile-check", _valid_g1()), ("tap-bench", _valid_g2()), ("tactile-crawl", _valid_g4())):
        fp = tmp_path / f"{cmd}.json"
        fp.write_text(json.dumps(payload), encoding="utf-8")
        assert rollout_main([cmd, "--in", str(fp), "--ledger", str(ledger_p)]) == 0

    ledger2 = json.loads(ledger_p.read_text(encoding="utf-8"))
    prom2 = evaluate_promotion(ledger2)
    assert prom2["esp32_lx6_runtime_cycles_measured"] is True
    assert prom2["tracks"]["track2_firmware_virtual_bumper_slam"]["ready_for_production_integration"] is True
    assert prom2["tracks"]["track3_ball_passive_qualification"]["ready_for_production_integration"] is False

    # Complete G5 -> all tracks ready
    g5_p = tmp_path / "g5.json"
    g5_p.write_text(json.dumps(_valid_g5()), encoding="utf-8")
    assert rollout_main(["ball-passive", "--in", str(g5_p), "--ledger", str(ledger_p)]) == 0
    assert rollout_main(["promote-check", "--ledger", str(ledger_p)]) == 0
