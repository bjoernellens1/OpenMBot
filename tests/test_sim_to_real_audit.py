"""Unit tests for the Sim-to-Real Uncertainty, Cross-Physics & Sensitivity Audit Harness."""

import json
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from sim.mujoco.ball_distill import (
    CompactMlpStudent,
    ESP32_PENDING_STATUS,
    SymbolicLawStudent,
    load_seed_fallback_teacher,
)
from sim.mujoco.sim_to_real_audit import (
    AuditPerturbation,
    PHYSICAL_VALIDATION_STATUS,
    PHYSICS_TIERS,
    compute_sensitivity_ranking,
    default_cross_physics_suite,
    default_stress_suite,
    main as audit_main,
    run_sim_to_real_audit,
)


def _compact_stress_subset() -> tuple[AuditPerturbation, ...]:
    """Minimal fast subset covering inflation, damping, timestep, sensor, and actuator axes."""
    wanted = {
        "inflation_soft",
        "damping_low_0.5x",
        "timestep_fine_0.5ms",
        "imu_noise_2.5x_bias_drift",
        "control_delay_plus_40ms",
        "motor_gain_asymmetry_15pct",
    }
    return tuple(p for p in default_stress_suite(fast=True) if p.name in wanted)


def test_sensitivity_ranking_orders_and_aggregates_by_physical_parameter():
    baseline = {
        "name": "tier_elastic",
        "mean_hold_s": 1.0,
        "min_hold_s": 0.8,
        "capture_rate": 1.0,
    }
    stress_results = [
        {
            "name": "inflation_soft",
            "category": "inflation",
            "physical_parameter": "ball_inflation_stiffness",
            "bench_measurement": "P0 Exp 2-3",
            "provenance_status": "assumed",
            "mean_hold_s": 0.40,
            "min_hold_s": 0.20,
            "capture_rate": 0.50,
        },
        {
            "name": "inflation_firm",
            "category": "inflation",
            "physical_parameter": "ball_inflation_stiffness",
            "bench_measurement": "P0 Exp 2-3",
            "provenance_status": "assumed",
            "mean_hold_s": 0.85,
            "min_hold_s": 0.70,
            "capture_rate": 1.0,
        },
        {
            "name": "damping_low_0.5x",
            "category": "damping",
            "physical_parameter": "ball_viscoelastic_damping",
            "bench_measurement": "P0 Exp 3 & 6",
            "provenance_status": "assumed",
            "mean_hold_s": 0.70,
            "min_hold_s": 0.50,
            "capture_rate": 0.75,
        },
        {
            "name": "encoder_quant_3deg",
            "category": "sensor",
            "physical_parameter": "encoder_quantization_backlash",
            "bench_measurement": "Passive backlash check",
            "provenance_status": "assumed",
            "mean_hold_s": 0.98,
            "min_hold_s": 0.80,
            "capture_rate": 1.0,
        },
    ]

    ranked = compute_sensitivity_ranking(baseline, stress_results, duration_s=1.0)
    assert [r["rank"] for r in ranked] == [1, 2, 3]
    assert [r["physical_parameter"] for r in ranked] == [
        "ball_inflation_stiffness",
        "ball_viscoelastic_damping",
        "encoder_quantization_backlash",
    ]
    assert ranked[0]["worst_stress_group"] == "inflation_soft"
    assert ranked[0]["max_hold_drop_s"] == pytest.approx(0.60)
    assert ranked[0]["max_capture_drop_pp"] == pytest.approx(50.0)
    assert ranked[0]["max_sensitivity_score"] > ranked[1]["max_sensitivity_score"] > ranked[2]["max_sensitivity_score"]


def test_deterministic_cross_physics_and_stress_audit_schema():
    teacher, prov = load_seed_fallback_teacher(seed_index=1)
    subset = _compact_stress_subset()

    report_a = run_sim_to_real_audit(
        teacher,
        actor_provenance=prov,
        seed=151,
        scenario_count=1,
        duration_s=0.25,
        release_scale=0.35,
        flex_subdivisions=1,
        stress_suite=subset,
    )
    report_b = run_sim_to_real_audit(
        teacher,
        actor_provenance=prov,
        seed=151,
        scenario_count=1,
        duration_s=0.25,
        release_scale=0.35,
        flex_subdivisions=1,
        stress_suite=subset,
    )

    # Exact determinism across repeated seeded runs.
    assert report_a == report_b

    # JSON round-trip validity and explicit schema / hardware-deferral labeling.
    serialized = json.loads(json.dumps(report_a))
    assert serialized["schema_version"] == "sim_to_real_audit.v1"
    assert serialized["actor"]["actor_type"] == "ElasticBouncePolicy"
    assert serialized["evaluation_config"]["split_instances"] == "held_out_instances"
    assert serialized["evaluation_config"]["split_releases"] == "held_out_releases"

    # Cross-physics matrix covers all 4 required tiers.
    cp = serialized["cross_physics_matrix"]
    assert tuple(cp.keys()) == PHYSICS_TIERS
    for tier in PHYSICS_TIERS:
        assert cp[tier]["physics_tier"] == tier
        assert cp[tier]["zero_assistance_verified"] is True
        assert 0.0 <= cp[tier]["mean_hold_s"] <= 0.25 + 1e-6
    assert serialized["flex_calibration"]["calibrated_k1_n_m"] >= 100.0

    # Readiness block enforces explicit deferred physical validation and safety boundaries.
    readiness = serialized["sim_to_real_readiness"]
    assert readiness["physical_validation_status"] == PHYSICAL_VALIDATION_STATUS
    assert readiness["physical_validation_status"] == "deferred_until_mid_january_hardware_available"
    assert readiness["esp32_lx6_status"] == ESP32_PENDING_STATUS
    assert readiness["simulation_only"] is True
    assert readiness["physical_actuation_authorized"] is False
    assert readiness["zero_assistance_verified_all"] is True

    # Timestep convergence was computed from dt=1.0 ms vs 0.5 ms.
    tc = readiness["timestep_convergence"]
    assert tc["coarse_dt_s"] == pytest.approx(0.001)
    assert tc["fine_dt_s"] == pytest.approx(0.0005)
    assert tc["abs_hold_diff_s"] >= 0.0

    # Worst-group summary accurately reflects minimum hold across all evaluated groups.
    all_groups = [*cp.values(), *serialized["stress_results"]]
    min_overall_hold = min(g["mean_hold_s"] for g in all_groups)
    assert readiness["worst_group"]["overall_mean_hold_s"] == pytest.approx(min_overall_hold)

    # Sensitivity ranking & physical bench priority exclude numerical-only timestep check from bench list.
    ranking = serialized["sensitivity_ranking"]
    assert len(ranking) == len(subset)
    assert [r["rank"] for r in ranking] == list(range(1, len(ranking) + 1))
    bench_order = readiness["priority_mid_january_bench_order"]
    assert all(b["physical_parameter"] != "solver_timestep_convergence" for b in bench_order)
    assert [b["priority"] for b in bench_order] == list(range(1, len(bench_order) + 1))

    # 11-item mid-January readiness checklist present and well-formed.
    checklist = readiness["mid_january_readiness"]
    assert len(checklist) == 11
    assert checklist[-1]["status"] == PHYSICAL_VALIDATION_STATUS


def test_audit_supports_distilled_mlp_and_symbolic_students():
    # Minimal synthetic fit to keep unit test fast while exercising full student paths.
    rng = np.random.default_rng(7)
    mlp = CompactMlpStudent(history_len=3, hidden_dim=4, use_phase_features=True, ablation="full", seed=7)
    x_dummy = rng.normal(scale=0.2, size=(12, mlp.in_dim)).astype(np.float32)
    y_dummy = rng.uniform(-0.1, 0.1, size=(12, 2)).astype(np.float32)
    mlp.fit(x_dummy, y_dummy, epochs=5, lr=0.02)

    sym = SymbolicLawStudent(max_terms=4)
    obs_dummy = rng.normal(scale=0.2, size=(16, 11)).astype(np.float32)
    sym.fit(obs_dummy, rng.uniform(-0.1, 0.1, size=(16, 2)).astype(np.float32))

    cp_two = tuple(p for p in default_cross_physics_suite() if p.physics_tier in ("rigid", "elastic"))
    st_two = tuple(p for p in default_stress_suite(fast=True) if p.name in ("inflation_soft", "encoder_quant_3deg"))

    rep_mlp = run_sim_to_real_audit(
        mlp,
        seed=151,
        scenario_count=1,
        duration_s=0.15,
        cross_physics_suite=cp_two,
        stress_suite=st_two,
    )
    rep_sym = run_sim_to_real_audit(
        sym,
        seed=151,
        scenario_count=1,
        duration_s=0.15,
        cross_physics_suite=cp_two,
        stress_suite=st_two,
    )

    assert rep_mlp["actor"]["actor_type"] == "CompactMlpStudent"
    assert rep_mlp["actor"]["param_bytes"] == mlp.param_bytes
    assert rep_mlp["sim_to_real_readiness"]["physical_validation_status"] == PHYSICAL_VALIDATION_STATUS
    assert rep_mlp["sim_to_real_readiness"]["zero_assistance_verified_all"] is True

    assert rep_sym["actor"]["actor_type"] == "SymbolicLawStudent"
    assert rep_sym["actor"]["param_bytes"] == sym.param_bytes
    assert rep_sym["sim_to_real_readiness"]["physical_validation_status"] == PHYSICAL_VALIDATION_STATUS
    assert rep_sym["sim_to_real_readiness"]["zero_assistance_verified_all"] is True


def test_cli_smoke_writes_valid_json(tmp_path: Path):
    out_path = tmp_path / "audit_smoke.json"
    rc = audit_main(
        [
            "--seed-index",
            "0",
            "--fast",
            "--scenarios",
            "1",
            "--duration-s",
            "0.15",
            "--json-out",
            str(out_path),
        ]
    )
    assert rc == 0
    assert out_path.exists()
    data = json.loads(out_path.read_text())
    assert data["schema_version"] == "sim_to_real_audit.v1"
    assert set(data["cross_physics_matrix"].keys()) == set(PHYSICS_TIERS)
    assert data["sim_to_real_readiness"]["physical_validation_status"] == PHYSICAL_VALIDATION_STATUS
