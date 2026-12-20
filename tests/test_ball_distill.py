"""Unit tests for P4 B5 distillation, MAP-Elites teacher ingestion, and acceptance gates."""

import json
from pathlib import Path
import shutil
import subprocess
import tempfile

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from sim.mujoco.ball_distill import (
    B5AcceptanceConfig,
    BUDGET_PARAM_BYTES,
    BUDGET_RAM_BYTES,
    CompactMlpStudent,
    ESP32_PENDING_STATUS,
    SymbolicLawStudent,
    TemporalFeatureBuffer,
    benchmark_student_c99_host,
    compare_student_families,
    evaluate_b5_acceptance,
    load_seed_fallback_teacher,
    load_validated_teacher,
    run_b5_ablation_suite,
    select_smallest_qualified,
)
from sim.mujoco.ball_map_elites import DUTY_CAP, ElasticBouncePolicy, seed_policies


def _make_fake_elites_report(path: Path, *, include_validation: bool = True, fine_dt: float = 0.0005) -> Path:
    seeds = seed_policies()
    elites = [
        {
            "cell": [0, 0],
            "fitness": 2.4,
            "mean_hold_s": 1.4,
            "capture_rate": 1.0,
            "origin": "gen2_high_train_overfit",
            "descriptors": {},
            "weights": seeds[0][1].tolist(),
        },
        {
            "cell": [1, 2],
            "fitness": 2.1,
            "mean_hold_s": 1.3,
            "capture_rate": 1.0,
            "origin": "gen3_robust_finalist",
            "descriptors": {},
            "weights": seeds[1][1].tolist(),
        },
    ]
    validation = []
    if include_validation:
        validation = [
            {
                "origin": "gen2_high_train_overfit",
                "cell": [0, 0],
                "train_fitness": 2.4,
                "held_out_fine_dt_s": fine_dt,
                "held_out_min_hold_s": 0.40,
                "held_out_mean_hold_s": 0.65,
                "held_out_capture_rate": 0.50,
                "runs": [],
            },
            {
                "origin": "gen3_robust_finalist",
                "cell": [1, 2],
                "train_fitness": 2.1,
                "held_out_fine_dt_s": fine_dt,
                "held_out_min_hold_s": 1.15,
                "held_out_mean_hold_s": 1.35,
                "held_out_capture_rate": 1.00,
                "runs": [],
            },
        ]
    report = {
        "archive": {"axes": [], "num_elites": len(elites), "coverage": 0.05, "elites": elites},
        "finalist_validation": validation,
    }
    path.write_text(json.dumps(report, indent=2))
    return path


def test_load_validated_teacher_selects_best_held_out_finalist_and_records_provenance(tmp_path):
    report_path = _make_fake_elites_report(tmp_path / "elites.json")
    teacher, prov = load_validated_teacher(
        report_path,
        min_held_out_hold_s=1.0,
        min_held_out_capture_rate=0.9,
    )
    assert isinstance(teacher, ElasticBouncePolicy)
    assert prov["teacher_kind"] == "validated_map_elites_finalist"
    assert prov["origin"] == "gen3_robust_finalist"
    assert prov["cell"] == [1, 2]
    assert prov["train_fitness"] == pytest.approx(2.1)
    assert prov["held_out_mean_hold_s"] == pytest.approx(1.35)
    assert prov["held_out_min_hold_s"] == pytest.approx(1.15)
    assert prov["held_out_capture_rate"] == pytest.approx(1.0)
    assert prov["source_report"] == str(report_path)
    assert np.allclose(teacher.weights, seed_policies()[1][1])


def test_load_validated_teacher_rejects_unvalidated_coarse_dt_or_failing_thresholds(tmp_path):
    no_val_path = _make_fake_elites_report(tmp_path / "no_val.json", include_validation=False)
    with pytest.raises(ValueError, match="finalist_validation"):
        load_validated_teacher(no_val_path)

    coarse_dt_path = _make_fake_elites_report(tmp_path / "coarse.json", fine_dt=0.002)
    with pytest.raises(ValueError, match="fine_dt"):
        load_validated_teacher(coarse_dt_path)

    valid_path = _make_fake_elites_report(tmp_path / "valid.json")
    with pytest.raises(ValueError, match="held_out_mean_hold_s"):
        load_validated_teacher(valid_path, min_held_out_hold_s=2.0)

    fallback_teacher, fallback_prov = load_seed_fallback_teacher(1)
    assert isinstance(fallback_teacher, ElasticBouncePolicy)
    assert fallback_prov["teacher_kind"] == "seed_fallback"
    assert fallback_prov["source_report"] is None


def test_b5_acceptance_gates_enforce_5pp_critical_failures_param_and_ram_budgets():
    cfg = B5AcceptanceConfig()
    teacher_eval = {
        "duration_s": 1.0,
        "mean_hold_s": 1.0,
        "min_hold_s": 1.0,
        "capture_rate": 1.0,
        "scenario_holds_s": [1.0, 1.0],
        "scenario_captured": [True, True],
    }

    # 1. Passing all simulation & static memory gates, while ESP32 board gate remains pending.
    student_ok = {
        "duration_s": 1.0,
        "mean_hold_s": 0.98,
        "min_hold_s": 0.96,
        "capture_rate": 0.96,  # 4 pp loss <= 5 pp
        "scenario_holds_s": [1.0, 0.96],
        "scenario_captured": [True, True],
    }
    res_ok = evaluate_b5_acceptance(
        teacher_eval, student_ok, param_bytes=4096, working_ram_bytes=1004, config=cfg
    )
    assert res_ok["simulation_gates_passed"] is True
    assert res_ok["gates"]["recovery_loss_within_5pp"] is True
    assert res_ok["gates"]["no_new_critical_failures"] is True
    assert res_ok["gates"]["param_bytes_within_budget"] is True
    assert res_ok["gates"]["working_ram_within_budget"] is True
    assert res_ok["hardware_profiling_gate_passed"] is False
    assert res_ok["overall_b5_passed"] is False

    # 2. Fails 5 pp recovery loss gate.
    student_loss = dict(student_ok, capture_rate=0.90)  # 10 pp loss > 5 pp
    res_loss = evaluate_b5_acceptance(
        teacher_eval, student_loss, param_bytes=4096, working_ram_bytes=1004, config=cfg
    )
    assert res_loss["gates"]["recovery_loss_within_5pp"] is False
    assert res_loss["simulation_gates_passed"] is False

    # 3. Fails new critical failure regression (teacher held scenario 1, student collapsed early).
    student_crit = {
        "duration_s": 1.0,
        "mean_hold_s": 0.55,
        "min_hold_s": 0.10,
        "capture_rate": 0.96,
        "scenario_holds_s": [1.0, 0.10],
        "scenario_captured": [True, False],
    }
    res_crit = evaluate_b5_acceptance(
        teacher_eval, student_crit, param_bytes=4096, working_ram_bytes=1004, config=cfg
    )
    assert res_crit["gates"]["no_new_critical_failures"] is False
    assert res_crit["new_critical_failure_indices"] == [1]
    assert res_crit["simulation_gates_passed"] is False

    # 4. Fails 16 KiB parameter storage budget.
    res_param = evaluate_b5_acceptance(
        teacher_eval, student_ok, param_bytes=BUDGET_PARAM_BYTES + 4, working_ram_bytes=1004, config=cfg
    )
    assert res_param["gates"]["param_bytes_within_budget"] is False
    assert res_param["simulation_gates_passed"] is False

    # 5. Fails 8 KiB working RAM budget.
    res_ram = evaluate_b5_acceptance(
        teacher_eval, student_ok, param_bytes=4096, working_ram_bytes=BUDGET_RAM_BYTES + 4, config=cfg
    )
    assert res_ram["gates"]["working_ram_within_budget"] is False
    assert res_ram["simulation_gates_passed"] is False


def test_host_c99_benchmark_is_strictly_separated_from_esp32_lx6_board_measurement():
    student = CompactMlpStudent(history_len=3, hidden_dim=12, ablation="full", seed=151)
    bench = benchmark_student_c99_host(student, iterations=500, target_control_hz=50)
    assert bench["measured_on"] == "host_cpu"
    assert bench["satisfies_esp32_hw_gate"] is False
    if shutil.which("cc") or shutil.which("gcc"):
        assert bench["available"] is True
        assert bench["mean_us"] > 0.0
        assert bench["est_50hz_cpu_pct"] >= 0.0
        assert bench["c99_param_bytes"] == student.param_bytes
        assert bench["c99_working_ram_bytes"] == student.working_ram_bytes

    eval_ok = {
        "duration_s": 1.0,
        "mean_hold_s": 1.0,
        "min_hold_s": 1.0,
        "capture_rate": 1.0,
        "scenario_holds_s": [1.0],
        "scenario_captured": [True],
    }
    acc = evaluate_b5_acceptance(
        eval_ok,
        eval_ok,
        param_bytes=student.param_bytes,
        working_ram_bytes=student.working_ram_bytes,
        host_benchmark=bench,
    )
    assert acc["host_benchmark"]["measured_on"] == "host_cpu"
    assert acc["host_benchmark"]["satisfies_esp32_hw_gate"] is False
    assert acc["esp32_lx6_board_measurement"]["measured_on_esp32"] is False
    assert acc["esp32_lx6_board_measurement"]["status"] == ESP32_PENDING_STATUS
    assert acc["gates"]["esp32_p99_inference_within_budget"] is None
    assert acc["hardware_profiling_gate_passed"] is False
    assert acc["overall_b5_passed"] is False


def test_select_smallest_qualified_ignores_unqualified_and_picks_smallest_param_bytes():
    candidates = [
        {
            "name": "tiny_unqualified",
            "family": "symbolic_law",
            "param_bytes": 16,
            "working_ram_bytes": 116,
            "closed_loop": {"capture_rate": 0.0, "mean_hold_s": 0.1},
            "b5_acceptance": {"simulation_gates_passed": False, "recovery_loss_pp": 100.0},
        },
        {
            "name": "mlp_large",
            "family": "temporal_mlp",
            "param_bytes": 3840,
            "working_ram_bytes": 1004,
            "closed_loop": {"capture_rate": 1.0, "mean_hold_s": 1.0},
            "b5_acceptance": {"simulation_gates_passed": True, "recovery_loss_pp": 0.0},
        },
        {
            "name": "linear_small",
            "family": "linear_baseline",
            "param_bytes": 120,
            "working_ram_bytes": 1004,
            "closed_loop": {"capture_rate": 1.0, "mean_hold_s": 0.99},
            "b5_acceptance": {"simulation_gates_passed": True, "recovery_loss_pp": 0.0},
        },
    ]
    winner = select_smallest_qualified(candidates)
    assert winner is not None
    assert winner["name"] == "linear_small"
    assert select_smallest_qualified([candidates[0]]) is None


def test_symbolic_law_recovers_sparse_polynomial_formula_and_exports_valid_c99():
    rng = np.random.default_rng(151)
    obs = rng.normal(0.0, 0.3, size=(200, 11)).astype(np.float32)
    # True sparse law: common = -0.45*pitch - 0.12*az*pitch; diff = 0.50*roll + 0.10*w_mean*roll
    common = -0.45 * obs[:, 1] - 0.12 * obs[:, 5] * obs[:, 1]
    diff = 0.50 * obs[:, 0] + 0.10 * obs[:, 6] * obs[:, 0]
    y = np.column_stack((common, diff)).astype(np.float32)

    law = SymbolicLawStudent(max_terms=4)
    rmse = law.fit(obs, y)
    assert rmse < 1e-4
    formulas = law.formula_strings()
    assert "pitch" in formulas["common"]
    assert "roll" in formulas["differential"]
    assert law.param_bytes < 100

    hdr = law.export_c_header("b5_sym_test")
    assert "b5_sym_test_step" in hdr
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is not None:
        core_dir = Path(__file__).resolve().parents[1] / "firmware/core"
        with tempfile.TemporaryDirectory() as td:
            hdr_path = Path(td) / "sym.h"
            src_path = Path(td) / "check.c"
            obj_path = Path(td) / "check.o"
            hdr_path.write_text(hdr)
            src_path.write_text(
                '#include "sym.h"\n'
                "int main(void) {\n"
                "    ball_policy_obs_t obs = {0};\n"
                "    float out[2] = {0.0f, 0.0f};\n"
                "    return b5_sym_test_step(&obs, out) ? 0 : 1;\n"
                "}\n"
            )
            subprocess.run(
                [cc, "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(core_dir), "-I", td,
                 "-c", str(src_path), "-o", str(obj_path)],
                check=True,
                timeout=30,
            )


def test_compact_mlp_student_fits_exports_c_header_and_respects_budget():
    rng = np.random.default_rng(151)
    student = CompactMlpStudent(history_len=5, hidden_dim=16, use_phase_features=True)
    assert student.param_bytes < BUDGET_PARAM_BYTES

    no_phase = CompactMlpStudent(history_len=5, hidden_dim=16, ablation="no_phase_contact")
    assert no_phase.use_phase_features is False
    assert no_phase.in_dim == student.in_dim - 3
    buf_no_phase = TemporalFeatureBuffer(history_len=5, ablation="no_phase_contact")
    assert buf_no_phase.input_dim == no_phase.in_dim

    X = rng.normal(0.0, 0.5, size=(120, student.in_dim)).astype(np.float32)
    Y = np.clip(np.column_stack((-0.2 * X[:, 1], 0.2 * X[:, 0])), -DUTY_CAP, DUTY_CAP).astype(np.float32)
    rmse = student.fit(X, Y, epochs=100, lr=0.03)
    assert rmse < 0.04

    lr, c, d = student.act_lr(X[0])
    assert np.all(np.abs(lr) <= DUTY_CAP + 1e-6)

    hdr = student.export_c_header("b5_test")
    assert "ball_policy_model_t b5_test_model" in hdr
    assert ".history_len = 5u" in hdr
    assert ".hidden_dim = 16u" in hdr


def test_compare_student_families_runs_mlp_linear_symbolic_and_selects_smallest_qualified():
    teacher, provenance = load_seed_fallback_teacher(1)
    report = compare_student_families(
        teacher,
        teacher_provenance=provenance,
        seed=151,
        train_scenarios=1,
        held_out_scenarios=1,
        duration_s=0.35,
        history_lengths=(1, 5),
        ablations=("full", "no_phase_contact"),
        hidden_dim=12,
        linear_history_lengths=(1,),
        symbolic_max_terms=6,
        epochs=35,
        run_host_c99_benchmark=True,
        host_benchmark_iterations=200,
    )
    assert report["teacher_provenance"]["teacher_kind"] == "seed_fallback"
    assert len(report["mlp_ablations"]) == 4
    assert len(report["linear_baselines"]) == 1
    assert report["linear_baselines"][0]["hidden_dim"] == 0
    assert "formulas" in report["symbolic_law"]
    families = {c["family"] for c in report["candidates"]}
    assert families == {"temporal_mlp", "linear_baseline", "symbolic_law"}
    assert report["esp32_lx6_board_measurement"]["measured_on_esp32"] is False
    assert all(
        c["b5_acceptance"]["esp32_lx6_board_measurement"]["measured_on_esp32"] is False
        for c in report["candidates"]
    )
    assert all(
        c["b5_acceptance"]["host_benchmark"]["measured_on"] == "host_cpu"
        for c in report["candidates"]
    )
    assert all(c["within_param_budget"] for c in report["mlp_ablations"])

    selected = report["selected_smallest_qualified"]
    qualified = [c for c in report["candidates"] if c["b5_acceptance"]["simulation_gates_passed"]]
    if qualified:
        assert selected is not None
        assert selected["param_bytes"] == min(c["param_bytes"] for c in qualified)
        assert report["selected_c_header"]
    else:
        assert selected is None
        assert report["selected_c_header"] == ""


def test_b5_ablation_suite_runs_closed_loop_with_dagger_and_ablations():
    _, w_seed = seed_policies()[1]
    teacher = ElasticBouncePolicy(w_seed)
    report = run_b5_ablation_suite(
        teacher,
        seed=151,
        train_scenarios=1,
        held_out_scenarios=1,
        duration_s=0.35,
        history_lengths=(1, 5),
        ablations=("full", "no_vertical_accel"),
        hidden_dim=12,
        epochs=40,
    )
    assert len(report["mlp_ablations"]) == 4
    assert all(r["within_param_budget"] for r in report["mlp_ablations"])
    assert "formulas" in report["symbolic_law"]
    assert "ball_policy_model_t" in report["best_c_header"]
