"""Unit tests for P4 B5 distillation, sensor/temporal ablations, and symbolic regression."""

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from sim.mujoco.ball_distill import (
    BUDGET_PARAM_BYTES,
    CompactMlpStudent,
    SymbolicLawStudent,
    TemporalFeatureBuffer,
    run_b5_ablation_suite,
)
from sim.mujoco.ball_map_elites import DUTY_CAP, ElasticBouncePolicy, seed_policies


def test_symbolic_law_recovers_sparse_polynomial_formula():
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


def test_compact_mlp_student_fits_exports_c_header_and_respects_budget():
    rng = np.random.default_rng(151)
    student = CompactMlpStudent(history_len=5, hidden_dim=16, use_phase_features=True)
    assert student.param_bytes < BUDGET_PARAM_BYTES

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
