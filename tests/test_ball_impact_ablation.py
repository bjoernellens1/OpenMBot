"""Tests for matched B0-B3 observation ablation on impact-aware dynamic ball balancing."""
from __future__ import annotations

import json
import math
import subprocess
import sys

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from sim.mujoco.ball_impact_ablation import (
    ABLATION_MODES,
    B2_EXTRA_NAMES,
    B3_EXTRA_NAMES,
    MODE_SPECS,
    BallImpactObsExtractor,
    CompactResidualPolicy,
    evaluate_mode_on_scenario,
    matched_seed_policies,
    run_b0_b3_ablation,
    run_b0_b3_multiseed,
)
from sim.mujoco.ball_map_elites import DUTY_CAP
from sim.mujoco.ball_randomization import BallInstanceSampler
from sim.mujoco.ball_release import VirtualHandRelease


def _make_settled_trial(seed: int = 151):
    sampler = BallInstanceSampler(base_seed=seed)
    inst = sampler.sample("train", 0)
    rel = sampler.sample_release("train", 0, scale=0.35)
    trial = inst.make_trial(dt=0.001)
    trial.attach()
    snap = VirtualHandRelease(trial, rel).execute()
    mujoco.mj_resetData(trial.model, trial.data)
    trial.data.qpos[:] = snap.qpos
    trial.data.qvel[:] = snap.qvel
    trial.data.xfrc_applied[:] = 0.0
    trial.drive.reset(trial.data.qpos[trial.wheel_angles])
    mujoco.mj_forward(trial.model, trial.data)
    return inst, rel, snap, trial


def test_mode_metadata_dimensions_and_finite_outputs():
    expected_dims = {"B0": 11, "B1": 17, "B2": 17, "B3": 17}
    assert tuple(MODE_SPECS.keys()) == ABLATION_MODES
    assert B2_EXTRA_NAMES == (
        "contact_onset_prob",
        "inferred_vertical_impulse",
        "inferred_lateral_impulse",
        "inferred_angular_impulse_norm",
        "inferred_left_right_asymmetry",
        "contact_confidence",
    )
    assert B3_EXTRA_NAMES == (
        "left_normal_n",
        "right_normal_n",
        "caster_normal_n",
        "both_wheels_loaded",
        "ball_floor_compression_m",
        "modal_heave_m",
    )

    inst, _, _, trial = _make_settled_trial(seed=151)
    try:
        init_enc = np.rint(np.rad2deg(trial.data.qpos[trial.wheel_angles]))
        outputs: dict[str, np.ndarray] = {}
        for mode in ABLATION_MODES:
            ext = BallImpactObsExtractor(mode=mode)
            assert ext.obs_dim == expected_dims[mode]
            assert len(ext.feature_names) == expected_dims[mode]
            if mode == "B3":
                assert ext.privileged_upper_bound_only is True
                assert ext.deployable_on_robot is False
                assert ext.privileged_access_allowed is True
            else:
                assert ext.privileged_upper_bound_only is False
                assert ext.deployable_on_robot is True
                assert ext.privileged_access_allowed is False
                with pytest.raises(RuntimeError, match="forbidden"):
                    ext._extract_b3_privileged(trial)

            ext.reset(init_enc, seed=7)
            rng = np.random.default_rng(123)
            # Extract 4 sequential steps to exercise rolling window + acoustic + H0 paths.
            obs = None
            for step in range(4):
                obs = ext.extract(
                    trial,
                    prev_common=0.05 * step,
                    prev_diff=-0.02 * step,
                    t_s=step * 0.02,
                    rng=rng,
                    imu_noise_sd=inst.imu_noise_sd,
                )
                assert obs.shape == (expected_dims[mode],)
                assert obs.dtype == np.float32
                assert np.all(np.isfinite(obs))
            assert obs is not None
            outputs[mode] = obs

        # Shared 11 onboard IMU+encoder+prev_cmd features are bit-identical across B0-B3.
        for mode in ("B1", "B2", "B3"):
            assert np.allclose(outputs[mode][:11], outputs["B0"], atol=1e-6)
    finally:
        trial.detach()


def test_strict_non_leakage_blocks_contact_force_and_modal_state_for_b0_b1_b2(monkeypatch):
    """B0, B1, and B2 produce identical outputs when mj_contactForce is blocked & mode_qpos perturbed."""
    inst, _, _, trial = _make_settled_trial(seed=202)
    try:
        init_enc = np.rint(np.rad2deg(trial.data.qpos[trial.wheel_angles]))

        # Baseline extraction on unmodified trial state.
        baseline: dict[str, np.ndarray] = {}
        for mode in ABLATION_MODES:
            ext = BallImpactObsExtractor(mode=mode)
            ext.reset(init_enc, seed=99)
            rng = np.random.default_rng(555)
            for step in range(3):
                vec = ext.extract(
                    trial,
                    prev_common=0.04,
                    prev_diff=-0.01,
                    t_s=step * 0.02,
                    rng=rng,
                    imu_noise_sd=inst.imu_noise_sd,
                )
            baseline[mode] = vec

        # Perturb privileged modal_heave (mode_qpos) and sphere z-position WITHOUT stepping physics.
        orig_mode_q = trial.data.qpos[trial.mode_qpos].copy()
        orig_sphere_z = float(trial.data.xpos[trial.sphere][2])
        trial.data.qpos[trial.mode_qpos] = orig_mode_q + 0.045
        trial.data.xpos[trial.sphere][2] = orig_sphere_z - 0.025

        # B3 must reflect the privileged perturbation.
        ext_b3_pert = BallImpactObsExtractor(mode="B3")
        ext_b3_pert.reset(init_enc, seed=99)
        rng_b3 = np.random.default_rng(555)
        for step in range(3):
            b3_pert = ext_b3_pert.extract(
                trial,
                prev_common=0.04,
                prev_diff=-0.01,
                t_s=step * 0.02,
                rng=rng_b3,
                imu_noise_sd=inst.imu_noise_sd,
            )
        assert not np.allclose(b3_pert[11:], baseline["B3"][11:])
        assert b3_pert[-1] == pytest.approx(baseline["B3"][-1] + 0.045, abs=1e-5)

        # Now poison mujoco.mj_contactForce so ANY contact ground-truth read raises immediately.
        def _forbid_contact_force(*_args, **_kwargs):
            raise RuntimeError("PRIVILEGED_CONTACT_GROUND_TRUTH_READ")

        monkeypatch.setattr(mujoco, "mj_contactForce", _forbid_contact_force)

        # B3 MUST fail when mj_contactForce is blocked.
        with pytest.raises(RuntimeError, match="PRIVILEGED_CONTACT_GROUND_TRUTH_READ"):
            ext_b3_pert.extract(trial, prev_common=0.04, prev_diff=-0.01, t_s=0.08)

        # B0, B1, and B2 MUST succeed AND return exact identical outputs despite both perturbations!
        for mode in ("B0", "B1", "B2"):
            ext = BallImpactObsExtractor(mode=mode)
            ext.reset(init_enc, seed=99)
            rng = np.random.default_rng(555)
            for step in range(3):
                vec = ext.extract(
                    trial,
                    prev_common=0.04,
                    prev_diff=-0.01,
                    t_s=step * 0.02,
                    rng=rng,
                    imu_noise_sd=inst.imu_noise_sd,
                )
            assert np.array_equal(vec, baseline[mode]), (
                f"Mode {mode} leaked privileged state or contact ground truth!"
            )
    finally:
        trial.detach()


def test_strict_stock_duty_cap_and_zero_post_release_assistance():
    # 1. Policy-level hard ±0.23 clamp under extreme weights and observations.
    for mode in ABLATION_MODES:
        spec_m = MODE_SPECS[mode]
        huge = np.full(
            CompactResidualPolicy(
                spec_m.obs_dim, np.asarray(spec_m.feature_scale, dtype=np.float32), hidden_dim=8
            ).n_params,
            50.0,
            dtype=np.float32,
        )
        pol = CompactResidualPolicy(
            spec_m.obs_dim,
            np.asarray(spec_m.feature_scale, dtype=np.float32),
            hidden_dim=8,
            params=huge,
        )
        lr, c, d = pol.act(np.ones(spec_m.obs_dim, dtype=np.float32) * 100.0)
        assert abs(c) <= DUTY_CAP + 1e-9
        assert abs(d) <= DUTY_CAP + 1e-9
        assert np.all(np.abs(lr) <= DUTY_CAP + 1e-9)

    # 2. Closed-loop scenario verifies zero assistance and stock duty cap across all 4 modes.
    from sim.mujoco.ball_impact_ablation import CachedScenario

    inst, rel, snap, trial = _make_settled_trial(seed=151)
    trial.detach()
    sc = CachedScenario(0, inst, rel, snap)
    for mode in ABLATION_MODES:
        _, params = matched_seed_policies(mode, hidden_dim=4, seed=151)[0]
        out = evaluate_mode_on_scenario(
            mode, params, sc, hidden_dim=4, duration_s=0.25, dt=0.001
        )
        assert out["zero_assistance_verified"] is True
        assert out["duty_cap_verified"] is True
        assert out["max_abs_duty_applied"] <= DUTY_CAP + 1e-9
        assert math.isfinite(out["hold_s"])
        assert math.isfinite(out["max_abs_roll_deg"])
        assert math.isfinite(out["ball_displacement_m"])


def test_run_b0_b3_ablation_deterministic_smoke_and_json_contract(tmp_path):
    kwargs = dict(
        seed=151,
        generations=1,
        batch_size=2,
        train_scenarios=1,
        held_out_scenarios=2,
        duration_s=0.30,
        dt=0.001,
        eval_dt=0.001,
        release_scale=0.35,
        hidden_dim=4,
    )
    rep1 = run_b0_b3_ablation(**kwargs)
    rep2 = run_b0_b3_ablation(**kwargs)

    # Strict determinism across identical seed & budget.
    assert rep1 == rep2

    # Valid strict JSON without NaN/Inf.
    raw = json.dumps(rep1, allow_nan=False)
    parsed = json.loads(raw)
    assert parsed["schema_version"] == "openmbot.ball_impact_b0_b3_ablation.v1"
    assert parsed["esp32_lx6_measured"] is False
    assert parsed["config"]["duty_cap"] == pytest.approx(DUTY_CAP)

    table = parsed["comparison_table"]
    assert [row["mode"] for row in table] == list(ABLATION_MODES)

    budgets = {row["eval_budget_candidates"] for row in table}
    assert len(budgets) == 1, "All four modes B0-B3 must share identical evaluation budget"

    b0 = parsed["modes"]["B0"]
    required_fields = (
        "mean_hold_s",
        "min_hold_s",
        "capture_rate",
        "max_abs_roll_deg",
        "ball_displacement_m",
        "param_bytes",
        "working_ram_bytes_est",
        "privileged_upper_bound_only",
        "deployable_on_robot",
        "zero_assistance_verified",
        "duty_cap_verified",
        "delta_vs_b0",
    )
    for row in table:
        for k in required_fields:
            assert k in row
        assert row["zero_assistance_verified"] is True
        assert row["duty_cap_verified"] is True
        assert row["max_abs_duty_applied"] <= DUTY_CAP + 1e-9
        assert row["param_bytes"] > 0
        assert row["working_ram_bytes_est"] > 0
        assert row["delta_vs_b0"]["mean_hold_s"] == pytest.approx(
            row["mean_hold_s"] - b0["mean_hold_s"], abs=1e-4
        )
        assert row["delta_vs_b0"]["param_bytes"] == row["param_bytes"] - b0["param_bytes"]

        if row["mode"] == "B3":
            assert row["privileged_upper_bound_only"] is True
            assert row["deployable_on_robot"] is False
        else:
            assert row["privileged_upper_bound_only"] is False
            assert row["deployable_on_robot"] is True

    # Verify CLI entrypoint writes valid JSON report.
    out_json = tmp_path / "b0_b3_smoke.json"
    proc = subprocess.run(
        [
            sys.executable,
            "-m",
            "sim.mujoco.ball_impact_ablation",
            "--seed", "151",
            "--generations", "1",
            "--batch-size", "1",
            "--train-scenarios", "1",
            "--held-out-scenarios", "1",
            "--duration-s", "0.20",
            "--hidden-dim", "4",
            "--out", str(out_json),
        ],
        check=True,
        capture_output=True,
        text=True,
        timeout=120,
    )
    assert out_json.exists()
    cli_report = json.loads(out_json.read_text())
    assert [r["mode"] for r in cli_report["comparison_table"]] == list(ABLATION_MODES)
    assert cli_report["modes"]["B3"]["privileged_upper_bound_only"] is True
    assert cli_report["modes"]["B3"]["deployable_on_robot"] is False
    assert "comparison_table" in proc.stdout


def test_workers_deterministic_parity():
    """workers=1 and workers=2 produce bit-identical comparison_table metrics and reports."""
    kwargs = dict(
        seed=151,
        generations=1,
        batch_size=2,
        train_scenarios=1,
        held_out_scenarios=1,
        duration_s=0.35,
        dt=0.001,
        eval_dt=0.001,
        release_scale=0.35,
        hidden_dim=4,
    )
    rep_w1 = run_b0_b3_ablation(**kwargs, workers=1)
    rep_w2 = run_b0_b3_ablation(**kwargs, workers=2)

    assert rep_w1["comparison_table"] == rep_w2["comparison_table"]
    assert rep_w1 == rep_w2

    with pytest.raises(ValueError, match="workers"):
        run_b0_b3_ablation(**kwargs, workers=0)


def test_multiseed_aggregation_summary(tmp_path):
    """Multi-seed runner aggregates cross-seed mean/std/min/max and preserves per-seed reports."""
    rep = run_b0_b3_multiseed(
        seeds=(151, 2026),
        generations=1,
        batch_size=2,
        train_scenarios=1,
        held_out_scenarios=1,
        duration_s=0.35,
        workers=2,
    )

    raw = json.dumps(rep, allow_nan=False)
    parsed = json.loads(raw)

    assert parsed["schema_version"] == "openmbot.ball_impact_b0_b3_ablation_multiseed.v1"
    assert parsed["seeds"] == [151, 2026]
    assert parsed["num_seeds"] == 2
    assert parsed["esp32_lx6_measured"] is False
    assert set(parsed["per_seed"].keys()) == {"151", "2026"}

    for s_key in ("151", "2026"):
        seed_rep = parsed["per_seed"][s_key]
        assert seed_rep["config"]["seed"] == int(s_key)
        assert [r["mode"] for r in seed_rep["comparison_table"]] == list(ABLATION_MODES)
        assert seed_rep["esp32_lx6_measured"] is False

    summary = parsed["summary_table"]
    assert [row["mode"] for row in summary] == list(ABLATION_MODES)

    agg_metrics = (
        "mean_hold_s",
        "min_hold_s",
        "capture_rate",
        "max_abs_roll_deg",
        "ball_displacement_m",
    )
    stat_keys = ("mean", "std", "min", "max")

    for row in summary:
        mode = row["mode"]
        assert row["num_seeds"] == 2
        assert row["esp32_lx6_measured"] is False
        assert row["zero_assistance_verified"] is True
        assert row["duty_cap_verified"] is True
        assert row["max_abs_duty_applied"] <= DUTY_CAP + 1e-9

        if mode == "B3":
            assert row["privileged_upper_bound_only"] is True
            assert row["deployable_on_robot"] is False
        else:
            assert row["privileged_upper_bound_only"] is False
            assert row["deployable_on_robot"] is True

        seed_rows = [parsed["per_seed"][str(s)]["modes"][mode] for s in (151, 2026)]
        for metric in agg_metrics:
            stats = row[metric]
            assert set(stats.keys()) == set(stat_keys)
            vals = np.array([sr[metric] for sr in seed_rows], dtype=np.float64)
            assert stats["mean"] == pytest.approx(float(np.mean(vals)), abs=1e-4)
            assert stats["std"] == pytest.approx(float(np.std(vals, ddof=0)), abs=1e-4)
            assert stats["min"] == pytest.approx(float(np.min(vals)), abs=1e-4)
            assert stats["max"] == pytest.approx(float(np.max(vals)), abs=1e-4)

            d_stats = row["delta_vs_b0"][metric]
            assert set(d_stats.keys()) == set(stat_keys)
            d_vals = np.array([sr["delta_vs_b0"][metric] for sr in seed_rows], dtype=np.float64)
            assert d_stats["mean"] == pytest.approx(float(np.mean(d_vals)), abs=1e-4)
            assert d_stats["std"] == pytest.approx(float(np.std(d_vals, ddof=0)), abs=1e-4)
            assert d_stats["min"] == pytest.approx(float(np.min(d_vals)), abs=1e-4)
            assert d_stats["max"] == pytest.approx(float(np.max(d_vals)), abs=1e-4)

    # Guard rails on invalid arguments.
    with pytest.raises(ValueError, match="non-empty"):
        run_b0_b3_multiseed(seeds=())
    with pytest.raises(ValueError, match="unique"):
        run_b0_b3_multiseed(seeds=(151, 151))
    with pytest.raises(ValueError, match="workers"):
        run_b0_b3_multiseed(seeds=(151,), workers=0)

    # Verify CLI --seeds + --workers entrypoint.
    out_json = tmp_path / "b0_b3_multiseed.json"
    proc = subprocess.run(
        [
            sys.executable,
            "-m",
            "sim.mujoco.ball_impact_ablation",
            "--seeds", "151", "2026",
            "--workers", "2",
            "--generations", "0",
            "--batch-size", "1",
            "--train-scenarios", "1",
            "--held-out-scenarios", "1",
            "--duration-s", "0.15",
            "--hidden-dim", "4",
            "--out", str(out_json),
        ],
        check=True,
        capture_output=True,
        text=True,
        timeout=120,
    )
    assert out_json.exists()
    cli_rep = json.loads(out_json.read_text())
    assert cli_rep["seeds"] == [151, 2026]
    assert [r["mode"] for r in cli_rep["summary_table"]] == list(ABLATION_MODES)
    assert cli_rep["summary_by_mode"]["B3"]["privileged_upper_bound_only"] is True
    assert cli_rep["summary_by_mode"]["B3"]["deployable_on_robot"] is False
    assert cli_rep["esp32_lx6_measured"] is False
    assert "summary_table" in proc.stdout
