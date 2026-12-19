"""MuJoCo continuous-contact IMU sampling-rate sweep & M1-M5 scaling smoke tests (Refs #127).

Skips cleanly in Linux Host tests CI where optional MuJoCo/trimesh/scipy packages are
not installed.
"""
from __future__ import annotations

from pathlib import Path

import pytest

pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from sim.mujoco.impact_scaling_benchmark import (
    generate_continuous_contact_dataset,
    run_imu_rate_sweep,
    run_scaling_study,
)


EVIDENCE_DIR = Path(__file__).resolve().parents[1] / "docs/evidence/2026-12-16"


def test_mujoco_imu_rate_sweep_90_to_800hz_with_clipping_and_fifo():
    report = run_imu_rate_sweep(
        rates_hz=(90.0, 200.0, 400.0, 800.0),
        accel_ranges_g=(8.0, 2.0),
        n_positive=5,
        n_negative=4,
        seed=127,
        evidence_dir=EVIDENCE_DIR,
    )
    assert report["schema_version"] == "openmbot.mujoco.imu_rate_sweep.v1"
    assert report["continuous_contact_source"] == "mujoco_mj_contactForce"
    assert report["n_positive"] == 5
    assert report["n_negative"] == 4

    rows_8g = [r for r in report["results"] if r["accel_range_g"] == 8.0]
    rows_2g = [r for r in report["results"] if r["accel_range_g"] == 2.0]
    assert len(rows_8g) == 4
    assert len(rows_2g) == 4

    # Expected samples per impact scales monotonically with IMU rate
    ex_samples = [r["expected_samples_per_impact"] for r in rows_8g]
    assert all(ex_samples[i] < ex_samples[i + 1] for i in range(len(ex_samples) - 1))

    # FIFO batching activates at >= 200 Hz while 90 Hz uses direct-register polling (batch=1)
    assert rows_8g[0]["fifo_batch_size"] == 1
    assert rows_8g[-1]["fifo_batch_size"] >= 4

    # Every row reports localization, direction, force RMSE, TPR, FPR + 95% Clopper-Pearson UCB
    for r in rows_8g:
        assert r["tpr"] >= 0.60
        assert 0.0 <= r["fpr"] <= r["fpr_upper_95"] <= 1.0
        assert r["localization_error_mean_cm"] is not None
        assert r["direction_error_mean_deg"] is not None
        assert r["force_rmse_n"] is not None

    # ±2g clipping should produce >= clipping than ±8g on impacts
    assert sum(r["trials_with_clipping"] for r in rows_2g) >= sum(r["trials_with_clipping"] for r in rows_8g)


def test_mujoco_continuous_contact_scaling_study_h0_variants_vs_c3_l1():
    models = ("C3", "L1", "H0", "H0.1", "H0.2", "H0.3", "H0.4")
    report = run_scaling_study(
        tiers=(20,),
        model_ids=models,
        imu_rate_hz=200.0,
        seed=127,
        evidence_dir=EVIDENCE_DIR,
    )
    assert report["schema_version"] == "openmbot.mujoco.impact_scaling_study.v1"
    assert report["continuous_contact_source"] == "mujoco_mj_contactForce"
    assert report["shared_cad_grid_between_generator_and_estimator"] is False
    assert report["esp32_lx6_measured"] is False

    tier = report["tier_results"]["20"]
    assert tier["n_train"] + tier["n_val"] + tier["n_test"] == tier["n_total"]
    assert tier["n_test"] >= 3

    for mid in models:
        m = tier["models"][mid]
        assert 0.0 <= m["tpr"] <= 1.0
        assert 0.0 <= m["fpr"] <= 1.0
        if tier["n_test_negative"] > 0:
            assert m["fpr_upper_95"] is not None
            assert m["fpr"] <= m["fpr_upper_95"] <= 1.0
        assert m["miss_penalized_loc_mean_cm"] is not None
        assert m["total_embedded_bytes"] > m["learned_weights_bytes"]

    # H0.4 stays strictly under 2 KiB learned params while reporting complete Flash+RAM footprint
    assert report["esp32_footprints"]["H0.4"]["learned_weights_bytes"] < 2048
    assert report["esp32_footprints"]["H0.1"]["learned_weights_bytes"] == 472

    # Modality-dropout stress checks stay finite and safe (no NaNs, zero FP on IMU drop)
    for mid in ("H0.3", "H0.4"):
        stress = tier["modality_dropout_stress"][mid]
        for tag in ("mic_dropped", "encoder_dropped", "imu_dropped"):
            assert stress[tag]["all_finite"] is True
        assert stress["imu_dropped"]["fpr"] == 0.0


def test_parallel_workers_deterministic_parity():
    import numpy as np

    sweep_1 = run_imu_rate_sweep(
        rates_hz=(200.0,),
        accel_ranges_g=(8.0,),
        n_positive=4,
        n_negative=4,
        seed=127,
        evidence_dir=EVIDENCE_DIR,
        workers=1,
    )
    sweep_2 = run_imu_rate_sweep(
        rates_hz=(200.0,),
        accel_ranges_g=(8.0,),
        n_positive=4,
        n_negative=4,
        seed=127,
        evidence_dir=EVIDENCE_DIR,
        workers=2,
    )
    assert sweep_1 == sweep_2
    r1 = sweep_1["results"][0]
    r2 = sweep_2["results"][0]
    for key in ("tpr", "fpr", "localization_error_mean_cm", "direction_error_mean_deg"):
        assert r1[key] == r2[key]

    ds_1 = generate_continuous_contact_dataset(
        12,
        seed=127,
        imu_rate_hz=200.0,
        accel_range_g=8.0,
        evidence_dir=EVIDENCE_DIR,
        workers=1,
    )
    ds_2 = generate_continuous_contact_dataset(
        12,
        seed=127,
        imu_rate_hz=200.0,
        accel_range_g=8.0,
        evidence_dir=EVIDENCE_DIR,
        workers=2,
    )
    assert len(ds_1) == len(ds_2) == 12
    for ep1, ep2 in zip(ds_1, ds_2):
        for key in (
            "episode_id",
            "trial_id",
            "is_contact",
            "expected_hypothesis",
            "contact_point_body_m",
            "impulse_6d",
        ):
            assert ep1[key] == ep2[key]
        for arr_key in ("t_s", "accel_imu", "gyro", "audio"):
            assert np.array_equal(ep1[arr_key], ep2[arr_key])
