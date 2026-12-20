"""Unit tests for P1b realistic settling and gradual hand release."""

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from sim.mujoco.ball_elastic import ElasticBallConfig, ElasticTrial, ball_from_profile
from sim.mujoco.ball_profiles import provisional_profiles
from sim.mujoco.ball_release import (
    ReleaseConfig,
    VirtualHandRelease,
    compare_release_modes,
    run_post_release,
    sample_release_config,
)


def _nominal_trial(dt=0.001):
    profile = provisional_profiles()["nominal"]
    return ElasticTrial(ball_from_profile(profile), ElasticBallConfig.from_profile(profile), dt=dt)


def test_release_is_deterministic_logs_work_and_enforces_zero_post_release_assist():
    cfg = ReleaseConfig(
        offset_xy_m=(0.005, -0.004),
        yaw_deg=35.0,
        roll_deg=2.0,
        pitch_deg=-1.5,
        extra_indentation_m=0.005,
        asymmetric_unload_torque_nm=0.025,
        release_duration_s=0.12,
    )
    with _nominal_trial() as trial:
        snap1 = VirtualHandRelease(trial, cfg).execute()
        snap2 = VirtualHandRelease(trial, cfg).execute()

        np.testing.assert_allclose(snap1.qpos, snap2.qpos, atol=1e-10)
        np.testing.assert_allclose(snap1.qvel, snap2.qvel, atol=1e-10)
        assert snap1.settled_floor_sag_m > 0.0
        assert snap1.peak_hand_force_n > 0.1
        assert np.isfinite(snap1.hand_work_j)
        assert np.all(trial.data.xfrc_applied == 0.0)

        rollout = run_post_release(trial, snap1, duration_s=0.6)
        assert rollout["zero_assistance_verified"]
        assert rollout["mode"] == "motors_off"
        assert rollout["az_trace_200hz"] is not None
        assert len(rollout["az_trace_200hz"]["time_s"]) > 50


def test_asymmetric_motors_off_release_exhibits_passive_instability():
    cfg = ReleaseConfig(
        offset_xy_m=(0.010, 0.012),
        roll_deg=4.5,
        extra_indentation_m=0.006,
        asymmetric_unload_torque_nm=0.05,
        release_duration_s=0.10,
    )
    with _nominal_trial() as trial:
        snap = VirtualHandRelease(trial, cfg).execute()
        passive = run_post_release(trial, snap, duration_s=2.5, record_z_accel=False)
        assert passive["zero_assistance_verified"]
        assert not passive["captured"]
        assert passive["first_support_loss_s"] is not None
        assert passive["failure_direction"] in ("+roll", "-roll", "+pitch", "-pitch")


def test_paired_modes_start_from_identical_post_release_state():
    rng = np.random.default_rng(151)
    cfg = sample_release_config(rng, scale=0.6)

    def simple_pd(trial, _tick):
        w, x, y, z = trial.data.qpos[trial.base_qpos + 3:trial.base_qpos + 7]
        up_x = 2.0 * (x * z - w * y)
        up_y = 2.0 * (y * z + w * x)
        up_z = 1.0 - 2.0 * (x * x + y * y)
        roll = np.arctan2(up_y, up_z)
        pitch = np.arctan2(up_x, np.hypot(up_y, up_z))
        common = np.clip(-0.8 * pitch, -0.23, 0.23)
        diff = np.clip(0.8 * roll, -0.23, 0.23)
        return np.array((common - diff, common + diff))

    open_loop = np.tile(np.array((0.08, 0.08)), (30, 1))
    with _nominal_trial() as trial:
        comparison = compare_release_modes(
            trial, cfg, duration_s=0.5, open_loop_sequence=open_loop, feedback_controller=simple_pd
        )
        assert set(comparison["modes"]) == {"motors_off", "open_loop", "feedback"}
        for mode_res in comparison["modes"].values():
            assert mode_res["zero_assistance_verified"]
        # Actuated modes must diverge physically from motors-off.
        assert (
            comparison["modes"]["open_loop"]["sphere_drift_m"]
            != comparison["modes"]["motors_off"]["sphere_drift_m"]
        )
