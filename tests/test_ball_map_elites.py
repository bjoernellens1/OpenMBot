"""Unit tests for P3 MAP-Elites dynamic strategy discovery."""

import math
import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from sim.mujoco.ball_map_elites import (
    DUTY_CAP,
    ElasticBouncePolicy,
    compute_descriptors,
    run_map_elites,
    seed_policies,
    validate_finalists,
)


def test_descriptors_capture_frequency_phase_asymmetry_and_reversals():
    dt = 0.020
    t = np.arange(0.0, 2.0, dt)
    f_bounce = 5.0
    az = 1.5 * np.sin(2.0 * math.pi * f_bounce * t)

    # In-phase excitation vs anti-phase damping commands.
    cmd_in = 0.15 * np.sin(2.0 * math.pi * f_bounce * t)
    cmd_anti = -0.15 * np.sin(2.0 * math.pi * f_bounce * t)
    cmds_in = np.column_stack((cmd_in, cmd_in))
    cmds_anti = np.column_stack((cmd_anti * 0.5, cmd_anti * 1.5))  # asymmetric L/R

    wr = np.column_stack((np.sin(2.0 * math.pi * 2.0 * t), np.sin(2.0 * math.pi * 2.0 * t)))
    contact = np.ones_like(t)
    contact[::4] = 0.0  # 75% intermittent contact duty cycle
    yaw = 0.3 * np.sin(2.0 * math.pi * 1.0 * t)

    d_in = compute_descriptors(az, cmds_in, wr, contact, yaw, 0.25, control_dt_s=dt)
    d_anti = compute_descriptors(az, cmds_anti, wr, contact, yaw, 0.25, control_dt_s=dt)

    assert d_in.dominant_control_freq_hz == pytest.approx(5.0, abs=0.6)
    assert d_in.wheel_contact_duty_cycle == pytest.approx(0.75)
    assert abs(d_in.cmd_bounce_phase_rad) < 0.35
    assert abs(abs(d_anti.cmd_bounce_phase_rad) - math.pi) < 0.35
    assert d_anti.lr_command_asymmetry > d_in.lr_command_asymmetry + 0.2
    assert d_in.wheel_reversals >= 4
    assert d_in.accumulated_yaw_deg > 30.0
    assert d_in.electrical_energy_j > 0.0


def test_policy_enforces_stock_duty_cap():
    policy = ElasticBouncePolicy(np.full((2, 16), 50.0))
    cmd = policy.act(np.ones(16))
    assert np.all(np.abs(cmd) <= DUTY_CAP + 1e-12)


def test_map_elites_smoke_search_and_held_out_finalist_validation():
    archive = run_map_elites(
        seed=151,
        generations=1,
        batch_size=2,
        scenario_count=1,
        duration_s=0.4,
        dt=0.001,
        release_scale=0.35,
        workers=1,
    )
    assert len(archive.cells) >= 1
    assert archive.best() is not None
    payload = archive.to_dict()
    assert payload["num_elites"] == len(archive.cells)
    assert len(payload["elites"][0]["descriptors"]) == 9

    val = validate_finalists(archive, base_seed=151, top_k=1, held_out_count=1, duration_s=0.3, fine_dt=0.0005)
    assert len(val) == 1
    assert val[0]["held_out_fine_dt_s"] == 0.0005
    assert val[0]["held_out_min_hold_s"] >= 0.0
