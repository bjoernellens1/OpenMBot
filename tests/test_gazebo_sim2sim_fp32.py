"""Host-CI-safe unit tests for Gazebo sim2sim FP32 controller wiring (no Gazebo/Podman required)."""
from __future__ import annotations

import math

import pytest

from openmbot.nav.stack import Goal, NavStack, StackConfig


def test_gazebo_drive_control_loads_traction_fp32_profiles():
    dc = pytest.importorskip("sim.gazebo.drive_control")
    DriveController, load_profile = dc.DriveController, dc.load_profile
    t_hybrid = load_profile("traction-fp32")
    assert t_hybrid.traction_fp32 is True
    assert t_hybrid.traction_fp32_direct is False

    t_direct = load_profile("traction-fp32-direct")
    assert t_direct.traction_fp32 is True
    assert t_direct.traction_fp32_direct is True

    ctl = DriveController(t_direct)
    assert ctl.fp32_tracker is not None

    # Clean high-grip motion: wheels and IMU agree -> scale_v stays high and <= 1.0
    imu = (0.02, ((1.0, 0.0, 9.81), (0.0, 0.0, 0.0)))
    wheels = (0.02, ((0.0, 10.0), (0.0, 10.0)))
    v_out, w_out, meta = ctl.update(0.02, 0.32, 0.0, imu, wheels, None)
    assert 0.0 < v_out <= 0.32 + 1e-6
    assert abs(w_out) < 1e-6
    assert 0.18 <= meta["scale_v"] <= 1.0
    assert 0.25 <= meta["scale_w"] <= 1.0

    # Immediate zero stop must always pass through as exact (0.0, 0.0)
    v0, w0, _ = ctl.update(0.04, 0.0, 0.0, imu, wheels, None)
    assert v0 == 0.0 and w0 == 0.0


def test_gazebo_drive_control_traction_fp32_cuts_throttle_on_wheelspin():
    dc = pytest.importorskip("sim.gazebo.drive_control")
    ctl = dc.DriveController(dc.load_profile("traction-fp32-direct"))
    # Step 1: stationary baseline
    ctl.update(0.02, 0.35, 0.0, (0.02, ((0.0, 0.0, 9.81), (0.0, 0.0, 0.0))), (0.02, ((0.0, 0.0), (0.0, 0.0))), None)
    # Step 2..6: wheels spin rapidly (~0.50 m/s) while IMU forward accel is near zero (pure wheelspin!)
    scales = []
    for i in range(2, 7):
        t = 0.02 * i
        w_rad = (0.15 + 0.10 * i) / 0.0319
        imu = (t, ((0.05, 0.0, 9.81), (0.0, 0.0, 0.0)))
        wheels = (t, ((0.0, w_rad), (0.0, w_rad)))
        v_out, _, meta = ctl.update(t, 0.35, 0.0, imu, wheels, None)
        assert v_out <= 0.35 + 1e-6
        scales.append(meta["scale_v"])
    assert min(scales) < 0.70


def test_nav_stack_accepts_use_fp32_residual():
    cfg_base = StackConfig(use_fp32_residual=False)
    s_base = NavStack([Goal(1.0, 0.0)], cfg_base)
    assert s_base.controller.use_fp32_residual is False

    cfg_fp32 = StackConfig(use_fp32_residual=True)
    s_fp32 = NavStack([Goal(1.0, 0.0)], cfg_fp32)
    assert s_fp32.controller.use_fp32_residual is True
    assert math.isfinite(s_fp32.controller.lim.v_max)
