"""Host-CI-safe unit tests for Gazebo Harmonic/DART Ball & Wheelie Sim2Sim harness.

Requires NO Gazebo, ROS, or Podman on Host CI.
Gates `sim.gazebo.ball_sim2sim` via `pytest.importorskip("sim.gazebo.ball_sim2sim")` so
Host CI skips cleanly if `sim/gazebo` dependencies are absent while locally verifying:
  - Thin-shell sphere inertia math I = (2/3) * m * R^2
  - Exact analytical crown equilibrium geometry and positive chassis clearances
  - Ball Arena SDF (`ball_world.sdf`) & Wheelie/Curb-Hop SDF (`wheelie_world.sdf`) generation
  - Zero-shot causal controller step bounds (BallSteerTier1Fusion + WheelieStateTracker)
"""
from __future__ import annotations

import math

import pytest

from firmware.core.ball_steer_fp32 import BALL_STEER_DUTY_CAP, BallSteerTier1Fusion
from firmware.core.wheelie_fp32 import WHEELIE_MODE_STOCK, WheelieStateTracker


def test_thin_shell_sphere_inertia_math():
    mod = pytest.importorskip("sim.gazebo.ball_sim2sim")
    # Default thin-shell ball: R = 0.125 m, m = 0.24 kg -> I = (2/3) * 0.24 * 0.015625 = 0.0025 kg*m^2
    assert math.isclose(mod.thin_shell_inertia(), (2.0 / 3.0) * 0.24 * (0.125 ** 2), rel_tol=1e-12)
    assert math.isclose(mod.thin_shell_inertia(0.24, 0.125), 0.0025, rel_tol=1e-12)
    assert math.isclose(mod.thin_shell_inertia(0.30, 0.10), 0.002, rel_tol=1e-12)
    with pytest.raises(ValueError):
        mod.thin_shell_inertia(0.0, 0.125)
    with pytest.raises(ValueError):
        mod.thin_shell_inertia(0.24, -0.1)


def test_ball_crown_equilibrium_pose_and_clearances():
    mod = pytest.importorskip("sim.gazebo.ball_sim2sim")
    from openmbot.model import mbot2_spec as spec
    from sim.gazebo.generate import CHASSIS_COLLISIONS

    pose = mod.compute_ball_crown_pose(ball_radius=0.125, ball_xy=(0.0, 0.0))
    cx, cy, cz = pose["sphere_in_axle"]
    assert cy == 0.0 and cz < 0.0
    # Verify exact simultaneous tangency to inner tire edge and caster sphere
    y_in = spec.HALF_TRACK_M - 0.5 * spec.WHEEL_WIDTH_M
    d_w = spec.WHEEL_RADIUS_M + math.sqrt(0.125 ** 2 - y_in ** 2)
    d_c = 0.125 + spec.CASTER_RADIUS_M
    assert math.isclose(math.hypot(cx, cz), d_w, abs_tol=1e-9)
    assert math.isclose(
        math.hypot(cx - spec.CASTER_X_M, cz - (spec.CASTER_RADIUS_M - spec.WHEEL_RADIUS_M)),
        d_c,
        abs_tol=1e-9,
    )
    # CoM forward of axle -> nose-up equilibrium pitch > 0, SDF Ry pitch < 0
    assert 0.02 < pose["nose_up_pitch_rad"] < 0.15
    assert math.isclose(pose["sdf_pitch_y_rad"], -pose["nose_up_pitch_rad"], abs_tol=1e-12)
    # Every chassis collision box clears the sphere surface
    for _name, (sx, sy, sz), bx, bh in CHASSIS_COLLISIONS:
        bz = bh - spec.WHEEL_RADIUS_M
        px = max(bx - 0.5 * sx, min(cx, bx + 0.5 * sx))
        py = max(-0.5 * sy, min(0.0, 0.5 * sy))
        pz = max(bz - 0.5 * sz, min(cz, bz + 0.5 * sz))
        clearance = math.sqrt((px - cx) ** 2 + py ** 2 + (pz - cz) ** 2) - 0.125
        assert clearance > 0.005


def test_ball_world_sdf_generation(tmp_path):
    mod = pytest.importorskip("sim.gazebo.ball_sim2sim")
    out = tmp_path / "ball_world.sdf"
    tree = mod.build_ball_world_sdf(out)
    assert out.exists() and out.stat().st_size > 2000

    world = tree.getroot().find("world")
    assert world is not None
    assert world.find("physics").get("type") == "dart"
    # Ball model with thin-shell inertia I = 2/3 m R^2 and compliant kp/kd + mu = 0.85
    ball = world.find("model[@name='ball']")
    assert ball is not None
    mass = float(ball.find(".//inertial/mass").text)
    ixx = float(ball.find(".//inertial/inertia/ixx").text)
    iyy = float(ball.find(".//inertial/inertia/iyy").text)
    izz = float(ball.find(".//inertial/inertia/izz").text)
    rad = float(ball.find(".//collision[@name='shell']/geometry/sphere/radius").text)
    mu = float(ball.find(".//collision[@name='shell']/surface/friction/ode/mu").text)
    kp = float(ball.find(".//collision[@name='shell']/surface/contact/ode/kp").text)
    kd = float(ball.find(".//collision[@name='shell']/surface/contact/ode/kd").text)
    assert math.isclose(mass, 0.24, abs_tol=1e-9)
    assert math.isclose(rad, 0.125, abs_tol=1e-9)
    assert all(math.isclose(val, 0.0025, rel_tol=1e-6) for val in (ixx, iyy, izz))
    assert math.isclose(mu, 0.85, abs_tol=1e-6)
    assert kp > 0.0 and kd > 0.0
    # Terrain features: 14 mm obstacle bar + 5 deg tilted ramp
    bar = world.find("model[@name='terrain_bar_14mm']")
    ramp = world.find("model[@name='terrain_ramp_5deg']")
    assert bar is not None and ramp is not None
    bar_size = [float(v) for v in bar.find(".//collision/geometry/box/size").text.split()]
    assert math.isclose(bar_size[2], 0.014, abs_tol=1e-6)
    ramp_pose = [float(v) for v in ramp.find("pose").text.split()]
    assert math.isclose(abs(math.degrees(ramp_pose[4])), 5.0, abs_tol=1e-4)
    # Canonical openmbot model present with WheelDrive C++ motor plugin
    robot = world.find("model[@name='openmbot']")
    assert robot is not None
    assert robot.find("plugin[@name='openmbot::WheelDrive']") is not None


def test_wheelie_world_sdf_generation(tmp_path):
    mod = pytest.importorskip("sim.gazebo.ball_sim2sim")
    out_flat = tmp_path / "wheelie_flat.sdf"
    tree_flat = mod.build_wheelie_world_sdf(out_flat, curb_height_m=0.0)
    assert out_flat.exists()
    assert tree_flat.getroot().find("world/model[@name='curb_bar']") is None

    out_curb = tmp_path / "wheelie_curb15.sdf"
    tree_curb = mod.build_wheelie_world_sdf(out_curb, curb_height_m=0.015)
    assert out_curb.exists()
    world = tree_curb.getroot().find("world")
    curb = world.find("model[@name='curb_bar']")
    assert curb is not None
    curb_size = [float(v) for v in curb.find(".//collision/geometry/box/size").text.split()]
    assert math.isclose(curb_size[2], 0.015, abs_tol=1e-6)
    # Office floor mu = 0.80 and rear_bracket contact sensor present for slam detection
    floor = world.find("model[@name='office_floor']")
    assert floor is not None
    mu = float(floor.find(".//collision/surface/friction/ode/mu").text)
    assert math.isclose(mu, 0.80, abs_tol=1e-6)
    robot = world.find("model[@name='openmbot']")
    assert robot is not None
    assert robot.find(".//sensor[@name='rear_bracket_contact']") is not None


def test_zero_shot_controller_step_bounds():
    mod = pytest.importorskip("sim.gazebo.ball_sim2sim")

    # Part 1: Ball classical + BallSteerTier1Fusion + causal crown proxy bounds
    fusion = BallSteerTier1Fusion(pitch_ref=0.072)
    for sc in mod.BALL_SCENARIOS:
        v_des, w_des, _ = mod.ball_course_reference(sc, 1.5, (0.12, -0.04), 0.10)
        assert math.isfinite(v_des) and math.isfinite(w_des)
        q_drop, q_asym = mod.causal_crown_proxy(0.05, 0.11, 0.072, -0.4)
        assert -1.0 <= q_drop <= 1.0 and -1.0 <= q_asym <= 1.0
        cl, cr = mod.ball_classical_step(0.05, 0.11, 0.072, 0.2, -0.15, 0.1, -2.0, -0.4, 0.1, v_des, w_des)
        assert -BALL_STEER_DUTY_CAP <= cl <= BALL_STEER_DUTY_CAP
        assert -BALL_STEER_DUTY_CAP <= cr <= BALL_STEER_DUTY_CAP
        fl, fr, ok, feats = fusion.step(
            roll=0.05, pitch=0.11, gx=0.2, gy=-0.15, gz=0.1,
            wl_rad_s=-2.0, wr_rad_s=-2.2, a_imu_x=0.3, a_imu_y=-0.1,
            az_centered=-0.4, az_hf_vib=0.1, quad_drop_front=q_drop, quad_lr_asym=q_asym,
            v_des_x=v_des, w_des_z=w_des, dt=0.02,
        )
        assert ok is True
        assert all(-1.0 <= f <= 1.0 for f in feats)
        assert -BALL_STEER_DUTY_CAP <= fl <= BALL_STEER_DUTY_CAP
        assert -BALL_STEER_DUTY_CAP <= fr <= BALL_STEER_DUTY_CAP

    # Part 2: WheelieStateTracker + wheelie_outer_reference bounds
    for sc in mod.WHEELIE_SCENARIOS:
        tracker = WheelieStateTracker()
        phase = {}
        for k in range(20):
            t_s = 0.02 * k
            tracker.update_imu_200hz(sf_x=2.5, sf_z=9.4, pitch_rate=0.8, gyro_z=0.05, dt=0.005)
            tgt_p, w_req, v_hint = mod.wheelie_outer_reference(sc, t_s, tracker, phase)
            ul, ur, uv, uw, feats = tracker.step(
                mode=WHEELIE_MODE_STOCK,
                v_l=0.30, v_r=0.31, sf_x=2.5, sf_y=0.02,
                pitch_rate=0.8, gyro_z=0.05, imu_hf_vib=0.05,
                target_pitch=tgt_p, w_req=w_req, v_req_hint=v_hint, dt=0.02,
            )
            assert all(math.isfinite(v) and -1.0 <= v <= 1.0 for v in (ul, ur, uv, uw))
            assert all(math.isfinite(f) and -1.0 <= f <= 1.0 for f in feats)
