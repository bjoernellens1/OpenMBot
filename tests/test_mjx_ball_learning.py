"""Optional JAX checks for the ball policy and shared motor plant."""

import io
import json
import sys

import numpy as np
import pytest

jax = pytest.importorskip("jax")
pytest.importorskip("mujoco.mjx")

from sim.mujoco import ball_learning, ball_stationary
from sim.mujoco.ball_capture import PITCH_CHECKPOINT, PitchRecovery, replay_capture
from sim.mujoco.ball_learning import observation
from sim.mujoco.ball_navigation import CHECKPOINT, calibrate_rest_imu, replay
from sim.mujoco.ball_push_recovery import replay_push
from sim.mujoco.drive import MotorPlant, ShieldDrive
from sim.mujoco.mjx_drive import raw_tick, snapshot


def test_inflatable_stationary_feedback_holds_the_level_release():
    checkpoint = json.loads(ball_stationary.CHECKPOINT.read_text())
    passive = ball_stationary.replay(checkpoint, 3., motor_off=True)
    closed_loop = ball_stationary.replay(checkpoint, 60.)
    assert passive["reason"] == "driven_tire_liftoff"
    assert closed_loop["reason"] == "window_complete"
    assert closed_loop["terminal_quiet_s"] == pytest.approx(60.)
    assert closed_loop["max_drift_m"] < .003
    assert 0. < closed_loop["max_applied_duty"] <= checkpoint["duty_cap"]


def test_learned_ball_feedback_settles_after_a_lateral_push():
    checkpoint = json.loads(ball_stationary.CHECKPOINT.read_text())
    checkpoint["recovery"] = json.loads(ball_stationary.RECOVERY_CHECKPOINT.read_text())
    result = ball_stationary.replay(checkpoint, 20., tilt=(.01, -.02), push=(0., -.19, -.013, 0.))
    assert result["controller"] == "learned_recovery"
    assert result["reason"] == "window_complete"
    assert result["terminal_quiet_s"] > 10.
    assert result["max_drift_m"] < .01
    assert result["max_applied_duty"] <= checkpoint["duty_cap"]


def test_refined_stationary_cli_recovers_from_a_side_push(tmp_path, monkeypatch):
    out = tmp_path/"refined-recovery"
    monkeypatch.setattr(sys, "argv", ["ball_stationary", "--out", str(out),
                                      "--profile", "refined", "--recovery", "--seconds", "12",
                                      "--tilt", ".010", "-.014",
                                      "--push", "0", "-.12", "-.007", "0"])
    ball_stationary.main()
    report = json.loads((out/"replay.json").read_text())
    assert report["ball"]["tire_segments"] == 192
    assert report["controller"] == "learned_recovery"
    assert report["reason"] == "window_complete"
    assert report["hold_s"] == pytest.approx(12.)
    assert report["max_drift_m"] < .015
    assert report["terminal_quiet_s"] > 8.


def test_refined_stationary_cli_roll_recovery_holds_through_a_2_45_degree_tilt(tmp_path, monkeypatch):
    out = tmp_path/"refined-roll-recovery"
    monkeypatch.setattr(sys, "argv", ["ball_stationary", "--out", str(out),
                                      "--profile", "refined", "--roll-recovery",
                                      "--seconds", "12", "--tilt", "2.45", "0"])
    ball_stationary.main()
    report = json.loads((out/"replay.json").read_text())
    assert report["ball"]["tire_segments"] == 192
    assert report["controller"] == "learned_roll_recovery"
    assert report["reason"] == "window_complete"
    assert report["hold_s"] == pytest.approx(12.)
    assert report["terminal_quiet_s"] > 6.
    assert report["max_drift_m"] < .12
    assert report["max_applied_duty"] <= .23


def test_large_ball_push_recovery_hands_back_to_stopped_feedback():
    pulse = dict(force_xy=(0., 1.2), duration=32., push_at=2.8, push_duration=.15, dt=.0005)
    baseline = replay_push(**pulse, baseline=True)
    recovery = replay_push(**pulse)
    assert baseline["reason"] == "driven_tire_liftoff"
    assert recovery["reason"] == "window_complete"
    assert recovery["hold_s"] == pytest.approx(32.)
    assert recovery["push_target"] == "sphere"
    assert pulse["push_at"] < recovery["recovery_start_s"] < recovery["stop_handoff_s"]
    assert recovery["terminal_quiet_s"] >= 2.
    assert recovery["max_drift_m"] <= .10
    assert abs(recovery["final_heading_deg"]) < 5.
    assert recovery["max_applied_duty"] <= .23


def test_large_ball_recovery_can_rearm_for_a_second_shove():
    sequence = dict(force_xy=(0., 1.2), duration=40., push_at=2.8, dt=.0005,
                    additional_pushes=[(15., .15, (0., 1.24))])
    previous = replay_push(**sequence, single_recovery=True)
    repeat = replay_push(**sequence)
    assert previous["reason"] == "driven_tire_liftoff"
    assert repeat["reason"] == "window_complete"
    assert repeat["hold_s"] == pytest.approx(40.)
    first, second = repeat["recovery_starts_s"]
    first_stop, second_stop = repeat["stop_handoffs_s"]
    assert 2.8 < first < first_stop < 15. < second < second_stop
    assert repeat["terminal_quiet_s"] >= 2.
    assert repeat["max_drift_m"] <= .10
    assert repeat["max_applied_duty"] <= .23


def test_large_ball_replay_reproduces_seeded_imu_noise():
    pulse = dict(force_xy=(0., 1.2), duration=2., push_at=.8, dt=.0005)
    noise = (.03, .003, .012)
    first = replay_push(**pulse, imu_noise=noise, noise_seed=42)
    same = replay_push(**pulse, imu_noise=noise, noise_seed=42)
    other = replay_push(**pulse, imu_noise=noise, noise_seed=43)
    assert first == same
    assert first["imu_noise"] == dict(tilt_sd_deg=.03, gyro_sd_rad_s=.003, accel_sd_mps2=.012, seed=42)
    assert first["max_drift_m"] != other["max_drift_m"]


@pytest.mark.parametrize("roll_deg", [-2.8, 2.8])
def test_static_roll_launch_recovers_and_holds_from_zero_inward_rate(roll_deg):
    report = replay_push(force_xy=(0., 0.), push_at=0., duration=26., dt=.0005,
                         static_roll_deg=roll_deg,
                         ball_properties={"mass_kg": 1.457, "ground_friction": .683,
                                          "contact_damping_ratio": .39})
    assert tuple(report["start_tilt_deg"]) == (roll_deg, 0.)
    assert report["initial_inward_roll_rate_deg_s"] == 0.
    assert report["push_force_xy_n"] == (0., 0.)
    assert report["controller"] == "static_roll_recovery"
    assert report["recovery_starts_s"][0] == 0.
    assert report["reason"] == "window_complete"
    assert report["max_drift_m"] < .10
    assert report["terminal_quiet_s"] >= 2.


@pytest.mark.parametrize("kind", ("box", "mesh"))
def test_mjx_oval_ball_convex_contact_matches_native(kind, monkeypatch):
    from mujoco import MjData, MjModel, mj_forward
    from mujoco import mjx
    from mujoco.mjx._src import collision_driver
    from scipy.spatial.transform import Rotation

    from sim.mujoco.mjx_ellipsoid import register_ellipsoid_contacts

    monkeypatch.setattr(collision_driver, "_COLLISION_FUNC", collision_driver._COLLISION_FUNC.copy())
    register_ellipsoid_contacts()
    size = (.30, .28, .26)
    rotation = Rotation.from_euler("yz", (27., -13.), degrees=True)
    orientation = " ".join(map(str, rotation.as_quat(scalar_first=True)))
    extent = np.linalg.norm(np.asarray(size) * rotation.as_matrix()[0])
    x = extent - .001 + .025
    if kind == "box":
        obstacle = f'<geom name="obstacle" type="box" pos="{x} 0 0" size=".025 .4 .4"/>'
    else:
        obstacle = f'<geom name="obstacle" type="mesh" pos="{x} 0 0" mesh="wall"/>'
    native = MjModel.from_xml_string(f"""
      <mujoco>
        <asset>
          <mesh name="wall" vertex="-.025 -.4 -.4 -.025 -.4 .4 -.025 .4 -.4 -.025 .4 .4
                                   .025 -.4 -.4 .025 -.4 .4 .025 .4 -.4 .025 .4 .4"/>
        </asset>
        <worldbody>
          {obstacle}
          <body quat="{orientation}">
            <freejoint/>
            <geom name="ball" type="ellipsoid" size=".30 .28 .26"/>
          </body>
        </worldbody>
        <contact><pair geom1="ball" geom2="obstacle"/></contact>
      </mujoco>""")
    raw = MjData(native)
    mj_forward(native, raw)
    model = mjx.put_model(native, impl="jax")
    data = mjx.put_data(native, raw, impl="jax")
    result = jax.jit(mjx.forward)(model, data)._impl.contact
    assert raw.ncon == 1
    assert float(result.dist[0]) == pytest.approx(raw.contact[0].dist, abs=1e-5)
    np.testing.assert_allclose(result.frame[0, 0], np.asarray(raw.contact[0].frame).reshape(3, 3)[0],
                               atol=1e-4)
    np.testing.assert_allclose(result.pos[0], raw.contact[0].pos, atol=1e-4)


def test_raw_tick_preserves_delay_slew_and_braking():
    drive = ShieldDrive(MotorPlant(duty_limit=.23))
    state = snapshot(drive)
    advance = jax.jit(raw_tick(drive))
    angles = np.zeros(2)
    for target in ((.23, -.23), (-.13, .18), (0., 0.)):
        command = np.array(target, dtype=np.float32)
        drive.command(command, angles)
        for tick in range(20):
            rate = np.array((tick/2, -tick/3), dtype=np.float32)
            expected = drive.advance(rate)
            state, actual = advance(state, command, rate)
            np.testing.assert_allclose(actual, expected, rtol=2e-6, atol=1e-8)
            np.testing.assert_allclose(state[2], drive.duty, atol=2e-8)


def test_stationary_pose_quality_penalizes_motion_and_heading():
    quality = ball_learning.stationary_pose_quality
    zero = np.zeros(2)
    assert quality(np, 0., zero, zero, 0.) == pytest.approx(1.)
    assert quality(np, 0., zero, np.array((0., -.02)), 0.) == pytest.approx(.5)
    assert quality(np, np.deg2rad(5.), zero, zero, 0.) == pytest.approx(.5)
    assert quality(np, 0., np.array((.05, 0.)), zero, np.deg2rad(4.)) == pytest.approx(1./3.)


def test_policy_observation_ignores_ball_and_world_translation():
    qpos = np.zeros(20)
    qpos[3], qpos[9], qpos[16] = 1., 1., 1.
    qvel = np.zeros(17)
    wheel_angles = [7, 8]
    baseline, _ = observation(np, qpos, qvel, wheel_angles, np.zeros(2), .1)
    qpos[:3] = 10.
    qpos[13:] = -7.
    qvel[:3] = 3.
    qvel[11:] = 10.
    changed, _ = observation(np, qpos, qvel, wheel_angles, np.zeros(2), .1)
    np.testing.assert_array_equal(changed, baseline)


def test_fast_solver_changes_only_the_mjx_training_model():
    trial = ball_learning.Trial(ball_learning.Ball())
    native = trial.model.opt
    expected = (native.iterations, native.ls_iterations)
    fast = ball_learning.make_training_model(trial.model, fast_solver=True).opt
    regular = ball_learning.make_training_model(trial.model, fast_solver=False).opt
    assert (fast.iterations, fast.ls_iterations) == (5, 12)
    assert (regular.iterations, regular.ls_iterations) == expected
    assert (native.iterations, native.ls_iterations) == expected


def test_native_selection_retains_the_initializer_if_mjx_leaders_degrade(monkeypatch):
    candidates = [("initial", np.array([0.])), ("generation 0", np.array([1.])),
                  ("generation 1", np.array([2.]))]
    angles = [(0., 0.), (3., 0.)]

    def replay(trial, weights, angle, duration):
        index = int(weights[0])
        early_loss = index == 1 and angle == angles[1]
        return {"hold_s": duration - (2 if early_loss else 0),
                "reason": "driven_tire_liftoff" if early_loss else "window_complete",
                "peak_abs_heading_change_deg": [8., 2., 35.][index]}

    monkeypatch.setattr(ball_learning, "native_replay", replay)
    weights, report = ball_learning.select_by_native_replay(None, candidates, angles, 5.)
    np.testing.assert_array_equal(weights, candidates[0][1])
    assert report["source"] == "initial"
    assert [row["min_hold_s"] for row in report["candidates"]] == [5., 3., 5.]


def test_native_selection_prioritizes_complete_starts_over_worst_hold(monkeypatch):
    candidates = [("initial", np.array([0.])), ("generation 0", np.array([1.]))]
    angles = [(0., 0.), (-5., 0.), (5., 0.), (0., -5.), (0., 5.)]
    holds = [[45., 1.318, 1.339, 2.709, 45.], [6.088, 1.346, 1.353, 3.974, 4.429]]

    def replay(trial, weights, angle, duration):
        hold = holds[int(weights[0])][angles.index(angle)]
        return {"hold_s": hold, "reason": "window_complete" if hold == duration else "driven_tire_liftoff",
                "peak_abs_heading_change_deg": 0.}

    monkeypatch.setattr(ball_learning, "native_replay", replay)
    weights, report = ball_learning.select_by_native_replay(None, candidates, angles, 45.)
    np.testing.assert_array_equal(weights, candidates[0][1])
    assert [row["completed_starts"] for row in report["candidates"]] == [2, 0]


def test_navigation_checkpoint_replays_sensor_control_and_records_support():
    checkpoint = json.loads(CHECKPOINT.read_text())
    with io.StringIO() as trace:
        report = replay(checkpoint, [1.], .1, trace=trace)
        poses = [json.loads(line) for line in trace.getvalue().splitlines()]
    assert report["hold_s"] == pytest.approx(.1)
    assert report["duty_cap"] == .23
    assert report["turn_s"] is None
    assert len(poses) == 5
    assert all(pose["support"] & 3 == 3 for pose in poses)


def test_pitch_recovery_settles_after_entering_the_pitch_band_and_then_expires():
    checkpoint = json.loads(PITCH_CHECKPOINT.read_text())
    features = np.zeros(len(ball_learning.FEATURE_NAMES))
    recovery = PitchRecovery(checkpoint)
    np.testing.assert_array_equal(recovery(features, 0), np.zeros(2))
    features[2] = -.85
    np.testing.assert_array_equal(recovery(features, 20), np.zeros(2))
    assert np.linalg.norm(recovery(features, 0)) > 0.
    features[2] = -.40
    recovery(features, 600)
    assert np.linalg.norm(recovery(features, 3000)) > 0.
    np.testing.assert_array_equal(recovery(features, 3620), np.zeros(2))
    np.testing.assert_array_equal(recovery(features, 0), np.zeros(2))


def test_pitch_settling_uses_roll_rate_wheel_difference_and_coupled_tilt():
    checkpoint = json.loads(PITCH_CHECKPOINT.read_text())
    checkpoint["common_differential_pulse"] = np.zeros((len(checkpoint["pulse_knot_s"]), 2))
    checkpoint["common_differential_feedback"] = np.zeros((2, 3))
    settling = np.zeros((2, 8))
    settling[0, 5] = 1.
    settling[1, 6:] = (1., 1.)
    checkpoint["common_differential_settling"] = settling
    recovery = PitchRecovery(checkpoint)
    features = np.zeros(len(ball_learning.FEATURE_NAMES))
    features[2] = -.85
    recovery(features, 0)
    features[[1, 2, 3, 7]] = (.2, -.4, -.1, .3)
    np.testing.assert_allclose(recovery(features, 600), (0., 0.))
    np.testing.assert_allclose(recovery(features, 820), (-.1, .22))


def test_moving_roll_capture_records_the_release_and_raw_duties():
    with io.StringIO() as trace:
        report = replay_capture(angle=(5., 0.), inward_roll_rate=6., duration=.1,
                                controller="balance", trace=trace)
        poses = [json.loads(line) for line in trace.getvalue().splitlines()]
    assert report["start_deg"] == [5., 0.]
    assert report["inward_roll_rate_deg_s"] == 6.
    assert report["hold_s"] == pytest.approx(.1)
    assert len(poses) == 5
    assert all(max(map(abs, pose["duty"])) <= .23 for pose in poses)


def test_rest_calibration_recovers_injected_accelerometer_and_gyro_biases():
    accel_bias = np.array((.0012, -.0009, .0011))
    gyro_bias = np.deg2rad((.025, -.03, .05))
    result = calibrate_rest_imu(accel_bias, .0005, 384, gyro_bias=gyro_bias)
    np.testing.assert_allclose(result.accel_bias, accel_bias, atol=.00035)
    np.testing.assert_allclose(result.gyro_bias, gyro_bias, atol=.000005)
    assert result.peak_gyro < .004
