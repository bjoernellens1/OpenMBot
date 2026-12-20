"""Optional solver checks for the free-sphere stock mBot2 bench."""

from dataclasses import replace
from io import StringIO
import json
import sys

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from sim.mujoco.ball_balance import Ball, SUPPORTS, Trial
from sim.mujoco.ball_compliance import INFLATABLE, measure
from openmbot.model.mass_properties import ASSEMBLED


def test_free_sphere_shares_stock_model_and_initial_support():
    bench = Trial(Ball())
    model = bench.model
    assert model.neq == 0
    for joint in ("floating_base", "sphere_free"):
        assert model.joint(joint).type[0] == mujoco.mjtJoint.mjJNT_FREE
    assert model.nu == 2
    assert model.body_mass.sum() - model.body("sphere").mass[0] == pytest.approx(ASSEMBLED.mass_kg)

    geometry = bench.geometry()
    assert geometry["valid"]
    assert geometry["clearance_m"] == pytest.approx(.00421, abs=.0001)
    assert all(geometry["static_normal_load_n"][name] > 0 for name in SUPPORTS)
    assert not Trial(Ball(diameter_mm=140)).geometry()["valid"]
    assert bench.trace(np.zeros(2))["support"] == sorted(SUPPORTS)


def test_out_of_round_release_uses_a_floor_consistent_rolling_velocity():
    from scipy.spatial.transform import Rotation

    ball = Ball(diameter_mm=600, axis_scale=(1.03, 1., 1/1.03))
    bench = Trial(ball, ball_phase_deg=(21., 56., 123.))
    assert bench.geometry()["valid"]
    assert bench.model.geom("ball").type[0] == mujoco.mjtGeom.mjGEOM_ELLIPSOID
    requested = (.024, -.012)
    bench.reset(ball_velocity_xy=requested)
    rate = bench.model.joint("sphere_free").dofadr[0]
    velocity = bench.data.qvel[rate:rate+3]
    attitude = Rotation.from_quat(bench.data.qpos[bench.ball_qpos+3:bench.ball_qpos+7], scalar_first=True)
    omega = attitude.apply(bench.data.qvel[rate+3:rate+6])
    assert velocity[:2] == pytest.approx(requested)
    np.testing.assert_allclose(velocity + np.cross(omega, bench.floor_arm(attitude)), 0., atol=1e-12)
    bench.reset()
    np.testing.assert_array_equal(bench.data.qvel, 0.)


def test_preloaded_placement_preserves_lean_phase_and_rolling_velocity():
    from sim.mujoco.ball_controls import preload_placement, support_signature

    ball = replace(INFLATABLE, axis_scale=(1.03, 1., 1/1.03))
    bench = Trial(ball, dt=.0005, ball_phase_deg=(21., 56., 123.))
    bench.reset(roll_deg=-1., pitch_deg=-.33, ball_velocity_xy=(.024, -.012))
    pose = bench.data.qpos.copy()
    velocity = bench.data.qvel.copy()
    before = support_signature(bench, np.zeros(6))
    assert before != 7
    report = preload_placement(bench)
    assert report["fit_found"]
    assert report["as_placed_support"] == before
    assert report["release_support"] == 7
    assert min(report["release_loads_n"]) > .1
    for start in (bench.base_qpos, bench.ball_qpos):
        np.testing.assert_array_equal(bench.data.qpos[start+3:start+7], pose[start+3:start+7])
    np.testing.assert_array_equal(bench.data.qvel, velocity)
    np.testing.assert_array_equal(bench.data.qpos[bench.wheel_angles], pose[bench.wheel_angles])


def test_motor_pulse_sphere_motion_and_reset_reproduce(tmp_path):
    bench = Trial(Ball())
    request = np.array((.23, .23))
    records = [bench.run(tmp_path / f"pulse-{index}.jsonl.gz", request, duration=.4)
               for index in range(2)]
    assert records[0]["sphere_displacement_m"] > .001
    assert records[0]["maximum_duty"] == pytest.approx(.23)
    assert records[0]["first_support_loss"] is None
    left, right = ({k: v for k, v in record.items() if k != "trace"} for record in records)
    assert left == right


def test_inflatable_contact_increases_compression_and_rebound():
    standard = replace(INFLATABLE, contact_time_s=Ball.contact_time_s,
                       contact_damping_ratio=Ball.contact_damping_ratio)
    standard_result = measure(standard)
    inflatable_result = measure(INFLATABLE)
    assert inflatable_result["first_rebound_height_m"] > standard_result["first_rebound_height_m"] + .001
    assert inflatable_result["loaded_floor_contact_compression_m"] > standard_result[
        "loaded_floor_contact_compression_m"] + .0003
    assert inflatable_result["loaded_two_tyre_support_s"] == pytest.approx(.7)
    assert not inflatable_result["loaded_chassis_contact"]


def test_gym_ball_rib_grip_follows_the_ball_frame():
    from scipy.spatial.transform import Rotation

    from sim.mujoco.ball_ribs import GYM_BALL_RINGS, RibbedGrip

    trial = Trial(INFLATABLE)
    model = trial.model
    floor_pair = np.flatnonzero(
        (model.pair_geom1 == trial.floor) | (model.pair_geom2 == trial.floor)
    ).item()
    initial = model.pair_friction[floor_pair].copy()
    grip = RibbedGrip(trial, .15)

    grip.update()
    np.testing.assert_allclose(model.pair_friction[floor_pair, :2], initial[:2] * 1.15)
    trial.data.qpos[trial.ball_qpos+3:trial.ball_qpos+7] = Rotation.from_euler(
        "x", np.pi / (2 * GYM_BALL_RINGS)
    ).as_quat(scalar_first=True)
    mujoco.mj_forward(model, trial.data)
    grip.update()
    grip.update()
    np.testing.assert_allclose(model.pair_friction[floor_pair, :2], initial[:2] * .85)
    np.testing.assert_array_equal(model.pair_friction[floor_pair, 2:], initial[2:])


def test_tire_collision_resolution_preserves_dimensions_and_support():
    coarse = Trial(INFLATABLE)
    refined = Trial(replace(INFLATABLE, tire_segments=192))

    def tire_vertices(trial):
        mesh_id = trial.model.mesh("crowned_tyre").id
        start = trial.model.mesh_vertadr[mesh_id]
        count = trial.model.mesh_vertnum[mesh_id]
        return trial.model.mesh_vert[start:start + count]

    coarse_vertices, refined_vertices = map(tire_vertices, (coarse, refined))
    assert len(refined_vertices) == 4 * len(coarse_vertices)
    np.testing.assert_allclose(np.sort(np.ptp(refined_vertices, axis=0)),
                               np.sort(np.ptp(coarse_vertices, axis=0)), atol=1e-6)
    np.testing.assert_array_equal(refined.model.body_mass, coarse.model.body_mass)
    assert refined.geometry()["valid"]
    assert refined.trace(np.zeros(2))["support"] == sorted(SUPPORTS)


@pytest.mark.parametrize(("turns", "first"), [(5, 90.), (6, -90.)])
def test_alternating_course_has_continuous_speed_and_expected_final_heading(turns, first):
    from sim.mujoco.ball_course import AlternatingCourse, FIRST_SPEED, SECOND_SPEED

    course = AlternatingCourse(turns, first)
    sample_period = .1
    references = np.asarray([course.reference(t) for t in np.arange(0., course.stop_s, sample_period)])
    assert course.turn_count == turns
    assert course.turn_deg == (first if turns % 2 else 0.)
    assert references[:, 0].sum()*sample_period == pytest.approx(course.path_m, abs=1e-6)
    assert references[:, 1].sum()*sample_period == pytest.approx(course.turn_deg, abs=1e-6)
    assert course.reference(course.stop_s) == pytest.approx((0., 0.))
    for i in range(1, turns):
        boundary = course.turn_start_s+i*course.turn_period_s
        expected = SECOND_SPEED if i % 2 else FIRST_SPEED
        assert course.reference(boundary-.001)[0] == pytest.approx(expected)
        assert course.reference(boundary+.001)[0] == pytest.approx(expected)


def test_paused_course_preserves_motion_and_resumes_after_each_hold():
    from sim.mujoco.ball_course import AlternatingCourse, PausedCourse

    base = AlternatingCourse(3, -90.)
    course = PausedCourse(base, 10.)
    assert course.stop_s == pytest.approx(base.stop_s + 2*(10.+base.ramp_s))
    sample_period = .1
    references = np.asarray([course.reference(t) for t in np.arange(0., course.stop_s, sample_period)])
    assert references[:, 0].sum()*sample_period == pytest.approx(base.path_m, abs=1e-6)
    assert references[:, 1].sum()*sample_period == pytest.approx(base.turn_deg, abs=1e-6)

    for (hold, resume, heading), expected_heading in zip(course.pause_windows, (-90., 0.), strict=True):
        assert heading == expected_heading
        assert resume-hold == pytest.approx(10.)
        assert course.reference(hold) == (0., 0.)
        assert course.reference((hold+resume)*.5) == (0., 0.)
        assert course.reference(resume) == (0., 0.)
        assert course.reference(hold-1.)[0] > 0.
        assert course.reference(resume+1.)[0] > 0.


def test_course_feedback_reference_loads_driven_tyres_on_smaller_ball():
    pytest.importorskip("jax")
    from sim.mujoco.ball_controls import support_signature
    from sim.mujoco.ball_course import COURSE_CHECKPOINT, Course, CourseFeedback

    checkpoint = json.loads(COURSE_CHECKPOINT.read_text())
    trial = Trial(replace(INFLATABLE, diameter_mm=430, tire_segments=checkpoint["tire_segments"]))
    controller = CourseFeedback(trial, checkpoint, Course(1.18, 90.))

    trial.data.qpos[:] = controller.rest["eq"]
    mujoco.mj_forward(trial.model, trial.data)
    assert support_signature(trial, np.zeros(6)) == 7


def test_course_recovers_after_a_lateral_push_and_finishes_at_rest(tmp_path, monkeypatch):
    pytest.importorskip("jax")
    from sim.mujoco.ball_course import main

    output = tmp_path / "course"
    monkeypatch.setattr(sys, "argv", ["ball_course", "--diameter", "600", "--mass", "1.45",
                                    "--turn", "left", "--recover-turns", "--hold-seconds", "3",
                                    "--gyro-bias", "0", "0", ".000873",
                                    "--sphere-push", "32.816", ".12", "-.675", ".913",
                                    "--out", str(output)])
    main()
    report = json.loads((output / "course.json").read_text())
    assert report["estimated_gyro_bias_rad_s"] == pytest.approx((0., 0., .000873), abs=.000005)
    assert report["turn_recovery_starts_s"] == pytest.approx([33.2], abs=.2)
    assert report["reason"] == "window_complete"
    assert report["signed_forward_m"] > 1.
    assert report["peak_path_error_m"] < .10
    assert report["heading_deg"] == pytest.approx(90., abs=5.)
    assert report["terminal_quiet_s"] >= 2.
    assert report["stop_drift_m"] < .02


def test_course_imu_noise_is_repeatable_and_affects_physics():
    pytest.importorskip("jax")
    from sim.mujoco.ball_course import COURSE_CHECKPOINT, Course, replay

    checkpoint = json.loads(COURSE_CHECKPOINT.read_text())
    course = Course(1.18, 90.)
    course.stop_s = .12
    options = dict(calibrate=False, stop_window_s=.08,
                   ball_properties={"diameter_mm": 600, "mass_kg": 1.45},
                   imu_noise=(.03, .003, .012))
    first = replay(course, checkpoint, noise_seed=25, **options)
    assert first == replay(course, checkpoint, noise_seed=25, **options)
    alternate = replay(course, checkpoint, noise_seed=29, **options)
    assert first["reason"] == alternate["reason"] == "window_complete"
    assert first["distance_m"] != alternate["distance_m"]
    assert first["imu_noise"] == {"tilt_sd_deg": .03, "gyro_sd_rad_s": .003,
                                  "accel_sd_mps2": .012, "seed": 25}


def test_stationary_trace_reports_loaded_contacts_at_finer_step():
    pytest.importorskip("jax")
    from sim.mujoco.ball_stationary import REFINED_CHECKPOINT, ROLL_CHECKPOINT, replay

    checkpoint = json.loads(REFINED_CHECKPOINT.read_text())
    checkpoint["roll_recovery"] = json.loads(ROLL_CHECKPOINT.read_text())["capture"]
    trace = StringIO()
    options = dict(dt=.00025, tilt=(5., 0.))
    result = replay(checkpoint, .040, trace=trace, **options)
    assert result == replay(checkpoint, .040, **options)
    assert result["physics_step_s"] == .00025

    first, second = map(json.loads, trace.getvalue().splitlines())
    assert second["time_s"] - first["time_s"] == pytest.approx(.020)
    assert first["support"] == 7
    assert first["normal_load_n"].keys() == set(SUPPORTS)
    assert all(load > .01 for load in first["normal_load_n"].values())
    assert len(second["body_gyro_rad_s"]) == 3
    assert len(second["wheel_torque_nm"]) == 2


def test_stationary_replay_initializes_inward_roll_at_the_selected_step():
    pytest.importorskip("jax")
    from sim.mujoco.ball_stationary import REFINED_CHECKPOINT, ROLL_CHECKPOINT, replay

    checkpoint = json.loads(REFINED_CHECKPOINT.read_text())
    checkpoint["roll_recovery"] = json.loads(ROLL_CHECKPOINT.read_text())["capture"]
    trace = StringIO()
    result = replay(checkpoint, .040, dt=.0005, tilt=(5., 0.), inward_roll_rate=9., trace=trace)
    first = json.loads(trace.getvalue().splitlines()[0])
    assert first["support"] == 7
    assert np.rad2deg(first["body_gyro_rad_s"][0]) == pytest.approx(-9., abs=.3)
    assert result["initial_inward_roll_rate_deg_s"] == 9.


def test_large_stationary_profile_replays_from_the_cli(tmp_path, monkeypatch):
    pytest.importorskip("jax")
    from sim.mujoco.ball_stationary import main

    output = tmp_path / "large"
    monkeypatch.setattr(sys, "argv", ["ball_stationary", "--profile", "large", "--roll-recovery",
                                    "--dt", ".0005", "--seconds", ".1", "--out", str(output)])
    main()
    report = json.loads((output / "replay.json").read_text())
    assert report["ball"]["diameter_mm"] == 600
    assert report["physics_step_s"] == .0005
    assert report["hold_s"] == pytest.approx(.1)
    assert report["reason"] == "window_complete"
