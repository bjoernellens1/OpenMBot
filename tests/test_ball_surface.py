"""Unit tests for P2a rotating body-fixed ribs, imperfect geometry, and coherent randomization."""

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from scipy.spatial.transform import Rotation

from sim.mujoco.ball_elastic import ElasticBallConfig, ElasticTrial, ball_from_profile
from sim.mujoco.ball_profiles import provisional_profiles
from sim.mujoco.ball_randomization import BallInstanceSampler
from sim.mujoco.ball_surface import BodyFixedSurface, SurfaceProfile


def test_surface_rotates_strictly_with_ball_quaternion():
    surface = BodyFixedSurface(SurfaceProfile(rib_amplitude_m=0.002, rib_count=20))
    profile = provisional_profiles()["nominal"]
    with ElasticTrial(ball_from_profile(profile), ElasticBallConfig.from_profile(profile), surface_hook=surface) as trial:
        ball_pos = trial.data.xpos[trial.sphere].copy()
        p_rel = np.array((0.05, -0.03, 0.29))

        # Evaluate at identity ball orientation.
        dr0 = surface.radial_offset_world(trial.data, trial.sphere, ball_pos + p_rel)
        n0 = surface.surface_normal_world(trial.data, trial.sphere, ball_pos + p_rel)

        # Rotate the ball AND the query point by the same arbitrary R in SO(3).
        rot = Rotation.from_euler("xyz", (37.0, -52.0, 118.0), degrees=True)
        trial.data.qpos[trial.ball_qpos + 3:trial.ball_qpos + 7] = rot.as_quat(scalar_first=True)
        mujoco.mj_forward(trial.model, trial.data)

        p_rot = ball_pos + rot.apply(p_rel)
        dr1 = surface.radial_offset_world(trial.data, trial.sphere, p_rot)
        n1 = surface.surface_normal_world(trial.data, trial.sphere, p_rot)

        assert dr1 == pytest.approx(dr0, abs=1e-12)
        np.testing.assert_allclose(n1, rot.apply(n0), atol=1e-6)


def test_directional_friction_distinguishes_along_rib_vs_across_rib():
    surf = BodyFixedSurface(SurfaceProfile(rib_axis_b=(0.0, 0.0, 1.0), mu_along_rib=0.55, mu_across_rib=0.90))
    # Point on the equator (u_b = [1, 0, 0]): rib tangent is [0, 1, 0], across-rib is [0, 0, 1].
    u_b = np.array((1.0, 0.0, 0.0))
    mu_along = surf.directional_friction(u_b, np.array((0.0, 1.0, 0.0)))
    mu_across = surf.directional_friction(u_b, np.array((0.0, 0.0, 1.0)))
    assert mu_along == pytest.approx(0.55)
    assert mu_across == pytest.approx(0.90)
    assert mu_across > mu_along + 0.3


def test_valve_mass_offset_settles_ball_toward_valve_down_orientation():
    profile = provisional_profiles()["nominal"]
    ball = ball_from_profile(profile)
    # Place valve CoM offset 15 mm along -z_b and start ball rotated 90 deg so valve is sideways.
    cfg = ElasticBallConfig.from_profile(profile)
    cfg = ElasticBallConfig(**{**cfg.__dict__, "valve_com_offset_b": (0.0, 0.0, -0.015)})

    with ElasticTrial(ball, cfg, dt=0.001) as trial:
        trial.data.qpos[trial.base_qpos] += 4.0  # park robot away
        q_side = Rotation.from_euler("x", 85.0, degrees=True).as_quat(scalar_first=True)
        trial.data.qpos[trial.ball_qpos + 3:trial.ball_qpos + 7] = q_side
        mujoco.mj_forward(trial.model, trial.data)
        z_valve_init = float((trial.data.xmat[trial.sphere].reshape(3, 3) @ np.array((0.0, 0.0, -1.0)))[2])

        for _ in range(1200):
            mujoco.mj_step(trial.model, trial.data)
        z_valve_after = float((trial.data.xmat[trial.sphere].reshape(3, 3) @ np.array((0.0, 0.0, -1.0)))[2])
        # Valve should rotate downward (more negative world z).
        assert z_valve_after < z_valve_init - 0.15


def test_perturbed_mesh_and_coherent_randomization_splits():
    surf = BodyFixedSurface(SurfaceProfile(radius_m=0.30, rib_amplitude_m=0.002))
    mesh = surf.build_perturbed_mesh(subdivisions=2)
    radii = np.linalg.norm(mesh.vertices, axis=1)
    assert radii.max() - radii.min() > 0.002

    sampler = BallInstanceSampler(base_seed=151)
    train_insts = [sampler.sample("train", i) for i in range(6)]
    held_insts = [sampler.sample("held_out_instances", i) for i in range(6)]

    # Disjoint IDs & seeds across splits.
    assert {x.seed for x in train_insts}.isdisjoint({x.seed for x in held_insts})
    assert {x.instance_id for x in train_insts}.isdisjoint({x.instance_id for x in held_insts})

    # Coherent pressure -> stiffness correlation across sampled instances.
    pressures = np.array([x.pressure_gauge_pa for x in train_insts + held_insts])
    stiffnesses = np.array([x.profile.k1_floor_n_m.value for x in train_insts + held_insts])
    corr = float(np.corrcoef(pressures, stiffnesses)[0, 1])
    assert corr > 0.7

    # Instantiate and step a full randomized ElasticTrial with BodyFixedSurface attached.
    with train_insts[0].make_trial(dt=0.001) as trial:
        for _ in range(100):
            mujoco.mj_step(trial.model, trial.data)
        assert np.all(np.isfinite(trial.data.qpos))
