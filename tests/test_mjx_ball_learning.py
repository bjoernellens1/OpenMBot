"""Optional JAX checks for the ball policy and shared motor plant."""

import numpy as np
import pytest

jax = pytest.importorskip("jax")
pytest.importorskip("mujoco.mjx")

from sim.mujoco.ball_learning import observation
from sim.mujoco.drive import MotorPlant, ShieldDrive
from sim.mujoco.mjx_drive import raw_tick, snapshot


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
