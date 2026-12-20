"""Contracts for replayable MuJoCo locomotion observations and support."""
import numpy as np
import pytest

pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from sim.mujoco.locomotion import (
    BOTH_TIRES, CASTER, CHASSIS, LEFT_TIRE, OBSERVATION_SIZE, Locomotion,
    generate_capture_corpus,
)


def test_capture_repeats_contacts_and_pending_motor_writes():
    env = Locomotion()
    capture, = generate_capture_corpus(env, count=1)
    assert capture.drive["tick_ms"] and np.any(capture.drive["commands"])

    def replay():
        observation, _ = env.reset(snapshot=capture)
        assert observation.shape == (OBSERVATION_SIZE,)
        assert env.contacts == BOTH_TIRES
        trace = []
        for action in ((.1, -.02), (.25, .02), (-.18, -.35), (0., 0.)):
            env.step(action, trace.append, stop_on_failure=False)
        return observation, trace, env.snapshot()

    first, second = replay(), replay()
    np.testing.assert_array_equal(first[0], second[0])
    assert first[1] == second[1]
    assert len(first[1]) == 80
    np.testing.assert_array_equal(first[2].physics, second[2].physics)
    np.testing.assert_array_equal(first[2].drive["commands"], second[2].drive["commands"])


def test_every_interruption_resets_consecutive_support(monkeypatch):
    env = Locomotion()
    contacts = iter(
        [BOTH_TIRES]*4 + [BOTH_TIRES | CASTER] + [BOTH_TIRES]*5
        + [LEFT_TIRE] + [BOTH_TIRES]*6 + [BOTH_TIRES | CHASSIS]
    )
    monkeypatch.setattr(env, "_contact_mask", lambda: next(contacts))
    _, _, terminated, truncated, info = env.step((0., 0.))
    assert terminated and not truncated
    assert info["longest_support_s"] == pytest.approx(.006)
    assert info["current_support_s"] == 0.
    assert info["support_ticks"] == 15
    assert info["end_reason"] == "chassis_strike"
