"""Optional MuJoCo dynamics contract for the trainable flat flip."""
import numpy as np
import pytest

pytest.importorskip("mujoco")

from sim.mujoco.flip_env import FlipEnv, MotorPlant, OBSERVATION_SIZE


def test_stock_rollout_has_two_duty_channels_and_resets_to_level():
    env = FlipEnv(MotorPlant(duty_limit=.25), horizon=12)
    start, info = env.reset()
    assert start.shape == (OBSERVATION_SIZE,)
    assert info["up_z"] > .999
    assert env.model.nu == 2

    positions = []
    for _ in range(2):
        env.reset()
        for step in range(12):
            _, _, terminated, truncated, info = env.step((8, 8))
            assert not terminated
            assert truncated == (step == 11)
            assert info["applied_duty"] == pytest.approx((.25, .25))
        positions.append(env.data.qpos.copy())
    np.testing.assert_array_equal(*positions)
    assert positions[-1][0] > .01
    with pytest.raises(ValueError):
        env.step((float("nan"), 0))


def test_inversion_without_ground_contact_does_not_count_as_roof_landing():
    env = FlipEnv()
    env.data.qpos[2:7] = (.8, 0, 0, 1, 0)
    # This is solely a success-metric fixture. Policies cannot set these coordinates.
    for _ in range(3):
        _, _, terminated, _, info = env.step((0, 0))
    assert info["inverted"] is True
    assert info["roof_landed"] is False
    assert not terminated


def test_balance_search_records_every_episode_and_replays_its_policy(tmp_path):
    import csv
    import gzip

    from sim.mujoco.balance_search import search

    result = search(tmp_path, seed=7, generations=1, population=8, horizon=12, duty_limit=.25)
    with gzip.open(tmp_path / "trace.csv.gz", "rt") as trace:
        rows = list(csv.DictReader(trace))
    assert {int(row["episode"]) for row in rows} == set(range(14))
    assert all(abs(float(row["requested_duty"])) <= .25 for row in rows)
    assert result["training_episodes"] == 8
    assert len(result["held_out"]) == 6
    with (tmp_path / "best-replay.csv").open() as trace:
        assert len(list(csv.DictReader(trace))) == 12
