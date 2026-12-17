"""Optional solver checks for the free-sphere stock mBot2 bench."""

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("trimesh")
pytest.importorskip("scipy")

from sim.mujoco.ball_balance import Ball, SUPPORTS, Trial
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
