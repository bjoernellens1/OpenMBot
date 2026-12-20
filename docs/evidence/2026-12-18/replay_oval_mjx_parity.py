"""Measure short uncontrolled releases with the same oval model in MuJoCo and MJX."""

import argparse
import json
from pathlib import Path

import jax
import mujoco
from mujoco import mjx
import numpy as np

from sim.mujoco.ball_balance import Ball, Trial
from sim.mujoco.ball_controls import preload_placement, support_signature
from sim.mujoco.ball_learning import write_report
from sim.mujoco.mjx_ellipsoid import register_ellipsoid_contacts

STEPS = 200
DT = 0.001


@jax.jit
def release(model, starting_state):
    initial = mjx.forward(model, starting_state)
    final = jax.lax.fori_loop(
        0, STEPS, lambda _, state: mjx.step(model, state), initial
    )
    return initial, final


def loads_on_mjx(trial, state):
    contact = state._impl.contact
    pairs = np.asarray(contact.geom)
    addresses = np.asarray(contact.efc_address)
    active = (addresses >= 0) & (
        np.asarray(contact.dist) < np.asarray(contact.includemargin)
    )
    kinds = np.sort(pairs, axis=1)
    forces = np.asarray(state._impl.efc_force)
    return [
        float(
            forces[
                addresses[
                    active & np.all(kinds == sorted((trial.ball_geom, geom)), axis=1)
                ]
            ].sum()
        )
        for geom in trial.supports
    ]


def compare(case):
    ball = Ball(**case["ball"], axis_scale=case["axis_scale"])
    trial = Trial(ball, DT, ball_phase_deg=case["phase_deg"])
    trial.reset(roll_deg=0.44, pitch_deg=-0.33)
    placement = preload_placement(trial)
    model = mjx.put_model(trial.model, impl="jax")
    data = mjx.put_data(trial.model, trial.data, impl="jax")
    initial, final = release(model, data)
    b = trial.ball_qpos
    start = trial.data.qpos[b : b + 2].copy()
    mujoco.mj_step(trial.model, trial.data, STEPS)
    mujoco.mj_forward(trial.model, trial.data)
    native_xy = trial.data.qpos[b : b + 2] - start
    gpu_xy = np.asarray(final.qpos[b : b + 2] - initial.qpos[b : b + 2])
    return dict(
        case=case["case"],
        native_start_loads_n=placement["release_loads_n"],
        mjx_start_loads_n=loads_on_mjx(trial, initial),
        native_final_support=support_signature(trial, np.zeros(6)),
        native_displacement_xy_m=native_xy.tolist(),
        mjx_displacement_xy_m=gpu_xy.tolist(),
        displacement_error_m=float(np.linalg.norm(native_xy - gpu_xy)),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--holdout", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    register_ellipsoid_contacts()
    cases = json.loads(args.holdout.read_bytes())["cases"]
    rows = []
    for case in cases:
        row = compare(case)
        rows.append(row)
        print(json.dumps(row), flush=True)
    write_report(
        args.out,
        dict(
            devices=list(map(str, jax.devices())),
            mujoco=mujoco.__version__,
            physics_step_s=DT,
            sample_s=STEPS * DT,
            results=rows,
        ),
    )


if __name__ == "__main__":
    main()
