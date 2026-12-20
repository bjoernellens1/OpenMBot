"""Measure center-force rolling response of the unloaded pressurized shell."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path

import mujoco
import numpy as np

from drop_pressurized_ball_shell import CONTACT_RADIUS_M, apply_pressure, shell
from release_pressurized_ball import PRESSURE_PA, RADIUS_M, STATE

DT = 0.0005
PUSH_ONSET = 0.25
PUSH_DURATION = 0.60
SECONDS = 1.50


def rolling_state(data, dofs, mass):
    points = data.flexvert_xpos
    velocities = data.qvel[dofs]
    center = np.average(points, weights=mass, axis=0)
    translation = np.average(velocities, weights=mass, axis=0)
    offset = points - center
    inertia = np.sum(mass * np.sum(offset**2, axis=1)) * np.eye(3)
    inertia -= np.einsum("ni,n,nj->ij", offset, mass, offset)
    momentum = np.sum(
        mass[:, None] * np.cross(offset, velocities - translation), axis=0
    )
    return center, translation, np.linalg.solve(inertia, momentum)


def probe(job):
    subdivisions, ipc = job
    model, data, bodies, positions, faces, volume = shell(
        DT,
        subdivisions,
        PRESSURE_PA,
        ipc,
        radius=RADIUS_M,
        reference_gauge_pa=PRESSURE_PA,
    )
    mass = model.body_mass[bodies]
    fractions = mass / mass.sum()
    dofs = model.jnt_dofadr[model.body_jntadr[bodies], None] + np.arange(3)

    def step(force=0.0):
        apply_pressure(data, bodies, faces, volume, PRESSURE_PA)
        data.xfrc_applied[bodies, 0] += force * fractions
        mujoco.mj_step(model, data)
        mujoco.mj_fwdPosition(model, data)

    for _ in range(round(1.0 / DT)):
        step()
    data.qpos[positions[:, 2]] += (
        CONTACT_RADIUS_M + 0.002 - data.flexvert_xpos[:, 2].min()
    )
    data.qvel.fill(0.0)
    model.opt.gravity[2] = -9.81
    mujoco.mj_forward(model, data)
    for _ in range(round(0.8 / DT)):
        step()
    state = np.empty(mujoco.mj_stateSize(model, STATE))
    mujoco.mj_getState(model, data, state, STATE)
    results = []
    for force_n in (0.0, 0.20, 0.80, 1.80):
        mujoco.mj_setState(model, data, state, STATE)
        mujoco.mj_forward(model, data)
        start = np.average(data.flexvert_xpos, weights=mass, axis=0)
        samples = []
        work = 0.0
        for i in range(round(SECONDS / DT)):
            time_s = i * DT
            phase = np.clip((time_s - PUSH_ONSET) / PUSH_DURATION, 0.0, 1.0)
            force = force_n * np.sin(np.pi * phase) ** 2
            step(force)
            work += float(force * np.average(data.qvel[dofs[:, 0]], weights=mass) * DT)
            if i % round(0.005 / DT) == 0 or i == round(SECONDS / DT) - 1:
                center, speed, spin = rolling_state(data, dofs, mass)
                samples.append(
                    (time_s + DT, center[0] - start[0], speed[0], spin[1], center[2])
                )
        values = np.asarray(samples)
        angle = float(np.trapezoid(values[:, 3], x=values[:, 0]))
        travel = float(values[-1, 1])
        results.append(
            dict(
                force_peak_n=force_n,
                force_impulse_ns=force_n * PUSH_DURATION / 2,
                forward_m=travel,
                peak_forward_speed_mps=float(values[:, 2].max()),
                rotation_rad=angle,
                translation_minus_rotation_m=travel - RADIUS_M * angle,
                height_change_m=float(np.ptp(values[:, 4])),
                applied_work_j=work,
                warnings=int(sum(w.number for w in data.warning)),
                samples=samples,
            )
        )
        print(subdivisions, ipc, force_n, round(travel, 5), round(angle, 5), flush=True)
    return {
        "vertices": len(bodies),
        "floor_contact": "ipc" if ipc else "constraint",
        "trials": results,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    with ProcessPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(probe, product((2, 3), (False, True))))
    report = dict(
        mujoco=mujoco.__version__,
        timestep_s=DT,
        pressure_pa=PRESSURE_PA,
        radius_m=RADIUS_M,
        onset_s=PUSH_ONSET,
        duration_s=PUSH_DURATION,
        sample_columns=["time_s", "forward_m", "forward_mps", "spin_rad_s", "height_m"],
        results=results,
    )
    (args.out / "floor-mobility.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
