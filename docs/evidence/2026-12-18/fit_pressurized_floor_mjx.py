"""Fit a batched MJX sphere's rolling response to the explicit shell fixture."""

import argparse
import json
from pathlib import Path
from time import perf_counter

import jax
import jax.numpy as jnp
import mujoco
from mujoco import mjx
import numpy as np

from drop_pressurized_ball_shell import MASS_KG
from probe_pressurized_floor_mobility import DT, PUSH_DURATION, PUSH_ONSET, SECONDS
from release_pressurized_ball import RADIUS_M


def sphere_model():
    mass, radius = MASS_KG, RADIUS_M
    inertia = 2.0 * mass * radius**2 / 3.0
    return mujoco.MjModel.from_xml_string(f"""
<mujoco model="rolling shell surrogate">
  <option timestep="{DT}" solver="CG" iterations="16"/>
  <worldbody>
    <geom name="floor" type="plane" size="3 3 .1"/>
    <body name="ball" pos="0 0 {radius}">
      <freejoint/>
      <inertial pos="0 0 0" mass="{mass}" diaginertia="{inertia} {inertia} {inertia}"/>
      <geom name="sphere" type="sphere" size="{radius}"/>
    </body>
  </worldbody>
  <contact>
    <pair geom1="sphere" geom2="floor" condim="6" friction=".7 .7 .001 .00005 .00005" solref=".01 1"/>
  </contact>
</mujoco>""")


def rollouts(model, initial):
    times = DT * jnp.arange(round(SECONDS / DT))
    phase = jnp.clip((times - PUSH_ONSET) / PUSH_DURATION, 0.0, 1.0)
    envelope = jnp.sin(jnp.pi * phase) ** 2

    def episode(parameters, force):
        friction, damping = parameters
        tuned = model.replace(
            pair_friction=model.pair_friction.at[0, 3:5].set(friction),
            dof_damping=model.dof_damping.at[3:].set(damping),
        )

        def advance(data, amplitude):
            external = data.xfrc_applied.at[1, 0].set(force * amplitude)
            data = mjx.step(tuned, data.replace(xfrc_applied=external))
            return data, data.qvel[4]

        final, pitch_rates = jax.lax.scan(advance, initial, envelope)
        return jnp.array((final.qpos[0] - initial.qpos[0], DT * pitch_rates.sum()))

    return jax.jit(jax.vmap(jax.vmap(episode, in_axes=(None, 0)), in_axes=(0, None)))


def native_run(model, parameters, forces):
    model.pair_friction[0, 3:5] = parameters[0]
    model.dof_damping[3:] = parameters[1]
    results = []
    for force in forces:
        data = mujoco.MjData(model)
        spin = 0.0
        for i in range(round(SECONDS / DT)):
            phase = np.clip((i * DT - PUSH_ONSET) / PUSH_DURATION, 0.0, 1.0)
            data.xfrc_applied[1, 0] = force * np.sin(np.pi * phase) ** 2
            mujoco.mj_step(model, data)
            spin += DT * data.qvel[4]
        results.append([float(data.qpos[0]), float(spin)])
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    if jax.default_backend() not in {"rocm", "gpu", "cuda"}:
        parser.error("Require a GPU backend.")
    args.out.mkdir(parents=True, exist_ok=False)
    fixture = json.loads(args.fixture.read_bytes())
    fixture = fixture.get("unloaded_floor_mobility", fixture)
    rows = next(
        row["trials"]
        for row in fixture["results"]
        if row["vertices"] == 642 and row["floor_contact"] == "ipc"
    )
    driven = [r for r in rows if r["force_peak_n"] > 0.0]
    force = np.array([r["force_peak_n"] for r in driven])
    target = np.array([[r["forward_m"], r["rotation_rad"]] for r in driven])
    train, holdout = (0, 2), 1
    baseline = (0.00005, 0.0)
    candidates = np.array(
        [
            baseline,
            *[
                (r, b)
                for r in np.geomspace(0.00005, 0.018, 27)
                for b in np.linspace(0.0, 0.24, 9)
            ],
        ],
        dtype=np.float32,
    )
    print(
        jax.default_backend(),
        len(candidates) * len(force),
        "batched rollouts",
        flush=True,
    )
    raw = sphere_model()
    model = mjx.put_model(raw)
    simulate = rollouts(model, mjx.make_data(model))
    start = perf_counter()
    evaluations = np.asarray(
        simulate(jnp.asarray(candidates), jnp.asarray(force, dtype=jnp.float32))
    )
    elapsed = perf_counter() - start
    metrics = (evaluations - target) * np.array([1.0, RADIUS_M])
    error = np.mean(metrics[:, train, :] ** 2, axis=(1, 2))
    best = int(np.argmin(error))
    selected = candidates[best]
    report = dict(
        backend=jax.default_backend(),
        devices=list(map(str, jax.devices())),
        mujoco=mujoco.__version__,
        timestep_s=DT,
        reference_radius_m=RADIUS_M,
        reference_inertia_kg_m2=2.0 * MASS_KG * RADIUS_M**2 / 3.0,
        worlds=len(candidates) * len(force),
        first_batch_s=elapsed,
        train_forces_n=force[list(train)].tolist(),
        holdout_force_n=float(force[holdout]),
        response_columns=["forward_m", "rotation_rad"],
        target=target.tolist(),
        baseline=list(baseline),
        fitted_parameters=selected.tolist(),
        parameter_columns=["rolling_friction_m", "rotational_damping_nm_s_per_rad"],
        mjx_baseline=evaluations[0].tolist(),
        mjx_fitted=evaluations[best].tolist(),
        native_baseline=native_run(raw, baseline, force),
        native_fitted=native_run(raw, selected, force),
        train_rmse_m=[float(np.sqrt(error[0])), float(np.sqrt(error[best]))],
        holdout_abs_forward_error_m=[
            float(abs(metrics[i, holdout, 0])) for i in (0, best)
        ],
    )
    (args.out / "fit.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report), flush=True)


if __name__ == "__main__":
    main()
