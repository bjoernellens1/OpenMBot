"""Drop an explicit pressurized flex shell against a static plane in MuJoCo."""

import argparse
from contextlib import nullcontext
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import trimesh

RADIUS_M = 0.225
MASS_KG = 1.05
DROP_M = 0.050
THICKNESS_M = 0.0018
YOUNG_PA = 8.0e6
POISSON = 0.45
AMBIENT_PA = 101325.0
GAMMA = 1.4
CONTACT_RADIUS_M = 0.001


def add_tyre_probe(root, world):
    from sim.mujoco.robot_model import stock_model

    robot, assets = stock_model(tire_segments=192)
    tyre = ET.fromstring(robot).find("asset/mesh[@name='crowned_tyre']")
    ET.SubElement(root, "asset").append(tyre)
    carrier = ET.SubElement(
        world, "body", name="probe_carrier", pos="0 0 .80", gravcomp="1"
    )
    ET.SubElement(
        carrier, "inertial", pos="0 0 0", mass=".22", diaginertia=".0001 .0001 .0001"
    )
    ET.SubElement(
        carrier, "joint", name="probe_slide", type="slide", axis="0 0 1", damping="1.8"
    )
    wheel = ET.SubElement(carrier, "body", name="probe_wheel", gravcomp="1")
    ET.SubElement(
        wheel, "joint", name="probe_spin", type="hinge", axis="0 1 0", damping=".01"
    )
    ET.SubElement(
        wheel,
        "geom",
        name="probe_tyre",
        type="mesh",
        mesh="crowned_tyre",
        mass=".031",
        contype="2",
        conaffinity="4",
        condim="3",
        friction=".70 .001 .00005",
    )
    return {tyre.get("file"): assets[tyre.get("file")]}


def shell(
    dt,
    subdivision,
    gauge_pressure_pa,
    ipc,
    wheel_load=False,
    *,
    robot=False,
    visuals=False,
    radius=RADIUS_M,
    reference_gauge_pa=None,
):
    # Reuse the same relaxed mesh across pressure arms. The thin-membrane
    # estimate initializes prestretch before the numerical settling phase.
    nominal_gauge = (
        gauge_pressure_pa if reference_gauge_pa is None else reference_gauge_pa
    )
    strain_per_pa_m = (1.0 - POISSON) / (2.0 * THICKNESS_M * YOUNG_PA)
    relaxed_radius = radius / (1.0 + nominal_gauge * radius * strain_per_pa_m)
    prestretch = 1.0 - gauge_pressure_pa * relaxed_radius * strain_per_pa_m
    if not np.isfinite(prestretch) or prestretch <= 0.0:
        raise ValueError(
            "The thin-membrane initialization needs positive prestretch factor."
        )
    inflated_radius = relaxed_radius / prestretch
    mesh = trimesh.creation.icosphere(subdivisions=subdivision, radius=inflated_radius)
    inflated = np.asarray(mesh.vertices)
    relaxed = inflated * (relaxed_radius / inflated_radius)
    faces = np.asarray(mesh.faces)
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0.0

    if robot:
        from sim.mujoco.robot_model import stock_model

        if wheel_load:
            raise ValueError("Choose the stock robot or the isolated tyre fixture.")
        xml, assets = stock_model(dt=dt, visuals=visuals, tire_segments=192)
        root = ET.fromstring(xml)
        world = root.find("worldbody")
        option = root.find("option")
        # Ground and robot collide with the shell through separate masks.
        option.attrib.update(
            gravity="0 0 0",
            integrator="discrete",
            solver="CG",
            jacobian="sparse",
            iterations="60",
            tolerance="1e-10",
        )
    else:
        root = ET.Element("mujoco", model="Pressurized shell drop")
        ET.SubElement(
            root,
            "option",
            timestep=str(dt),
            gravity="0 0 0",
            integrator="discrete",
            solver="CG",
            jacobian="sparse",
            iterations="60",
            tolerance="1e-10",
        )
        world = ET.SubElement(root, "worldbody")
        ET.SubElement(
            world,
            "geom",
            name="floor",
            type="plane",
            size="2 2 .3",
            friction=".70 .001 .00005",
            solref=".01 1",
        )
        assets = add_tyre_probe(root, world) if wheel_load else {}
    flex = ET.SubElement(
        world,
        "flexcomp",
        name="ball",
        type="direct",
        dim="2",
        mass=str(MASS_KG),
        pos="0 0 .45",
        radius=str(CONTACT_RADIUS_M),
        rgba=".78 .30 .10 1",
        point=" ".join(map(str, relaxed.ravel())),
        element=" ".join(map(str, faces.ravel())),
    )
    ET.SubElement(
        flex,
        "elasticity",
        young=str(YOUNG_PA),
        poisson=str(POISSON),
        thickness=str(THICKNESS_M),
        damping=".003",
        elastic2d="both",
    )
    ET.SubElement(
        flex,
        "contact",
        condim="3",
        friction=".70",
        solref=".01 1",
        selfcollide="none",
        ipc=str(ipc).lower(),
        contype="4",
        conaffinity="3",
    )
    model = mujoco.MjModel.from_xml_string(
        ET.tostring(root, encoding="unicode"), assets
    )
    data = mujoco.MjData(model)
    bodies = model.flex_vertbodyid.copy()
    addresses = model.jnt_qposadr[model.body_jntadr[bodies]]
    if np.any(model.body_jntnum[bodies] != 3):
        raise RuntimeError(
            "The pressure load requires one translational body per free node."
        )
    dofs = addresses[:, None] + np.arange(3)
    data.qpos[dofs] += inflated - relaxed
    mujoco.mj_forward(model, data)
    return model, data, bodies, dofs, faces, float(mesh.volume)


def volumes_and_areas(points, faces):
    triangles = points[faces] - points.mean(axis=0)
    area_vectors = 0.5 * np.cross(
        triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
    )
    volume = float(np.einsum("ij,ij->", triangles[:, 0], area_vectors) / 3.0)
    return volume, area_vectors


def apply_pressure(data, bodies, faces, inflated_volume, gauge_pressure_pa):
    volume, areas = volumes_and_areas(data.flexvert_xpos, faces)
    if not np.isfinite(volume) or volume <= 0.0:
        raise FloatingPointError(
            "The pressurized mesh lost its positive enclosed volume."
        )
    gauge = (AMBIENT_PA + gauge_pressure_pa) * (
        inflated_volume / volume
    ) ** GAMMA - AMBIENT_PA
    pressure_forces = np.zeros((len(bodies), 3))
    np.add.at(pressure_forces, faces.ravel(), np.repeat(gauge * areas / 3.0, 3, axis=0))
    data.xfrc_applied[bodies, :3] = pressure_forces
    return volume, gauge


def pressurized_step(model, data, bodies, faces, inflated_volume, gauge_pressure_pa):
    apply_pressure(data, bodies, faces, inflated_volume, gauge_pressure_pa)
    mujoco.mj_step(model, data)
    mujoco.mj_fwdPosition(model, data)


def drop(dt, subdivision, gauge_pressure_pa, ipc, trace=None):
    args = shell(dt, subdivision, gauge_pressure_pa, ipc)
    model, data, bodies, vertex_qpos, faces, inflated_volume = args
    pressure_args = (model, data, bodies, faces, inflated_volume, gauge_pressure_pa)
    for _ in range(round(1.0 / dt)):
        pressurized_step(*pressure_args)
    initial_points = data.flexvert_xpos.copy()
    center_z = float(initial_points[:, 2].mean())
    height = np.ptp(initial_points[:, 2])
    relative_contact_z = center_z - initial_points[:, 2].min() + CONTACT_RADIUS_M
    settled_volume = volumes_and_areas(initial_points, faces)[0]
    data.qpos[vertex_qpos[:, 2]] += relative_contact_z + DROP_M - center_z
    data.qvel.fill(0.0)
    data.time = 0.0
    model.opt.gravity[2] = -9.81
    mujoco.mj_forward(model, data)

    previous = float(data.flexvert_xpos[:, 2].mean())
    impact = rebound = None
    peak_flattening, minimum_clearance = 0.0, DROP_M
    for tick in range(round(0.8 / dt)):
        if trace is not None and tick % max(1, round(0.002 / dt)) == 0:
            trace.write(
                json.dumps(
                    dict(
                        time_s=data.time,
                        qpos=data.qpos.tolist(),
                        shell_height_m=float(np.ptp(data.flexvert_xpos[:, 2])),
                    )
                )
                + "\n"
            )
        pressurized_step(*pressure_args)
        z = data.flexvert_xpos[:, 2]
        current = float(z.mean())
        peak_flattening = max(peak_flattening, height - np.ptp(z))
        minimum_clearance = min(minimum_clearance, float(z.min() - CONTACT_RADIUS_M))
        if impact is None and data.time > 0.09 and current > previous:
            impact = data.time
        elif impact is not None and current < previous:
            rebound = max(0.0, previous - relative_contact_z)
            break
        previous = current

    return dict(
        mujoco=mujoco.__version__,
        timestep_s=dt,
        ipc_floor=ipc,
        nodes=len(bodies),
        test_drop_m=DROP_M,
        mass_kg=MASS_KG,
        gauge_pressure_nominal_pa=gauge_pressure_pa,
        young_modulus_pa=YOUNG_PA,
        shell_thickness_m=THICKNESS_M,
        initial_shell_height_m=float(height),
        settled_volume_m3=settled_volume,
        max_height_reduction_m=float(peak_flattening),
        minimum_floor_clearance_m=minimum_clearance,
        first_rebound_height_m=rebound,
        first_upward_motion_s=impact,
        numerical_warnings=int(sum(w.number for w in data.warning)),
    )


def load_tyre(dt, subdivision, gauge_pressure_pa, ipc, trace=None):
    from openmbot.model import mbot2_spec as spec

    model, data, bodies, vertex_qpos, faces, volume = shell(
        dt, subdivision, gauge_pressure_pa, ipc, wheel_load=True
    )
    pressure_args = (model, data, bodies, faces, volume, gauge_pressure_pa)
    for _ in range(round(1.0 / dt)):
        pressurized_step(*pressure_args)
    data.qpos[vertex_qpos[:, 2]] += (
        CONTACT_RADIUS_M + 0.002 - data.flexvert_xpos[:, 2].min()
    )
    model.opt.gravity[2] = -9.81
    data.qvel.fill(0.0)
    mujoco.mj_forward(model, data)
    for _ in range(round(0.8 / dt)):
        pressurized_step(*pressure_args)
    z = data.flexvert_xpos[:, 2]
    original_height = float(np.ptp(z))
    probe_qpos = int(model.joint("probe_slide").qposadr[0])
    probe_rate = int(model.joint("probe_slide").dofadr[0])
    spin_rate = int(model.joint("probe_spin").dofadr[0])
    wheel = model.body("probe_wheel").id
    data.qpos[probe_qpos] += (
        z.max() + spec.WHEEL_RADIUS_M + CONTACT_RADIUS_M + 0.0005 - data.xpos[wheel, 2]
    )
    mujoco.mj_forward(model, data)
    board_load_n = 2.45
    loaded_heights, reactions, velocities = [], [], []
    for tick in range(round(1.25 / dt)):
        elapsed = tick * dt
        data.qfrc_applied[probe_rate] = -board_load_n * min(elapsed / 0.25, 1.0)
        if 0.85 < elapsed < 1.10:
            data.qfrc_applied[spin_rate] = 0.012
        else:
            data.qfrc_applied[spin_rate] = 0.0
        pressurized_step(*pressure_args)
        if trace is not None and tick % max(1, round(0.010 / dt)) == 0:
            trace.write(
                json.dumps(
                    dict(
                        time_s=elapsed,
                        qpos=data.qpos.tolist(),
                        shell_height_m=float(np.ptp(data.flexvert_xpos[:, 2])),
                        applied_load_n=-float(data.qfrc_applied[probe_rate]),
                        reaction_n=float(data.qfrc_constraint[probe_rate]),
                    )
                )
                + "\n"
            )
        if 0.65 < elapsed < 0.80:
            loaded_heights.append(float(np.ptp(data.flexvert_xpos[:, 2])))
            reactions.append(float(data.qfrc_constraint[probe_rate]))
        if 0.85 < elapsed < 1.10:
            velocities.append(float(data.qvel[spin_rate]))
    return dict(
        mujoco=mujoco.__version__,
        timestep_s=dt,
        ipc_floor=ipc,
        nodes=len(bodies),
        wheel_load_requested_n=board_load_n,
        mean_reaction_n=float(np.mean(reactions)),
        loaded_shell_height_reduction_m=original_height
        - float(np.mean(loaded_heights)),
        peak_abs_wheel_rate_rad_s=max(map(abs, velocities)),
        numerical_warnings=int(sum(w.number for w in data.warning)),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--dt", type=float, default=0.0005)
    parser.add_argument("--subdivision", type=int, default=2, choices=(1, 2))
    parser.add_argument("--pressure-pa", type=float, default=4000.0)
    parser.add_argument("--ipc", action="store_true")
    parser.add_argument(
        "--wheel-load",
        action="store_true",
        help="load the shell through a moving stock tyre",
    )
    parser.add_argument(
        "--trace", type=Path, help="write the deforming shell poses for rendering"
    )
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    if args.trace is not None:
        args.trace.parent.mkdir(parents=True, exist_ok=True)
    with args.trace.open("w") if args.trace else nullcontext() as trace:
        measure = load_tyre if args.wheel_load else drop
        result = measure(args.dt, args.subdivision, args.pressure_pa, args.ipc, trace)
    args.out.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result), flush=True)
