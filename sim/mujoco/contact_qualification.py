"""Measure chassis clearance and replay saved controls with matched shield timing."""

import argparse
import gzip
import hashlib
from itertools import product
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from openmbot.model import mbot2_spec as spec
from scripts import gen_robot_model as meshgen
from sim.mujoco.balance_search import BalancePolicy
from sim.mujoco.drive import MotorPlant, ShieldDrive
from sim.mujoco.robot_model import stock_model

RADII_M = (.03032, .0319, .03225)
TIMESTEPS_S = (.001, .0005, .00025)
SHIELD_DT_S = .001
ACTION_DT_S = .020
IMPACT_WINDOW_S = .012
PITCH_RATE_RAD_S = math.radians(5)
# MBOT2.STEP registered chassis edge, refined using 0.005 mm meshing tolerance.
CAD_POINT_M = (-.042, .02587565, -.01275000481)


def vertical(pitch):
    return np.array([math.sin(pitch), 0., math.cos(pitch)])


def cad_angle(radius):
    x, _, z = CAD_POINT_M
    return math.atan2(-x, -z) - math.acos(radius / math.hypot(x, z))


def chassis_vertices(xml, assets, *, original=False):
    """Use the uncompiled procedural vertices independently of the contact engine."""
    root = ET.fromstring(xml)
    meshes = {mesh.get("name"): mesh.get("file") for mesh in root.findall("asset/mesh")}
    chassis = root.find("worldbody/body[@name='chassis']")
    vertices = {}
    for geom in chassis.findall("geom"):
        name = geom.get("name")
        if geom.get("type") == "mesh":
            obj = assets[meshes[geom.get("mesh")]].decode().splitlines()
            vertices[name] = np.asarray([line.split()[1:] for line in obj if line.startswith("v ")], float)
        elif geom.get("type") == "box":
            center = np.fromstring(geom.get("pos"), sep=" ")
            half_size = np.fromstring(geom.get("size"), sep=" ")
            vertices[name] = center + half_size * np.array(list(product((-1, 1), repeat=3)))
    if original:
        original_names = ("deck", "front_web", "side_plate_right", "side_plate_left",
                          "rear_bracket_right", "rear_bracket_left")
        pieces = [meshgen.build_part(kind, data).convex_hull.vertices
                  for material, kind, data in spec.body_parts() if material == "alu_blue"]
        vertices = {name: pts for name, pts in vertices.items() if not name.startswith("rear_flange")}
        vertices.update(zip(original_names, pieces, strict=True))
    return vertices


def clearance(vertices, radius):
    names = [name for name, points in vertices.items() for _ in points]
    points = np.concatenate(list(vertices.values()))
    first = next(deg for deg in np.arange(0., 90.01, .1)
                 if (points @ vertical(math.radians(deg))).min() + radius <= 0)
    lo, hi = math.radians(first-.1), math.radians(first)
    for _ in range(32):
        midpoint = (lo + hi) / 2
        if (points @ vertical(midpoint)).min() + radius > 0:
            lo = midpoint
        else:
            hi = midpoint
    heights = points @ vertical(hi)
    index = np.argmin(heights)
    parts = sorted({names[j] for j in np.flatnonzero(heights <= heights[index] + 1e-8)})
    return {"pitch_deg": math.degrees(hi), "parts": parts, "point_axle_m": points[index].tolist(),
            "axle_support_height_m": radius}


def floor_contacts(data, floor):
    for contact in data.contact:
        if contact.efc_address < 0:
            continue
        if contact.geom1 == floor:
            yield contact.geom2, contact
        elif contact.geom2 == floor:
            yield contact.geom1, contact


def contact_location(model, data, contacts):
    """Identify the first active parts and report the deepest contact point."""
    _, selected = min(contacts, key=lambda match: match[1].dist)
    position = selected.pos.copy()
    rotation = data.xmat[model.body("chassis").id].reshape(3, 3)
    point = rotation.T @ (position - data.qpos[:3])
    return {"time_s": data.time, "parts": sorted({model.geom(geom).name for geom, _ in contacts}),
            "point_world_m": position.tolist(), "point_axle_m": point.tolist(),
            "axle_support_height_m": float(data.qpos[2]),
            "contact_gap_m": float(selected.dist)}


def slow_replay(model, radius, approx):
    """Prescribe 5°/s tilt on a tire-height fixture and sample MuJoCo collisions at 1 kHz."""
    data = mujoco.MjData(model)
    floor = model.geom("floor").id
    wheel_joints = [model.joint(f"{side}_hinge").qposadr[0] for side in ("left", "right")]
    supports = {model.geom(name).id for name in ("left_tread", "right_tread", "caster_contact")}
    data.qpos[2] = radius
    # Counterrotate the tires, so their fixed polygon phase retains a bottom vertex.
    data.qvel[4] = -PITCH_RATE_RAD_S
    data.qvel[[model.joint(f"{side}_hinge").dofadr[0] for side in ("left", "right")]] = PITCH_RATE_RAD_S
    start = math.radians(approx - 2)
    for step in range(round(4/math.degrees(PITCH_RATE_RAD_S)/model.opt.timestep)):
        data.time = step * model.opt.timestep
        pitch = start + PITCH_RATE_RAD_S * data.time
        data.qpos[3:7] = (math.cos(pitch/2), 0., -math.sin(pitch/2), 0.)
        data.qpos[wheel_joints] = pitch
        mujoco.mj_forward(model, data)
        contacts = [(geom, c) for geom, c in floor_contacts(data, floor) if geom not in supports]
        if contacts:
            return {**contact_location(model, data, contacts), "pitch_deg": math.degrees(pitch)}
    raise RuntimeError("Slow pitch fixture did not produce a chassis contact near the sweep prediction")


def qualify_geometry():
    rows = []
    for radius in RADII_M:
        xml, assets = stock_model(tire_radius=radius)
        procedure = clearance(chassis_vertices(xml, assets), radius)
        model = mujoco.MjModel.from_xml_string(xml, assets)
        replay = slow_replay(model, radius, procedure["pitch_deg"])
        reference = math.degrees(cad_angle(radius))
        rows.append({"radius_m": radius, "cad_deg": reference, "cad_point_axle_m": CAD_POINT_M,
                     "old_procedural": clearance(chassis_vertices(xml, assets, original=True), radius),
                     "procedural": procedure, "slow_replay": replay,
                     "cad_difference_deg": procedure["pitch_deg"] - reference,
                     "replay_difference_deg": replay["pitch_deg"] - procedure["pitch_deg"]})
    return rows


def mechanical_energy(model, data):
    mujoco.mj_energyPos(model, data)
    mujoco.mj_energyVel(model, data)
    return float(data.energy.sum())


def angular_momentum(model, data, point):
    """Sum rotational and orbital angular momentum of all links about a world point."""
    h = np.zeros(3)
    jacp, jacr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    for body in range(1, model.nbody):
        mujoco.mj_jacBodyCom(model, data, jacp, jacr, body)
        axes = data.ximat[body].reshape(3, 3)
        omega = jacr @ data.qvel
        linear = model.body_mass[body] * (jacp @ data.qvel)
        h += axes @ (model.body_inertia[body] * (axes.T @ omega))
        h += np.cross(data.xipos[body] - point, linear)
    return h.tolist()


def phase_controls(report, drive, model, data, steps):
    """Replay the original feedback or flip policy on the current state at 50 Hz."""
    if "duty_knots" in report:
        knots = np.asarray(report["duty_knots"])
        for step in range(steps):
            yield knots[min(step * len(knots) // steps, len(knots) - 1)]
        return

    policy = BalancePolicy(**{key: report["best_policy"][key] for key in BalancePolicy.__dataclass_fields__})
    catch = math.radians(policy.catch_deg)
    target = math.radians(policy.target_deg)
    body = model.body("chassis").id
    velocity = np.zeros(6)
    caught = False
    for step in range(steps):
        up = data.xmat[body, 6:9]
        pitch = math.atan2(up[0], up[2])
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, body, velocity, 1)
        if step * ACTION_DT_S < policy.reverse_s:
            duty = -policy.reverse_duty
        elif not caught and pitch < catch:
            duty = policy.launch_duty
        else:
            caught = True
            duty = (policy.feedforward + policy.pitch_gain*(target-pitch)
                    + policy.rate_gain*velocity[1] + policy.speed_gain*velocity[3])
        limit = drive.duty_limit if drive.mode == "raw" else 1.0
        yield np.full(2, np.clip(duty, -limit, limit))


def free_replay(report, dt, mass_profile, trace):
    steps_per_tick = round(SHIELD_DT_S / dt)
    ticks_per_write = round(ACTION_DT_S / SHIELD_DT_S)
    model = mujoco.MjModel.from_xml_string(*stock_model(dt, mass_profile=mass_profile))
    data = mujoco.MjData(model)
    floor = model.geom("floor").id
    body = model.body("chassis").id
    tires = {model.geom(f"{side}_tread").id for side in ("left", "right")}
    supports = tires | {model.geom("caster_contact").id}
    for geom in tires:
        model.geom_friction[geom, 0] = report.get("tread_friction", .86)
    angles = [model.joint(f"{side}_hinge").qposadr[0] for side in ("left", "right")]
    rates = [model.joint(f"{side}_hinge").dofadr[0] for side in ("left", "right")]
    drive = ShieldDrive(MotorPlant(**report["plant"]), report.get("mode", "raw"))
    mujoco.mj_step(model, data, round(.200/dt))
    mujoco.mj_fwdPosition(model, data)
    drive.reset(data.qpos[angles])
    data.time = 0.
    peak_pitch, peak_tilt = -90., 0.
    strike, point = None, None
    longest, consecutive, strike_count = 0, 0, 0
    impact_work, impact_steps, was_striking = 0., 0, False
    for command in phase_controls(report, drive, model, data, report["horizon"]):
        drive.command(command, data.qpos[angles])
        for _ in range(ticks_per_write):
            data.ctrl[:] = drive.advance(data.qvel[rates])
            for _ in range(steps_per_tick):
                contacts = list(floor_contacts(data, floor))
                floor_ids = {geom for geom, _ in contacts}
                striking = bool(floor_ids - supports)
                strike_count += striking and not was_striking
                was_striking = striking
                pitch = math.degrees(math.atan2(data.xmat[body, 6], data.xmat[body, 8]))
                tilt = math.degrees(math.acos(np.clip(data.xmat[body, 8], -1, 1)))
                peak_pitch, peak_tilt = max(peak_pitch, pitch), max(peak_tilt, tilt)
                consecutive = consecutive + 1 if floor_ids == tires else 0
                longest = max(longest, consecutive)

                if striking and strike is None:
                    strike = contact_location(model, data, [(g, c) for g, c in contacts if g not in supports])
                    point = np.array(strike["point_world_m"])
                    strike["pitch_deg"] = pitch
                    strike["angular_momentum_before_kg_m2_s"] = angular_momentum(model, data, point)
                    strike["mechanical_energy_before_j"] = mechanical_energy(model, data)

                tracing_impact = point is not None and impact_steps < round(IMPACT_WINDOW_S/dt)
                if tracing_impact:
                    velocity_before = data.qvel.copy()
                trace.write(json.dumps({
                    "time_s": data.time, "pitch_deg": pitch, "tilt_deg": tilt,
                    "contacts": {model.geom(g).name: float(c.dist) for g, c in contacts},
                    "qpos": data.qpos.tolist(), "qvel": data.qvel.tolist(),
                    "request": command.tolist(), "applied_duty": drive.duty.tolist(),
                    "torque_nm": data.ctrl.tolist(),
                }, separators=(",", ":")) + "\n")

                mujoco.mj_step(model, data)
                if tracing_impact:
                    mean_velocity = .5 * (velocity_before + data.qvel)
                    impact_work += float((data.qfrc_actuator + data.qfrc_passive) @ mean_velocity) * dt
                    impact_steps += 1
                mujoco.mj_fwdPosition(model, data)
                if tracing_impact and impact_steps == round(IMPACT_WINDOW_S/dt):
                    after = mechanical_energy(model, data)
                    strike.update(angular_momentum_after_kg_m2_s=angular_momentum(model, data, point),
                                  mechanical_energy_after_j=after, noncontact_work_j=impact_work,
                                  impact_window_s=impact_steps*dt,
                                  apparent_contact_energy_loss_j=strike["mechanical_energy_before_j"]+impact_work-after)

    return {"timestep_s": dt, "shield_tick_s": SHIELD_DT_S, "motor_write_s": ACTION_DT_S,
            "shield_ticks": drive.tick_ms, "motor_writes": report["horizon"],
            "mass_profile": mass_profile, "first_strike": strike, "peak_pitch_deg": peak_pitch,
            "peak_tilt_deg": peak_tilt, "strikes": strike_count, "longest_two_tire_s": longest*dt}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--wheelie", type=Path, help="existing balance_search summary.json")
    parser.add_argument("--flip", type=Path, help="existing search policy.json")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    geometry = qualify_geometry()
    geometry_pass = abs(geometry[-1]["cad_difference_deg"]) <= 2 and all(
        abs(row["replay_difference_deg"]) <= .5 for row in geometry)
    summary = {"mujoco_version": mujoco.__version__, "geometry_pass": geometry_pass,
               "geometry": geometry, "policies": {}, "replays": []}
    for control in ("wheelie", "flip"):
        path = getattr(args, control)
        if path is None:
            continue
        source = path.read_bytes()
        report = json.loads(source)
        settings = {name: report[name] for name in ("plant", "horizon", "mode", "tread_friction")
                    if name in report}
        if control == "wheelie":
            settings["best_policy"] = {name: report["best_policy"][name]
                                       for name in BalancePolicy.__dataclass_fields__}
        else:
            settings["duty_knots"] = report["duty_knots"]
        summary["policies"][control] = {"source_sha256": hashlib.sha256(source).hexdigest(),
                                        "replay_settings": settings}
        for profile in ("legacy", "stock"):
            for dt in TIMESTEPS_S:
                log = f"{control}-{profile}-{dt*1000:g}ms.jsonl.gz"
                with gzip.open(args.out / log, "wt", encoding="utf-8") as trace:
                    result = free_replay(settings, dt, profile, trace)
                summary["replays"].append({"control": control, "trace": log, **result})
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps({"geometry_pass": geometry_pass,
                      "angles_deg": [row["procedural"]["pitch_deg"] for row in geometry],
                      "replays": len(summary["replays"])}))
    if not geometry_pass:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
