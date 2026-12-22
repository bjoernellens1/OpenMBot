"""Screen an unmodified stock mBot2 on a free sphere in MuJoCo."""

import argparse
from dataclasses import asdict, dataclass, replace
import gzip
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.optimize import least_squares, nnls
from scipy.spatial.transform import Rotation

from openmbot.model import mbot2_spec as spec
from openmbot.model.ball_caster_physics import (
    HOUSING_COLLISION_BOXES,
    BallCasterPhysicsParams,
    ball_caster_assembled,
    normalize_caster_profile,
)
from openmbot.model.mass_properties import ASSEMBLED
from sim.mujoco.drive import MotorPlant, ShieldDrive
from sim.mujoco.ball_ribs import TEXTURE_NAME, paint_bands
from sim.mujoco.robot_model import node, stock_model


SUPPORTS = ("left_tread", "right_tread", "caster_contact")
DIAMETERS_MM = (120, 140, 160, 180, 200, 250, 300, 350, 400)
SHIELD_DT = .001
WRITE_DT = .020
CONTACT_GAP = -.00001


def _validate_solref(pair, name):
    if pair is None:
        return
    if len(pair) != 2 or not all(math.isfinite(v) and v != 0. for v in pair):
        raise ValueError(f"{name} must be a 2-tuple of finite nonzero numbers")
    if (pair[0] > 0.) != (pair[1] > 0.):
        raise ValueError(f"{name} values must be both positive (time, damp) or both negative (-k, -b)")


@dataclass(frozen=True)
class Ball:
    diameter_mm: int = 200
    mass_kg: float = .350
    inertia_factor: float = .4
    tire_friction: float = .70
    caster_friction: float = .40
    ground_friction: float = .70
    contact_time_s: float = .006
    contact_damping_ratio: float = 1.
    tire_segments: int = 48
    floor_solref: tuple[float, float] | None = None
    tire_solref: tuple[float, float] | None = None
    caster_solref: tuple[float, float] | None = None
    axis_scale: tuple[float, float, float] | None = None

    def __post_init__(self):
        parameters = (self.contact_time_s, self.contact_damping_ratio)
        if not all(math.isfinite(value) and value > 0. for value in parameters):
            raise ValueError("Sphere contact time and damping ratio must be finite and positive")
        if not isinstance(self.tire_segments, int) or self.tire_segments < 48:
            raise ValueError("Tire collision mesh requires at least 48 circumferential segments")
        _validate_solref(self.floor_solref, "floor_solref")
        _validate_solref(self.tire_solref, "tire_solref")
        _validate_solref(self.caster_solref, "caster_solref")
        if self.axis_scale is not None:
            if len(self.axis_scale) != 3 or not all(math.isfinite(x) and x > 0. for x in self.axis_scale):
                raise ValueError("Ball axis scales must be three finite positive values")
            object.__setattr__(self, "axis_scale", tuple(self.axis_scale))

    @property
    def radius(self):
        return self.diameter_mm / 2000.


def sphere_model(ball, dt=.001, *, visuals=False, paint_ribs=False, caster_profile="stock"):
    """Add a free ball to the robot model (supports legacy_ball/stock, stock_axle, and pom25_ball casters)."""
    profile = normalize_caster_profile(caster_profile)
    stock_xml, assets = stock_model(
        dt=dt, visuals=visuals, tire_segments=ball.tire_segments, caster_profile=profile,
    )
    root = ET.fromstring(stock_xml)
    world = root.find("worldbody")
    radius = ball.radius
    body = node(world, "body", name="sphere", pos=(0, 0, radius))
    node(body, "freejoint", name="sphere_free")
    inertia = (ball.inertia_factor * ball.mass_kg * radius**2,) * 3
    geom_type, size = "sphere", radius
    if ball.axis_scale is not None:
        squared = np.square(ball.axis_scale)
        inertia = .5 * inertia[0] * (sum(squared) - squared)
        geom_type, size = "ellipsoid", tuple(radius * np.asarray(ball.axis_scale))
    node(body, "inertial", pos=(0, 0, 0), mass=ball.mass_kg, diaginertia=tuple(inertia))
    ball_geom = node(body, "geom", type=geom_type, name="ball", size=size, contype=4,
                     conaffinity=2, group=0, rgba=(.73, .32, .13, 1.))
    if paint_ribs:
        asset = root.find("asset")
        node(asset, "texture", name=TEXTURE_NAME, type="2d", builtin="flat", width=16, height=1536)
        node(asset, "material", name=TEXTURE_NAME, texture=TEXTURE_NAME, rgba=(1, 1, 1, 1))
        ball_geom.set("material", TEXTURE_NAME)
        ball_geom.set("rgba", "1 1 1 1")
    pairs = node(root, "contact")
    default_solref = (ball.contact_time_s, ball.contact_damping_ratio)
    solrefs = (
        ball.tire_solref or default_solref,
        ball.tire_solref or default_solref,
        ball.caster_solref or default_solref,
        ball.floor_solref or default_solref,
    )
    for geom, friction, solref in zip((*SUPPORTS, "floor"),
                                      (ball.tire_friction, ball.tire_friction, ball.caster_friction,
                                       ball.ground_friction),
                                      solrefs, strict=True):
        node(pairs, "pair", geom1="ball", geom2=geom, condim=6,
             friction=(friction, friction, .001, .00005, .00005),
             solref=solref)
    if profile == "pom25_ball":
        # Add gym-ball contact pairs for the beveled PETG clamshell housing lips to detect PVC indentation drag
        for h_name, _, _ in HOUSING_COLLISION_BOXES:
            node(pairs, "pair", geom1="ball", geom2=h_name, condim=4,
                 friction=(.55, .55, .001, .00005, .00005),
                 solref=ball.caster_solref or default_solref)
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
    if paint_ribs:
        paint_bands(model)
    return model


class Trial:
    def __init__(self, ball, dt=.001, *, visuals=False, ball_phase_deg=(0., 0., 0.),
                 caster_profile="stock", cup_preset="dry_petg_pom"):
        self.ball = ball
        self.caster_profile = normalize_caster_profile(caster_profile)
        self.cup_preset = cup_preset
        if len(ball_phase_deg) != 3 or not all(map(math.isfinite, ball_phase_deg)):
            raise ValueError("Ball phase must contain three finite Euler angles")
        self.ball_phase = Rotation.from_euler("xyz", ball_phase_deg, degrees=True)
        self.ball_axes = ball.radius * np.asarray(ball.axis_scale or (1., 1., 1.))
        self.model = sphere_model(ball, dt, visuals=visuals, caster_profile=self.caster_profile)
        self.data = mujoco.MjData(self.model)
        self.cup_physics = None
        if self.caster_profile == "pom25_ball":
            from sim.mujoco.ball_caster_sim import BallCasterCupPhysics
            self.cup_physics = BallCasterCupPhysics(self.model, BallCasterPhysicsParams.preset(cup_preset))
        self.assembled_props = ball_caster_assembled() if self.caster_profile == "pom25_ball" else ASSEMBLED
        self.chassis = self.model.body("chassis").id
        self.sphere = self.model.body("sphere").id
        self.floor = self.model.geom("floor").id
        self.ball_geom = self.model.geom("ball").id
        self.supports = tuple(self.model.geom(name).id for name in SUPPORTS)
        self.chassis_geoms = tuple(g for g in range(self.model.ngeom)
                                   if self.model.geom_contype[g] == 2 and g not in self.supports)
        self.wheels = [self.model.joint(f"{side}_hinge") for side in ("left", "right")]
        self.wheel_angles = [int(joint.qposadr[0]) for joint in self.wheels]
        self.wheel_rates = [int(joint.dofadr[0]) for joint in self.wheels]
        self.base_qpos = int(self.model.joint("floating_base").qposadr[0])
        self.ball_qpos = int(self.model.joint("sphere_free").qposadr[0])
        self.plant = MotorPlant(duty_limit=.23)
        self.drive = ShieldDrive(self.plant)
        self.physics_per_tick = round(SHIELD_DT / dt)
        self.sphere_in_axle, self.stationary = self._find_start()
        self.reset()

    def gap(self, geom):
        return float(mujoco.mj_geomDistance(self.model, self.data, geom, self.ball_geom, 10., None))

    def floor_arm(self, attitude):
        """Return the offset from the ball center to its lowest undeformed point."""
        axes = getattr(self, "ball_axes", self.ball.radius * np.asarray(self.ball.axis_scale or (1., 1., 1.)))
        up_local = attitude.as_matrix()[2]
        reach = np.linalg.norm(axes * up_local)
        return attitude.apply(-np.square(axes) * up_local / reach)

    def _find_start(self):
        """Touch three registered support geoms, then align the gravity line."""
        axle = self.base_qpos
        sphere = self.ball_qpos
        ball_phase = getattr(self, "ball_phase", Rotation.identity())
        self.data.qpos[axle:axle + 3] = 0.
        self.data.qpos[sphere+3:sphere+7] = ball_phase.as_quat(scalar_first=True)
        radius = self.ball.radius
        reach = spec.WHEEL_RADIUS_M + math.sqrt(max(radius**2 - .049**2, 0.))

        def residual(center):
            self.data.qpos[sphere:sphere + 3] = center
            mujoco.mj_kinematics(self.model, self.data)
            return np.array([self.gap(geom) - CONTACT_GAP for geom in self.supports])

        fit = least_squares(residual, (.009, 0, -reach), diff_step=.0001,
                            bounds=((-radius, -.025, -2*radius), (radius, .025, 0.)),
                            xtol=1e-10, gtol=1e-10, ftol=1e-10)
        center = fit.x
        from_center = np.asarray(self.assembled_props.centroid_m) - center
        axis = np.cross(from_center, (0., 0., 1.))
        axis_norm = np.linalg.norm(axis)
        angle = math.atan2(axis_norm, from_center[2])
        attitude = Rotation.from_rotvec(axis * (angle / axis_norm)) if axis_norm else Rotation.identity()
        ball_attitude = ball_phase
        floor_reach = radius
        if self.ball.axis_scale is not None:
            ball_attitude = attitude * ball_attitude
            floor_reach = -float(self.floor_arm(ball_attitude)[2])
        ball_world = np.array((0., 0., floor_reach + CONTACT_GAP))
        self.data.qpos[axle:axle + 7] = (
            *list(ball_world - attitude.apply(center)), *attitude.as_quat(scalar_first=True),
        )
        self.data.qpos[sphere:sphere + 3] = ball_world
        self.data.qpos[sphere+3:sphere+7] = ball_attitude.as_quat(scalar_first=True)
        mujoco.mj_forward(self.model, self.data)
        return center, self.data.qpos.copy()

    def reset(self, *, roll_deg=0., pitch_deg=0., ball_velocity_xy=(0., 0.)):
        """Set the chassis lean and independent floor-relative ball motion at release."""
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:] = self.stationary
        if roll_deg or pitch_deg:
            axle = self.base_qpos
            sphere = self.ball_qpos
            initial = Rotation.from_quat(self.stationary[axle+3:axle+7], scalar_first=True)
            perturbed = Rotation.from_euler("xy", (roll_deg, -pitch_deg), degrees=True) * initial
            self.data.qpos[axle:axle+3] = self.stationary[sphere:sphere+3] - perturbed.apply(self.sphere_in_axle)
            self.data.qpos[axle+3:axle+7] = perturbed.as_quat(scalar_first=True)
        if len(ball_velocity_xy) != 2 or not all(map(math.isfinite, ball_velocity_xy)):
            raise ValueError("Ball velocity must contain two finite horizontal components")
        vx, vy = ball_velocity_xy
        if vx or vy:
            orientation = Rotation.from_quat(self.data.qpos[self.ball_qpos+3:self.ball_qpos+7], scalar_first=True)
            floor_arm = self.floor_arm(orientation)
            floor_reach = -floor_arm[2]
            omega = np.array((-vy / floor_reach, vx / floor_reach, 0.))
            ball_rate = int(self.model.joint("sphere_free").dofadr[0])
            self.data.qvel[ball_rate:ball_rate+3] = (vx, vy, -np.cross(omega, floor_arm)[2])
            self.data.qvel[ball_rate+3:ball_rate+6] = orientation.inv().apply(omega)
        self.drive.reset(self.data.qpos[self.wheel_angles])
        mujoco.mj_forward(self.model, self.data)

    def geometry(self):
        gaps = {self.model.geom(geom).name: self.gap(geom) for geom in self.supports}
        chassis, clearance = min(((self.model.geom(g).name, self.gap(g)) for g in self.chassis_geoms),
                                 key=lambda pair: pair[1])
        contacts = self.contacts()
        # Positive multiples of the ball normals must be able to sum to a vertical robot reaction.
        normals = []
        support_names = []
        for contact in contacts:
            support = next((name for name in contact["parts"] if name in SUPPORTS), None)
            if "ball" in contact["parts"] and support is not None:
                radial = np.asarray(contact["point_m"]) - self.data.xpos[self.sphere]
                if self.ball.axis_scale is not None:
                    frame = self.data.xmat[self.sphere].reshape(3, 3)
                    radial = frame @ (frame.T @ radial / np.square(self.ball_axes))
                normals.append(radial / np.linalg.norm(radial))
                support_names.append(support)
        residual = None
        static_loads = dict.fromkeys(SUPPORTS, 0.)
        if normals:
            weight = self.assembled_props.mass_kg * 9.81
            loads, residual = nnls(np.stack(normals, axis=1), np.array((0., 0., weight)))
            for name, load in zip(support_names, loads):
                static_loads[name] += float(load)
        valid = max(abs(gap) for gap in gaps.values()) < .0001 and clearance > 0
        return {
            "sphere_axle_m": self.sphere_in_axle.tolist(), "support_gaps_m": gaps,
            "clearance_m": clearance, "clearance_part": chassis,
            "static_normal_load_n": static_loads,
            "normal_only_equilibrium_residual_n": residual,
            "valid": bool(valid),
        }

    def contacts(self):
        forces = np.zeros(6)
        contacts = []
        for index, contact in enumerate(self.data.contact):
            if contact.efc_address < 0:
                continue
            g1, g2 = map(int, contact.geom)
            mujoco.mj_contactForce(self.model, self.data, index, forces)
            # Slip is relative velocity of the touching surfaces at the same contact point.
            body1, body2 = self.model.geom_bodyid[[g1, g2]]
            jac1 = np.zeros((3, self.model.nv))
            jac2 = np.zeros_like(jac1)
            mujoco.mj_jac(self.model, self.data, jac1, None, contact.pos, body1)
            mujoco.mj_jac(self.model, self.data, jac2, None, contact.pos, body2)
            tangential = contact.frame.reshape(3, 3)[1:] @ ((jac2 - jac1) @ self.data.qvel)
            contacts.append({
                "parts": [self.model.geom(g).name for g in (g1, g2)],
                "point_m": contact.pos.tolist(), "gap_m": float(contact.dist),
                "normal_n": float(forces[0]), "tangent_n": float(np.linalg.norm(forces[1:3])),
                "slip_mps": float(np.linalg.norm(tangential)),
            })
        return contacts

    def trace(self, request):
        body = self.chassis
        rotation = self.data.xmat[body].reshape(3, 3)
        contacts = self.contacts()
        supported = {name for row in contacts if "ball" in row["parts"] and row["normal_n"] > .01
                     for name in row["parts"] if name in SUPPORTS}
        unwanted = [row["parts"] for row in contacts if row["normal_n"] > .01
                    and (("floor" in row["parts"] and "ball" not in row["parts"])
                         or ("ball" in row["parts"] and "floor" not in row["parts"]
                             and all(name not in SUPPORTS for name in row["parts"])))]
        return {
            "time_s": float(self.data.time),
            "qpos": self.data.qpos.tolist(),
            "roll_deg": math.degrees(math.atan2(rotation[2, 1], rotation[2, 2])),
            "pitch_deg": math.degrees(math.atan2(rotation[2, 0], np.hypot(rotation[0, 0], rotation[1, 0]))),
            "heading_deg": math.degrees(math.atan2(rotation[1, 0], rotation[0, 0])),
            "sphere_position_m": self.data.xpos[self.sphere].tolist(),
            "sphere_quaternion_wxyz": self.data.xquat[self.sphere].tolist(),
            "body_from_sphere_m": (self.data.xpos[body] - self.data.xpos[self.sphere]).tolist(),
            "wheel_rpm": (self.data.qvel[self.wheel_rates] * (60 / math.tau)).tolist(),
            "request": request.tolist(), "applied_duty": self.drive.duty.tolist(),
            "torque_nm": self.drive.torque.tolist(), "support": sorted(supported), "contacts": contacts, "unwanted_support": unwanted,
            "clearance_m": min(self.gap(geom) for geom in self.chassis_geoms),
        }

    def run(self, output, request, *, duration=5., pulse_start=.100, pulse_duration=.200,
            roll_deg=0., pitch_deg=0.):
        self.reset(roll_deg=roll_deg, pitch_deg=pitch_deg)
        initial = self.trace(np.zeros(2))
        first_loss = None
        run = longest = 0
        min_clearance = initial["clearance_m"]
        max_roll = abs(initial["roll_deg"])
        max_slip = max_torque = max_duty = max_wheel_rpm = 0.
        command = np.zeros(2)
        with gzip.open(output, "wt", compresslevel=3) as file:
            file.write(json.dumps(initial) + "\n")
            for tick in range(round(duration / SHIELD_DT)):
                t = tick * SHIELD_DT
                if tick % round(WRITE_DT / SHIELD_DT) == 0:
                    command = request if pulse_start <= t < pulse_start + pulse_duration - 1e-9 else np.zeros(2)
                    self.drive.command(command, self.data.qpos[self.wheel_angles])
                self.data.ctrl[:] = self.drive.advance(self.data.qvel[self.wheel_rates])
                if self.cup_physics is not None:
                    for _ in range(self.physics_per_tick):
                        self.cup_physics.step(self.data)
                else:
                    mujoco.mj_step(self.model, self.data, self.physics_per_tick)
                mujoco.mj_forward(self.model, self.data)
                row = self.trace(command)
                if row["support"] == sorted(SUPPORTS) and row["clearance_m"] > 0 and not row["unwanted_support"]:
                    run += 1
                    longest = max(longest, run)
                else:
                    if first_loss is None:
                        first_loss = {"time_s": row["time_s"], "support": row["support"],
                                      "clearance_m": row["clearance_m"],
                                      "parts": [contact["parts"] for contact in row["contacts"]]}
                    run = 0
                min_clearance = min(min_clearance, row["clearance_m"])
                max_roll = max(max_roll, abs(row["roll_deg"]))
                max_slip = max(max_slip, *(c["slip_mps"] for c in row["contacts"]), 0.)
                max_torque = max(max_torque, *map(abs, row["torque_nm"]))
                max_duty = max(max_duty, *map(abs, row["applied_duty"]))
                max_wheel_rpm = max(max_wheel_rpm, *map(abs, row["wheel_rpm"]))
                file.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
        return {
            "trace": output.name, "request": request.tolist(),
            "initial_roll_perturbation_deg": roll_deg, "initial_pitch_perturbation_deg": pitch_deg,
            "first_support_loss": first_loss,
            "longest_three_support_s": longest * SHIELD_DT, "minimum_clearance_m": min_clearance,
            "maximum_abs_roll_deg": max_roll, "maximum_slip_mps": max_slip, "maximum_torque_nm": max_torque,
            "maximum_duty": max_duty, "maximum_wheel_rpm": max_wheel_rpm,
            "final_roll_deg": row["roll_deg"], "final_heading_deg": row["heading_deg"],
            "sphere_displacement_m": float(np.linalg.norm(row["sphere_position_m"][:2])),
        }


def screen(output):
    output.mkdir(parents=True, exist_ok=False)
    geometry = {}
    for diameter in DIAMETERS_MM:
        trial = Trial(Ball(diameter_mm=diameter))
        geometry[diameter] = trial.geometry()
    print(json.dumps({diameter: row["clearance_m"] for diameter, row in geometry.items()}), flush=True)
    results = []
    profiles = {"off": (0., 0.), "common_forward": (.23, .23), "common_reverse": (-.23, -.23),
                "differential_left": (-.23, .23), "differential_right": (.23, -.23)}
    # Sparse parameter screen around the first admissible sizes and nominal contacts.
    nominal = Ball()
    candidates = [
        nominal, replace(nominal, diameter_mm=250), replace(nominal, diameter_mm=300),
        replace(nominal, mass_kg=.150), replace(nominal, mass_kg=.700),
        replace(nominal, inertia_factor=2/3),
        replace(nominal, tire_friction=.30), replace(nominal, tire_friction=.95),
        replace(nominal, caster_friction=.20), replace(nominal, caster_friction=.65),
        replace(nominal, ground_friction=.30), replace(nominal, ground_friction=.95),
    ]
    for index, ball in enumerate(candidates):
        trial = Trial(ball)
        config = trial.geometry()
        row = {"ball": asdict(ball), "geometry": config, "runs": {}}
        results.append(row)
        if not config["valid"]:
            continue
        row["runs"]["off"] = trial.run(output / f"{index:02d}-off.jsonl.gz", np.zeros(2))
        print(json.dumps({"case": index, "ball": row["ball"], "off": row["runs"]["off"]}), flush=True)
        if index <= 2:
            for name, request in profiles.items():
                if name != "off":
                    row["runs"][name] = trial.run(output / f"{index:02d}-{name}.jsonl.gz",
                                                  np.array(request), duration=1.)
            for roll in (-5., 5.):
                name = f"passive-roll-{roll:+g}"
                row["runs"][name] = trial.run(output / f"{index:02d}-{name}.jsonl.gz", np.zeros(2),
                                             duration=2., roll_deg=roll)
    for dt in (.0005, .00025):
        trial = Trial(nominal, dt)
        results.append({"ball": asdict(nominal), "geometry": trial.geometry(), "timestep_s": dt,
                        "runs": {"off": trial.run(output / f"convergence-{dt:g}.jsonl.gz", np.zeros(2))}})
    report = {"mujoco": mujoco.__version__, "shield_dt_s": SHIELD_DT, "write_dt_s": WRITE_DT,
              "motor_plant": asdict(Trial(nominal).plant), "baseline_physics_dt_s": SHIELD_DT,
              "noise": "deterministic runs, no random sensor or reset perturbations",
              "geometry": geometry, "results": results}
    (output / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    screen(args.out)


if __name__ == "__main__":
    main()
