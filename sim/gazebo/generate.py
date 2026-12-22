"""Generate the Gazebo Harmonic bench from the OpenMBot robot geometry."""

import argparse
import math
import random
from pathlib import Path
import xml.etree.ElementTree as ET

from openmbot.model import mbot2_spec as spec
from openmbot.model.ball_caster_physics import (
    BALL_CASTER_CENTER_M,
    BALL_CASTER_RADIUS_M,
    HOUSING_COLLISION_BOXES,
    STOCK_ROLLER_WIDTH_M,
    ball_caster_assembled,
    ball_caster_links,
    normalize_caster_profile,
)
from openmbot.model.mass_properties import ASSEMBLED, LINKS, TENSOR_KEYS


# Name, size, longitudinal centre and height above the floor.
CHASSIS_COLLISIONS = (
    ("deck", (0.123, 0.088, 0.004), 0.0245, 0.019),
    ("rear_bracket", (0.025, 0.087, 0.029), -0.050, 0.038),
    ("electronics", (0.108, 0.084, 0.043), 0.025, 0.071),
    ("front_sensors", (0.026, 0.082, 0.056), 0.094, 0.039),
)


# Effective contact coefficients and speed-dependent axle resistance. These
# are simulation profiles; the rigid-contact solver does not deform the soil.
SURFACES = {
    "office": ((0.55, 0.57, 0.60, 1), 0.80, 0.00012, 0.010),
    "gravel": ((0.42, 0.41, 0.39, 1), 0.66, 0.00055, 0.024),
    "sand": ((0.75, 0.61, 0.40, 1), 0.45, 0.00160, 0.045),
    "carpet": ((0.30, 0.43, 0.39, 1), 0.92, 0.00110, 0.015),
}


def element(parent, tag, value=None, **attributes):
    child = ET.SubElement(parent, tag, attributes)
    if value is not None:
        child.text = " ".join(f"{n:.9g}" for n in value) if isinstance(value, tuple) else str(value)
    return child


def plugin(parent, system, name, **parameters):
    node = element(parent, "plugin", filename=f"gz-sim-{system}-system", name=f"gz::sim::systems::{name}")
    for tag, value in parameters.items():
        element(node, tag, value)
    return node


def shape(parent, name, dimensions, pose=None, *, color=None, friction=None):
    item = element(parent, "collision" if color is None else "visual", name=name)
    if pose is not None:
        element(item, "pose", pose)
    geometry = element(item, "geometry")
    for kind, properties in dimensions.items():
        primitive = element(geometry, kind)
        for tag, value in properties.items():
            element(primitive, tag, value)
    if color is not None:
        material = element(item, "material")
        element(material, "ambient", color)
        element(material, "diffuse", color)
    if friction is not None:
        ode = element(element(element(item, "surface"), "friction"), "ode")
        element(ode, "mu", friction)
        element(ode, "mu2", friction)
    return item


def mesh_visual(link, name, uri):
    geometry = element(element(link, "visual", name=name), "geometry")
    element(element(geometry, "mesh"), "uri", uri)


def inertia(link, props):
    node = element(link, "inertial")
    element(node, "pose", (*props.centroid_m, 0, 0, 0))
    element(node, "mass", props.mass_kg)
    moments = element(node, "inertia")
    for axis, value in zip(TENSOR_KEYS, props.tensor_kg_m2):
        element(moments, axis, value)


def box(size):
    return {"box": {"size": size}}


def stage(parent, name, pose, size, color, friction=0.8):
    model = element(parent, "model", name=name)
    element(model, "static", "true")
    element(model, "pose", pose)
    link = element(model, "link", name="surface")
    shape(link, "paint", box(size), color=color)
    if friction is not None:
        shape(link, "surface", box(size), friction=friction)


def sensor(parent, name, kind, rate, topic, pose=None):
    node = element(parent, "sensor", name=name, type=kind)
    if pose is not None:
        element(node, "pose", pose)
    element(node, "always_on", "true")
    element(node, "update_rate", rate)
    element(node, "topic", f"/openmbot/{topic}")
    return node


def camera(link, name, topic, pose, resolution, rate, fov):
    node = element(sensor(link, name, "camera", rate, topic, pose), "camera")
    element(node, "horizontal_fov", fov)
    element(node, "camera_info_topic", f"/openmbot/{topic}/camera_info")
    image = element(node, "image")
    element(image, "width", resolution[0])
    element(image, "height", resolution[1])
    element(image, "format", "R8G8B8")
    clip = element(node, "clip")
    element(clip, "near", 0.003)
    element(clip, "far", 12 if name == "overview" else 0.12)


def sonar(link):
    origin = (spec.SONAR_TUBE_FRONT_X + 0.001, 0, spec.SONAR_EYE_Z, 0, 0, 0)
    node = element(sensor(link, "sonar_geometry", "gpu_lidar", 20, "sonar/raw", origin), "lidar")
    scan = element(node, "scan")
    for direction in ("horizontal", "vertical"):
        axis = element(scan, direction)
        element(axis, "samples", 19)
        element(axis, "resolution", 1)
        element(axis, "min_angle", -math.pi / 10)
        element(axis, "max_angle", math.pi / 10)
    ranges = element(node, "range")
    element(ranges, "min", 0.03)
    element(ranges, "max", spec.SONAR_MAX_RANGE_M)
    element(ranges, "resolution", 0.001)


def robot(world, gains, slip, drive_torque, brake_torque, limit_fixtures, damping,
          caster_profile="stock"):
    profile = normalize_caster_profile(caster_profile)
    links = ball_caster_links() if profile == "pom25_ball" else LINKS
    assembled = ball_caster_assembled() if profile == "pom25_ball" else ASSEMBLED
    model = element(world, "model", name="openmbot", canonical_link="base_link")
    radius = spec.WHEEL_RADIUS_M
    element(model, "pose", (0, 0, radius + 0.0005, 0, 0, 0))
    chassis = element(model, "link", name="base_link")
    inertia(chassis, links["base_link"])
    # A thin deck and three envelopes preserve the front/rear strike heights.
    for name, size, x, height in CHASSIS_COLLISIONS:
        shape(chassis, name, box(size), (x, 0, height - radius, 0, 0, 0), friction=0.55)
    if profile == "pom25_ball":
        for h_name, h_pos, h_half in HOUSING_COLLISION_BOXES:
            shape(chassis, h_name, box(tuple(2.0 * s for s in h_half)), (*h_pos, 0, 0, 0), friction=0.45)
    meshdir = Path(__file__).resolve().parents[2] / "ros/openmbot_ros/meshes"
    mesh_visual(chassis, "body", (meshdir / "mbot2_body.dae").as_uri())
    imu = element(sensor(chassis, "imu", "imu", 200, "imu"), "imu")
    # Quiet MAVLink captures provide a starting noise level at rest.
    for kind, stddevs in (("angular_velocity", (0.0006, 0.0005, 0.0003)),
                          ("linear_acceleration", (0.017, 0.017, 0.025))):
        axes = element(imu, kind)
        for axis, stddev in zip("xyz", stddevs):
            noise = element(element(axes, axis), "noise", type="gaussian")
            element(noise, "stddev", stddev)
            if kind == "angular_velocity" and axis == "x":
                element(noise, "mean", 0.0065)
    sonar(chassis)
    for index, y in enumerate(spec.QUAD_SPOT_Y):
        camera(chassis, f"ground_{index}", f"ground/{index}", (spec.QUAD_X, y, spec.QUAD_SPOT_Z, 0, math.pi / 2, 0),
               (8, 8), 25, 0.30)
    if limit_fixtures:
        for name, *_ in CHASSIS_COLLISIONS:
            topic = f"contacts/{name}"
            contact = element(sensor(chassis, f"{name}_contact", "contact", 100, topic), "contact")
            element(contact, "collision", name)
            element(contact, "topic", f"/openmbot/{topic}")
    caster = element(model, "link", name="caster_link")
    if profile == "pom25_ball":
        r = BALL_CASTER_RADIUS_M
        caster_x = BALL_CASTER_CENTER_M[0]
        element(caster, "pose", (caster_x, 0, r - radius, 0, 0, 0))
        inertia(caster, links["caster_link"])
        shape(caster, "ball", {"sphere": {"radius": r}}, friction=0.45)
        shape(caster, "ball_visual", {"sphere": {"radius": r}}, color=(0.94, 0.67, 0.29, 1))
        joint = element(model, "joint", name="caster_joint", type="ball")
        element(joint, "parent", "base_link")
        element(joint, "child", "caster_link")
    elif profile == "stock_axle":
        r = spec.CASTER_RADIUS_M
        caster_x = spec.CASTER_X_M
        element(caster, "pose", (caster_x, 0, r - radius, 0, 0, 0))
        inertia(caster, links["caster_link"])
        roller_stl = meshdir / "stock_caster_roller.stl"
        if not roller_stl.exists():
            from openmbot.model.ball_caster_physics import stock_roller_stl_bytes

            roller_stl.parent.mkdir(parents=True, exist_ok=True)
            roller_stl.write_bytes(stock_roller_stl_bytes())
        mesh_geom = {"mesh": {"uri": roller_stl.as_uri()}}
        shape(caster, "ball", mesh_geom, (0, 0, 0, 0, 0, 0), friction=0.55)
        shape(caster, "ball_visual", mesh_geom, (0, 0, 0, 0, 0, 0), color=(0.45, 0.48, 0.52, 1))
        joint = element(model, "joint", name="caster_joint", type="revolute")
        element(joint, "parent", "base_link")
        element(joint, "child", "caster_link")
        c_axis = element(joint, "axis")
        element(c_axis, "xyz", (0, 1, 0))
        element(element(c_axis, "dynamics"), "damping", 0.00002)
    elif profile == "stock_cylinder":
        r = spec.CASTER_RADIUS_M
        caster_x = spec.CASTER_X_M
        element(caster, "pose", (caster_x, 0, r - radius, 0, 0, 0))
        inertia(caster, links["caster_link"])
        cyl = {"cylinder": {"radius": r, "length": STOCK_ROLLER_WIDTH_M}}
        shape(caster, "ball", cyl, (0, 0, 0, math.pi / 2, 0, 0), friction=0.55)
        shape(caster, "ball_visual", cyl, (0, 0, 0, math.pi / 2, 0, 0), color=(0.45, 0.48, 0.52, 1))
        joint = element(model, "joint", name="caster_joint", type="revolute")
        element(joint, "parent", "base_link")
        element(joint, "child", "caster_link")
        c_axis = element(joint, "axis")
        element(c_axis, "xyz", (0, 1, 0))
        element(element(c_axis, "dynamics"), "damping", 0.00002)
    else:
        r = spec.CASTER_RADIUS_M
        caster_x = spec.CASTER_X_M
        element(caster, "pose", (caster_x, 0, r - radius, 0, 0, 0))
        inertia(caster, links["caster_link"])
        shape(caster, "ball", {"sphere": {"radius": r}}, friction=0.5)
        shape(caster, "ball_visual", {"sphere": {"radius": r}}, color=(0.45, 0.48, 0.52, 1))
        joint = element(model, "joint", name="caster_joint", type="ball")
        element(joint, "parent", "base_link")
        element(joint, "child", "caster_link")
    contact = element(sensor(caster, "contact", "contact", 100, "contacts"), "contact")
    element(contact, "collision", "ball")
    element(contact, "topic", "/openmbot/contacts")

    drive = element(model, "plugin", name="openmbot::WheelDrive", filename="openmbot-wheel-drive")
    for tag, gain in zip(("kp", "ki", "kd"), gains):
        element(drive, tag, gain)
    element(drive, "drive_torque", drive_torque)
    element(drive, "brake_torque", brake_torque)
    tires = plugin(model, "wheel-slip", "WheelSlip")
    publisher = plugin(model, "joint-state-publisher", "JointStatePublisher",
                       topic="/openmbot/joints", update_rate=50)
    width = spec.WHEEL_WIDTH_M
    wheel_load_n = 9.81 * assembled.mass_kg * (1 - assembled.centroid_m[0] / caster_x) / 2
    for side, sign in (("left", 1), ("right", -1)):
        name = f"{side}_wheel"
        link = element(model, "link", name=f"{name}_link")
        element(link, "pose", (0, sign * spec.HALF_TRACK_M, 0, 0, 0, 0))
        inertia(link, links[name])
        shape(link, "tire", {"cylinder": {"radius": radius, "length": width}},
              (0, 0, 0, math.pi / 2, 0, 0), friction=0.86)
        mesh_visual(link, "wheel_mesh", (meshdir / "mbot2_wheel.dae").as_uri())
        joint = element(model, "joint", name=f"{name}_joint", type="revolute")
        element(joint, "parent", "base_link")
        element(joint, "child", f"{name}_link")
        axis = element(joint, "axis")
        element(axis, "xyz", (0, 1, 0))
        limit = element(axis, "limit")
        element(limit, "effort", max(drive_torque, brake_torque))
        element(limit, "velocity", 250 * math.tau / 60)
        element(element(axis, "dynamics"), "damping", damping)
        if limit_fixtures:
            topic = f"contacts/{side}"
            contact = element(sensor(link, "wheel_contact", "contact", 100, topic), "contact")
            element(contact, "collision", "tire")
            element(contact, "topic", f"/openmbot/{topic}")
        wheel = element(tires, "wheel", link_name=f"{name}_link")
        element(wheel, "slip_compliance_lateral", 0.045)
        element(wheel, "slip_compliance_longitudinal", slip)
        element(wheel, "wheel_radius", radius)
        element(wheel, "wheel_normal_force", wheel_load_n)
        element(publisher, "joint_name", f"{name}_joint")


def add_limit_fixtures(world):
    stage(world, "floor_step", (0.0, -0.42, 0.004, 0, 0, 0),
          (0.050, 0.19, 0.008), (0.78, 0.49, 0.20, 1))
    stage(world, "one_wheel_step", (0.23, -0.367, 0.006, 0, 0, 0),
          (0.085, 0.034, 0.012), (0.78, 0.49, 0.20, 1))
    # Two static chocks straddle the left tyre at (0.85, 0.253).
    for name, x in (("chock_back", 0.808), ("chock_front", 0.892)):
        stage(world, name, (x, 0.253, 0.020, 0, 0, 0), (0.018, 0.032, 0.040), (0.68, 0.27, 0.19, 1))
    stage(world, "chock_guide", (0.85, 0.278, 0.020, 0, 0, 0),
          (0.104, 0.014, 0.040), (0.68, 0.27, 0.19, 1))
    # A close upper stop keeps the tyre from climbing out while the other spins.
    stage(world, "chock_cap", (0.85, 0.253, 0.070, 0, 0, 0),
          (0.068, 0.015, 0.013), (0.68, 0.27, 0.19, 1))


def add_gravel(world):
    """Fixed irregular aggregate, with up to 7 mm protruding above the floor."""
    rng = random.Random(1837)
    aggregate = element(world, "model", name="gravel_aggregate")
    element(aggregate, "static", "true")
    link = element(aggregate, "link", name="stones")
    for row in range(10):
        for column in range(25):
            radius = rng.uniform(0.007, 0.013)
            exposed = rng.uniform(0.002, 0.007)
            pose = (-1.48 + column * 0.106 + rng.uniform(-0.027, 0.027),
                    -0.73 + row * 0.119 + rng.uniform(-0.027, 0.027), exposed - radius, 0, 0, 0)
            dimensions = {"sphere": {"radius": radius}}
            name = f"stone_{row}_{column}"
            grey = rng.uniform(0.28, 0.68)
            shape(link, name, dimensions, pose, friction=0.66)
            shape(link, name + "_paint", dimensions, pose, color=(grey, grey * 0.95, grey * 0.88, 1))


def build(gains, slip, drive_torque, brake_torque, slick_friction,
          limit_fixtures=False, surface="office", caster_profile="stock"):
    sdf = ET.Element("sdf", version="1.10")
    world = element(sdf, "world", name="bench")
    physics = element(world, "physics", name="dart", type="dart")
    element(physics, "max_step_size", 0.001)
    element(physics, "real_time_factor", 1)
    plugin(world, "physics", "Physics")
    plugin(world, "user-commands", "UserCommands")
    plugin(world, "scene-broadcaster", "SceneBroadcaster")
    plugin(world, "imu", "Imu")
    plugin(world, "contact", "Contact")
    plugin(world, "sensors", "Sensors", render_engine="ogre2")
    scene = element(world, "scene")
    element(scene, "ambient", (0.60, 0.60, 0.60, 1))
    element(scene, "background", (0.16, 0.20, 0.25, 1))
    sun = element(world, "light", name="sun", type="directional")
    element(sun, "direction", (-0.3, 0.3, -1))
    element(sun, "diffuse", (0.7, 0.7, 0.7, 1))
    element(sun, "cast_shadows", "true")
    floor, friction, damping, default_slip = SURFACES[surface]
    wall = (0.40, 0.56, 0.71, 1)
    stage(world, f"{surface}_floor", (0, -0.5, -0.025, 0, 0, 0), (3.4, 2.0, 0.05), floor, friction)
    stage(world, "slick", (0, 0.90, -0.025, 0, 0, 0), (3.4, 0.8, 0.05), (0.59, 0.69, 0.73, 1), slick_friction)
    stage(world, "front_wall", (1.525, 0, 0.15, 0, 0, 0), (0.05, 2.6, 0.3), wall)
    stage(world, "back_wall", (-1.63, 0, 0.15, 0, 0, 0), (0.06, 2.6, 0.3), wall)
    stage(world, "left_wall", (0, 1.32, 0.15, 0, 0, 0), (3.2, 0.04, 0.3), wall)
    stage(world, "right_wall", (0, -1.52, 0.15, 0, 0, 0), (3.2, 0.04, 0.3), wall)
    stage(world, "angled_target", (1.08, 0.74, 0.10, 0, 0, -0.70), (0.035, 0.35, 0.2), (0.83, 0.53, 0.27, 1))
    stage(world, "ramp", (0.58, -0.85, 0.030, 0, -0.14, 0), (0.62, 0.33, 0.020), (0.34, 0.63, 0.40, 1))
    for index, paint in enumerate(((0.78, 0.14, 0.12, 1), (0.14, 0.28, 0.85, 1), (0.05, 0.06, 0.07, 1))):
        stage(world, f"stripe_{index}", (0.12 + index * 0.07, 0, 0.0001, 0, 0, 0),
              (0.026, 0.38, 0.0001), paint, None)
    view = element(world, "model", name="overview")
    element(view, "static", "true")
    camera(element(view, "link", name="camera_link"), "overview", "overview",
           (-2.05, 0.02, 2.15, 0, 0.78, 0.0), (640, 480), 10, 1.12)
    if limit_fixtures:
        add_limit_fixtures(world)
    if surface == "gravel":
        add_gravel(world)
    robot(world, gains, default_slip if slip is None else slip,
          drive_torque, brake_torque, limit_fixtures, damping,
          caster_profile=caster_profile)
    ET.indent(sdf)
    return ET.ElementTree(sdf)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--kp", type=float, default=0.0055)
    parser.add_argument("--ki", type=float, default=0.012)
    parser.add_argument("--kd", type=float, default=0.00006)
    parser.add_argument("--wheel-slip", type=float, help="override the surface profile's wheel slip")
    parser.add_argument("--surface", choices=SURFACES, default="office", help="main floor material profile")
    parser.add_argument("--slick-friction", type=float, default=0.11, help="slick lane contact friction")
    parser.add_argument("--limit-fixtures", action="store_true", help="add step, chock and drive-wheel contact sensors")
    parser.add_argument("--drive-torque", type=float, default=0.145, help="per-wheel stall torque in N m")
    parser.add_argument("--brake-torque", type=float, default=0.115, help="per-wheel braking torque limit in N m")
    args = parser.parse_args()
    if any(not math.isfinite(v) or v <= 0 for v in (args.kp, args.drive_torque, args.brake_torque)):
        parser.error("kp and torque limits must be positive and finite")
    if any(v is not None and (not math.isfinite(v) or v < 0) for v in
           (args.ki, args.kd, args.wheel_slip, args.slick_friction)):
        parser.error("ki, kd, wheel slip and slick friction must be nonnegative and finite")
    build((args.kp, args.ki, args.kd), args.wheel_slip,
          args.drive_torque, args.brake_torque, args.slick_friction, args.limit_fixtures, args.surface).write(
        args.out, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
