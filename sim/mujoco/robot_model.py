"""Generate MuJoCo geometry and inertia from the OpenMBot STEP-refined twin."""
from functools import lru_cache
import math
import xml.etree.ElementTree as ET

import numpy as np

from openmbot.model import mbot2_spec as spec
from openmbot.model.ball_caster_physics import (
    BALL_CASTER_CENTER_M,
    BALL_CASTER_RADIUS_M,
    HOUSING_COLLISION_BOXES,
    STOCK_ROLLER_WIDTH_M,
    ball_caster_links,
    normalize_caster_profile,
    stock_roller_mesh_trimesh,
)
from scripts import gen_robot_model as meshgen
from openmbot.model.mass_properties import LINKS, MassProperties
from sim.mujoco.contact_geometry import aluminium_contacts


def node(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {
        key: " ".join(str(x) for x in value) if isinstance(value, tuple) else str(value)
        for key, value in attrs.items()
    })


def _mesh(asset, assets, name, geometry, *, visual=False):
    filename = name + ".obj"
    assets[filename] = geometry.export(
        file_type="obj", include_normals=True, include_color=False, include_texture=False,
    ).encode()
    node(asset, "mesh", name=name, file=filename, inertia="shell" if visual else "convex")
    return name


def _visuals(asset, assets, name, scene):
    for key, geometry in scene.geometry.items():
        name_key = f"{name}_{key}"
        material = spec.MATERIALS[key]
        _mesh(asset, assets, name_key, geometry, visual=True)
        node(asset, "material", name=name_key, rgba=(*material["color"], material.get("alpha", 1.0)),
             specular=1.0 - material["rough"], shininess=1.0 - material["rough"],
             emission=.24 if "emissive" in material else 0)
        yield name_key


def _visual_geom(body, name, link):
    node(body, "geom", name=f"{link}_{name}", type="mesh", mesh=name, material=name,
         contype=0, conaffinity=0, group=2)


# Exact inertials from the STEP-refined MuJoCo baseline at 23f57be.
# Keep these fixed across timestep and collision sweeps.
_LEGACY_BASE = MassProperties(
    .482, (.019610752122969442, -.000018672199170123594, .01398489242986673),
    (.0005511325134795746, .0008725568573117822, .0010205080383126008,
     .000030112503230893282, .000006604248520403173, .0000003302559681312271),
)
_LEGACY_WHEEL = MassProperties(
    .031, (0, 0, 0), (1.0871280208333333e-5, 2.041989375e-5, 1.0871280208333333e-5, 0, 0, 0),
)
_LEGACY_LINKS = {
    "base_link": _LEGACY_BASE, "left_wheel": _LEGACY_WHEEL, "right_wheel": _LEGACY_WHEEL,
    "caster_link": MassProperties(.008, (0, 0, 0), (2.048e-7,) * 3 + (0,) * 3),
}


def _inertial(body, props):
    node(body, "inertial", pos=props.centroid_m, mass=props.mass_kg, fullinertia=props.tensor_kg_m2)


def _component_bounds(body, name):
    lo, hi = np.array(spec.CONTACT_BOUNDS_M[name])
    node(body, "geom", name=name, type="box", pos=tuple((lo+hi)/2), size=tuple((hi-lo)/2))


ROOF_GEOMS = ("electronics", "shield_shell", "joystick")


@lru_cache(maxsize=24)
def stock_model(dt=.001, visuals=False, stand=False, *,
                tire_radius=spec.WHEEL_RADIUS_M, mass_profile="stock", tire_segments=48,
                caster_profile="stock"):
    """Return MJCF and mesh assets. The stand profile fixes the base for motor identification.

    caster_profile:
      - "legacy_ball" (alias "stock"): canonical Ø16 mm spherical proxy at X = 60.14 mm (default for
        historical baseline reproducibility).
      - "stock_axle" (alias "stock_fixed_roller"): physically faithful MBOT2.STEP cylindrical lateral
        roller (r = 8 mm, width = 23.5 mm) on a 1-DOF Y-axis hinge (rolls longitudinally, scrubs on yaw).
      - "pom25_ball" (alias "pom25"): audited Ø25.0 mm POM ball roller caster at (43.5, 0, -19.75) mm
        with exact STL-derived clamshell inertia and beveled housing-lip collision geoms.
    """
    profile = normalize_caster_profile(caster_profile)
    if profile == "pom25_ball":
        links = ball_caster_links()
    else:
        links = {"stock": LINKS, "legacy": _LEGACY_LINKS}[mass_profile]
    root = ET.Element("mujoco", model="OpenMBot STEP-refined mBot2")
    node(root, "compiler", angle="radian", inertiafromgeom="false")
    options = node(root, "option", timestep=dt, solver="Newton", integrator="implicitfast", cone="elliptic")
    node(options, "flag", multiccd="enable")
    defaults = node(root, "default")
    node(defaults, "geom", contype=2, conaffinity=1, condim=4, priority=1, group=3,
         friction=(.53,.002,.00005), solref=(.006,1.0))
    asset = node(root, "asset")
    assets = {}
    world = node(root, "worldbody")
    node(world, "light", pos=(0,-.8,1.3), dir=(0,.5,-1), diffuse=(.85,.85,.85))
    node(world, "light", pos=(-.5,.4,.7), dir=(.5,-.4,-1), diffuse=(.32,.32,.32), castshadow="false")
    node(world, "geom", name="floor", type="plane", size=(10,10,.1), group=0, priority=0,
         contype=1, conaffinity=2, friction=(.86,.003,.0001), rgba=(.30,.33,.36,1))
    radius = tire_radius
    body = node(world, "body", name="chassis", pos=(0,0,.24 if stand else radius+.00005))
    if not stand:
        node(body, "freejoint", name="floating_base")
    parts = spec.body_parts()
    _inertial(body, links["base_link"])
    for name, geometry in aluminium_contacts(parts):
        node(body, "geom", name=name, type="mesh", mesh=_mesh(asset, assets, name, geometry))
    for name, mat in (("shield_shell", "shell_smoke"), ("electronics", "pi_body"), ("joystick", "button")):
        _, kind, data = next(part for part in parts if part[0] == mat)
        geometry = meshgen.build_part(kind, data).convex_hull
        node(body, "geom", name=name, type="mesh", mesh=_mesh(asset, assets, name, geometry))
    for name in ("sonar", "quad"):
        _component_bounds(body, name)
    if visuals:
        for name in _visuals(asset, assets, "body", meshgen.build_body()):
            _visual_geom(body, name, "chassis")

    wheel_scene = meshgen.build_wheel()
    tread_shape = wheel_scene.geometry["rubber"] if tire_segments == 48 else meshgen.wheel_tread(tire_segments)
    tread = tread_shape.convex_hull
    if radius != spec.WHEEL_RADIUS_M:
        scale = radius / spec.WHEEL_RADIUS_M
        tread.apply_scale((scale, 1, scale))
    tire = _mesh(asset, assets, "crowned_tyre", tread)
    wheel_visuals = list(_visuals(asset, assets, "wheel", wheel_scene)) if visuals else ()
    motors = node(root, "actuator")
    for side, sign in (("left", 1), ("right", -1)):
        wheel = node(body, "body", name=f"{side}_wheel", pos=(0, sign*spec.HALF_TRACK_M, 0))
        _inertial(wheel, links[f"{side}_wheel"])
        node(wheel, "joint", name=f"{side}_hinge", type="hinge", axis=(0,1,0), damping=.0001)
        node(wheel, "geom", name=f"{side}_tread", type="mesh", mesh=tire, condim=6,
             friction=(.86,.003,.00006))
        for name in wheel_visuals:
            _visual_geom(wheel, name, side)
        node(motors, "motor", name=f"{side}_motor", joint=f"{side}_hinge")

    if profile == "pom25_ball":
        r = BALL_CASTER_RADIUS_M
        cx = BALL_CASTER_CENTER_M[0]
        # Attach beveled PETG clamshell underside collision geoms to chassis (detects gym-ball / curb lip drag!)
        for h_name, h_pos, h_size in HOUSING_COLLISION_BOXES:
            node(body, "geom", name=h_name, type="box", pos=h_pos, size=h_size,
                 contype=2, conaffinity=5, condim=4, friction=(.45, .002, .00005),
                 rgba=(.14, .46, .47, .90))
        caster = node(body, "body", name="caster", pos=(cx, 0, r - radius))
        _inertial(caster, links["caster_link"])
        node(caster, "joint", name="caster_ball", type="ball", damping=.00002)
        node(caster, "geom", name="caster_contact", type="sphere", size=r, condim=6,
             group=0, friction=(.45, .0004, .00003), rgba=(.94, .67, .29, 1))
    elif profile == "stock_axle":
        r = spec.CASTER_RADIUS_M
        caster = node(body, "body", name="caster", pos=(spec.CASTER_X_M, 0, r - radius))
        _inertial(caster, links["caster_link"])
        # 1-DOF Y-axis hinge + STEP Solid 27 crowned/tapered tread mesh (3.31 mm crown @ R=8 mm, 1.5 mm fillets, 3.25 mm ends)
        roller_mesh = _mesh(asset, assets, "stock_caster_roller", stock_roller_mesh_trimesh())
        node(caster, "joint", name="caster_roller_hinge", type="hinge", axis=(0, 1, 0), damping=.00002)
        node(caster, "geom", name="caster_contact", type="mesh", mesh=roller_mesh, condim=6,
             group=0, friction=(.55, .0004, .00003), rgba=(.55, .59, .65, 1))
    elif profile == "stock_cylinder":
        r = spec.CASTER_RADIUS_M
        caster = node(body, "body", name="caster", pos=(spec.CASTER_X_M, 0, r - radius))
        _inertial(caster, links["caster_link"])
        # Previous full-width cylindrical lateral roller (r=8 mm, width=23.5 mm) preserved for A/B comparison
        node(caster, "joint", name="caster_roller_hinge", type="hinge", axis=(0, 1, 0), damping=.00002)
        node(caster, "geom", name="caster_contact", type="cylinder",
             size=(r, 0.5 * STOCK_ROLLER_WIDTH_M), euler=(math.pi / 2, 0, 0), condim=6,
             group=0, friction=(.55, .0004, .00003), rgba=(.55, .59, .65, 1))
    else:
        r = spec.CASTER_RADIUS_M
        caster = node(body, "body", name="caster", pos=(spec.CASTER_X_M, 0, r - radius))
        _inertial(caster, links["caster_link"])
        node(caster, "joint", name="caster_ball", type="ball", damping=.00001)
        node(caster, "geom", name="caster_contact", type="sphere", size=r, condim=6,
             group=0, friction=(.42, .0004, .00003), rgba=(.55, .59, .65, 1))
    return ET.tostring(root, encoding="unicode"), assets
