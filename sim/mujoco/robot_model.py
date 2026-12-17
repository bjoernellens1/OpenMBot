"""Generate MuJoCo geometry and inertia from the OpenMBot STEP-refined twin."""
from functools import lru_cache
import xml.etree.ElementTree as ET

import numpy as np

from openmbot.model import mbot2_spec as spec
from scripts import gen_robot_model as meshgen
from sim.gazebo import mass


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


def _chassis_properties(aluminium):
    """Reuse the teardown masses with shape inertia for each aluminium piece."""
    total_volume = sum(mesh.volume for mesh in aluminium)
    pieces = []
    for mesh in aluminium:
        weight = mass.PARTS[0][0] * mesh.volume / total_volume
        pieces.append((weight, mesh.center_mass, mesh.moment_inertia * (weight / mesh.volume)))
    for weight, center, size in mass.PARTS[1:]:
        box_inertia = weight / 12 * (sum(v*v for v in size) - np.square(size))
        pieces.append((weight, np.array(center), np.diag(box_inertia)))
    weight = sum(p[0] for p in pieces)
    center = sum(w*p for w, p, _ in pieces) / weight
    tensor = sum(I + w*((d @ d)*np.eye(3) - np.outer(d, d))
                 for w, p, I in pieces for d in (p-center,))
    return weight, tuple(center), tuple(tensor[i, j] for i, j in ((0,0),(1,1),(2,2),(0,1),(0,2),(1,2)))


def _component_bounds(body, name):
    lo, hi = np.array(spec.CONTACT_BOUNDS_M[name])
    node(body, "geom", name=name, type="box", pos=tuple((lo+hi)/2), size=tuple((hi-lo)/2))


ROOF_GEOMS = ("electronics", "shield_shell", "joystick")


@lru_cache(maxsize=6)
def stock_model(dt=.001, visuals=False, stand=False):
    """Return MJCF and mesh assets. The stand profile fixes the base for motor identification."""
    root = ET.Element("mujoco", model="OpenMBot STEP-refined mBot2")
    node(root, "compiler", angle="radian", inertiafromgeom="false")
    options = node(root, "option", timestep=dt, integrator="implicitfast", cone="elliptic")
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
    radius = spec.WHEEL_RADIUS_M
    body = node(world, "body", name="chassis", pos=(0,0,.24 if stand else radius+.00005))
    if not stand:
        node(body, "freejoint", name="floating_base")
    parts = spec.body_parts()
    aluminium = [meshgen.build_part(kind, data).convex_hull
                 for material, kind, data in parts if material == "alu_blue"]
    weight, center, inertia = _chassis_properties(aluminium)
    node(body, "inertial", pos=center, mass=weight, fullinertia=inertia)
    names = ("deck", "front_web", "side_plate_right", "side_plate_left",
             "rear_bracket_right", "rear_bracket_left")
    for name, geometry in zip(names, aluminium, strict=True):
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
    tire = _mesh(asset, assets, "crowned_tyre", wheel_scene.geometry["rubber"].convex_hull)
    wheel_visuals = list(_visuals(asset, assets, "wheel", wheel_scene)) if visuals else ()
    width = spec.WHEEL_WIDTH_M
    spin = .5 * mass.WHEEL_MASS_KG * (radius**2 + .6*spec.WHEEL["bore_r"]**2)
    cross = .5*spin + mass.WHEEL_MASS_KG * width**2 / 12
    motors = node(root, "actuator")
    for side, sign in (("left", 1), ("right", -1)):
        wheel = node(body, "body", name=f"{side}_wheel", pos=(0, sign*spec.HALF_TRACK_M, 0))
        node(wheel, "inertial", mass=mass.WHEEL_MASS_KG, pos=(0,0,0), diaginertia=(cross,spin,cross))
        node(wheel, "joint", name=f"{side}_hinge", type="hinge", axis=(0,1,0), damping=.0001)
        node(wheel, "geom", name=f"{side}_tread", type="mesh", mesh=tire, condim=6,
             friction=(.86,.003,.00006))
        for name in wheel_visuals:
            _visual_geom(wheel, name, side)
        node(motors, "motor", name=f"{side}_motor", joint=f"{side}_hinge")

    r = spec.CASTER_RADIUS_M
    caster = node(body, "body", name="caster", pos=(spec.CASTER_X_M,0,r-radius))
    caster_spin = .4*mass.CASTER_MASS_KG*r*r
    node(caster, "inertial", mass=mass.CASTER_MASS_KG, pos=(0,0,0), diaginertia=(caster_spin,)*3)
    node(caster, "joint", name="caster_ball", type="ball", damping=.00001)
    node(caster, "geom", name="caster_contact", type="sphere", size=r, condim=6,
         group=0, friction=(.42,.0004,.00003), rgba=(.55,.59,.65,1))
    return ET.tostring(root, encoding="unicode"), assets
