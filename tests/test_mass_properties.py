"""Parity of the stock mass estimate after converting backend link frames."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from openmbot.model.mass_properties import ASSEMBLED, LINKS, TENSOR_KEYS, MassProperties, combine
from sim.gazebo.generate import robot


ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "ros" / "openmbot_ros" / "urdf"


def matrix(tensor):
    xx, yy, zz, xy, xz, yz = tensor
    return np.array(((xx, xy, xz), (xy, yy, yz), (xz, yz, zz)))


def packed(tensor):
    return tuple(tensor[i, j] for i, j in ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)))


def check_mass_properties(parts):
    for part in parts:
        inertia = matrix(part.tensor_kg_m2)
        np.testing.assert_array_equal(inertia, inertia.T)
        moments = np.linalg.eigvalsh(inertia)
        assert np.all(moments > 0)
        assert moments[-1] <= moments[0] + moments[1]

    assembled = combine(parts)
    assert assembled.mass_kg == pytest.approx(.502123, abs=1e-5)
    np.testing.assert_allclose(assembled.centroid_m, ASSEMBLED.centroid_m, rtol=0, atol=1e-5)
    np.testing.assert_allclose(assembled.tensor_kg_m2, ASSEMBLED.tensor_kg_m2, rtol=.001)


@pytest.mark.parametrize("filename", ["mbot2_simple.urdf", "mbot2.urdf.xacro"])
def test_urdf_estimate(filename):
    root = ET.parse(URDF / filename).getroot()
    joints = {joint.find("child").get("link"): joint for joint in root.findall("joint")}
    offsets = {"base_link": np.zeros(3)}
    for name in LINKS.keys() - offsets.keys():
        joint = joints[name]
        assert joint.find("parent").get("link") == "base_link"
        offsets[name] = np.fromstring(joint.find("origin").get("xyz"), sep=" ")
    parts = []
    for name in LINKS:
        inertial = root.find(f'link[@name="{name}"]/inertial')
        origin = inertial.find("origin")
        center = np.fromstring(origin.get("xyz"), sep=" ") if origin is not None else np.zeros(3)
        inertia = inertial.find("inertia")
        link_mass = float(inertial.find("mass").get("value"))
        assert link_mass == pytest.approx(LINKS[name].mass_kg, abs=1e-6)
        parts.append(MassProperties(link_mass, tuple(center + offsets[name]),
                                    tuple(float(inertia.get(key)) for key in TENSOR_KEYS)))
    check_mass_properties(parts)


def test_gazebo_estimate():
    world = ET.Element("world")
    robot(world, (1, 0, 0), 0, .145, .115, False, .0001)
    sdf_model = world.find("model")
    parts = []
    for name in LINKS:
        sdf_name = name + "_link" if name.endswith("_wheel") else name
        link = sdf_model.find(f'link[@name="{sdf_name}"]')
        inertial = link.find("inertial")
        local = np.fromstring(inertial.findtext("pose"), sep=" ")[:3]
        offset = np.fromstring(link.findtext("pose", "0 0 0"), sep=" ")[:3]
        link_mass = float(inertial.findtext("mass"))
        assert link_mass == pytest.approx(LINKS[name].mass_kg, abs=1e-6)
        parts.append(MassProperties(link_mass, tuple(local + offset),
                                   tuple(float(inertial.findtext(f"inertia/{key}")) for key in TENSOR_KEYS)))
    check_mass_properties(parts)


def test_mujoco_estimate():
    mujoco = pytest.importorskip("mujoco")
    pytest.importorskip("trimesh")
    pytest.importorskip("scipy")
    from sim.mujoco.robot_model import stock_model

    model = mujoco.MjModel.from_xml_string(*stock_model())
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    axle = data.body("chassis").xpos
    parts = []
    for name, body_name in zip(LINKS, ("chassis", "left_wheel", "right_wheel", "caster")):
        body = model.body(body_name)
        principal_axes = data.body(body_name).ximat.reshape(3, 3)
        tensor = principal_axes @ np.diag(body.inertia) @ principal_axes.T
        assert body.mass[0] == pytest.approx(LINKS[name].mass_kg, abs=1e-6)
        parts.append(MassProperties(body.mass[0], tuple(data.body(body_name).xipos - axle), packed(tensor)))
    check_mass_properties(parts)
