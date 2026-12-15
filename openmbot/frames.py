"""Frame tree of the robot from the expanded URDF: joints with origin xyz/rpy (REP-103)."""

import xml.etree.ElementTree as ET


def _floats(text, default):
    return [float(v) for v in text.split()] if text else list(default)


def frames_from_urdf(text):
    """Parse expanded URDF text: {'root','links','joints':[{name,type,parent,child,xyz,rpy,axis}]}."""
    robot = ET.fromstring(text.split("?>", 1)[-1] if text.lstrip().startswith("<?xml") else text)
    joints = []
    for joint in robot.findall("joint"):
        origin = joint.find("origin")
        axis = joint.find("axis")
        joints.append({
            "name": joint.get("name"), "type": joint.get("type"),
            "parent": joint.find("parent").get("link"), "child": joint.find("child").get("link"),
            "xyz": _floats(origin.get("xyz") if origin is not None else None, (0, 0, 0)),
            "rpy": _floats(origin.get("rpy") if origin is not None else None, (0, 0, 0)),
            "axis": _floats(axis.get("xyz") if axis is not None else None, (0, 0, 1)),
        })
    links = [link.get("name") for link in robot.findall("link")]
    children = {j["child"] for j in joints}
    root = next(link for link in links if link not in children)
    return {"root": root, "links": links, "joints": joints}
