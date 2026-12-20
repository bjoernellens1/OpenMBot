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


def frames_from_spec():
    """The same tree straight from the one robot spec (openmbot.model.mbot2_spec), plus each frame's
    kind and metadata (LED colour, eye index, screen size) for the 3D page. Joint origins are local."""
    from openmbot.model import mbot2_spec as spec
    joints = [{"name": f.joint_name, "type": f.joint_type, "parent": f.parent, "child": f.name,
               "xyz": list(f.xyz), "rpy": list(f.rpy), "axis": [0.0, 1.0, 0.0] if f.joint_type == "continuous" else [0.0, 0.0, 1.0],
               "kind": f.kind, **f.meta} for f in spec.FRAMES if f.parent]
    floor = {"radius": spec.WHEEL_RADIUS_M, "halfTrack": spec.HALF_TRACK_M, "width": spec.WHEEL_WIDTH_M,
             "casterX": spec.CASTER_X_M, "casterZ": spec.CASTER_RADIUS_M - spec.WHEEL_RADIUS_M,
             "bodySize": spec.BODY_BOX_M, "bodyCenter": spec.BODY_BOX_CENTER_M}
    return {"root": "base_footprint", "links": [f.name for f in spec.FRAMES], "joints": joints, "floor": floor}
