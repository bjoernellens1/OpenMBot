"""Collision-only corrections from the registered chassis section dimensions."""

from scripts import gen_robot_model as meshgen


def aluminium_contacts(parts):
    names = ("deck", "front_web", "side_plate_right", "side_plate_left",
             "rear_bracket_right", "rear_bracket_left")
    aluminium = [(kind, data) for material, kind, data in parts if material == "alu_blue"]
    for name, (kind, data) in zip(names, aluminium, strict=True):
        if name.startswith("side_plate"):
            # The original visual bevel ran below the registered rear edge.
            # Build the lower run from its CAD tangencies, in the axle frame.
            rear_lower = ((-.0406055, -.012, 0), (-.0421055, -.0115981, 0),
                          (-.0659, .0021397, 0), (-.068, .005777, 0))
            data = {**data, "poly": [*rear_lower, *data["poly"][3:]]}
        yield name, meshgen.build_part(kind, data).convex_hull

    # The low flange has a gap across the centre. Two convex pieces preserve
    # the supported contact edge without closing the central cutout.
    flange = [(-.042, -.01275, 0), (-.039, -.01325, 0),
              (-.037, -.01325, 0), (-.037, -.01025, 0), (-.042, -.01025, 0)]
    for side, lo, hi in (("right", -.0258756, -.0130303), ("left", .0129697, .0258756)):
        geometry = meshgen.build_part(
            "extrude", {"poly": flange, "plane": "xz", "a0": lo, "a1": hi, "arc": 1})
        yield f"rear_flange_{side}", geometry.convex_hull
