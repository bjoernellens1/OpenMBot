"""Mass estimates from the mBot2 teardown and the shared component layout."""

from math import fsum

from openmbot.model import mbot2_spec as spec


WHEEL_MASS_KG = 0.031
CASTER_MASS_KG = 0.008
# Name, size, longitudinal centre and height above the floor.
CHASSIS_COLLISIONS = (
    ("deck", (0.123, 0.088, 0.004), 0.0245, 0.019),
    ("rear_bracket", (0.025, 0.087, 0.029), -0.050, 0.038),
    ("electronics", (0.108, 0.084, 0.043), 0.025, 0.071),
    ("front_sensors", (0.026, 0.082, 0.056), 0.094, 0.039),
)
# mBot2 axle-relative centres and bounding-box sizes, in metres.
# The 154 g shield includes the 44.6 g battery.
PARTS = (
    (0.110, (0.018, 0, -0.0039), (0.165, 0.088, 0.033)),  # aluminium deck and brackets
    (0.070, (-0.011, 0.01975, 0.0), (0.046, 0.0665, 0.024)),
    (0.070, (0.011, -0.01975, 0.0), (0.046, 0.0665, 0.024)),
    (0.1094, (0.023, 0, 0.0291), (0.105, 0.080, 0.035)),  # shield shell and boards
    (0.0446, (0.036, 0, 0.0361), (0.018, 0.065, 0.018)),  # battery
    (0.036, ((spec.PI_X0 + spec.PI_X1) / 2, (spec.PI_Y0 + spec.PI_Y1) / 2, (spec.PI_Z0 + spec.PI_Z1) / 2), (0.035, 0.0845, 0.019)),
    (0.024, ((spec.SONAR_X + spec.SONAR_TUBE_FRONT_X) / 2, 0, 0.02175), (0.022, 0.058, 0.036)),
    (0.014, (spec.QUAD_X, 0, spec.QUAD_Z), (0.024, 0.080, 0.009)),
    (0.004, (0.025, 0, 0.0111), (0.100, 0.080, 0.050)),  # remaining mass after caster
)


def chassis_properties():
    mass = fsum(part[0] for part in PARTS)
    centre = tuple(fsum(weight * r[axis] for weight, r, _ in PARTS) / mass for axis in range(3))
    tensor = {}
    for i, j, name in ((0, 0, "ixx"), (1, 1, "iyy"), (2, 2, "izz"),
                       (0, 1, "ixy"), (0, 2, "ixz"), (1, 2, "iyz")):
        total = 0.0
        for weight, position, size in PARTS:
            shift = tuple(a - b for a, b in zip(position, centre))
            if i == j:
                total += weight * fsum(size[k]**2 / 12 + shift[k]**2 for k in range(3) if k != i)
            else:
                total -= weight * shift[i] * shift[j]
        tensor[name] = total
    return mass, centre, tensor

