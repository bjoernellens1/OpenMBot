"""Nominal component mass estimates for a stock mBot2, in SI units.

Centroids use the driven axle midpoint, X forward, Y left, Z up.
Tensors are centroidal and expressed along those axes. CAD solids were
aggregated by named assembly using the reconstruction's nominal density
priors. Source row numbers are zero-based. See docs/ROBOT-MODEL.md.
"""
from dataclasses import dataclass
from math import fsum

from openmbot.model import mbot2_spec as spec


RECONSTRUCTION_SHA256 = "b7c501ad2d3e4c4fa14df4c55eb144d96f8cf59a1c0142b4c0dc3777e985cb39"
TENSOR_KEYS = ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")


@dataclass(frozen=True)
class MassProperties:
    mass_kg: float
    centroid_m: tuple[float, float, float]
    # Symmetric tensor, using the order in TENSOR_KEYS.
    tensor_kg_m2: tuple[float, float, float, float, float, float]

    def in_link_frame(self, origin):
        return MassProperties(self.mass_kg, tuple(c - o for c, o in zip(self.centroid_m, origin)),
                              self.tensor_kg_m2)


COMPONENTS = {
    # Source rows: 1.
    "aluminium_chassis": MassProperties(0.1180308591,
        (0.021483924, -6.1771648e-06, 0.0074050364),
        (0.00015047985567143, 0.00026847188261878, 0.00039459586986247, 2.7718574685356e-09, 8.8548329749715e-06, 6.5651307396434e-10)),
    # Source rows: 0.
    "shield_excluding_battery": MassProperties(0.07,
        (0.02518199, -0.00033304674, 0.039510228),
        (4.51173387e-05, 6.43684615e-05, 9.9842827e-05, 2.80624022e-07, -2.30317325e-06, -1.78213896e-07)),
    # Source rows: 2.
    "cyberpi": MassProperties(0.038,
        (-0.013953179, 0.00044113441, 0.05118936),
        (2.316091488e-05, 4.53286534e-06, 2.649908872e-05, 6.70773302e-08, -5.08350434e-09, -2.1134441e-07)),
    # Source rows: 41.
    "battery_proxy": MassProperties(0.0446,
        (0.04, 0.0, 0.028),
        (6.3183333333333e-06, 1.1614583333333e-05, 1.7189583333333e-05, 0.0, 0.0, 0.0)),
    # Source rows: 3, 4.
    "gearboxes": MassProperties(0.036,
        (0.0, -4.6090000000005e-06, -2.8140599e-06),
        (3.9582380246867e-05, 1.296925019383e-05, 4.9167817640697e-05, 1.2866578371243e-05, 0.0, 0.0)),
    # Source rows: 10, 11.
    "motor_cans": MassProperties(0.064,
        (0.0, -4.6089500000002e-06, -2.8148132e-06),
        (8.9609427676175e-06, 2.8319168435966e-05, 3.3527965411583e-05, 6.0917108705508e-06, 1.345428224e-20, 1.195936192e-20)),
    # Source rows: 5, 7, 31.
    "left_rim_tire_hub_screw": MassProperties(0.0256921009732,
        (-2.4923306314748e-16, 0.056726903960723, -2.8148132e-06),
        (8.4369491625666e-06, 1.6107279863658e-05, 8.4369462875666e-06, 0.0, -7.5837876250533e-11, -2.8308890463997e-20)),
    # Source rows: 6, 8, 30.
    "right_rim_tire_hub_screw": MassProperties(0.0256921009732,
        (-4.6690799467212e-17, -0.056736121960723, -2.8148132e-06),
        (8.4369870375666e-06, 1.6107279863658e-05, 8.4369084125666e-06, 0.0, -6.4874362199704e-11, 5.4237989941292e-20)),
    # Source rows: 9, 13, 15, 32, 34.
    "sonar": MassProperties(0.02,
        (0.089419639975195, -4.6089725442419e-06, 0.02440501671939),
        (6.5194829452384e-06, 2.1904825358383e-06, 5.3954740579605e-06, -2.6292820729662e-16, -8.9609468954471e-08, -3.2251295509295e-15)),
    # Source rows: 12, 14, 33, 35, 36, 37, 38, 39, 40.
    "quad_rgb": MassProperties(0.016,
        (0.078480748211781, -4.6089737921869e-06, -0.018191961080051),
        (9.1545306253657e-06, 8.0900019928349e-07, 9.7939494427117e-06, -3.4614072955412e-17, 5.5257508232649e-09, -1.0559735889161e-17)),
    # Source rows: 16.
    "cad_caster_roller": MassProperties(0.0069928648205005,
        (0.060141593, -5.4608973e-05, -0.022323611),
        (2.6645828890845e-07, 1.873492469312e-07, 2.6645828890845e-07, 0.0, 0.0, 0.0)),
    # Source rows: 17.
    "caster_mount": MassProperties(0.0030071351794995,
        (0.069817753, -4.6089801e-06, -0.01655319),
        (3.9458879048732e-07, 1.3609937476896e-07, 4.3729678587631e-07, 2.5808716628108e-16, -4.3080513280757e-08, 1.2427787530807e-16)),
    # Source rows: 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29.
    "fasteners_excluding_hub_screws": MassProperties(0.025107967248,
        (0.036446681120726, -4.609e-06, 0.012678848717409),
        (3.1034972022308e-05, 6.3832893848183e-05, 7.7770332397841e-05, 5.3763423675607e-06, 5.1808256237673e-06, -1.1035397269179e-15)),
    # Source rows: 42.
    "wiring_proxy": MassProperties(0.009,
        (0.02, 0.0, 0.012),
        (4.0875e-06, 6.3375e-06, 8.5875e-06, 0.0, 0.0, 0.0)),
}


def combine(parts):
    """Combine signed component moments, then shift the tensor to the centroid."""
    parts = tuple(parts)
    mass = fsum(part.mass_kg for part in parts)
    center = tuple(fsum(part.mass_kg * part.centroid_m[axis] for part in parts) / mass
                   for axis in range(3))
    contributions = []
    for part in parts:
        x, y, z = (p - c for p, c in zip(part.centroid_m, center))
        shift = (y*y + z*z, x*x + z*z, x*x + y*y, -x*y, -x*z, -y*z)
        contributions.append(tuple(moment + part.mass_kg * delta
                                   for moment, delta in zip(part.tensor_kg_m2, shift)))
    tensor = tuple(fsum(terms) for terms in zip(*contributions))
    return MassProperties(mass, center, tensor)


ASSEMBLED = combine(COMPONENTS.values())
_WHEEL_COMPONENTS = {"left_wheel": "left_rim_tire_hub_screw",
                     "right_wheel": "right_rim_tire_hub_screw"}
CASTER_ORIGIN = (spec.CASTER_X_M, 0.0, spec.CASTER_RADIUS_M - spec.WHEEL_RADIUS_M)
_CASTER_MASS_KG = COMPONENTS["cad_caster_roller"].mass_kg
_CASTER_MOMENT = .4 * _CASTER_MASS_KG * spec.CASTER_RADIUS_M**2
_caster = MassProperties(_CASTER_MASS_KG, CASTER_ORIGIN, (_CASTER_MOMENT,) * 3 + (0.0,) * 3)
_removed_caster = MassProperties(-_caster.mass_kg, _caster.centroid_m,
                                 tuple(-moment for moment in _caster.tensor_kg_m2))

# Transfer the spherical proxy to the spinning link at its ground-tangent origin.
# The difference in first and second moments between the original CAD roller
# and this proxy stays in the fixed assembly, along with the physical mount.
_fixed_components = tuple(part for name, part in COMPONENTS.items()
                          if name not in _WHEEL_COMPONENTS.values())
_base = combine((*_fixed_components, _removed_caster))
LINKS = {
    "base_link": _base,
    "left_wheel": COMPONENTS[_WHEEL_COMPONENTS["left_wheel"]].in_link_frame((0, spec.HALF_TRACK_M, 0)),
    "right_wheel": COMPONENTS[_WHEEL_COMPONENTS["right_wheel"]].in_link_frame((0, -spec.HALF_TRACK_M, 0)),
    "caster_link": _caster.in_link_frame(CASTER_ORIGIN),
}
