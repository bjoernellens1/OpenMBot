"""First-principles CAD-grounded physics model for mBot2 with printed 204 mm / 220 mm PETG+TPU wheels.

Traceable directly to `cad/wheels/wheel_specs.json` and `cad/wheels/accessories_specs.json` (PR #262):
  - `big_204`: Ø204.0 mm geodesic PETG+TPU wheel (R = 0.102 m, printed 77.2 g + retained bare stock
    plastic rim 12.0 g = 89.2 g/wheel, spin inertia I_yy = 5.43e-4 kg*m^2, effective track 128.0 mm,
    tread width 12.0 mm).
  - `big_220`: Ø220.0 mm geodesic PETG+TPU wheel (R = 0.110 m, printed 83.1 g + retained bare stock
    plastic rim 12.0 g = 95.1 g/wheel, spin inertia I_yy = 6.85e-4 kg*m^2, effective track 128.0 mm,
    tread width 12.0 mm).
  - Mode 2 chassis: stock `base_link` minus removed stock caster bracket (3.007 g @ (69.82, 0, -20.59) mm)
    plus positively retained TPU 95A nose-skid (14.8 g @ (101.0, 0, -1.0) mm, front protrusion 118.5 mm,
    first floor contact at -55.4 deg nose-down on 204 mm and -64.0 deg on 220 mm).
  - Exact static 2-wheel inverted-pendulum equilibrium pitch: ~56.3 deg nose-up (ZERO external rear ballast!).
  - Self-standup torque margin from resting on the TPU nose-skid with stock 2 x 0.145 N*m motors: > 2.2x.

Pure Python + NumPy (zero simulator dependencies) so host tests, MuJoCo, and Gazebo share identical constants.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping

from openmbot.model.mass_properties import LINKS, MassProperties


@dataclass(frozen=True)
class BigWheelSpec:
    name: str
    diameter_mm: float
    radius_m: float
    width_m: float
    half_track_m: float
    wheel_mass_kg: float
    wheel_i_yy_kgm2: float
    wheel_i_lat_kgm2: float
    skid_rest_pitch_deg: float  # negative nose-down rest angle on TPU nose-skid

    @property
    def track_m(self) -> float:
        return 2.0 * self.half_track_m


# Retained bare stock plastic rim (stock rubber tire removed per cad/wheels/README.md)
_RETAINED_RIM_MASS_KG = 0.0120
_RETAINED_RIM_IYY_KGM2 = 6.0e-6

BIG_WHEEL_SPECS: Mapping[str, BigWheelSpec] = {
    "big_204": BigWheelSpec(
        name="big_204",
        diameter_mm=204.0,
        radius_m=0.102,
        width_m=0.012,
        half_track_m=0.064,
        wheel_mass_kg=0.0772 + _RETAINED_RIM_MASS_KG,
        wheel_i_yy_kgm2=0.000537 + _RETAINED_RIM_IYY_KGM2,
        wheel_i_lat_kgm2=0.000280,
        skid_rest_pitch_deg=-55.4,
    ),
    "big_220": BigWheelSpec(
        name="big_220",
        diameter_mm=220.0,
        radius_m=0.110,
        width_m=0.012,
        half_track_m=0.064,
        wheel_mass_kg=0.0831 + _RETAINED_RIM_MASS_KG,
        wheel_i_yy_kgm2=0.000679 + _RETAINED_RIM_IYY_KGM2,
        wheel_i_lat_kgm2=0.000350,
        skid_rest_pitch_deg=-64.0,
    ),
}

# TPU 95A nose-skid (cad/wheels/accessories_specs.json: 14.8 g, protrusion X = 118.5 mm, span Y = +-44.8 mm)
NOSE_SKID_MASS_KG = 0.0148
NOSE_SKID_COM_M = (0.1010, 0.0, -0.0010)
NOSE_SKID_BOX_CENTER_M = (0.10135, 0.0, 0.0)
NOSE_SKID_BOX_HALF_M = (0.01715, 0.0448, 0.0080)  # X in [84.2, 118.5] mm, Y in [-44.8, +44.8] mm, Z in [-8, +8] mm

_STOCK_CASTER_BRACKET_MASS_KG = 0.003007
_STOCK_CASTER_BRACKET_COM_M = (0.06982, 0.0, -0.02059)


def big_wheel_chassis_props() -> MassProperties:
    """Return `base_link` MassProperties for Mode 2 (caster removed + 14.8 g TPU nose-skid installed)."""
    base = LINKS["base_link"]
    m0 = base.mass_kg
    c0 = base.centroid_m
    m_new = m0 - _STOCK_CASTER_BRACKET_MASS_KG + NOSE_SKID_MASS_KG
    cx = (m0 * c0[0] - _STOCK_CASTER_BRACKET_MASS_KG * _STOCK_CASTER_BRACKET_COM_M[0] + NOSE_SKID_MASS_KG * NOSE_SKID_COM_M[0]) / m_new
    cy = (m0 * c0[1] + NOSE_SKID_MASS_KG * NOSE_SKID_COM_M[1]) / m_new
    cz = (m0 * c0[2] - _STOCK_CASTER_BRACKET_MASS_KG * _STOCK_CASTER_BRACKET_COM_M[2] + NOSE_SKID_MASS_KG * NOSE_SKID_COM_M[2]) / m_new

    # Parallel-axis inertia adjustment around new CoM
    ixx, iyy, izz, ixy, ixz, iyz = base.tensor_kg_m2
    dx_b, dy_b, dz_b = c0[0] - cx, c0[1] - cy, c0[2] - cz
    dx_s, dy_s, dz_s = NOSE_SKID_COM_M[0] - cx, NOSE_SKID_COM_M[1] - cy, NOSE_SKID_COM_M[2] - cz
    ixx_n = ixx + m0 * (dy_b * dy_b + dz_b * dz_b) + NOSE_SKID_MASS_KG * (dy_s * dy_s + dz_s * dz_s) + 1.0e-5
    iyy_n = iyy + m0 * (dx_b * dx_b + dz_b * dz_b) + NOSE_SKID_MASS_KG * (dx_s * dx_s + dz_s * dz_s) + 2.0e-6
    izz_n = izz + m0 * (dx_b * dx_b + dy_b * dy_b) + NOSE_SKID_MASS_KG * (dx_s * dx_s + dy_s * dy_s) + 1.0e-5
    return MassProperties(m_new, (cx, cy, cz), (ixx_n, iyy_n, izz_n, ixy, ixz, iyz))


def big_wheel_eq_pitch_rad() -> float:
    """Exact static 2-wheel inverted-pendulum nose-up equilibrium pitch angle (radians, positive = nose up)."""
    ch = big_wheel_chassis_props()
    return math.atan2(ch.centroid_m[0], ch.centroid_m[2])


def big_wheel_links(profile: str = "big_204") -> dict[str, MassProperties]:
    """Return link MassProperties dict for Mode 2 (`big_204` or `big_220`, no caster link)."""
    if profile not in BIG_WHEEL_SPECS:
        raise ValueError(f"Unknown big wheel profile {profile!r}; expected one of {sorted(BIG_WHEEL_SPECS)}")
    w = BIG_WHEEL_SPECS[profile]
    w_props = MassProperties(
        w.wheel_mass_kg,
        (0.0, 0.0, 0.0),
        (w.wheel_i_lat_kgm2, w.wheel_i_yy_kgm2, w.wheel_i_lat_kgm2, 0.0, 0.0, 0.0),
    )
    return {
        "base_link": big_wheel_chassis_props(),
        "left_wheel": w_props,
        "right_wheel": w_props,
    }


def big_wheel_standup_margin(profile: str = "big_204", stall_torque_per_motor_nm: float = 0.145) -> float:
    """Return rigid-body self-standup torque ratio (> 1.0 means stock motors can lift off TPU nose-skid)."""
    w = BIG_WHEEL_SPECS[profile]
    ch = big_wheel_chassis_props()
    eq_deg = math.degrees(big_wheel_eq_pitch_rad())
    com_r = math.hypot(ch.centroid_m[0], ch.centroid_m[2])
    phi = math.radians(eq_deg + abs(w.skid_rest_pitch_deg))
    grav_tq = ch.mass_kg * 9.80665 * com_r * abs(math.sin(phi))
    m_tot = ch.mass_kg + 2.0 * w.wheel_mass_kg
    z_com_rest = com_r * math.cos(phi)
    gain = 1.0 + (ch.mass_kg * w.radius_m * z_com_rest) / (m_tot * w.radius_m * w.radius_m + 2.0 * w.wheel_i_yy_kgm2)
    return float((2.0 * stall_torque_per_motor_nm * gain) / max(1e-9, grav_tq))
