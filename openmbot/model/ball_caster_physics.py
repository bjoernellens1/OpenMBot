"""First-principles physics model for the OpenMBot Ø25.0 mm POM ball roller caster.

Traceable directly to the audited CAD geometry in `cad/wheels/generate_ball_caster.py` and
`cad/wheels/ball_caster_specs.json` (PR #264):
  - Ball: solid Ø25.00 mm POM/Acetal sphere (rho = 1410 kg/m^3, m = 11.536 g, R = 0.0125 m)
    centered at base_link (0.0435, 0.0, -0.01975) m (ground tangent at Z = -0.03225 m).
  - Housing: 2-piece bolted PETG clamshell (11.900 cm^3 @ 92% FDM density = 13.904 g) plus
    2x M3x30 socket screws & locknuts (4.30 g) rigidly mounted on base_link, replacing the
    stock caster roller (6.993 g) and stock bracket (3.007 g).
  - Internal bearing mechanics: 4 upper oblique PETG bearing facets (60 deg / 120 deg in XZ,
    lateral slope 0.42 -> exact unit normals u_i = (+/-0.4610, +/-0.3872, +0.7985)) with
    +0.15 mm radial running clearance and unilateral normal-load-proportional Coulomb friction.
  - Housing lip envelope: beveled underside with Z_lip = -27.25 mm (5.0 mm flat-floor clearance,
    beveled up to Z = -22.25 mm at X = 23..26 and X = 61.5..65 mm) for gym-ball lip-drag
    detection in MuJoCo and Gazebo.

Pure Python + NumPy (zero simulator hard dependencies) so host tests and analytical screening
run everywhere, while MuJoCo (`sim/mujoco/ball_caster_sim.py`) and Gazebo (`sim/gazebo/generate.py`)
consume the exact same constants and torque law.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping

import numpy as np

from openmbot.model import mbot2_spec as spec
from openmbot.model.mass_properties import COMPONENTS, MassProperties, combine


# ---------------------------------------------------------------------------
# Exact CAD-derived geometry & inertia constants (SI units, base_link frame)
# ---------------------------------------------------------------------------
BALL_CASTER_CENTER_M: tuple[float, float, float] = (0.0435, 0.0, -0.01975)
BALL_CASTER_RADIUS_M: float = 0.0125
# MBOT2.STEP Solid 27 stock lateral roller contour (revolved about Y-axis):
#   Total width 23.50 mm, central cylindrical crown 3.31 mm at R = 8.00 mm,
#   1.50 mm shoulder fillets tapering linearly to R = 3.25 mm at ends (|Y| = 11.75 mm).
STOCK_ROLLER_WIDTH_M: float = 0.02350
STOCK_ROLLER_CROWN_WIDTH_M: float = 0.00331
STOCK_ROLLER_RADIUS_M: float = 0.00800
STOCK_ROLLER_FILLET_RADIUS_M: float = 0.00150
STOCK_ROLLER_END_RADIUS_M: float = 0.00325
POM_DENSITY_KG_M3: float = 1410.0

CASTER_PROFILE_ALIASES: Mapping[str, str] = {
    "stock": "legacy_ball",
    "legacy_ball": "legacy_ball",
    "stock_axle": "stock_axle",
    "stock_fixed_roller": "stock_axle",
    "stock_cylinder": "stock_cylinder",
    "pom25": "pom25_ball",
    "pom25_ball": "pom25_ball",
}


def normalize_caster_profile(profile: str) -> str:
    """Resolve canonical caster profile ('legacy_ball', 'stock_axle', 'stock_cylinder', or 'pom25_ball')."""
    if profile not in CASTER_PROFILE_ALIASES:
        raise ValueError(
            f"Unknown caster_profile {profile!r}; expected one of {sorted(CASTER_PROFILE_ALIASES)}"
        )
    return CASTER_PROFILE_ALIASES[profile]


def stock_roller_contour_points(fillet_steps: int = 8) -> tuple[tuple[float, float], ...]:
    """Return symmetric (y_m, r_m) meridian points for the STEP Solid 27 crowned/tapered stock roller.

    Profile is revolved around the transverse Y-axis:
      - |Y| <= 1.655 mm : cylindrical flat crown at R = 8.00 mm
      - Shoulder fillets : R_fillet = 1.50 mm tangent to outer cone
      - Outer ends       : linear taper to R = 3.25 mm at |Y| = 11.75 mm
    """
    y_flat = 0.5 * STOCK_ROLLER_CROWN_WIDTH_M
    r_max = STOCK_ROLLER_RADIUS_M
    r_fillet = STOCK_ROLLER_FILLET_RADIUS_M
    y_end = 0.5 * STOCK_ROLLER_WIDTH_M
    r_end = STOCK_ROLLER_END_RADIUS_M

    yc, rc = y_flat, r_max - r_fillet
    dy, dr = y_end - yc, r_end - rc
    dist = math.hypot(dy, dr)
    theta_tan = math.asin(r_fillet / dist) - math.atan2(dr, dy)

    pos_half: list[tuple[float, float]] = [(y_flat, r_max)]
    for k in range(1, fillet_steps + 1):
        t = theta_tan * k / fillet_steps
        pos_half.append((yc + r_fillet * math.sin(t), rc + r_fillet * math.cos(t)))
    pos_half.append((y_end, r_end))

    neg_half = [(-y, r) for y, r in reversed(pos_half)]
    return tuple(neg_half + pos_half)


def stock_roller_lean_reach_m(lean_deg: float, *, cylinder: bool = False) -> float:
    """Return vertical reach below the caster axle at a given lateral chassis lean angle (deg)."""
    rad = math.radians(abs(float(lean_deg)))
    if cylinder:
        return STOCK_ROLLER_RADIUS_M * math.cos(rad) + (0.5 * STOCK_ROLLER_WIDTH_M) * math.sin(rad)
    pts = stock_roller_contour_points(fillet_steps=16)
    return max(r * math.cos(rad) + abs(y) * math.sin(rad) for y, r in pts)


def stock_roller_mesh_arrays(
    segments: int = 48, fillet_steps: int = 8
) -> tuple[np.ndarray, np.ndarray]:
    """Build watertight revolved (vertices_m, faces) arrays for the STEP stock roller around Y-axis."""
    profile = stock_roller_contour_points(fillet_steps=fillet_steps)
    angles = np.linspace(0.0, math.tau, segments, endpoint=False)
    ca = np.cos(angles)
    sa = np.sin(angles)

    verts: list[tuple[float, float, float]] = []
    # South/north pole end-cap centers
    verts.append((0.0, profile[0][0], 0.0))
    verts.append((0.0, profile[-1][0], 0.0))
    ring_start = 2
    for y_m, r_m in profile:
        for c, s in zip(ca, sa):
            verts.append((r_m * float(c), y_m, r_m * float(s)))

    faces: list[tuple[int, int, int]] = []
    n_rings = len(profile)
    # Negative-Y end cap (outward normal -Y)
    for j in range(segments):
        jn = (j + 1) % segments
        faces.append((0, ring_start + j, ring_start + jn))
    # Side surface quads split into triangles (outward radial normal)
    for i in range(n_rings - 1):
        r0 = ring_start + i * segments
        r1 = ring_start + (i + 1) * segments
        for j in range(segments):
            jn = (j + 1) % segments
            faces.append((r0 + j, r1 + j, r1 + jn))
            faces.append((r0 + j, r1 + jn, r0 + jn))
    # Positive-Y end cap (outward normal +Y)
    last_ring = ring_start + (n_rings - 1) * segments
    for j in range(segments):
        jn = (j + 1) % segments
        faces.append((1, last_ring + jn, last_ring + j))

    return np.asarray(verts, dtype=np.float64), np.asarray(faces, dtype=np.int32)


def stock_roller_mesh_trimesh(segments: int = 48, fillet_steps: int = 8):
    """Return convex `trimesh.Trimesh` for the STEP Solid 27 stock roller (lazy trimesh import)."""
    import trimesh

    verts, faces = stock_roller_mesh_arrays(segments=segments, fillet_steps=fillet_steps)
    mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
    return mesh.convex_hull


def stock_roller_stl_bytes(segments: int = 48, fillet_steps: int = 8) -> bytes:
    """Serialize the STEP Solid 27 stock roller mesh as deterministic binary STL (zero trimesh dependency)."""
    import struct

    verts, faces = stock_roller_mesh_arrays(segments=segments, fillet_steps=fillet_steps)
    header = b"OpenMBot STEP Solid 27 crowned stock roller (m)".ljust(80, b"\x00")[:80]
    chunks = [header, struct.pack("<I", len(faces))]
    for i0, i1, i2 in faces:
        v0, v1, v2 = verts[i0], verts[i1], verts[i2]
        n = np.cross(v1 - v0, v2 - v0)
        ln = float(np.linalg.norm(n))
        if ln > 1e-15:
            n = n / ln
        else:
            n = np.zeros(3)
        chunks.append(
            struct.pack(
                "<12fH",
                float(n[0]), float(n[1]), float(n[2]),
                float(v0[0]), float(v0[1]), float(v0[2]),
                float(v1[0]), float(v1[1]), float(v1[2]),
                float(v2[0]), float(v2[1]), float(v2[2]),
                0,
            )
        )
    return b"".join(chunks)
BALL_CASTER_BALL_MASS_KG: float = (4.0 / 3.0) * math.pi * (BALL_CASTER_RADIUS_M ** 3) * POM_DENSITY_KG_M3
BALL_CASTER_BALL_INERTIA_KG_M2: float = 0.4 * BALL_CASTER_BALL_MASS_KG * (BALL_CASTER_RADIUS_M ** 2)

# Measured from cad/wheels/mbot2_ball_caster_{left,right}.stl @ 92% FDM PETG (1168.4 kg/m^3)
HOUSING_PETG_MASS_KG: float = 0.01390425
HOUSING_PETG_COM_M: tuple[float, float, float] = (0.0464626, 0.0, -0.0130594)
HOUSING_PETG_TENSOR_KG_M2: tuple[float, float, float, float, float, float] = (
    1.3199595e-6, 3.3313718e-6, 3.5318117e-6, 0.0, -1.7597310e-8, 0.0,
)

# 2x M3x30 socket screws + locknuts at X = 0.0275 & 0.0610, Z = -0.0185, span Y in [-0.015, +0.015]
_M3_SINGLE_MASS_KG: float = 0.00215
_M3_L_M: float = 0.030
_M3_I_TRANS: float = _M3_SINGLE_MASS_KG * (_M3_L_M ** 2) / 12.0
_M3_I_AXIAL: float = 0.5 * _M3_SINGLE_MASS_KG * (0.0018 ** 2)
_M3_FRONT = MassProperties(
    _M3_SINGLE_MASS_KG, (0.0610, 0.0, -0.0185),
    (_M3_I_TRANS, _M3_I_AXIAL, _M3_I_TRANS, 0.0, 0.0, 0.0),
)
_M3_REAR = MassProperties(
    _M3_SINGLE_MASS_KG, (0.0275, 0.0, -0.0185),
    (_M3_I_TRANS, _M3_I_AXIAL, _M3_I_TRANS, 0.0, 0.0, 0.0),
)

BALL_CASTER_HOUSING_COMPONENT = combine((
    MassProperties(HOUSING_PETG_MASS_KG, HOUSING_PETG_COM_M, HOUSING_PETG_TENSOR_KG_M2),
    _M3_FRONT,
    _M3_REAR,
))

# Exact 4 upper oblique bearing facet unit vectors (ball center -> PETG facet, base_link frame).
# Derived directly from generate_ball_caster.py: angle in {60, 120} deg in XZ, lateral slope = 0.42.
_FACET_SLOPE: float = 0.42
_FACET_NORM: float = math.hypot(1.0, _FACET_SLOPE)
FACET_UNIT_VECTORS: np.ndarray = np.array(
    [
        [math.cos(math.radians(a)) / _FACET_NORM, s_y * _FACET_SLOPE / _FACET_NORM, math.sin(math.radians(a)) / _FACET_NORM]
        for a in (60.0, 120.0)
        for s_y in (1.0, -1.0)
    ],
    dtype=np.float64,
)  # shape (4, 3): [ux, uy, uz] = (+/-0.4610, +/-0.3872, +0.7985)

# Conservative housing underside collision boxes (center_m, half_extents_m) in base_link frame
# matching PROFILE in cad/wheels/generate_ball_caster.py:
#   - Rear/front capture lips down to Z = -27.25 mm (X = 30..33 and 54..57, |Y| <= 12 mm)
#   - Upper beveled shell & M3 ears (X = 23..65, Z = -22.25..-3.0, |Y| <= 12 mm)
HOUSING_COLLISION_BOXES: tuple[tuple[str, tuple[float, float, float], tuple[float, float, float]], ...] = (
    ("caster_housing_body", (0.0440, 0.0, -0.012625), (0.0210, 0.0120, 0.009625)),
    ("caster_housing_lip_rear", (0.0315, 0.0, -0.02475), (0.0015, 0.0120, 0.0025)),
    ("caster_housing_lip_front", (0.0555, 0.0, -0.02475), (0.0015, 0.0120, 0.0025)),
)

# Material / lubrication presets for internal PETG-on-POM cup friction (pending bench tribology)
CUP_FRICTION_PRESETS: Mapping[str, float] = {
    "ptfe_lubed": 0.10,    # dry PTFE or silicone smear on the 4 PETG bearing facets
    "dry_petg_pom": 0.18,  # nominal clean dry PETG on polished POM/Acetal
    "rough_dry": 0.26,     # conservative upper bound (rough layer ridges / unlubed)
}


@dataclass(frozen=True)
class BallCasterPhysicsParams:
    """Physical parameters for the Ø25.0 mm POM ball caster internal bearing & contact model."""

    name: str = "dry_petg_pom"
    center_m: tuple[float, float, float] = BALL_CASTER_CENTER_M
    radius_m: float = BALL_CASTER_RADIUS_M
    ball_mass_kg: float = BALL_CASTER_BALL_MASS_KG
    cup_mu: float = 0.18              # Coulomb friction coefficient between POM ball & PETG facets
    cup_viscous_nms_rad: float = 2e-6 # Tiny viscous stabilizer for smooth low-speed integration
    v_reg_m_s: float = 0.003          # Slip-velocity regularization (3 mm/s -> crisp dry Coulomb)
    ground_mu: float = 0.45           # Nominal POM-on-floor/PVC friction (overridden by pair friction)
    # Hertzian/membrane stiffness boost vs Ø16 mm stock roller on soft PVC (~(25/16)^0.5 = 1.25x)
    membrane_stiffness_scale: float = 1.25
    housing_lip_z_m: float = -0.02725

    def __post_init__(self) -> None:
        if self.radius_m <= 0.0 or self.ball_mass_kg <= 0.0:
            raise ValueError("radius_m and ball_mass_kg must be positive")
        if self.cup_mu < 0.0 or self.cup_viscous_nms_rad < 0.0 or self.v_reg_m_s <= 0.0:
            raise ValueError("cup_mu >= 0, cup_viscous >= 0, and v_reg_m_s > 0 required")

    @classmethod
    def preset(cls, name: str = "dry_petg_pom") -> "BallCasterPhysicsParams":
        if name not in CUP_FRICTION_PRESETS:
            raise KeyError(f"Unknown ball caster preset {name!r}; expected one of {sorted(CUP_FRICTION_PRESETS)}")
        return cls(name=name, cup_mu=CUP_FRICTION_PRESETS[name])

    @property
    def effective_rolling_mu_forward(self) -> float:
        """Exact effective rolling friction mu_eff = |tau_y| / (R * F_z) for pure forward roll."""
        ux, _, uz = FACET_UNIT_VECTORS[0]
        return self.cup_mu * math.hypot(ux, uz) / uz  # 1.1547 * cup_mu

    @property
    def effective_rolling_mu_lateral(self) -> float:
        """Exact effective rolling friction mu_eff = |tau_x| / (R * F_z) for pure lateral/yaw roll."""
        _, uy, uz = FACET_UNIT_VECTORS[0]
        return self.cup_mu * math.hypot(uy, uz) / uz  # 1.1114 * cup_mu

    @property
    def effective_spin_mu_vertical(self) -> float:
        """Exact effective vertical spin resistance |tau_z| / (R * F_z) for pure drilling spin."""
        ux, uy, uz = FACET_UNIT_VECTORS[0]
        return self.cup_mu * math.hypot(ux, uy) / uz  # 0.7540 * cup_mu


def ball_caster_links() -> dict[str, MassProperties]:
    """Return exact robot link MassProperties with stock caster replaced by the Ø25 mm POM ball caster."""
    caster_ball = MassProperties(
        BALL_CASTER_BALL_MASS_KG,
        BALL_CASTER_CENTER_M,
        (BALL_CASTER_BALL_INERTIA_KG_M2,) * 3 + (0.0,) * 3,
    )
    excluded = {"left_rim_tire_hub_screw", "right_rim_tire_hub_screw", "cad_caster_roller", "caster_mount"}
    fixed_parts = [part for name, part in COMPONENTS.items() if name not in excluded]
    fixed_parts.append(BALL_CASTER_HOUSING_COMPONENT)
    base = combine(fixed_parts)
    return {
        "base_link": base,
        "left_wheel": COMPONENTS["left_rim_tire_hub_screw"].in_link_frame((0.0, spec.HALF_TRACK_M, 0.0)),
        "right_wheel": COMPONENTS["right_rim_tire_hub_screw"].in_link_frame((0.0, -spec.HALF_TRACK_M, 0.0)),
        "caster_link": caster_ball.in_link_frame(BALL_CASTER_CENTER_M),
    }


def ball_caster_assembled() -> MassProperties:
    """Combined assembled MassProperties of mBot2 equipped with the Ø25 mm POM ball caster."""
    links = ball_caster_links()
    parts = [
        links["base_link"],
        COMPONENTS["left_rim_tire_hub_screw"],
        COMPONENTS["right_rim_tire_hub_screw"],
        MassProperties(
            BALL_CASTER_BALL_MASS_KG,
            BALL_CASTER_CENTER_M,
            (BALL_CASTER_BALL_INERTIA_KG_M2,) * 3 + (0.0,) * 3,
        ),
    ]
    return combine(parts)


def solve_facet_loads(load_on_cup_local: np.ndarray) -> tuple[np.ndarray, float]:
    """Solve unilateral normal loads N_i >= 0 on the 4 upper PETG bearing facets (+ lower lip fallback).

    Parameters
    ----------
    load_on_cup_local : array_like, shape (3,)
        Net external contact force transmitted by the ball INTO the housing, expressed in
        the robot `base_link` frame (N). Under normal floor support, F_z > 0 (pushing ball up
        into the 4 upper oblique facets).

    Returns
    -------
    facet_loads_n : ndarray, shape (4,)
        Non-negative normal forces (N) on the 4 upper oblique PETG facets.
    lip_load_n : float
        Non-negative normal force (N) on the lower capture lips when F_z < 0 (inverted capture).
    """
    f = np.asarray(load_on_cup_local, dtype=np.float64).reshape(3)
    if float(np.linalg.norm(f)) < 1e-12:
        return np.zeros(4, dtype=np.float64), 0.0

    # Inverted / downward pull on ball: supported by lower capture lips rather than upper facets
    if f[2] <= 0.0:
        return np.zeros(4, dtype=np.float64), float(np.linalg.norm(f))

    # Exact closed-form elastic equal-stiffness compliance projection onto the 4 symmetric facets:
    # A = U^T U = diag(4 ux^2, 4 uy^2, 4 uz^2) is diagonal; check if all 4 facets are in compression.
    u = FACET_UNIT_VECTORS  # (4, 3)
    diag_a = np.sum(u * u, axis=0)  # (3,)
    n_all = u @ (f / diag_a)
    if np.all(n_all >= 0.0):
        return n_all, 0.0

    # Active-set non-negative least squares over the 4 facets (exact, zero scipy dependency!)
    # Minimize ||U^T n - f||_2^2 subject to n >= 0 by checking non-empty subsets of size 1..3.
    best_err = float("inf")
    best_n = np.zeros(4, dtype=np.float64)
    for mask in range(1, 15):
        idx = [i for i in range(4) if (mask >> i) & 1]
        sub_u = u[idx]  # (k, 3)
        gram = sub_u @ sub_u.T  # (k, k)
        rhs = sub_u @ f         # (k,)
        try:
            sol = np.linalg.solve(gram, rhs)
        except np.linalg.LinAlgError:
            continue
        if np.all(sol >= -1e-12):
            sol = np.maximum(sol, 0.0)
            res = sub_u.T @ sol - f
            err = float(res @ res)
            if err < best_err:
                best_err = err
                best_n = np.zeros(4, dtype=np.float64)
                best_n[idx] = sol
    return best_n, 0.0


def cup_friction_torque(
    omega_rel_local: np.ndarray,
    load_on_cup_local: np.ndarray,
    params: BallCasterPhysicsParams | None = None,
) -> tuple[np.ndarray, dict]:
    """Compute the exact passive 3D resisting torque of the PETG cup ON the POM ball (base_link frame).

    Guarantees strict energy passivity: dot(omega_rel_local, tau_on_ball) <= 0 for all inputs.
    Applying +tau_on_ball to the ball body and -tau_on_ball to the chassis conserves angular momentum.
    """
    p = params or BallCasterPhysicsParams()
    w = np.asarray(omega_rel_local, dtype=np.float64).reshape(3)
    f = np.asarray(load_on_cup_local, dtype=np.float64).reshape(3)

    facet_loads, lip_load = solve_facet_loads(f)
    tau = np.zeros(3, dtype=np.float64)

    # 1. Exact Coulomb friction across the 4 upper oblique bearing facets
    for i in range(4):
        ni = float(facet_loads[i])
        if ni <= 0.0:
            continue
        r_i = p.radius_m * FACET_UNIT_VECTORS[i]
        v_i = np.cross(w, r_i)  # guaranteed tangent to facet i (v_i . u_i == 0)
        speed = float(np.linalg.norm(v_i))
        f_fric = -(p.cup_mu * ni / math.hypot(speed, p.v_reg_m_s)) * v_i
        tau += np.cross(r_i, f_fric)

    # 2. Lower capture lip drag if inverted (ball resting on lower lip ring at Z = Z_lip)
    if lip_load > 0.0:
        w_norm = float(np.linalg.norm(w))
        lip_r = p.radius_m * 0.92
        tau -= (p.cup_mu * lip_load * lip_r / math.hypot(w_norm * lip_r, p.v_reg_m_s)) * (w * lip_r)

    # 3. Tiny viscous damping for smooth numerical integration at zero load
    tau -= p.cup_viscous_nms_rad * w

    power_w = float(np.dot(w, tau))  # strictly <= 0.0 (passive dissipation!)
    w_mag = float(np.linalg.norm(w))
    f_mag = float(np.linalg.norm(f))
    eff_mu = (
        float(np.linalg.norm(tau)) / (p.radius_m * f_mag)
        if f_mag > 1e-9
        else 0.0
    )
    info = {
        "facet_loads_n": [round(float(x), 5) for x in facet_loads],
        "lip_load_n": round(float(lip_load), 5),
        "sum_facet_loads_n": round(float(np.sum(facet_loads)), 5),
        "wedge_factor": round(float(np.sum(facet_loads) / f[2]), 4) if f[2] > 1e-9 else 0.0,
        "effective_rolling_mu": round(eff_mu, 4),
        "dissipated_power_w": round(-power_w, 6),
        "omega_rel_rad_s": round(w_mag, 4),
    }
    return tau, info


def rolling_regime_analysis(
    ground_mu: float,
    params: BallCasterPhysicsParams | None = None,
    normal_load_n: float | None = None,
) -> dict:
    """Predict whether the Ø25 mm POM ball rolls or slides on a given surface vs stock fixed roller."""
    p = params or BallCasterPhysicsParams()
    if normal_load_n is None:
        # Static flat-floor caster load from assembled CoM & lever arm
        asm = ball_caster_assembled()
        normal_load_n = 9.81 * asm.mass_kg * (asm.centroid_m[0] / p.center_m[0])

    mu_fwd = p.effective_rolling_mu_forward
    mu_lat = p.effective_rolling_mu_lateral
    rolls_fwd = bool(ground_mu > mu_fwd)
    rolls_lat = bool(ground_mu > mu_lat)

    # Net horizontal drag force at ground patch = min(ground_mu, mu_eff) * F_n
    ball_fwd_drag_n = min(ground_mu, mu_fwd) * normal_load_n
    ball_lat_drag_n = min(ground_mu, mu_lat) * normal_load_n

    # Stock fixed-axis plastic roller (axle along Y: rolls freely forward ~0.04, scrubs laterally at full ground_mu!)
    stock_asm_load_n = 9.81 * 0.547 * (0.020 / spec.CASTER_X_M)
    stock_fwd_drag_n = min(ground_mu, 0.04) * stock_asm_load_n
    stock_lat_drag_n = ground_mu * stock_asm_load_n

    # Yaw resisting torque around robot axle midpoint (drag * caster_x)
    ball_yaw_torque_nm = ball_lat_drag_n * p.center_m[0]
    stock_yaw_torque_nm = stock_lat_drag_n * spec.CASTER_X_M
    yaw_reduction_factor = stock_yaw_torque_nm / max(1e-9, ball_yaw_torque_nm)

    return {
        "preset": p.name,
        "cup_mu": p.cup_mu,
        "ground_mu": ground_mu,
        "normal_load_n": round(normal_load_n, 4),
        "mu_eff_forward": round(mu_fwd, 4),
        "mu_eff_lateral": round(mu_lat, 4),
        "rolls_forward": rolls_fwd,
        "rolls_lateral": rolls_lat,
        "ball_fwd_drag_n": round(ball_fwd_drag_n, 4),
        "ball_lat_drag_n": round(ball_lat_drag_n, 4),
        "stock_fwd_drag_n": round(stock_fwd_drag_n, 4),
        "stock_lat_drag_n": round(stock_lat_drag_n, 4),
        "ball_yaw_torque_nm": round(ball_yaw_torque_nm, 5),
        "stock_yaw_torque_nm": round(stock_yaw_torque_nm, 5),
        "yaw_torque_reduction_x": round(yaw_reduction_factor, 2),
    }
