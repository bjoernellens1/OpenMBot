#!/usr/bin/env python3
"""Parametric generator for ultralight, rigid, single-pause PETG + TPU 95A mBot2 wheels.

Audit-hardened revision (incorporating all Codex gpt-6.3-astra P0/P1/P2 findings):
- P0.1 Stock Hub Interface: Matches the MBOT2.STEP plastic wheel rim through-hole grid
  (15.84 mm square = +/-7.92 mm, plus 31.68 mm cross BCD) with Ø4.4 mm clearance holes for
  through-bolted M4x20 screws + nuts + washers (6 mm printed core + 8 mm stock rim = 14 mm
  stack; stock tires removed) and a Ø10.5 mm center shaft-screw clearance bore (bolt-centered
  registration; the STEP Ø10.2 mm hub feature is a 0.8 mm recess, not a protruding boss).
- P0.2 Rim Fastener Clearance: Moves all 6 M3 rim clamp stations inward to 5.8 mm radial
  distance from bolt centerline to the TPU inner wall (full clearance for Ø5.5 mm socket
  head, Ø6.35 mm hex nut across corners, washer, and tool; uses M3x10 screws + nuts).
- P1.5 Wider Tire Crown: Widens flat outer TPU crown from 0.4 mm to 1.0 mm per half
  (2.0 mm combined full-radius tread contact, 12.0 mm total assembled width) with finer
  288-segment smoothness and clean smooth-tread default (optional subtle sipes).
- P1.6 Reflection-Symmetric Kinematic Two-Pin Alignment: Places the 2 diametrically opposite
  tight locating pin holes (Ø1.85 mm for 1.75 mm filament) on the Y reflection axis (90 deg
  and 270 deg, k in (1, 4)) and relieves the other 4 holes to Ø2.15 mm, so flipping two
  identical halves face-to-face aligns 8/8 M4 holes, 6/6 M3 holes, and 2/2 tight pins!
- Strictly watertight, positive-volume, single-pause M600 at Z = 3.00 mm, <= 45.0 deg overhang.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np
import shapely
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
import trimesh


PETG_DENSITY_G_CM3 = 1.27
TPU_DENSITY_G_CM3 = 1.21

# Traceable MBOT2.STEP stock plastic wheel rim interface constants (mm)
STEP_HUB_SQUARE_HALF_MM = 7.920    # 15.839 mm square side (7.920 mm pitch)
STEP_HUB_CROSS_R_MM = 15.840       # 31.679 mm cross BCD
STEP_HUB_BOSS_OD_MM = 10.20        # Stock center locating boss OD
STEP_RIM_THICKNESS_MM = 8.00       # Stock rim thickness at M4 clearance holes
STEP_RIM_OUTBOARD_Y_MM = 61.00     # Stock rim outboard face |Y|


@dataclass(frozen=True)
class WheelSpec:
    name: str
    od_mm: float = 204.0           # 204 mm fits 210x250 / 220x220 beds; 220 mm fits 256x256 beds
    petg_z_mm: float = 3.0         # PETG thickness per half (assembled core = 6.0 mm)
    tpu_flare_z_mm: float = 2.0    # Exact 45 deg flare -> 2.0 mm radial flare, zero overhang > 45 deg
    tpu_crown_z_mm: float = 1.0    # 1.0 mm flat crown per half -> 2.0 mm combined full-radius tread width (P1.5)
    rim_radial_mm: float = 5.6     # PETG structural rim radial width
    tpu_inset_mm: float = 0.6      # TPU inner wall inset from PETG rim inner edge -> 5.0 mm weld land
    hub_od_mm: float = 43.0        # Hub OD clearing 15.84 mm square & 31.68 mm BCD M4 holes
    hub_bore_mm: float = 10.5      # Ø10.5 mm locating bore (+0.15 mm radial registration on Ø10.2 mm STEP boss, P0.1)
    m4_hole_d_mm: float = 4.4      # Ø4.4 mm clearance covering both 15.84 mm STEP & 16.0 mm Makeblock grid
    spoke_w_mm: float = 2.4        # Solid perimeter truss struts (3 perimeters @ 0.40-0.42 mm)
    mid_ring_w_mm: float = 2.2     # Intermediate anti-buckling ring radial width
    n_sectors: int = 6             # 6 V-truss pairs = 12 tangential struts + 6 rim clamp bosses
    rim_bolt_inset_mm: float = 5.2 # Bolt center 5.2 mm inside r_petg_in -> 5.8 mm clear to TPU wall (P0.2!)
    rim_boss_r_mm: float = 4.2     # Ø8.4 mm boss around Ø3.2 mm M3 hole -> 2.6 mm radial ligament
    n_tread_sipes: int = 0         # Smooth high-contact crown default (avoids 280 Hz faceted vibration, P1.5)
    sipe_depth_mm: float = 0.0
    n_circle_pts: int = 288        # Smooth 1.25 deg circular resolution (divisible by 48 and 6)

    @property
    def r_out(self) -> float:
        return self.od_mm / 2.0

    @property
    def r_petg_out(self) -> float:
        return self.r_out - self.tpu_flare_z_mm

    @property
    def r_petg_in(self) -> float:
        return self.r_petg_out - self.rim_radial_mm

    @property
    def r_tpu_in(self) -> float:
        return self.r_petg_in + self.tpu_inset_mm

    @property
    def r_rim_bolt(self) -> float:
        return self.r_petg_in - self.rim_bolt_inset_mm

    @property
    def r_mid(self) -> float:
        return 0.56 * self.r_petg_in

    @property
    def total_half_z_mm(self) -> float:
        return self.petg_z_mm + self.tpu_flare_z_mm + self.tpu_crown_z_mm


def _circle_ring(r: float, n: int, cx: float = 0.0, cy: float = 0.0) -> np.ndarray:
    ang = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    return np.column_stack([cx + r * np.cos(ang), cy + r * np.sin(ang)])


def _tread_ring(r_base: float, n: int, n_sipes: int, depth: float) -> np.ndarray:
    ang = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    if depth <= 0.0 or n_sipes <= 0:
        r = np.full(n, r_base)
    else:
        wave = np.cos(n_sipes * ang)
        indent = np.clip((wave - 0.72) / (1.0 - 0.72), 0.0, 1.0)
        r = r_base - depth * indent
    return np.column_stack([r * np.cos(ang), r * np.sin(ang)])


def build_petg_2d_polygon(spec: WheelSpec) -> tuple[Polygon, Polygon]:
    """Build exact 2D PETG structural truss polygon and TPU base weld annulus."""
    n_c = spec.n_circle_pts
    outer_pts = _circle_ring(spec.r_petg_out, n_c)
    tpu_in_pts = _circle_ring(spec.r_tpu_in, n_c)
    petg_in_pts = _circle_ring(spec.r_petg_in, n_c)

    rim = Polygon(outer_pts, [petg_in_pts[::-1]])
    hub = Point(0.0, 0.0).buffer(spec.hub_od_mm / 2.0, quad_segs=32)
    mid_ring = Point(0.0, 0.0).buffer(spec.r_mid + spec.mid_ring_w_mm / 2.0, quad_segs=48).difference(
        Point(0.0, 0.0).buffer(spec.r_mid - spec.mid_ring_w_mm / 2.0, quad_segs=48)
    )

    spokes = []
    bosses = []
    rim_bolt_holes = []
    dowel_holes = []

    r_hub_attach = spec.hub_od_mm / 2.0 - 2.0
    r_rim_attach = spec.r_petg_in + 1.5
    r_rim_boss = spec.r_rim_bolt
    half_sw = spec.spoke_w_mm / 2.0

    for k in range(spec.n_sectors):
        theta_apex = (2.0 * math.pi * k) / spec.n_sectors
        theta_mid = theta_apex + math.pi / spec.n_sectors

        # V-pair connects hub tangentially through the inward-shifted M3 rim boss out to the structural rim
        px_rim = r_rim_attach * math.cos(theta_apex)
        py_rim = r_rim_attach * math.sin(theta_apex)
        bx = r_rim_boss * math.cos(theta_apex)
        by = r_rim_boss * math.sin(theta_apex)
        # Radial bridge tying the inward-shifted rim boss cleanly to the outer PETG rim
        spokes.append(LineString([(bx, by), (px_rim, py_rim)]).buffer(2.2, cap_style=1))
        for sgn in (-1.0, 1.0):
            th_h = theta_apex + sgn * math.radians(36.0)
            px_h = r_hub_attach * math.cos(th_h)
            py_h = r_hub_attach * math.sin(th_h)
            spokes.append(LineString([(px_h, py_h), (bx, by)]).buffer(half_sw, cap_style=1))

        # Rim M3 clamp boss cleanly clear of TPU inner wall (5.8 mm axis-to-TPU clearance, P0.2)
        bosses.append(Point(bx, by).buffer(spec.rim_boss_r_mm, quad_segs=16))
        rim_bolt_holes.append(Point(bx, by).buffer(1.60, quad_segs=16))  # Ø3.2 mm M3 clearance

        # Reflection-symmetric kinematic 2-pin locating on intermediate ring (P1.6):
        # k in (1, 4) -> 90 deg & 270 deg lie directly on the Y reflection axis, so flipping
        # two identical halves face-to-face aligns BOTH tight Ø1.85 mm pins + all 8 M4 + all 6 M3!
        dx = spec.r_mid * math.cos(theta_mid)
        dy = spec.r_mid * math.sin(theta_mid)
        bosses.append(Point(dx, dy).buffer(2.8, quad_segs=12))
        pin_r = 0.925 if k in (1, 4) else 1.075
        dowel_holes.append(Point(dx, dy).buffer(pin_r, quad_segs=12))

    inner_truss = unary_union([hub, mid_ring, *spokes, *bosses])
    inner_truss = inner_truss.buffer(2.2, quad_segs=12).buffer(-2.2, quad_segs=12)
    inner_truss = inner_truss.intersection(Point(0.0, 0.0).buffer(spec.r_petg_out - 0.8, quad_segs=48))
    body = unary_union([rim, inner_truss])

    # Subtract locating center bore + STEP-matched M4 through-bolt patterns (P0.1) + rim & dowel holes
    holes = [Point(0.0, 0.0).buffer(spec.hub_bore_mm / 2.0, quad_segs=24)]
    r_m4 = spec.m4_hole_d_mm / 2.0
    for sx in (-STEP_HUB_SQUARE_HALF_MM, STEP_HUB_SQUARE_HALF_MM):
        for sy in (-STEP_HUB_SQUARE_HALF_MM, STEP_HUB_SQUARE_HALF_MM):
            holes.append(Point(sx, sy).buffer(r_m4, quad_segs=16))
    for px, py in (
        (STEP_HUB_CROSS_R_MM, 0.0), (-STEP_HUB_CROSS_R_MM, 0.0),
        (0.0, STEP_HUB_CROSS_R_MM), (0.0, -STEP_HUB_CROSS_R_MM),
    ):
        holes.append(Point(px, py).buffer(r_m4, quad_segs=16))
    holes.extend(rim_bolt_holes)
    holes.extend(dowel_holes)

    petg_poly = body.difference(unary_union(holes))
    assert isinstance(petg_poly, Polygon), f"Expected single Polygon, got {type(petg_poly)}"

    outer_pts = np.round(outer_pts, 4)
    tpu_in_pts = np.round(tpu_in_pts, 4)
    petg_poly = shapely.set_precision(petg_poly, 1e-4)
    petg_poly = Polygon(outer_pts, [np.round(np.asarray(interior.coords), 4) for interior in petg_poly.interiors])
    tpu_base_poly = Polygon(outer_pts, [tpu_in_pts[::-1]])
    return petg_poly, tpu_base_poly


def _triangulate_polygon_2d(poly: Polygon) -> tuple[np.ndarray, np.ndarray]:
    cdt = shapely.constrained_delaunay_triangles(poly)
    verts_map: dict[tuple[float, float], int] = {}
    verts: list[tuple[float, float]] = []
    faces: list[tuple[int, int, int]] = []

    for tri in cdt.geoms:
        coords = list(tri.exterior.coords)[:3]
        idx = []
        for x, y in coords:
            key = (round(float(x), 4), round(float(y), 4))
            vid = verts_map.get(key)
            if vid is None:
                vid = len(verts)
                verts_map[key] = vid
                verts.append(key)
            idx.append(vid)
        x0, y0 = verts[idx[0]]
        x1, y1 = verts[idx[1]]
        x2, y2 = verts[idx[2]]
        area2 = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0)
        if area2 < 0.0:
            idx[1], idx[2] = idx[2], idx[1]
        if abs(area2) > 1e-10:
            faces.append((idx[0], idx[1], idx[2]))

    return np.asarray(verts, dtype=np.float64), np.asarray(faces, dtype=np.int64)


def _extrude_wall_ring(ring_xy: np.ndarray, z0: float, z1: float, outward_ccw: bool) -> tuple[np.ndarray, np.ndarray]:
    pts = np.round(np.asarray(ring_xy, dtype=np.float64), 4)
    if np.allclose(pts[0], pts[-1]):
        pts = pts[:-1]
    x, y = pts[:, 0], pts[:, 1]
    signed_area = 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
    if (signed_area > 0.0) != outward_ccw:
        pts = pts[::-1]
    n = len(pts)
    verts = np.vstack([
        np.column_stack([pts, np.full(n, z0)]),
        np.column_stack([pts, np.full(n, z1)]),
    ])
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces.append((i, j, n + j))
        faces.append((i, n + j, n + i))
    return verts, np.asarray(faces, dtype=np.int64)


def _loft_rings(ring0_xy: np.ndarray, z0: float, ring1_xy: np.ndarray, z1: float, outward_ccw: bool = True) -> tuple[np.ndarray, np.ndarray]:
    assert len(ring0_xy) == len(ring1_xy)
    n = len(ring0_xy)
    r0 = ring0_xy if outward_ccw else ring0_xy[::-1]
    r1 = ring1_xy if outward_ccw else ring1_xy[::-1]
    verts = np.vstack([
        np.column_stack([r0, np.full(n, z0)]),
        np.column_stack([r1, np.full(n, z1)]),
    ])
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces.append((i, j, n + j))
        faces.append((i, n + j, n + i))
    return verts, np.asarray(faces, dtype=np.int64)


def build_wheel_half_mesh(spec: WheelSpec) -> tuple[trimesh.Trimesh, dict]:
    """Generate a strictly watertight, manifold single-half PETG + TPU wheel mesh."""
    petg_poly, tpu_base_poly = build_petg_2d_polygon(spec)
    z0 = 0.0
    z_pause = spec.petg_z_mm
    z_flare = z_pause + spec.tpu_flare_z_mm
    z_top = spec.total_half_z_mm

    all_verts: list[np.ndarray] = []
    all_faces: list[np.ndarray] = []
    offset = 0

    def add_part(v: np.ndarray, f: np.ndarray) -> None:
        nonlocal offset
        all_verts.append(v)
        all_faces.append(f + offset)
        offset += len(v)

    # 1. Bottom cap (Z = 0.0, -Z normal)
    v2, f2 = _triangulate_polygon_2d(petg_poly)
    add_part(np.column_stack([v2, np.full(len(v2), z0)]), f2[:, [0, 2, 1]])

    # 2. PETG outer wall + interior hole walls (Z = 0.0 -> z_pause)
    v_ext, f_ext = _extrude_wall_ring(np.asarray(petg_poly.exterior.coords), z0, z_pause, outward_ccw=True)
    add_part(v_ext, f_ext)
    for interior in petg_poly.interiors:
        v_in, f_in = _extrude_wall_ring(np.asarray(interior.coords), z0, z_pause, outward_ccw=False)
        add_part(v_in, f_in)

    # 3. Exposed PETG top cap at Z = z_pause (exact difference without internal coplanar faces)
    n_c = spec.n_circle_pts
    tpu_in_ring = np.round(_circle_ring(spec.r_tpu_in, n_c), 4)
    exposed_petg_top = Polygon(tpu_in_ring, [np.round(np.asarray(interior.coords), 4) for interior in petg_poly.interiors])
    vt2, ft2 = _triangulate_polygon_2d(exposed_petg_top)
    add_part(np.column_stack([vt2, np.full(len(vt2), z_pause)]), ft2)

    # 4. TPU inner cylindrical wall (Z = z_pause -> z_top)
    v_tin, f_tin = _loft_rings(tpu_in_ring, z_pause, tpu_in_ring, z_top, outward_ccw=False)
    add_part(v_tin, f_tin)

    # 5. TPU outer 45-degree flared wall (Z = z_pause -> z_flare)
    ring_base = np.round(_circle_ring(spec.r_petg_out, n_c), 4)
    ring_crown = np.round(_tread_ring(spec.r_out, n_c, spec.n_tread_sipes, spec.sipe_depth_mm), 4)
    v_fl, f_fl = _loft_rings(ring_base, z_pause, ring_crown, z_flare, outward_ccw=True)
    add_part(v_fl, f_fl)

    # 6. TPU cylindrical outer crown wall (Z = z_flare -> z_top, 1.0 mm per half -> 2.0 mm assembled!)
    v_cr, f_cr = _loft_rings(ring_crown, z_flare, ring_crown, z_top, outward_ccw=True)
    add_part(v_cr, f_cr)

    # 7. TPU top annulus cap at Z = z_top
    v_tcap = np.vstack([
        np.column_stack([tpu_in_ring, np.full(n_c, z_top)]),
        np.column_stack([ring_crown, np.full(n_c, z_top)]),
    ])
    f_tcap = []
    for i in range(n_c):
        j = (i + 1) % n_c
        f_tcap.append((i, n_c + i, n_c + j))
        f_tcap.append((i, n_c + j, j))
    add_part(v_tcap, np.asarray(f_tcap, dtype=np.int64))

    verts = np.round(np.vstack(all_verts), 4)
    mesh = trimesh.Trimesh(vertices=verts, faces=np.vstack(all_faces), process=True)
    mesh.merge_vertices(digits_vertex=4)
    mesh.update_faces(mesh.nondegenerate_faces())
    trimesh.repair.fix_normals(mesh)

    # Exact STL volumes & inertia estimates (reporting BOTH 100% solid AND slicer estimate transparently!)
    petg_vol_solid_cm3 = (petg_poly.area * spec.petg_z_mm) * 1e-3
    total_vol_solid_cm3 = float(mesh.volume) * 1e-3
    tpu_vol_solid_cm3 = max(0.0, total_vol_solid_cm3 - petg_vol_solid_cm3)

    petg_mass_solid_g = petg_vol_solid_cm3 * PETG_DENSITY_G_CM3
    tpu_mass_solid_g = tpu_vol_solid_cm3 * TPU_DENSITY_G_CM3
    petg_mass_fdm_g = petg_mass_solid_g * 0.90
    tpu_mass_fdm_g = tpu_mass_solid_g * 0.82

    # Compute exact Z-axis rotational inertia of solid STL (in kg*m^2) using trimesh principal inertia
    mesh_kg_m = mesh.copy()
    mesh_kg_m.apply_scale(1e-3)  # mm -> m
    vol_m3 = float(mesh_kg_m.volume)
    avg_rho = ((petg_mass_fdm_g + tpu_mass_fdm_g) * 1e-3) / max(1e-12, vol_m3)
    mesh_kg_m.density = avg_rho
    iz_half_kgm2 = float(mesh_kg_m.moment_inertia[2, 2])
    iz_wheel_kgm2 = 2.0 * iz_half_kgm2

    tri_z = mesh.triangles_center[:, 2]
    normals = mesh.face_normals
    down_mask = (tri_z > 0.05) & (normals[:, 2] < -1e-4)
    max_overhang_deg = (
        float(np.degrees(np.arcsin(np.clip(np.abs(normals[down_mask, 2]), 0.0, 1.0))).max())
        if np.any(down_mask)
        else 0.0
    )

    # Effective assembled geometry when bolted to STEP stock rim outboard face (|Y| = 61 mm)
    inboard_tpu_y = STEP_RIM_OUTBOARD_Y_MM - spec.tpu_flare_z_mm - spec.tpu_crown_z_mm
    center_plane_y = STEP_RIM_OUTBOARD_Y_MM + spec.petg_z_mm
    outboard_tpu_y = STEP_RIM_OUTBOARD_Y_MM + 2.0 * spec.petg_z_mm + spec.tpu_flare_z_mm + spec.tpu_crown_z_mm

    stats = {
        "name": spec.name,
        "od_mm": spec.od_mm,
        "half_z_mm": spec.total_half_z_mm,
        "assembled_width_mm": round(2.0 * spec.total_half_z_mm, 2),
        "combined_full_radius_crown_mm": round(2.0 * spec.tpu_crown_z_mm, 2),
        "pause_z_mm": spec.petg_z_mm,
        "pause_layer_0p20mm": int(round(spec.petg_z_mm / 0.20)) + 1,
        "hub_bore_mm": spec.hub_bore_mm,
        "hub_square_mm": round(2.0 * STEP_HUB_SQUARE_HALF_MM, 3),
        "hub_cross_bcd_mm": round(2.0 * STEP_HUB_CROSS_R_MM, 3),
        "rim_bolt_radius_mm": round(spec.r_rim_bolt, 2),
        "rim_bolt_to_tpu_mm": round(spec.r_tpu_in - spec.r_rim_bolt, 2),
        "effective_track_on_stock_rim_mm": round(2.0 * center_plane_y, 2),
        "inboard_tpu_y_mm": round(inboard_tpu_y, 2),
        "outboard_tpu_y_mm": round(outboard_tpu_y, 2),
        "is_watertight": bool(mesh.is_watertight),
        "is_volume": bool(mesh.is_volume),
        "n_vertices": int(len(mesh.vertices)),
        "n_faces": int(len(mesh.faces)),
        "max_overhang_deg": round(max_overhang_deg, 2),
        "petg_tpu_bond_area_mm2": round(float(tpu_base_poly.area), 1),
        "half_petg_fdm_g": round(petg_mass_fdm_g, 1),
        "half_tpu_fdm_g": round(tpu_mass_fdm_g, 1),
        "half_petg_solid_g": round(petg_mass_solid_g, 1),
        "half_tpu_solid_g": round(tpu_mass_solid_g, 1),
        "half_total_fdm_g": round(petg_mass_fdm_g + tpu_mass_fdm_g, 1),
        "assembled_wheel_fdm_g": round(2.0 * (petg_mass_fdm_g + tpu_mass_fdm_g), 1),
        "assembled_wheel_solid_g": round(2.0 * (petg_mass_solid_g + tpu_mass_solid_g), 1),
        "four_halves_tpu_fdm_g": round(4.0 * tpu_mass_fdm_g, 1),
        "wheel_iz_fdm_kgm2": round(iz_wheel_kgm2, 6),
        "bbox_mm": [round(float(x), 2) for x in mesh.extents],
    }
    return mesh, stats


def render_engineering_preview(spec: WheelSpec, stats: dict, out_png: Path) -> None:
    """Render a crisp 3-panel engineering preview PNG."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon as MplPoly

    petg_poly, _ = build_petg_2d_polygon(spec)
    tread_outer = _tread_ring(spec.r_out, spec.n_circle_pts, spec.n_tread_sipes, spec.sipe_depth_mm)
    tpu_in = _circle_ring(spec.r_tpu_in, spec.n_circle_pts)

    fig = plt.figure(figsize=(15.5, 5.8), dpi=160, facecolor="#0f141c")
    gs = fig.add_gridspec(2, 3, width_ratios=[1.35, 1.0, 1.0], height_ratios=[1.0, 1.0], wspace=0.22, hspace=0.35)

    ax1 = fig.add_subplot(gs[:, 0])
    ax1.set_facecolor("#0f141c")
    ax1.add_patch(MplPoly(tread_outer, closed=True, facecolor="#ff6b2b", edgecolor="#ff9e64", lw=0.9, zorder=1))
    ax1.add_patch(MplPoly(tpu_in, closed=True, facecolor="#0f141c", edgecolor="none", zorder=2))
    ax1.add_patch(MplPoly(np.asarray(petg_poly.exterior.coords), closed=True, facecolor="#3b82f6", edgecolor="#93c5fd", lw=0.6, alpha=0.92, zorder=3))
    for hole in petg_poly.interiors:
        ax1.add_patch(MplPoly(np.asarray(hole.coords), closed=True, facecolor="#0f141c", edgecolor="#1e3a5f", lw=0.45, zorder=4))
    ax1.plot(tread_outer[:, 0], tread_outer[:, 1], color="#ff6b2b", lw=2.2, zorder=5, label=f"TPU 95A Tire (OD {spec.od_mm:.0f} mm, 2.0 mm crown)")
    ax1.plot(tpu_in[:, 0], tpu_in[:, 1], color="#fbbf24", lw=0.9, ls="--", zorder=5, label=f"PETG/TPU Weld Edge (M3 bolt {stats['rim_bolt_to_tpu_mm']:.1f} mm clear)")
    lim = spec.r_out * 1.14
    ax1.set_xlim(-lim, lim)
    ax1.set_ylim(-spec.r_out * 1.32, lim)
    ax1.set_aspect("equal")
    ax1.set_title(
        f"Top View: {spec.od_mm:.0f} mm Audited V-Truss Wheel\n"
        f"Printed ~{stats['assembled_wheel_fdm_g']:.0f} g ({stats['assembled_wheel_solid_g']:.0f} g solid, STEP 15.84 mm hub)",
        color="white", fontsize=10.5, fontweight="bold", pad=10,
    )
    ax1.tick_params(colors="#94a3b8", labelsize=8)
    for sp in ax1.spines.values():
        sp.set_color("#334155")
    ax1.set_xlabel("X (mm)", color="#cbd5e1", fontsize=9)
    ax1.set_ylabel("Y (mm)", color="#cbd5e1", fontsize=9)
    ax1.legend(loc="lower center", fontsize=7.6, facecolor="#1e293b", edgecolor="#475569", labelcolor="white")

    ax2 = fig.add_subplot(gs[0, 1:])
    ax2.set_facecolor("#111827")
    zp = spec.petg_z_mm
    zf = zp + spec.tpu_flare_z_mm
    zt = spec.total_half_z_mm
    ax2.add_patch(MplPoly([(spec.hub_bore_mm/2, 0), (spec.hub_od_mm/2, 0), (spec.hub_od_mm/2, zp), (spec.hub_bore_mm/2, zp)],
                          facecolor="#3b82f6", edgecolor="#93c5fd", lw=1.0))
    ax2.add_patch(MplPoly([(spec.hub_od_mm/2, 0), (spec.r_petg_in, 0), (spec.r_petg_in, zp), (spec.hub_od_mm/2, zp)],
                          facecolor="#3b82f6", edgecolor="#60a5fa", lw=0.7, alpha=0.45, hatch="//"))
    ax2.add_patch(MplPoly([(spec.r_petg_in, 0), (spec.r_petg_out, 0), (spec.r_petg_out, zp), (spec.r_petg_in, zp)],
                          facecolor="#2563eb", edgecolor="#93c5fd", lw=1.2))
    tpu_prof = [(spec.r_tpu_in, zp), (spec.r_petg_out, zp), (spec.r_out, zf), (spec.r_out, zt), (spec.r_tpu_in, zt)]
    ax2.add_patch(MplPoly(tpu_prof, facecolor="#ff6b2b", edgecolor="#fed7aa", lw=1.3))
    ax2.axhline(0.0, color="#64748b", lw=2.0)
    ax2.axhline(zp, color="#facc15", lw=1.6, ls="--")
    ax2.text(2.0, zp + 0.35, f"M600 PAUSE @ Z={zp:.1f} mm (Layer {stats['pause_layer_0p20mm']} @ 0.20 mm): PETG -> TPU 95A",
             color="#fde047", fontsize=8.0, fontweight="bold")
    ax2.text(spec.r_petg_out - 24.0, zt + 0.35, "45° Flare + 1.0 mm Crown (0 Supports)", color="#fdba74", fontsize=8, fontweight="bold")
    ax2.set_xlim(0, spec.r_out + 6)
    ax2.set_ylim(-0.6, zt + 2.0)
    ax2.set_title("Single-Extruder Print Orientation (1 Half on Build Plate — ONE Manual Pause)", color="white", fontsize=10, fontweight="bold")
    ax2.set_xlabel("Radius from Axle Center (mm)", color="#cbd5e1", fontsize=8.5)
    ax2.set_ylabel("Print Z (mm)", color="#cbd5e1", fontsize=8.5)
    ax2.tick_params(colors="#94a3b8", labelsize=8)
    for sp in ax2.spines.values():
        sp.set_color("#334155")

    ax3 = fig.add_subplot(gs[1, 1:])
    ax3.set_facecolor("#111827")
    for sgn in (-1.0, 1.0):
        ax3.add_patch(MplPoly([(spec.hub_bore_mm/2, 0), (spec.hub_od_mm/2, 0), (spec.hub_od_mm/2, sgn*zp), (spec.hub_bore_mm/2, sgn*zp)],
                              facecolor="#3b82f6", edgecolor="#93c5fd", lw=0.9))
        ax3.add_patch(MplPoly([(spec.hub_od_mm/2, 0), (spec.r_petg_in, 0), (spec.r_petg_in, sgn*zp), (spec.hub_od_mm/2, sgn*zp)],
                              facecolor="#3b82f6", edgecolor="#60a5fa", lw=0.6, alpha=0.45, hatch="//"))
        ax3.add_patch(MplPoly([(spec.r_petg_in, 0), (spec.r_petg_out, 0), (spec.r_petg_out, sgn*zp), (spec.r_petg_in, sgn*zp)],
                              facecolor="#2563eb", edgecolor="#93c5fd", lw=1.1))
        tp = [(spec.r_tpu_in, sgn*zp), (spec.r_petg_out, sgn*zp), (spec.r_out, sgn*zf), (spec.r_out, sgn*zt), (spec.r_tpu_in, sgn*zt)]
        ax3.add_patch(MplPoly(tp, facecolor="#ff6b2b", edgecolor="#fed7aa", lw=1.2))
    ax3.axhline(0.0, color="#22d3ee", lw=1.2, ls=":")
    ax3.axvline(spec.r_out, color="#4ade80", lw=1.6, ls="--")
    ax3.text(spec.r_out - 33.0, 0.4, "Flat Z=0 Mating Plane\n(4x M4x20 Hub + 6x M3x10 Rim)", color="#67e8f9", fontsize=7.6, fontweight="bold")
    ax3.text(spec.r_out + 1.0, 0.0, "Floor /\nLoop\nTrack", color="#4ade80", fontsize=8, fontweight="bold", va="center")
    ax3.text(14.0, -zt + 0.5, f"Symmetric {2*zp:.1f} mm PETG Core + Twin 1.0 mm TPU Crowns ({2*zt:.1f} mm Total Width)",
             color="#e2e8f0", fontsize=8.0, fontweight="bold")
    ax3.set_xlim(0, spec.r_out + 14)
    ax3.set_ylim(-zt - 1.4, zt + 1.4)
    ax3.set_title("Assembled Wheel Cross-Section (2 Halves Back-to-Back, Z=0 to Z=0)", color="white", fontsize=10, fontweight="bold")
    ax3.set_xlabel("Radius from Axle Center (mm)", color="#cbd5e1", fontsize=8.5)
    ax3.set_ylabel("Wheel Width (mm)", color="#cbd5e1", fontsize=8.5)
    ax3.tick_params(colors="#94a3b8", labelsize=8)
    for sp in ax3.spines.values():
        sp.set_color("#334155")

    fig.savefig(out_png, dpi=160, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description="Generate audited single-pause PETG+TPU mBot2 wheel STLs.")
    ap.add_argument("--out-dir", type=Path, default=Path("cad/wheels"))
    ap.add_argument("--preview-png", type=Path, default=None)
    args = ap.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    specs = [
        WheelSpec(name="mbot2_wheel_204mm_half", od_mm=204.0),
        WheelSpec(name="mbot2_wheel_220mm_half", od_mm=220.0),
    ]
    report = {}
    for spec in specs:
        mesh, stats = build_wheel_half_mesh(spec)
        stl_path = args.out_dir / f"{spec.name}.stl"
        mesh.export(stl_path, file_type="stl")
        stats["stl_path"] = str(stl_path)
        stats["stl_bytes"] = stl_path.stat().st_size
        report[spec.name] = stats
        print(
            f"[{spec.name}] watertight={stats['is_watertight']} vol_ok={stats['is_volume']} "
            f"overhang={stats['max_overhang_deg']}deg rim_bolt_clear={stats['rim_bolt_to_tpu_mm']}mm "
            f"FULL WHEEL={stats['assembled_wheel_fdm_g']}g ({stats['assembled_wheel_solid_g']}g solid) -> {stl_path}"
        )

    if args.preview_png is not None:
        args.preview_png.parent.mkdir(parents=True, exist_ok=True)
        render_engineering_preview(specs[0], report[specs[0].name], args.preview_png)
        print(f"Rendered preview PNG -> {args.preview_png}")

    (args.out_dir / "wheel_specs.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
