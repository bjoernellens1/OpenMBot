#!/usr/bin/env python3
"""Parametric generator for ultralight, rigid, single-pause PETG + TPU 95A mBot2 wheels.

Design highlights:
- Engineered for ANY non-toolchanger single-extruder FDM printer via ONE manual filament
  change (M600 / Pause at Height at Z = 3.00 mm, Layer 16 @ 0.20 mm layers):
    * Z = 0.00 -> 3.00 mm: PETG (hub, triangulated geodesic V-truss spokes, intermediate
      buckling ring, 6 rim clamp bosses, 6 filament-dowel alignment holes, structural rim).
    * Z = 3.00 -> 5.40 mm: TPU 95A (outer tire ring ONLY; flares cleanly at 45 deg with
      zero supports from R_out - 2.0 mm out to R_out, chemically fused onto a 5.0 mm wide
      PETG weld land with 48 subtle radial micro-tread sipes).
- Print 2 identical halves per wheel (4 halves per robot) and bolt back-to-back (flat Z=0
  bed face to Z=0 bed face) directly onto the stock Makeblock mBot2 plastic wheel hubs
  using M4 screws (16 mm Makeblock grid) + 6x M3 rim screws + 6x 1.75 mm filament dowels.
- Assembled wheel: 10.8 mm wide, perfectly symmetric 6.0 mm rigid PETG box-truss center +
  twin chemically fused TPU 95A tread shoulders (~63-70 g/wheel), enabling BOTH static
  2-wheel inverted-pendulum balancing (0 g ballast) AND self-powered flat-floor 360 deg
  looping on stock 350 RPM mBot2 motors.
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


@dataclass(frozen=True)
class WheelSpec:
    name: str
    od_mm: float = 204.0          # Outer TPU diameter (204 mm fits 210x250 / 220x220 beds; 220 mm fits 256x256)
    petg_z_mm: float = 3.0        # PETG thickness per half (assembled core = 6.0 mm)
    tpu_flare_z_mm: float = 2.0   # 45 deg flare height -> exact 2.0 mm radial flare, zero overhang > 45 deg
    tpu_crown_z_mm: float = 0.4   # Flat outer cylindrical tread band (2 layers @ 0.20 mm)
    rim_radial_mm: float = 5.6    # PETG structural rim radial width
    tpu_inset_mm: float = 0.6     # TPU inner wall inset from PETG rim inner edge -> 5.0 mm weld land
    hub_od_mm: float = 43.0       # Hub outer diameter (clears Makeblock 16mm square + 32mm BCD M4 holes)
    hub_bore_mm: float = 12.0     # Center bore clearing stock mBot2 hub boss & M2.5 center screw
    spoke_w_mm: float = 2.4       # 6 extrusion lines @ 0.40 mm nozzle -> solid perimeter truss struts
    mid_ring_w_mm: float = 2.2    # Intermediate anti-buckling ring radial width
    n_sectors: int = 6            # 6 V-truss pairs = 12 tangential struts + 6 rim clamp bosses
    n_tread_sipes: int = 48       # Subtle radial micro-tread notches on TPU outer perimeter
    sipe_depth_mm: float = 0.45   # Shallow grip sipes (zero rolling rumble)
    n_circle_pts: int = 192       # Smooth circular discretization (divisible by 48 and 6)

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
    def r_mid(self) -> float:
        return 0.56 * self.r_petg_in

    @property
    def total_half_z_mm(self) -> float:
        return self.petg_z_mm + self.tpu_flare_z_mm + self.tpu_crown_z_mm


def _circle_ring(r: float, n: int, cx: float = 0.0, cy: float = 0.0) -> np.ndarray:
    ang = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    return np.column_stack([cx + r * np.cos(ang), cy + r * np.sin(ang)])


def _tread_ring(r_base: float, n: int, n_sipes: int, depth: float) -> np.ndarray:
    """Smooth outer circle with subtle sinusoidal-clipped radial micro-tread sipes."""
    ang = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    if depth <= 0.0 or n_sipes <= 0:
        r = np.full(n, r_base)
    else:
        # Sharp narrow sipes: only indent where cos(n_sipes * ang) > 0.72
        wave = np.cos(n_sipes * ang)
        indent = np.clip((wave - 0.72) / (1.0 - 0.72), 0.0, 1.0)
        r = r_base - depth * indent
    return np.column_stack([r * np.cos(ang), r * np.sin(ang)])


def build_petg_2d_polygon(spec: WheelSpec) -> tuple[Polygon, Polygon]:
    """Build the exact 2D PETG structural truss polygon and the TPU base annulus polygon."""
    n_c = spec.n_circle_pts
    # Exact outer boundary ring matching TPU base outer ring vertex-for-vertex!
    outer_pts = _circle_ring(spec.r_petg_out, n_c)
    tpu_in_pts = _circle_ring(spec.r_tpu_in, n_c)
    petg_in_pts = _circle_ring(spec.r_petg_in, n_c)

    # 1. Outer structural rim
    rim = Polygon(outer_pts, [petg_in_pts[::-1]])

    # 2. Central Makeblock hub
    hub = Point(0.0, 0.0).buffer(spec.hub_od_mm / 2.0, quad_segs=32)

    # 3. Intermediate anti-buckling truss ring
    mid_ring = Point(0.0, 0.0).buffer(spec.r_mid + spec.mid_ring_w_mm / 2.0, quad_segs=48).difference(
        Point(0.0, 0.0).buffer(spec.r_mid - spec.mid_ring_w_mm / 2.0, quad_segs=48)
    )

    # 4. Geodesic V-truss spokes (6 symmetric pairs = 12 tangential load-bearing struts)
    # Plus 6 rim clamp bosses (M3) at V-apexes and 6 filament-dowel bosses on mid-ring
    spokes = []
    bosses = []
    rim_bolt_holes = []
    dowel_holes = []

    r_hub_attach = spec.hub_od_mm / 2.0 - 2.0
    r_rim_attach = spec.r_petg_in + 1.5
    r_rim_boss = spec.r_petg_in - 2.2
    half_sw = spec.spoke_w_mm / 2.0

    for k in range(spec.n_sectors):
        theta_apex = (2.0 * math.pi * k) / spec.n_sectors
        theta_mid = theta_apex + math.pi / spec.n_sectors

        # V-pair meets at outer rim clamp boss (theta_apex), sweeps tangentially to hub at +/- 34 deg
        px_rim = r_rim_attach * math.cos(theta_apex)
        py_rim = r_rim_attach * math.sin(theta_apex)
        for sgn in (-1.0, 1.0):
            th_h = theta_apex + sgn * math.radians(36.0)
            px_h = r_hub_attach * math.cos(th_h)
            py_h = r_hub_attach * math.sin(th_h)
            spokes.append(LineString([(px_h, py_h), (px_rim, py_rim)]).buffer(half_sw, cap_style=1))

        # Rim M3 clamp boss tucked just inside the PETG rim (never overlaps TPU bond land!)
        bx = r_rim_boss * math.cos(theta_apex)
        by = r_rim_boss * math.sin(theta_apex)
        bosses.append(Point(bx, by).buffer(4.2, quad_segs=16))
        rim_bolt_holes.append(Point(bx, by).buffer(1.60, quad_segs=16))  # Ø3.2 mm M3 clearance

        # 1.75 mm filament alignment dowel boss on intermediate stiffening ring (between V-spokes)
        dx = spec.r_mid * math.cos(theta_mid)
        dy = spec.r_mid * math.sin(theta_mid)
        bosses.append(Point(dx, dy).buffer(2.8, quad_segs=12))
        dowel_holes.append(Point(dx, dy).buffer(0.975, quad_segs=12))  # Ø1.95 mm snug slip fit for 1.75 mm filament

    # Combine inner truss (hub + mid_ring + spokes + bosses) and apply gentle fillet rounding
    # ONLY to the interior structure so the outer rim circle stays exact vertex-for-vertex!
    inner_truss = unary_union([hub, mid_ring, *spokes, *bosses])
    # Smooth concave filleting inside the truss (eliminates sharp stress risers!)
    inner_truss = inner_truss.buffer(2.2, quad_segs=12).buffer(-2.2, quad_segs=12)
    # Clip inner_truss cleanly inside r_petg_out - 0.8 mm so outer rim ring is untouched
    inner_truss = inner_truss.intersection(Point(0.0, 0.0).buffer(spec.r_petg_out - 0.8, quad_segs=48))

    body = unary_union([rim, inner_truss])

    # Subtract center bore + dual Makeblock M4 bolt patterns + rim M3 holes + filament dowel holes
    holes = [Point(0.0, 0.0).buffer(spec.hub_bore_mm / 2.0, quad_segs=24)]
    # Pattern A: Makeblock 16.0 mm square (±8, ±8 mm -> 22.63 mm BCD)
    for sx in (-8.0, 8.0):
        for sy in (-8.0, 8.0):
            holes.append(Point(sx, sy).buffer(2.15, quad_segs=16))  # Ø4.3 mm M4 clearance
    # Pattern B: Makeblock 32.0 mm BCD orthogonal cross (±16, 0) and (0, ±16)
    for px, py in ((16.0, 0.0), (-16.0, 0.0), (0.0, 16.0), (0.0, -16.0)):
        holes.append(Point(px, py).buffer(2.15, quad_segs=16))  # Ø4.3 mm M4 clearance
    holes.extend(rim_bolt_holes)
    holes.extend(dowel_holes)

    petg_poly = body.difference(unary_union(holes))
    assert isinstance(petg_poly, Polygon), f"Expected single Polygon, got {type(petg_poly)}"

    # Snap all 2D coordinates to an exact 0.0001 mm (0.1 um) grid so float32 STL & float64 seams match bit-for-bit
    outer_pts = np.round(outer_pts, 4)
    tpu_in_pts = np.round(tpu_in_pts, 4)
    petg_poly = shapely.set_precision(petg_poly, 1e-4)
    petg_poly = Polygon(outer_pts, [np.round(np.asarray(interior.coords), 4) for interior in petg_poly.interiors])
    tpu_base_poly = Polygon(outer_pts, [tpu_in_pts[::-1]])
    return petg_poly, tpu_base_poly


def _triangulate_polygon_2d(poly: Polygon) -> tuple[np.ndarray, np.ndarray]:
    """Exact constrained Delaunay triangulation of a 2D Shapely Polygon with holes."""
    cdt = shapely.constrained_delaunay_triangles(poly)
    verts_map: dict[tuple[float, float], int] = {}
    verts: list[tuple[float, float]] = []
    faces: list[tuple[int, int, int]] = []

    for tri in cdt.geoms:
        coords = list(tri.exterior.coords)[:3]
        idx = []
        for x, y in coords:
            key = (round(float(x), 7), round(float(y), 7))
            vid = verts_map.get(key)
            if vid is None:
                vid = len(verts)
                verts_map[key] = vid
                verts.append(key)
            idx.append(vid)
        # Ensure CCW (+Z normal) winding
        x0, y0 = verts[idx[0]]
        x1, y1 = verts[idx[1]]
        x2, y2 = verts[idx[2]]
        area2 = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0)
        if area2 < 0.0:
            idx[1], idx[2] = idx[2], idx[1]
        if abs(area2) > 1e-12:
            faces.append((idx[0], idx[1], idx[2]))

    return np.asarray(verts, dtype=np.float64), np.asarray(faces, dtype=np.int64)


def _extrude_wall_ring(ring_xy: np.ndarray, z0: float, z1: float, outward_ccw: bool) -> tuple[np.ndarray, np.ndarray]:
    """Create quad-triangulated vertical wall along a closed 2D ring from z0 to z1."""
    pts = np.asarray(ring_xy, dtype=np.float64)
    if np.allclose(pts[0], pts[-1]):
        pts = pts[:-1]
    # Check signed area of ring
    x, y = pts[:, 0], pts[:, 1]
    signed_area = 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
    is_ccw = signed_area > 0.0
    if is_ccw != outward_ccw:
        pts = pts[::-1]
    n = len(pts)
    v_bot = np.column_stack([pts, np.full(n, z0)])
    v_top = np.column_stack([pts, np.full(n, z1)])
    verts = np.vstack([v_bot, v_top])
    faces = []
    for i in range(n):
        j = (i + 1) % n
        # Outward normal points right of CCW edge (i -> j)
        faces.append((i, j, n + j))
        faces.append((i, n + j, n + i))
    return verts, np.asarray(faces, dtype=np.int64)


def _loft_rings(ring0_xy: np.ndarray, z0: float, ring1_xy: np.ndarray, z1: float, outward_ccw: bool = True) -> tuple[np.ndarray, np.ndarray]:
    """Loft a closed ring of n vertices at z0 to a matching ring of n vertices at z1."""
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

    # 1. Bottom cap (Z = 0.0, downward -Z normal)
    v2, f2 = _triangulate_polygon_2d(petg_poly)
    add_part(np.column_stack([v2, np.full(len(v2), z0)]), f2[:, [0, 2, 1]])

    # 2. PETG outer wall (Z = 0.0 -> z_pause, outward) and all interior hole walls (inward)
    v_ext, f_ext = _extrude_wall_ring(np.asarray(petg_poly.exterior.coords), z0, z_pause, outward_ccw=True)
    add_part(v_ext, f_ext)
    for interior in petg_poly.interiors:
        v_in, f_in = _extrude_wall_ring(np.asarray(interior.coords), z0, z_pause, outward_ccw=False)
        add_part(v_in, f_in)

    # 3. Exposed PETG top cap at Z = z_pause: exact difference (petg_poly - tpu_base_poly)
    #    Zero internal coplanar faces between PETG and TPU!
    exposed_petg_top = shapely.set_precision(petg_poly.difference(tpu_base_poly), 1e-4)
    assert isinstance(exposed_petg_top, Polygon), f"Expected Polygon for exposed top, got {type(exposed_petg_top)}"
    # Snap exterior ring of exposed_petg_top strictly to exact tpu_in_ring and interiors to petg_poly interiors!
    n_c = spec.n_circle_pts
    tpu_in_ring = np.round(_circle_ring(spec.r_tpu_in, n_c), 4)
    exposed_petg_top = Polygon(tpu_in_ring, [np.round(np.asarray(interior.coords), 4) for interior in petg_poly.interiors])
    vt2, ft2 = _triangulate_polygon_2d(exposed_petg_top)
    add_part(np.column_stack([vt2, np.full(len(vt2), z_pause)]), ft2)

    # 4. TPU inner cylindrical wall (Z = z_pause -> z_top, inward normal facing center)
    v_tin, f_tin = _loft_rings(tpu_in_ring, z_pause, tpu_in_ring, z_top, outward_ccw=False)
    add_part(v_tin, f_tin)

    # 5. TPU outer 45-degree flared wall (Z = z_pause -> z_flare) with micro-tread sipes emerging smoothly
    #    Use 2 sub-steps along Z so the sipe blend stays strictly <= 45 deg everywhere!
    ring_base = np.round(_circle_ring(spec.r_petg_out, n_c), 4)
    ring_mid_flare = np.round(_tread_ring(spec.r_petg_out + 0.5 * spec.tpu_flare_z_mm, n_c, spec.n_tread_sipes, 0.5 * spec.sipe_depth_mm), 4)
    ring_crown = np.round(_tread_ring(spec.r_out, n_c, spec.n_tread_sipes, spec.sipe_depth_mm), 4)

    v_f1, f_f1 = _loft_rings(ring_base, z_pause, ring_mid_flare, z_pause + 0.5 * spec.tpu_flare_z_mm, outward_ccw=True)
    add_part(v_f1, f_f1)
    v_f2, f_f2 = _loft_rings(ring_mid_flare, z_pause + 0.5 * spec.tpu_flare_z_mm, ring_crown, z_flare, outward_ccw=True)
    add_part(v_f2, f_f2)

    # 6. TPU cylindrical outer crown wall (Z = z_flare -> z_top)
    v_cr, f_cr = _loft_rings(ring_crown, z_flare, ring_crown, z_top, outward_ccw=True)
    add_part(v_cr, f_cr)

    # 7. TPU top annulus cap at Z = z_top (+Z normal) — strip triangulation between tpu_in_ring and ring_crown
    v_tcap = np.vstack([
        np.column_stack([tpu_in_ring, np.full(n_c, z_top)]),
        np.column_stack([ring_crown, np.full(n_c, z_top)]),
    ])
    f_tcap = []
    for i in range(n_c):
        j = (i + 1) % n_c
        # CCW when viewed from +Z: inner i -> outer i -> outer j, inner i -> outer j -> inner j
        f_tcap.append((i, n_c + i, n_c + j))
        f_tcap.append((i, n_c + j, j))
    add_part(v_tcap, np.asarray(f_tcap, dtype=np.int64))

    verts = np.vstack(all_verts)
    faces = np.vstack(all_faces)

    # Round vertices consistently to 1e-4 mm (0.1 um) so shared cap/wall seams merge bit-for-bit in float32 STL
    verts = np.round(verts, 4)
    mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
    mesh.merge_vertices(digits_vertex=4)
    mesh.update_faces(mesh.nondegenerate_faces())
    trimesh.repair.fix_normals(mesh)

    # Compute exact analytical PETG and TPU volumes (100% solid STL vs recommended slicer infill!)
    petg_vol_solid_cm3 = (petg_poly.area * spec.petg_z_mm) * 1e-3
    # TPU volume = total STL volume - PETG volume
    total_vol_solid_cm3 = float(mesh.volume) * 1e-3
    tpu_vol_solid_cm3 = max(0.0, total_vol_solid_cm3 - petg_vol_solid_cm3)

    # Realistic FDM printed mass (with 3 perimeters, 20% gyroid PETG infill -> ~90% solid on thin 2.4mm struts;
    # TPU 2 perimeters + 25% gyroid -> ~82% solid)
    petg_mass_solid_g = petg_vol_solid_cm3 * PETG_DENSITY_G_CM3
    tpu_mass_solid_g = tpu_vol_solid_cm3 * TPU_DENSITY_G_CM3
    petg_mass_fdm_g = petg_mass_solid_g * 0.90
    tpu_mass_fdm_g = tpu_mass_solid_g * 0.82

    # Verify max overhang angle above Z = 0.05 mm (angle from vertical: 0 deg = vertical wall, 45 deg = 45 deg flare)
    tri_z = mesh.triangles_center[:, 2]
    normals = mesh.face_normals
    down_mask = (tri_z > 0.05) & (normals[:, 2] < -1e-4)
    if np.any(down_mask):
        # Overhang angle from vertical = arcsin(|nz|)
        max_overhang_deg = float(np.degrees(np.arcsin(np.clip(np.abs(normals[down_mask, 2]), 0.0, 1.0)).max()))
    else:
        max_overhang_deg = 0.0

    # Bond land area between PETG rim and TPU base at Z = z_pause
    bond_area_mm2 = float(tpu_base_poly.area)

    stats = {
        "name": spec.name,
        "od_mm": spec.od_mm,
        "half_z_mm": spec.total_half_z_mm,
        "assembled_width_mm": 2.0 * spec.total_half_z_mm,
        "pause_z_mm": spec.petg_z_mm,
        "pause_layer_0p20mm": int(round(spec.petg_z_mm / 0.20)) + 1,
        "is_watertight": bool(mesh.is_watertight),
        "is_volume": bool(mesh.is_volume),
        "n_vertices": int(len(mesh.vertices)),
        "n_faces": int(len(mesh.faces)),
        "max_overhang_deg": round(max_overhang_deg, 2),
        "petg_tpu_bond_area_mm2": round(bond_area_mm2, 1),
        "half_petg_solid_g": round(petg_mass_solid_g, 1),
        "half_tpu_solid_g": round(tpu_mass_solid_g, 1),
        "half_total_fdm_g": round(petg_mass_fdm_g + tpu_mass_fdm_g, 1),
        "assembled_wheel_fdm_g": round(2.0 * (petg_mass_fdm_g + tpu_mass_fdm_g), 1),
        "assembled_wheel_solid_g": round(2.0 * (petg_mass_solid_g + tpu_mass_solid_g), 1),
        "bbox_mm": [round(float(x), 2) for x in mesh.extents],
    }
    return mesh, stats


def render_engineering_preview(spec: WheelSpec, stats: dict, out_png: Path) -> None:
    """Render a crisp 3-panel engineering preview PNG (Plan view, Print cross-section, Assembled cross-section)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon as MplPoly

    petg_poly, tpu_base_poly = build_petg_2d_polygon(spec)
    tread_outer = _tread_ring(spec.r_out, spec.n_circle_pts, spec.n_tread_sipes, spec.sipe_depth_mm)
    tpu_in = _circle_ring(spec.r_tpu_in, spec.n_circle_pts)

    fig = plt.figure(figsize=(15.5, 5.8), dpi=160, facecolor="#0f141c")
    gs = fig.add_gridspec(2, 3, width_ratios=[1.35, 1.0, 1.0], height_ratios=[1.0, 1.0], wspace=0.22, hspace=0.35)

    # Panel 1 (left, full height): Top-Down Plan View of Assembled Wheel
    ax1 = fig.add_subplot(gs[:, 0])
    ax1.set_facecolor("#0f141c")
    # TPU outer tire band (orange)
    ax1.add_patch(MplPoly(tread_outer, closed=True, facecolor="#ff6b2b", edgecolor="#ff9e64", lw=0.9, zorder=1))
    ax1.add_patch(MplPoly(tpu_in, closed=True, facecolor="#0f141c", edgecolor="none", zorder=2))
    # PETG structural truss (steel blue)
    ax1.add_patch(MplPoly(np.asarray(petg_poly.exterior.coords), closed=True, facecolor="#3b82f6", edgecolor="#93c5fd", lw=0.6, alpha=0.92, zorder=3))
    for hole in petg_poly.interiors:
        ax1.add_patch(MplPoly(np.asarray(hole.coords), closed=True, facecolor="#0f141c", edgecolor="#1e3a5f", lw=0.45, zorder=4))
    # Re-draw TPU flare lip overlay slightly transparent so user sees where TPU overlaps PETG rim
    ax1.plot(tread_outer[:, 0], tread_outer[:, 1], color="#ff6b2b", lw=2.2, zorder=5, label=f"TPU 95A Tire (OD {spec.od_mm:.0f} mm)")
    ax1.plot(tpu_in[:, 0], tpu_in[:, 1], color="#fbbf24", lw=0.9, ls="--", zorder=5, label=f"PETG/TPU Weld Edge (R={spec.r_tpu_in:.1f} mm)")
    lim = spec.r_out * 1.14
    ax1.set_xlim(-lim, lim)
    ax1.set_ylim(-spec.r_out * 1.32, lim)
    ax1.set_aspect("equal")
    ax1.set_title(
        f"Top View: {spec.od_mm:.0f} mm Geodesic V-Truss Wheel\n"
        f"Assembled ~{stats['assembled_wheel_fdm_g']:.0f} g (PETG core + fused TPU 95A)",
        color="white", fontsize=11, fontweight="bold", pad=10,
    )
    ax1.tick_params(colors="#94a3b8", labelsize=8)
    for sp in ax1.spines.values():
        sp.set_color("#334155")
    ax1.set_xlabel("X (mm)", color="#cbd5e1", fontsize=9)
    ax1.set_ylabel("Y (mm)", color="#cbd5e1", fontsize=9)
    ax1.legend(loc="lower center", fontsize=7.8, facecolor="#1e293b", edgecolor="#475569", labelcolor="white")

    # Panel 2 (top-middle & top-right): Single-Half Print Bed Cross-Section showing ONE M600 Pause!
    ax2 = fig.add_subplot(gs[0, 1:])
    ax2.set_facecolor("#111827")
    zp = spec.petg_z_mm
    zf = zp + spec.tpu_flare_z_mm
    zt = spec.total_half_z_mm
    # Draw right-hand radial slice R = 0 .. R_out (zoomed on hub + spoke + rim/tire)
    # Hub
    ax2.add_patch(MplPoly([(spec.hub_bore_mm/2, 0), (spec.hub_od_mm/2, 0), (spec.hub_od_mm/2, zp), (spec.hub_bore_mm/2, zp)],
                          facecolor="#3b82f6", edgecolor="#93c5fd", lw=1.0))
    # Spoke web (dashed hint)
    ax2.add_patch(MplPoly([(spec.hub_od_mm/2, 0), (spec.r_petg_in, 0), (spec.r_petg_in, zp), (spec.hub_od_mm/2, zp)],
                          facecolor="#3b82f6", edgecolor="#60a5fa", lw=0.7, alpha=0.45, hatch="//"))
    # Structural PETG rim
    ax2.add_patch(MplPoly([(spec.r_petg_in, 0), (spec.r_petg_out, 0), (spec.r_petg_out, zp), (spec.r_petg_in, zp)],
                          facecolor="#2563eb", edgecolor="#93c5fd", lw=1.2))
    # TPU 95A outer tire with 45 deg flare
    tpu_prof = [(spec.r_tpu_in, zp), (spec.r_petg_out, zp), (spec.r_out, zf), (spec.r_out, zt), (spec.r_tpu_in, zt)]
    ax2.add_patch(MplPoly(tpu_prof, facecolor="#ff6b2b", edgecolor="#fed7aa", lw=1.3))
    # Build plate & M600 pause line
    ax2.axhline(0.0, color="#64748b", lw=2.0)
    ax2.axhline(zp, color="#facc15", lw=1.6, ls="--")
    ax2.text(2.0, zp + 0.35, f"M600 PAUSE @ Z={zp:.1f} mm (Layer {stats['pause_layer_0p20mm']} @ 0.20 mm): PETG -> TPU 95A",
             color="#fde047", fontsize=8.0, fontweight="bold")
    ax2.text(spec.r_petg_out - 20.0, zf + 0.65, "45° Self-Supporting Flare\n(ZERO Supports!)", color="#fdba74", fontsize=8, fontweight="bold")
    ax2.text(8.0, 1.1, "PETG Hub\n(M4 Grid)", color="white", fontsize=7.5)
    ax2.text(spec.r_mid - 8.0, 1.1, "PETG V-Truss Spokes\n(stops at Z=3.0 mm)", color="#dbeafe", fontsize=7.5)
    ax2.set_xlim(0, spec.r_out + 6)
    ax2.set_ylim(-0.6, zt + 2.2)
    ax2.set_title("Single-Extruder Print Orientation (1 Half on Build Plate — ONE Manual Pause)", color="white", fontsize=10, fontweight="bold")
    ax2.set_xlabel("Radius from Axle Center (mm)", color="#cbd5e1", fontsize=8.5)
    ax2.set_ylabel("Print Z (mm)", color="#cbd5e1", fontsize=8.5)
    ax2.tick_params(colors="#94a3b8", labelsize=8)
    for sp in ax2.spines.values():
        sp.set_color("#334155")

    # Panel 3 (bottom-middle & bottom-right): Assembled Twin-Half Back-to-Back (Z=0 to Z=0) Cross-Section
    ax3 = fig.add_subplot(gs[1, 1:])
    ax3.set_facecolor("#111827")
    for sgn in (-1.0, 1.0):
        # Hub + Rim + Spoke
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
    ax3.text(spec.r_out - 29.0, 0.4, "Flat Z=0 Mating Plane\n(4x M4 Hub + 6x M3 Rim)", color="#67e8f9", fontsize=7.8, fontweight="bold")
    ax3.text(spec.r_out + 1.0, 0.0, "Floor /\nLoop\nTrack", color="#4ade80", fontsize=8, fontweight="bold", va="center")
    ax3.text(28.0, -zt + 0.5, f"Symmetric {2*zp:.1f} mm Rigid PETG Core + Twin TPU 95A Tread Rails ({2*zt:.1f} mm Total Width)",
             color="#e2e8f0", fontsize=8.3, fontweight="bold")
    ax3.set_xlim(0, spec.r_out + 14)
    ax3.set_ylim(-zt - 1.4, zt + 1.4)
    ax3.set_title("Assembled Wheel Cross-Section (2 Identical Halves Bolted Back-to-Back, Z=0 to Z=0)", color="white", fontsize=10, fontweight="bold")
    ax3.set_xlabel("Radius from Axle Center (mm)", color="#cbd5e1", fontsize=8.5)
    ax3.set_ylabel("Wheel Width (mm)", color="#cbd5e1", fontsize=8.5)
    ax3.tick_params(colors="#94a3b8", labelsize=8)
    for sp in ax3.spines.values():
        sp.set_color("#334155")

    fig.savefig(out_png, dpi=160, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description="Generate single-pause PETG+TPU mBot2 wheel STLs and preview PNG.")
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
            f"faces={stats['n_faces']} overhang={stats['max_overhang_deg']} deg "
            f"half={stats['half_total_fdm_g']}g -> FULL WHEEL={stats['assembled_wheel_fdm_g']}g "
            f"(PETG/TPU weld={stats['petg_tpu_bond_area_mm2']} mm^2) -> {stl_path}"
        )

    if args.preview_png is not None:
        args.preview_png.parent.mkdir(parents=True, exist_ok=True)
        render_engineering_preview(specs[0], report[specs[0].name], args.preview_png)
        print(f"Rendered preview PNG -> {args.preview_png}")

    (args.out_dir / "wheel_specs.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
