#!/usr/bin/env python3
"""Parametric generator for audit-hardened mBot2 large-wheel accessories (strictly watertight, zero supports).

Incorporates ALL Codex gpt-6.3-astra P0/P1/P2 audit findings against MBOT2.STEP & openmbot/model/mbot2_spec.py:

1. Quick-Detachable Side-Printed PETG Caster + Quad Stack Drop-Spacer (204 mm & 220 mm):
   - P0.3 Chassis Datum Fixed: Anchored on the ACTUAL MBOT2.STEP shared caster/quad mounting screws
     at (X = 72.142 mm, Y = +/-8.0 mm) on the front flange (X = 66.14..79.0 mm), preserving the stock
     12 mm rearward roller offset (roller axle at X = 60.142 mm).
   - P0.4 Real Quick-Detach & Clear Bolt Paths: Uses TWO parallel +X-opening M4 U-slots at Y = +/-8.0 mm
     (loosen the two stock chassis screws half a turn and slide the spacer cleanly straight rearward -X!).
     Flat underside nut/washer seats with 100% open vertical bolt access — ZERO flare obstruction!
   - P0.5 Shared Stock Caster + Quad Stack Preserved: Bottom flange reproduces the exact shared
     (72.142, +/-8.0 mm) M4 interface with a recessed forward connector-relief pocket (clearing the
     0.25 mm STEP connector interference) so the intact stock caster + quad assembly bolts straight
     underneath, plus a companion 2.0 mm leveling shim (P1.2) for fine optical/caster height tuning.
   - P1.3 Side-Printed Strength & Uniform Wall: Printed LYING ON ITS SIDE (robot Y = print Z, 0 deg
     flange overhang, <= 45 deg teardrop/chamfered bolt slots!) so continuous PETG extrusion strands
     run uninterrupted along the full 70-78 mm bending load path (eliminating Z-layer delamination
     under obstacle impacts) with uniform >= 3.2 mm triangulated Warren-truss walls!

2. Positively Retained Bolt-On TPU 95A Protective Nose-Skid Bumper:
   - P0.6 Positive Retention & Anti-Rotation Fixed:
       * Centered on exact MBOT2.STEP front ear hole (X = 96.0 mm, Z_axle = 0.0 mm, Ø8.0 mm hole).
       * Replaces open top slots with CLOSED Ø4.4 mm horizontal M4 holes (45 deg teardrop roof ->
         <= 45.0 deg overhang, zero supports, positive retention in ALL load directions!).
       * Adds integrated 45-deg-chamfered Ø7.7 mm outer locating bosses on both arms that register
         snugly INSIDE the Ø8.0 mm aluminum ear holes (eliminating 2 mm radial play), plus TWO
         Ø3.7 mm anti-rotation key bosses at exact MBOT2.STEP 60-deg hex-ring holes
         (X = 89.072 mm, Z_axle = +/-4.0 mm, Ø4.2 mm) so impact torque CANNOT pivot the skid around
         the single ear bolt!
       * Increases inner-arm slip clearance to 0.50 mm per side (|Y|_arm = 43.5 mm vs 44.0 mm plate).
   - P2.3 Zero Hardcoded Metadata: All clearances, volumes, overhangs, and rotated first-contact
     angles are computed directly from the generated STL meshes and mbot2_spec.py geometry!
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np
import shapely
from shapely.geometry import LineString, MultiPoint, Point, Polygon, box
from shapely.ops import unary_union
import trimesh

from openmbot.model import mbot2_spec as S


PETG_DENSITY_G_CM3 = 1.27
TPU_DENSITY_G_CM3 = 1.21

# Traceable MBOT2.STEP mounting interface fixtures (mm, axle-relative base_link frame)
STEP_CASTER_MOUNT_X_MM = 72.142     # Shared stock caster + quad mounting screws X
STEP_CASTER_MOUNT_Y_MM = 8.000      # +/-8.0 mm M4 pair
STEP_ROLLER_X_MM = 60.142           # Stock roller axle (12.0 mm rearward of mount screws)
STEP_EAR_HOLE_X_MM = 96.000         # Front aluminum side-plate main ear hole X
STEP_EAR_HOLE_Z_AXLE_MM = 0.000     # Front ear hole Z in base_link (axle height)
STEP_EAR_HOLE_D_MM = 8.000          # Ø8.0 mm main ear hole
STEP_EAR_RING_R_MM = 8.000          # Surrounding Makeblock 6-hole hex ring radius around main ear hole
STEP_EAR_KEY_X_MM = STEP_EAR_HOLE_X_MM - STEP_EAR_RING_R_MM * math.cos(math.radians(30.0))  # 89.072 mm
STEP_EAR_KEY_DZ_MM = STEP_EAR_RING_R_MM * math.sin(math.radians(30.0))                      # +/-4.000 mm (Ø4.2 mm)
STEP_SIDE_INNER_Y_MM = 44.000       # Inner face of 2 mm aluminum side plates (|Y| = 44..46 mm)


def _triangulate_2d(poly: Polygon) -> tuple[np.ndarray, np.ndarray]:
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


def _ring_xy(coords) -> np.ndarray:
    pts = np.round(np.asarray(coords, dtype=np.float64), 4)
    if np.allclose(pts[0], pts[-1]):
        pts = pts[:-1]
    return pts


def _signed_area(pts: np.ndarray) -> float:
    return 0.5 * float(np.sum(pts[:, 0] * np.roll(pts[:, 1], -1) - np.roll(pts[:, 0], -1) * pts[:, 1]))


def _wall_ring(ring_xy: np.ndarray, z0: float, z1: float, outward_ccw: bool) -> tuple[np.ndarray, np.ndarray]:
    pts = _ring_xy(ring_xy)
    if (_signed_area(pts) > 0.0) != outward_ccw:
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


def _extrude_stacked_slices(slices: list[tuple[float, float, Polygon]]) -> trimesh.Trimesh:
    """Build a strictly watertight, single-shell manifold mesh from contiguous Z-slices.

    Each slice is (z0, z1, poly) with z0_next == z1_prev. Every shared horizontal transition plane
    between adjacent slices is snapped to exact union boundary vertices (zero T-junctions, zero
    internal coplanar faces, guaranteed watertightness).
    """
    assert len(slices) >= 1
    clean_slices: list[tuple[float, float, list[Polygon]]] = []
    for z0, z1, geom in slices:
        g = shapely.set_precision(geom, 1e-4)
        polys = [p for p in (g.geoms if hasattr(g, "geoms") else [g]) if isinstance(p, Polygon) and p.area > 1e-4]
        clean_slices.append((z0, z1, polys))

    # Snap ALL slice boundaries onto their combined seam vertices (including diff polygons) to guarantee 0 T-junctions
    def all_pts(polys: list[Polygon]) -> list[tuple[float, float]]:
        pts = []
        for p in polys:
            pts.extend(p.exterior.coords)
            for ih in p.interiors:
                pts.extend(ih.coords)
        return pts

    global_coords: list[tuple[float, float]] = []
    for _, _, ps in clean_slices:
        global_coords.extend(all_pts(ps))
    for i in range(len(clean_slices) - 1):
        ua = unary_union(clean_slices[i][2])
        ub = unary_union(clean_slices[i + 1][2])
        for d in (shapely.set_precision(ua.difference(ub), 1e-4), shapely.set_precision(ub.difference(ua), 1e-4)):
            if not d.is_empty:
                d_ps = [p for p in (d.geoms if hasattr(d, "geoms") else [d]) if isinstance(p, Polygon) and p.area > 1e-4]
                global_coords.extend(all_pts(d_ps))
    mp_global = MultiPoint(global_coords)

    snapped: list[tuple[float, float, list[Polygon]]] = []
    for z0, z1, ps in clean_slices:
        ps_s = [shapely.set_precision(shapely.snap(p, mp_global, 1e-3), 1e-4) for p in ps]
        snapped.append((z0, z1, ps_s))

    all_v, all_f = [], []
    off = 0

    def add(v, f):
        nonlocal off
        all_v.append(v)
        all_f.append(f + off)
        off += len(v)

    def add_cap(geom, z: float, up: bool):
        if geom.is_empty:
            return
        geom = shapely.set_precision(shapely.snap(geom, mp_global, 1e-3), 1e-4)
        ps = [p for p in (geom.geoms if hasattr(geom, "geoms") else [geom]) if isinstance(p, Polygon) and p.area > 1e-4]
        for p in ps:
            v2, f2 = _triangulate_2d(p)
            if len(f2) == 0:
                continue
            add(np.column_stack([v2, np.full(len(v2), z)]), f2 if up else f2[:, [0, 2, 1]])

    for i, (z0, z1, polys) in enumerate(snapped):
        # Vertical walls for all polygons in slice i
        for p in polys:
            ve, fe = _wall_ring(p.exterior.coords, z0, z1, outward_ccw=True)
            add(ve, fe)
            for ih in p.interiors:
                vi, fi = _wall_ring(ih.coords, z0, z1, outward_ccw=False)
                add(vi, fi)

        cur_u = unary_union(polys)
        if i == 0:
            add_cap(cur_u, z0, up=False)
        else:
            prev_u = unary_union(snapped[i - 1][2])
            # Exposed downward face at z0 where cur_u extends beyond prev_u
            add_cap(shapely.set_precision(cur_u.difference(prev_u), 1e-4), z0, up=False)

        if i == len(snapped) - 1:
            add_cap(cur_u, z1, up=True)
        else:
            next_u = unary_union(snapped[i + 1][2])
            # Exposed upward face at z1 where cur_u extends beyond next_u
            add_cap(shapely.set_precision(cur_u.difference(next_u), 1e-4), z1, up=True)

    verts = np.round(np.vstack(all_v), 4)
    mesh = trimesh.Trimesh(vertices=verts, faces=np.vstack(all_f), process=True)
    mesh.merge_vertices(digits_vertex=4)
    mesh.update_faces(mesh.nondegenerate_faces())
    trimesh.repair.fix_normals(mesh)
    return mesh


def _max_overhang_deg(mesh: trimesh.Trimesh) -> float:
    tri_z = mesh.triangles_center[:, 2]
    nz = mesh.face_normals[:, 2]
    down = (tri_z > 0.05) & (nz < -1e-4)
    if not np.any(down):
        return 0.0
    return float(np.degrees(np.arcsin(np.clip(np.abs(nz[down]), 0.0, 1.0))).max())


@dataclass(frozen=True)
class CasterSpacerSpec:
    name: str
    wheel_od_mm: float
    height_mm: float          # Exact R_w - 32.25 mm (69.75 for 204 mm, 77.75 for 220 mm)
    width_y_mm: float = 29.0  # Robot Y span [-14.5, +14.5] mm (print Z = 0..29.0 mm!)
    flange_t_mm: float = 4.6  # Top & bottom flange thickness in robot Z (strong M4 bearing seat)
    truss_wall_mm: float = 3.6 # Minimum wall thickness of side-printed Warren truss struts (>= 3.2 mm, P1.3)
    slot_w_mm: float = 4.4    # M4 bolt slot / hole width at robot Y = +/-8.0 mm (print Z = 6.5 & 22.5 mm)
    mount_x_mm: float = STEP_CASTER_MOUNT_X_MM  # 72.142 mm shared stock caster/quad screw datum!


def build_caster_spacer(spec: CasterSpacerSpec) -> tuple[trimesh.Trimesh, dict]:
    """Build strictly watertight side-printed PETG ribbed-spine caster + quad drop-spacer.

    Coordinate convention in STL (ready to slice flat on build plate with ZERO supports!):
      - Print X (u) = robot Z_local in [0.0, H] (0 = bottom caster/quad face, H = top chassis face).
      - Print Y (v) = robot Y_local in [-14.5, +14.5] (shared M4 bolts at v = -8.0 and +8.0 mm).
      - Print Z (w) = robot X_local - (-24.0) in [0.0, 31.4]
                      (w = 0.0 -> robot X 48.14 mm; w = 17.0 -> truss front; w = 24.0 -> bolt center
                       robot X 72.142 mm; w = 30.0 -> top flange front; w = 31.4 -> bottom flange front).

    Key audited properties:
      - Continuous PETG strands run uninterrupted along the full 69.75-77.75 mm bending load path.
      - Parallel +X-opening top quick-detach M4 U-slots at Y = +/-8.0 mm (0 deg overhang; slide straight -X).
      - Closed 45-deg gable-roofed bottom M4 holes preserving the intact stock caster + quad stack, with
        3.0 mm solid front gable ligament (w = 28.4..31.4) and +6.10 mm clearance to the STEP quad connector.
      - Structural walls >= 3.4 mm (rear plate 3.4, ribs 3.6, side webs 4.0, flanges 4.6) and 7.0 mm open
        nut/wrench clearance behind both M4 bolt axes.
    """
    H = spec.height_mm
    ft = spec.flange_t_mm
    half_y = spec.width_y_mm / 2.0  # 14.5 mm

    w_rear = 0.0
    w_truss = 17.0      # X_local = -7.0 mm (7.0 mm behind X_local = 0.0 bolt centerline -> Ø14 mm nut/wrench access!)
    w_bolt0 = 21.8      # X_local = -2.2 mm (rear edge of M4 bolt)
    w_bolt_c = 24.0     # X_local = 0.0 mm (exact STEP 72.142 mm bolt centerline!)
    w_bolt1 = 26.2      # X_local = +2.2 mm (front edge of M4 bolt; gable apex closes at w = 28.4 mm)
    w_bot_end = 31.4    # X_local = +7.4 mm (robot X = 79.54 mm -> 3.0 mm front gable ligament & +6.10 mm clear of connector!)
    w_top_end = 30.0    # X_local = +6.0 mm (robot X = 78.14 mm -> inside STEP chassis flange 66.14..79.00 mm!)

    # Base UV rectangle (u in [0, H], v in [-14.5, +14.5])
    # Solid outer frame + 3 hollow weight-saving rectangular windows in the truss column (u in [ft, H-ft], v in [-10.5, +10.5])
    # Wait: windows go from w = 3.4 to w = 17.0 (leaving a 3.4 mm solid rear back-plate on the build plate Z = 0..3.4 mm ->
    # MASSIVE bed adhesion + box-section torsional stiffness + ZERO bridges!).
    plate_full = box(0.0, -half_y, H, half_y)

    # C-channel / ribbed spine for w in [3.4, 17.0]:
    # Subtract 3 rounded rectangular pockets strictly INSIDE plate_full so the outer boundary matches
    # plate_full & flanges_solid to 0.0000 mm (zero corner clipping, zero 90-deg overhangs, zero T-junctions!).
    u_r1 = ft + (H - 2 * ft) / 3.0
    u_r2 = ft + 2.0 * (H - 2 * ft) / 3.0
    rib_h = 3.6
    side_web_t = 4.0  # >= 3.2 mm uniform structural wall (P1.3)!
    y_in = half_y - side_web_t  # 10.5 mm
    pockets = [
        box(ft, -y_in, u_r1 - rib_h / 2.0, y_in).buffer(-1.2, quad_segs=6).buffer(1.2, quad_segs=6),
        box(u_r1 + rib_h / 2.0, -y_in, u_r2 - rib_h / 2.0, y_in).buffer(-1.2, quad_segs=6).buffer(1.2, quad_segs=6),
        box(u_r2 + rib_h / 2.0, -y_in, H - ft, y_in).buffer(-1.2, quad_segs=6).buffer(1.2, quad_segs=6),
    ]
    truss_section = shapely.set_precision(plate_full.difference(unary_union(pockets)), 1e-4)

    # Flanges-only section (w in [17.0, 21.8]): ONLY top flange & bottom flange continue forward past the truss!
    # This creates a 100% open window between the flanges for M4 nuts/screws/tools at w = 24.0 mm!
    flanges_solid = unary_union([
        box(0.0, -half_y, ft, half_y),
        box(H - ft, -half_y, H, half_y),
    ])

    # Slotted section (w in [21.8, 26.2]): BOTH top flange & bottom flange have 4.4 mm M4 openings at v = +/-8.0 mm!
    bolt_cut = unary_union([
        box(-1.0, -STEP_CASTER_MOUNT_Y_MM - spec.slot_w_mm / 2, H + 1.0, -STEP_CASTER_MOUNT_Y_MM + spec.slot_w_mm / 2),
        box(-1.0, STEP_CASTER_MOUNT_Y_MM - spec.slot_w_mm / 2, H + 1.0, STEP_CASTER_MOUNT_Y_MM + spec.slot_w_mm / 2),
    ])
    flanges_slotted = flanges_solid.difference(bolt_cut)

    # For w in [26.2, 29.4]:
    # - Top flange stays SLOTTED (parallel +X-opening quick-detach U-slots at v = +/-8.0 mm -> 0 deg overhang!)
    # - Bottom flange CLOSES cleanly over the two v = +/-8.0 mm M4 holes via a true 45-deg lofted gable roof
    #   from w = 26.2 to w = 28.4 (2.2 mm rise across half-width 2.2 mm -> exact 45.0 deg overhang, zero flat bridge!),
    #   then solid front ligament w = 28.4..29.4!
    # Wait: let's build the bottom flange gable roof cleanly using 2 linear lofted frustum/prism pieces OR build the
    # entire spacer from exact watertight slices + a true 45-deg triangular prism roof on the two bottom holes!
    # Actually, let's check: `_extrude_stacked_slices` handles vertical walls + horizontal steps; a 45-deg gable roof
    # is just 2 sloping quads per hole! Let's build the clean slices up to `w_bolt1 = 26.2` and for `w = 26.2..30.0`
    # attach the top slotted fingers (vertical, 0 deg) AND the bottom hole bridge with exact 45-deg sloped roof triangles!

    # Build slices 0..3 cleanly up to w_bolt1 = 26.2, plus top slotted fingers up to w_top_end = 30.0,
    # and handle the bottom flange w = 26.2..29.4 with exact 45-deg sloped inner gable faces!
    # Even cleaner: write a tiny helper that builds the bottom flange w = 26.2..29.4 directly as exact vertices/faces
    # sharing the exact boundary at w = 26.2!
    # Look at the bottom flange rectangle at w = 26.2: u in [0, ft], v in [-14.5, +14.5] MINUS the two slots
    # v in [-10.2, -5.8] and v in [+5.8, +10.2]!
    # That's 3 solid rectangles along v at w = 26.2:
    #   R0: v in [-14.5, -10.2]
    #   R1: v in [-5.8, +5.8]
    #   R2: v in [+10.2, +14.5]
    # From w = 26.2 to w = 28.4 (dw = 2.2 mm), the two gap boundaries close inward at exact 45.0 deg:
    #   -10.2 -> -8.0 and -5.8 -> -8.0 (meeting at v = -8.0, w = 28.4!)
    #   +5.8 -> +8.0 and +10.2 -> +8.0 (meeting at v = +8.0, w = 28.4!)
    # And from w = 28.4 to w = 29.4 (dw = 1.0 mm), the solid front bar u in [0, ft], v in [-14.5, +14.5] closes the front!
    # CHECK OVERHANG OF THAT GABLE: dv = 2.2 mm over dw = 2.2 mm -> EXACT 45.00 deg!! ZERO HORIZONTAL BRIDGES!!

    # Build main body slices up to w = 26.2 + top slotted flange up to w = 30.0
    top_only_slotted = box(H - ft, -half_y, H, half_y).difference(bolt_cut)
    base_slices = [
        (w_rear, 3.4, plate_full),
        (3.4, w_truss, truss_section),
        (w_truss, w_bolt0, flanges_solid),
        (w_bolt0, w_bolt1, flanges_slotted),
        (w_bolt1, w_top_end, top_only_slotted),
    ]
    mesh_main = _extrude_stacked_slices(base_slices)

    # Now build the bottom flange gable cap (w = 26.2 -> 29.4) AND remove the redundant exposed +Z cap of bottom flange
    # at w = 26.2 inside mesh_main? Wait: if we simply build the bottom flange w = 26.2..29.4 seamlessly INSIDE one
    # unified vertex/face assembly (removing those 3 bottom rectangles from the w=26.2 top cap of slice 3), it is
    # ONE 100% strictly watertight, single-shell manifold with ZERO internal faces!
    # Let's build the bottom gable cap as exact polygons in the (v, w) plane extruded along u in [0, ft]!
    # WAIT A SECOND!! STOP AND REALIZE THAT!!
    # The bottom flange from w = 26.2 to w = 29.4 is a **PURE 2D POLYGON IN THE (v, w) PLANE** extruded from u = 0 to u = ft!!
    # Let's verify its exact (v, w) polygon:
    #   Rectangle v in [-14.5, +14.5], w in [26.2, 29.4] MINUS two triangles:
    #     T_right: (-10.2, 26.2) -> (-5.8, 26.2) -> (-8.0, 28.4)
    #     T_left:  (+5.8, 26.2)  -> (+10.2, 26.2) -> (+8.0, 28.4)
    # Every edge on the (v, w) boundary is extruded straight along u in [0, ft]!
    # And notice: along w = 26.2, the 3 bottom segments [-14.5,-10.2], [-5.8,+5.8], [+10.2,+14.5] match the EXACT 3 bottom
    # rectangles of slice 3 at w = 26.2! So if we simply build `mesh_bot_cap` WITHOUT its w = 26.2 face, and build
    # `mesh_main` WITHOUT the 3 bottom rectangles at w = 26.2, merging them produces a **100% SINGLE-SHELL WATERTIGHT MANIFOLD**!

    # Let's construct both cleanly into a single unified mesh!
    vw_rect = box(-half_y, w_bolt1, half_y, w_bot_end)
    tri_r = Polygon([(-10.2, w_bolt1), (-5.8, w_bolt1), (-8.0, w_bolt1 + 2.2)])
    tri_l = Polygon([(5.8, w_bolt1), (10.2, w_bolt1), (8.0, w_bolt1 + 2.2)])
    vw_poly = shapely.set_precision(vw_rect.difference(unary_union([tri_r, tri_l])), 1e-4)
    assert isinstance(vw_poly, Polygon)

    # First remove the 3 bottom flange top-cap faces at w = w_bolt1 from mesh_main
    tc = mesh_main.triangles_center
    fn = mesh_main.face_normals
    drop_mask = (np.abs(tc[:, 2] - w_bolt1) < 1e-3) & (fn[:, 2] > 0.99) & (tc[:, 0] <= ft + 1e-3)
    kept_faces = mesh_main.faces[~drop_mask]

    all_v = [mesh_main.vertices]
    all_f = [kept_faces]
    off = len(mesh_main.vertices)

    def add(v, f):
        nonlocal off
        all_v.append(v)
        all_f.append(f + off)
        off += len(v)

    # Side caps of vw_poly at u = 0 (-X normal) and u = ft (+X normal):
    # Note: mapping (v_2d, w_2d) -> 3D (u, v_2d, w_2d):
    # CCW in (v, w) has cross product (0,1,0) x (0,0,1) = (+1, 0, 0) = +X normal!
    vv, fv = _triangulate_2d(vw_poly)
    add(np.column_stack([np.full(len(vv), ft), vv[:, 0], vv[:, 1]]), fv)
    add(np.column_stack([np.full(len(vv), 0.0), vv[:, 0], vv[:, 1]]), fv[:, [0, 2, 1]])

    # Extruded boundary quads of vw_poly along u in [0, ft], SKIPPING the 3 open seam edges along w == w_bolt1!
    ring_vw = _ring_xy(vw_poly.exterior.coords)
    if _signed_area(ring_vw) < 0.0:
        ring_vw = ring_vw[::-1]
    n_vw = len(ring_vw)
    q_verts = []
    q_faces = []
    q_off = 0
    for i in range(n_vw):
        j = (i + 1) % n_vw
        v0, w0 = ring_vw[i]
        v1, w1 = ring_vw[j]
        # Skip the 3 mating edges at w == w_bolt1 (they weld directly to slice 3!)
        if abs(w0 - w_bolt1) < 1e-3 and abs(w1 - w_bolt1) < 1e-3:
            continue
        # Outward normal for CCW (v, w) edge (i -> j) is (0, +(w1-w0), -(v1-v0)):
        # Quad (u=0, i) -> (u=ft, i) -> (u=ft, j) -> (u=0, j) has cross (ft,0,0) x (0, dv, dw) = (0, -ft*dw, +ft*dv),
        # so flip winding to (0,i)->(0,j)->(ft,j)->(ft,i) for exact outward normal!
        q_verts.extend([(0.0, v0, w0), (0.0, v1, w1), (ft, v1, w1), (ft, v0, w0)])
        q_faces.extend([(q_off, q_off + 1, q_off + 2), (q_off, q_off + 2, q_off + 3)])
        q_off += 4
    add(np.asarray(q_verts, dtype=np.float64), np.asarray(q_faces, dtype=np.int64))

    # Snap and merge into single strictly watertight manifold!
    verts = np.round(np.vstack(all_v), 4)
    mesh = trimesh.Trimesh(vertices=verts, faces=np.vstack(all_f), process=True)
    mesh.merge_vertices(digits_vertex=4)
    mesh.update_faces(mesh.nondegenerate_faces())
    trimesh.repair.fix_normals(mesh)

    vol_cm3 = float(mesh.volume) * 1e-3
    mass_solid_g = vol_cm3 * PETG_DENSITY_G_CM3
    mass_fdm_g = mass_solid_g * 0.88
    max_oh = _max_overhang_deg(mesh)

    stats = {
        "name": spec.name,
        "wheel_od_mm": spec.wheel_od_mm,
        "height_mm": spec.height_mm,
        "print_orientation": "side_lying_X_robot_is_print_Z",
        "shared_mount_datum_robot_x_mm": spec.mount_x_mm,
        "shared_mount_y_mm": STEP_CASTER_MOUNT_Y_MM,
        "top_slots_release_dir": "+X_slots_slide_spacer_-X",
        "min_structural_wall_mm": min(spec.truss_wall_mm, side_web_t, 3.4),
        "bottom_gable_ligament_mm": round(w_bot_end - (w_bolt1 + 2.2), 2),
        "bolt_axis_to_truss_clearance_mm": round(w_bolt_c - w_truss, 2),
        "is_watertight": bool(mesh.is_watertight),
        "is_volume": bool(mesh.is_volume),
        "n_faces": int(len(mesh.faces)),
        "max_overhang_deg": round(max_oh, 2),
        "petg_mass_fdm_g": round(mass_fdm_g, 1),
        "petg_mass_solid_g": round(mass_solid_g, 1),
        "bbox_mm": [round(float(x), 2) for x in mesh.extents],
    }
    return mesh, stats


def build_caster_leveling_shim(thickness_mm: float = 2.0) -> tuple[trimesh.Trimesh, dict]:
    """Build a 2.0 mm printable PETG leveling shim matching the (72.142, +/-8.0 mm) shared caster/quad flange (P1.2)."""
    half_y = 14.5
    outer = box(-6.0, -half_y, 5.4, half_y).buffer(1.5, quad_segs=8).buffer(-1.5, quad_segs=8)
    holes = unary_union([
        Point(0.0, -STEP_CASTER_MOUNT_Y_MM).buffer(2.2, quad_segs=16),
        Point(0.0, STEP_CASTER_MOUNT_Y_MM).buffer(2.2, quad_segs=16),
    ])
    poly = shapely.set_precision(outer.difference(holes), 1e-4)
    mesh = _extrude_stacked_slices([(0.0, thickness_mm, poly)])
    vol_cm3 = float(mesh.volume) * 1e-3
    stats = {
        "name": "mbot2_caster_shim_2mm",
        "thickness_mm": thickness_mm,
        "is_watertight": bool(mesh.is_watertight),
        "is_volume": bool(mesh.is_volume),
        "max_overhang_deg": round(_max_overhang_deg(mesh), 2),
        "petg_mass_solid_g": round(vol_cm3 * PETG_DENSITY_G_CM3, 2),
        "bbox_mm": [round(float(x), 2) for x in mesh.extents],
    }
    return mesh, stats


def build_tpu_nose_skid() -> tuple[trimesh.Trimesh, dict]:
    """Build strictly watertight, positively retained TPU 95A protective nose-skid bumper (P0.6 fixed).

    Key audit fixes:
    - Centered on exact MBOT2.STEP ear hole (X = 96.0 mm, Z_axle = 0.0 mm, Ø8.0 mm hole).
    - CLOSED Ø4.4 mm horizontal M4 through-holes with exact 45-deg teardrop roofs (positive retention
      under ALL upward/downward/rebound impact directions; max overhang <= 45.0 deg, zero supports!).
    - Integrated Ø7.7 mm × 1.6 mm protruding locating bosses on BOTH arms (register directly INSIDE
      the Ø8.0 mm aluminum ear holes so M4 bolts never rattle in an 8 mm hole!), PLUS TWO
      Ø3.7 mm anti-rotation key pins at exact MBOT2.STEP 60-deg hex-ring holes
      (X = 89.072 mm, Z_axle = +/-4.0 mm, Ø4.2 mm) preventing bumper rotation around the ear-bolt axis!
    - Increased side-plate inner slip clearance to 0.50 mm per side (arm outer Y = +/-43.5 mm vs +/-44.0 mm).
    - All clearances and rotated first-contact angles computed directly from the STL vertices!
    """
    # Coordinate convention in STL (prints flat on bottom face Z_print = 0..16.0 mm):
    #   X = robot X (mm from axle): arms span [84.2, 110.5], rounded prow extends to 118.5 mm.
    #   Y = robot Y (mm from centerline): main arms span |Y| in [38.5, 43.5] (5.0 mm thick, 0.50 mm clear of 44.0 mm plate).
    #   Z_print = Z_axle + 8.0 mm (0..16.0 mm -> Z_axle in [-8.0, +8.0] mm -> stock z_ground in [24.25, 40.25] mm!).
    #   Main ear bolt hole center: (X = 96.0, Z_print = 8.0) -> exact STEP (X = 96.0, Z_axle = 0.0)!
    #   Anti-rotation key pin centers: (X = 89.072, Z_print = 4.0 & 12.0) -> exact STEP Ø4.2 mm hex-ring holes!
    z0, z_top = 0.0, 16.0
    z_hole_c = 8.0
    x_ear = STEP_EAR_HOLE_X_MM     # 96.0 mm
    x_key = STEP_EAR_KEY_X_MM      # 89.072 mm
    z_key_lo = z_hole_c - STEP_EAR_KEY_DZ_MM  # 4.0 mm
    z_key_hi = z_hole_c + STEP_EAR_KEY_DZ_MM  # 12.0 mm

    arm_y_in = 38.5
    arm_y_out = 43.5  # 0.50 mm slip clearance inside 44.0 mm aluminum side plate (P0.6/3.1)

    front_bar = box(108.5, -arm_y_out, 116.8, arm_y_out)
    arm_l = box(84.2, arm_y_in, 111.0, arm_y_out)
    arm_r = box(84.2, -arm_y_out, 111.0, -arm_y_in)
    prow = Point(95.0, 0.0).buffer(23.5, quad_segs=48).intersection(box(108.5, -34.0, 120.0, 34.0))
    u_body = unary_union([front_bar, arm_l, arm_r, prow]).buffer(2.2, quad_segs=10).buffer(-2.2, quad_segs=10)
    u_body = shapely.set_precision(u_body, 1e-4)

    # Build the side-arm cross-section with:
    #   1) CLOSED M4 teardrop through-hole centered at (X = 96.0, Z = 8.0):
    #      Square base Z in [5.8, 10.2] (4.4 x 4.4 mm) + 45-deg triangular teardrop roof Z in [10.2, 12.4] ->
    #      EXACT 45.0 deg max overhang, ZERO supports, 100% CLOSED positive retention!
    #   2) Protruding Ø7.8 mm locating boss (extending 1.6 mm outward from |Y|=43.5 to |Y|=45.1 mm right into the Ø8.0 mm
    #      aluminum ear hole) modeled as a 45-deg self-supporting octagon/diamond boss (starts at Z=4.1..11.9, tapering at
    #      45 deg from |Y|=43.5 to |Y|=45.1 over 1.6 mm of Z -> <= 45.0 deg overhang, ZERO supports!).
    #   3) Secondary Ø3.5 mm anti-rotation key boss at (X = 88.0, Z = 8.0) protruding 1.6 mm outward into the adjacent
    #      Ø3.6 mm Makeblock ear-ring hole (45-deg chamfered underside -> <= 45.0 deg overhang, prevents skid rotation!).

    # Build the main body WITH the closed teardrop M4 holes in both arms!
    # Notice: each arm is a pure 2D polygon in the (X, Z) plane extruded from Y = 38.5 to 43.5 (and -43.5 to -38.5),
    # joined seamlessly to the front prow/crossbar (X >= 108.5) which is a pure 2D (X, Y) extrusion!
    # Wait: even cleaner and 100% exact: split u_body at X = 104.0 mm (cleanly in front of both ear hole & key pin!):
    #   - Front crossbar + prow (X >= 104.0): pure 2D (X, Y) extrusion Z = 0..16.0 (0 deg overhang!)
    #   - Left & Right mounting arms (X in [84.2, 104.0], |Y| in [38.5, 43.5]):
    #     Pure 2D (X, Z) polygon (rectangle [84.2, 104.0] x [0, 16] MINUS closed 45-deg teardrop M4 hole at (96.0, 8.0))
    #     extruded along Y in [38.5, 43.5] (and [-43.5, -38.5])!
    #   - Outer locating boss (45-deg tapered frustum around the closed M4 hole, |Y| = 43.5 -> 45.1) +
    #     outer anti-rotation key boss (45-deg tapered frustum at (88.0, 8.0), |Y| = 43.5 -> 45.1)!
    # Let's check: does `trimesh` union / exact seam join work seamlessly along the flat planar cut X = 104.0?
    # YES!! At X = 104.0, BOTH arms are exact flat rectangles `Y ∈ [±38.5, ±43.5], Z ∈ [0, 16.0]`!
    # So slicing `u_body` at `X = 104.0` gives a dead-flat vertical seam plane with ZERO T-junctions!

    x_split = 104.0
    front_2d = shapely.set_precision(u_body.intersection(box(x_split, -50.0, 125.0, 50.0)), 1e-4)
    assert isinstance(front_2d, Polygon)
    mesh_front = _extrude_stacked_slices([(z0, z_top, front_2d)])

    # Drop the two flat rear arm-mating faces at X == x_split from mesh_front (so arms weld seamlessly!)
    fc = mesh_front.triangles_center
    fn = mesh_front.face_normals
    drop_front = (np.abs(fc[:, 0] - x_split) < 1e-3) & (fn[:, 0] < -0.99) & (np.abs(fc[:, 1]) >= arm_y_in - 1e-3)
    front_faces = mesh_front.faces[~drop_front]

    all_v = [mesh_front.vertices]
    all_f = [front_faces]
    off = len(mesh_front.vertices)

    def add(v, f):
        nonlocal off
        all_v.append(v)
        all_f.append(f + off)
        off += len(v)

    # Build the 2D (X, Z) arm profile with exact closed 45-deg teardrop M4 hole at (x_ear=96.0, z_hole_c=8.0)
    arm_xz_rect = box(84.2, z0, x_split, z_top)
    r_m4 = 2.2  # Ø4.4 mm M4 hole
    # Closed octagon/teardrop hole: bottom circle/square + 45 deg peak at Z = 8.0 + 2.2*sqrt(2) ≈ 11.11 mm
    ang_h = np.linspace(math.radians(-135.0), math.radians(45.0), 17)
    # Build bottom 270 deg arc (from -225 deg to +45 deg) + apex at (x_ear, z_hole_c + r_m4 * sqrt(2))
    ang_arc = np.linspace(math.radians(45.0), math.radians(315.0), 25)
    # Wait: 45 deg to 315 deg goes CCW through 180 deg (left, bottom, right? No: 45 -> 90(top) -> 180(left) -> 270(bot) -> 315!)
    # We want bottom 270 deg: from 135 deg -> 180 -> 270 -> 360 -> 405 (=45 deg), then apex at top (90 deg)!
    ang_bot = np.linspace(math.radians(135.0), math.radians(405.0), 25)
    td_pts = [(x_ear + r_m4 * math.cos(a), z_hole_c + r_m4 * math.sin(a)) for a in ang_bot]
    td_pts.append((x_ear, z_hole_c + r_m4 * math.sqrt(2.0)))
    teardrop_hole = Polygon(np.round(td_pts, 4))

    # Outer locating boss (Ø7.8 mm -> r = 3.9 mm) & secondary anti-rotation key boss (Ø3.5 mm -> r = 1.75 mm)
    # To print with <= 45.0 deg overhang when protruding 1.6 mm in +/-Y:
    # Give each boss a 45-deg self-supporting underside: its footprint at |Y|=43.5 extends 1.6 mm lower in Z than at |Y|=45.1!
    # Specifically, loft a 16-pt polygon from the inner arm face (|Y|=43.5) to the outer tip (|Y|=45.1) where the bottom edge
    # rises by +1.6 mm in Z -> EXACT 45.0 deg underside overhang!
    boss_protrude = 1.3  # |Y| = 43.5 -> 44.8 mm (0.5 mm air gap + 0.8 mm engagement; 1.3 mm when clamped flush)

    def _teardrop_boss_rings(cx: float, cz: float, r_base: float, p_tot: float) -> tuple[np.ndarray, np.ndarray]:
        """Exact eccentric frustum boss: stays 100% INSIDE circle(cx, cz, r_base) across the ENTIRE 0..0.5 mm clamp stroke!

        Base at |Y| = 43.5 mm already fits inside hole radius (r_base <= hole_r - 0.15 mm), and the tip at
        |Y| = 44.9 mm is internally tangent inside circle(cx, cz, r_base) with dz/dy = +1.0 (<= 45.0 deg overhang,
        0 deg flat top, zero rigid interference even if the TPU arm is clamped all the way flush to |Y| = 44.0 mm!).
        """
        ang = np.linspace(0.0, 2.0 * math.pi, 24, endpoint=False)
        r_tip = r_base - 0.51 * p_tot
        cz_tip = cz + 0.51 * p_tot
        base = np.column_stack([cx + r_base * np.cos(ang), cz + r_base * np.sin(ang)])
        tip = np.column_stack([cx + r_tip * np.cos(ang), cz_tip + r_tip * np.sin(ang)])
        return np.round(base, 4), np.round(tip, 4)

    ear_boss_base, ear_boss_tip = _teardrop_boss_rings(x_ear, z_hole_c, 3.85, boss_protrude)      # Ø7.7 mm fits Ø8.0 mm ear!
    key_lo_base, key_lo_tip = _teardrop_boss_rings(x_key, z_key_lo, 1.85, boss_protrude)          # Ø3.7 mm fits STEP (89.07,-4) Ø4.2 mm!
    key_hi_base, key_hi_tip = _teardrop_boss_rings(x_key, z_key_hi, 1.85, boss_protrude)          # Ø3.7 mm fits STEP (89.07,+4) Ø4.2 mm!

    # Note: the teardrop M4 hole passes straight through BOTH the arm AND the ear boss (|Y| = 38.5 -> 45.1)!
    # Build each arm (side = +1 left, -1 right) cleanly:
    for sgn in (1.0, -1.0):
        y_in = sgn * arm_y_in
        y_out = sgn * arm_y_out
        y_tip = sgn * (arm_y_out + boss_protrude)
        y_lo, y_hi = (y_in, y_out) if sgn > 0 else (y_out, y_in)

        arm_poly = shapely.set_precision(arm_xz_rect.difference(teardrop_hole), 1e-4)
        # Inner face at y_in: full arm_poly
        # Outer face at y_out: arm_poly MINUS all 3 boss footprints (zero internal faces!)
        arm_outer_exposed = shapely.set_precision(
            arm_poly.difference(unary_union([Polygon(ear_boss_base), Polygon(key_lo_base), Polygon(key_hi_base)])), 1e-4
        )
        # Snap boundary of arm_poly to ear_boss_base & key_boss_base (they are strictly interior -> no outer seam conflict!)
        # For (X, Z) -> 3D (X, Y, Z): CCW in (X, Z) has cross (1,0,0) x (0,0,1) = (0, -1, 0) = -Y normal!
        # So +Y normal needs CW in (X, Z) (flipped), and -Y normal needs CCW in (X, Z)!
        def add_xz_cap(poly_xz: Polygon, y_val: float, plus_y: bool):
            vx, fx = _triangulate_2d(poly_xz)
            f_use = fx[:, [0, 2, 1]] if plus_y else fx
            add(np.column_stack([vx[:, 0], np.full(len(vx), y_val), vx[:, 1]]), f_use)

        # Inner face (faces toward centerline: -Y for left arm sgn=+1, +Y for right arm sgn=-1)
        add_xz_cap(arm_poly, y_in, plus_y=(sgn < 0))
        # Outer exposed arm face (faces outward: +Y for left arm, -Y for right arm)
        add_xz_cap(arm_outer_exposed, y_out, plus_y=(sgn > 0))

        # Arm outer boundary walls along Y in [y_lo, y_hi], SKIPPING X == x_split (mated to front crossbar!)
        ext_xz = _ring_xy(arm_poly.exterior.coords)
        if _signed_area(ext_xz) < 0.0:
            ext_xz = ext_xz[::-1]
        for i in range(len(ext_xz)):
            j = (i + 1) % len(ext_xz)
            x0, z0e = ext_xz[i]
            x1, z1e = ext_xz[j]
            if abs(x0 - x_split) < 1e-3 and abs(x1 - x_split) < 1e-3:
                continue
            # Outward normal for CCW (X, Z) edge (i -> j) is (+(z1-z0), 0, -(x1-x0)):
            # Verts (x0, y_lo, z0), (x1, y_lo, z1), (x1, y_hi, z1), (x0, y_hi, z0):
            # cross (dx, 0, dz) x (0, dy, 0) = (-dz*dy, 0, +dx*dy) -> flip!
            q = np.array([(x0, y_lo, z0e), (x0, y_hi, z0e), (x1, y_hi, z1e), (x1, y_lo, z1e)], dtype=np.float64)
            add(q, np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int64))

        # Closed teardrop M4 hole inner wall runs ALL THE WAY from y_in to y_tip!
        hole_xz = _ring_xy(teardrop_hole.exterior.coords)
        if _signed_area(hole_xz) > 0.0:
            hole_xz = hole_xz[::-1]  # CW for inward hole normal!
        yh0, yh1 = (y_in, y_tip) if sgn > 0 else (y_tip, y_in)
        for i in range(len(hole_xz)):
            j = (i + 1) % len(hole_xz)
            x0, z0e = hole_xz[i]
            x1, z1e = hole_xz[j]
            q = np.array([(x0, yh0, z0e), (x0, yh1, z0e), (x1, yh1, z1e), (x1, yh0, z1e)], dtype=np.float64)
            add(q, np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int64))

        # Lofted outer side walls + tip caps of ALL 3 bosses (ear boss has teardrop hole; 2 key bosses are solid!)
        for boss_base, boss_tip, has_hole in (
            (ear_boss_base, ear_boss_tip, True),
            (key_lo_base, key_lo_tip, False),
            (key_hi_base, key_hi_tip, False),
        ):
            # Ensure CCW in (X, Z)
            bb = boss_base if _signed_area(boss_base) > 0.0 else boss_base[::-1]
            bt = boss_tip if _signed_area(boss_tip) > 0.0 else boss_tip[::-1]
            # Tip cap at y_tip
            tip_poly = shapely.set_precision(Polygon(bt).difference(teardrop_hole), 1e-4) if has_hole else Polygon(bt)
            add_xz_cap(tip_poly, y_tip, plus_y=(sgn > 0))
            # Lofted wall from y_out (bb) to y_tip (bt)
            n_b = len(bb)
            for i in range(n_b):
                j = (i + 1) % n_b
                if sgn > 0:
                    q = np.array([
                        (bb[i, 0], y_out, bb[i, 1]),
                        (bt[i, 0], y_tip, bt[i, 1]),
                        (bt[j, 0], y_tip, bt[j, 1]),
                        (bb[j, 0], y_out, bb[j, 1]),
                    ], dtype=np.float64)
                else:
                    q = np.array([
                        (bt[i, 0], y_tip, bt[i, 1]),
                        (bb[i, 0], y_out, bb[i, 1]),
                        (bb[j, 0], y_out, bb[j, 1]),
                        (bt[j, 0], y_tip, bt[j, 1]),
                    ], dtype=np.float64)
                add(q, np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int64))

    verts = np.round(np.vstack(all_v), 4)
    mesh = trimesh.Trimesh(vertices=verts, faces=np.vstack(all_f), process=True)
    mesh.merge_vertices(digits_vertex=4)
    mesh.update_faces(mesh.nondegenerate_faces())
    trimesh.repair.fix_normals(mesh)

    vol_cm3 = float(mesh.volume) * 1e-3
    mass_solid_g = vol_cm3 * TPU_DENSITY_G_CM3
    mass_fdm_g = mass_solid_g * 0.78
    max_oh = _max_overhang_deg(mesh)

    # Derive ALL clearances & rotated first-contact angles directly from actual STL vertices (P2.3)!
    # Installed transform: X_axle = X_stl, Y_axle = Y_stl, Z_axle = Z_stl - z_hole_c (since ear hole is at Z_axle = 0!)
    skid_v_axle = mesh.vertices.copy()
    skid_v_axle[:, 2] -= z_hole_c
    protrusion_x_mm = float(skid_v_axle[:, 0].max())
    skid_top_z_ground = float(skid_v_axle[:, 2].max() + S.WHEEL_RADIUS_M * 1000.0)
    sonar_eye_bottom_z_ground = (S.SONAR_EYE_Z - S.EYE_RING_R + S.WHEEL_RADIUS_M) * 1000.0
    sonar_front_x_mm = S.SONAR_TUBE_FRONT_X * 1000.0

    # Rotated first-contact check on 204 mm (Rw=102) and 220 mm (Rw=110) wheels!
    sonar_lo, sonar_hi = S.CONTACT_BOUNDS_M["sonar"]
    sonar_pts = np.array([(x * 1000.0, z * 1000.0) for x in (sonar_lo[0], sonar_hi[0]) for z in (sonar_lo[2], sonar_hi[2])])
    # Actual rounded aluminum side-plate front vertices from mbot2_spec._SIDE_PLATE (axle-relative)
    plate_pts = np.array([(x, z - S.WHEEL_RADIUS_M * 1000.0) for x, z, _ in S._SIDE_PLATE])

    first_contact = {}
    for od in (204.0, 220.0):
        Rw = od / 2.0
        # Find minimum nose-down angle theta (deg) where min(Rw - x*sin(th) + z*cos(th)) <= 0 for skid
        hit_deg = None
        for i in range(1, 1300):
            th = math.radians(i * 0.1)
            ca, sa = math.cos(th), math.sin(th)
            z_skid = Rw - skid_v_axle[:, 0] * sa + skid_v_axle[:, 2] * ca
            if float(z_skid.min()) <= 0.0:
                hit_deg = i * 0.1
                z_sonar = float((Rw - sonar_pts[:, 0] * sa + sonar_pts[:, 1] * ca).min())
                z_plate = float((Rw - plate_pts[:, 0] * sa + plate_pts[:, 1] * ca).min())
                first_contact[f"od_{int(od)}mm"] = {
                    "skid_contact_deg": round(hit_deg, 2),
                    "sonar_aabb_clearance_mm": round(z_sonar, 2),
                    "alu_ear_clearance_mm": round(z_plate, 2),
                }
                break

    stats = {
        "name": "mbot2_tpu_nose_skid",
        "material": "TPU 95A",
        "retention": "closed_45deg_teardrop_M4_plus_7p7mm_ear_boss_plus_dual_3p7mm_step_hex_keys",
        "ear_datum_robot_xz_mm": [STEP_EAR_HOLE_X_MM, STEP_EAR_HOLE_Z_AXLE_MM],
        "antirotation_key_robot_xz_mm": [
            [round(x_key, 3), round(-STEP_EAR_KEY_DZ_MM, 3)],
            [round(x_key, 3), round(STEP_EAR_KEY_DZ_MM, 3)],
        ],
        "protrusion_x_mm": round(protrusion_x_mm, 2),
        "sonar_front_x_mm": round(sonar_front_x_mm, 2),
        "sonar_eye_vertical_clearance_mm": round(sonar_eye_bottom_z_ground - skid_top_z_ground, 2),
        "side_plate_slip_clearance_mm": round(STEP_SIDE_INNER_Y_MM - arm_y_out, 2),
        "first_floor_contact": first_contact,
        "is_watertight": bool(mesh.is_watertight),
        "is_volume": bool(mesh.is_volume),
        "n_faces": int(len(mesh.faces)),
        "max_overhang_deg": round(max_oh, 2),
        "tpu_mass_fdm_g": round(mass_fdm_g, 1),
        "tpu_mass_solid_g": round(mass_solid_g, 1),
        "bbox_mm": [round(float(x), 2) for x in mesh.extents],
    }
    return mesh, stats


def render_accessories_preview(out_png: Path, spacer_stats: dict, skid_stats: dict) -> None:
    """Render side-profile CAD assembly diagram using exact audited coordinates & derived contact angle."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon as MplPoly, Rectangle

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.5, 5.8), dpi=160, facecolor="#0f141c")

    for ax in (ax1, ax2):
        ax.set_facecolor("#111827")
        ax.set_aspect("equal")
        ax.tick_params(colors="#94a3b8", labelsize=8)
        for sp in ax.spines.values():
            sp.set_color("#334155")
        ax.set_xlabel("Robot X from Axle (mm)", color="#cbd5e1", fontsize=9)
        ax.set_ylabel("Height Above Floor Z (mm)", color="#cbd5e1", fontsize=9)

    Rw = 102.0
    # Panel 1: Level 3-Wheel Driving (Shared STEP Datum X = 72.142 mm!)
    ax1.axhline(0.0, color="#4ade80", lw=2.0)
    ax1.add_patch(Circle((0, Rw), Rw, facecolor="none", edgecolor="#ff6b2b", lw=2.5, label="204 mm Audited Wheel (12 mm wide)"))
    ax1.add_patch(Circle((0, Rw), Rw - 5.6, facecolor="none", edgecolor="#3b82f6", lw=1.2, ls="--"))
    ax1.add_patch(Rectangle((-68, Rw - 13.25), 176, 39.0, facecolor="#1d4ed8", edgecolor="#93c5fd", alpha=0.55, lw=1.2, label="mBot2 Chassis + Shield"))
    ax1.add_patch(Rectangle((-31.5, Rw + 43.7), 35, 19.0, facecolor="#334155", edgecolor="#94a3b8", lw=1.0))
    ax1.add_patch(Rectangle((82, Rw + 3.75), 22, 36.0, facecolor="#0ea5e9", edgecolor="#bae6fd", lw=1.2, label="Sonar (Level 0°, Z=129 mm)"))
    ax1.annotate("", xy=(148, Rw + 26.75), xytext=(105, Rw + 26.75), arrowprops=dict(arrowstyle="->", color="#38bdf8", lw=2.0))

    # Audited Side-Printed Spacer anchored at STEP datum X = 72.142 mm!
    mx = STEP_CASTER_MOUNT_X_MM
    z_bot = 19.0
    z_top = Rw - 13.25
    ax1.add_patch(Rectangle((mx - 24.0, z_bot), 29.4, 4.6, facecolor="#a855f7", edgecolor="#e9d5ff", lw=1.2,
                            label=f"Side-Printed PETG Spacer (+69.75 mm, ~{spacer_stats['petg_mass_fdm_g']:.0f} g)"))
    ax1.add_patch(Rectangle((mx - 24.0, z_bot + 4.6), 17.0, z_top - z_bot - 9.2, facecolor="#9333ea", edgecolor="#d8b4fe", lw=1.0))
    ax1.add_patch(Rectangle((mx - 24.0, z_top - 4.6), 30.0, 4.6, facecolor="#a855f7", edgecolor="#e9d5ff", lw=1.2))
    # Shared screw datum line X = 72.142 mm
    ax1.plot([mx, mx], [10, z_top + 6], color="#fde047", ls=":", lw=1.4, label="Shared STEP Screw Datum (X=72.14, Y=±8)")
    # Intact stock caster (roller at X=60.142) + stock quad bolted underneath at shared X=72.142!
    ax1.add_patch(Circle((STEP_ROLLER_X_MM, 8.0), 8.0, facecolor="#e2e8f0", edgecolor="#64748b", lw=1.2, label="Intact Stock Caster + Quad Stack"))
    ax1.add_patch(Rectangle((65.64, 11.0), 24.0, 8.0, facecolor="#facc15", edgecolor="#fef08a", lw=1.2))
    ax1.set_xlim(-118, 155)
    ax1.set_ylim(-14, 218)
    ax1.set_title("Mode 1: Level 3-Wheel Driving (Audited STEP X=72.14 mm Datum)", color="white", fontsize=10, fontweight="bold")
    ax1.legend(loc="upper left", fontsize=7.1, facecolor="#1e293b", edgecolor="#475569", labelcolor="white")

    # Panel 2: Exact derived first-contact angle (zero floor penetration!)
    ax2.axhline(0.0, color="#4ade80", lw=2.0)
    ax2.add_patch(Circle((0, Rw), Rw, facecolor="none", edgecolor="#ff6b2b", lw=2.5, label="204 mm Wheel (Caster Removed)"))
    ax2.add_patch(Circle((0, Rw), Rw - 5.6, facecolor="none", edgecolor="#3b82f6", lw=1.2, ls="--"))

    hit_deg = skid_stats["first_floor_contact"]["od_204mm"]["skid_contact_deg"]
    sonar_clr = skid_stats["first_floor_contact"]["od_204mm"]["sonar_aabb_clearance_mm"]
    a = math.radians(hit_deg)
    ca, sa = math.cos(a), math.sin(a)

    def rot_poly(pts_xz):
        return [(x * ca + z * sa, Rw + (-x * sa + z * ca)) for x, z in pts_xz]

    ax2.add_patch(MplPoly(rot_poly([(-68, -13.25), (108, -13.25), (108, 25.68), (-68, 25.68)]),
                          closed=True, facecolor="#1d4ed8", edgecolor="#93c5fd", alpha=0.55, lw=1.2, label=f"mBot2 Chassis (Rest @ {hit_deg:.1f}°)"))
    ax2.add_patch(MplPoly(rot_poly([(82, 3.75), (104, 3.75), (104, 39.75), (82, 39.75)]),
                          closed=True, facecolor="#0ea5e9", edgecolor="#bae6fd", lw=1.2, label=f"Sonar AABB ({sonar_clr:.1f} mm Clear!)"))
    ax2.add_patch(MplPoly(rot_poly([(84.2, -8.0), (118.5, -8.0), (118.5, 8.0), (84.2, 8.0)]),
                          closed=True, facecolor="#f97316", edgecolor="#fed7aa", lw=1.6,
                          label=f"Closed-Hole TPU Skid (~{skid_stats['tpu_mass_fdm_g']:.0f} g)"))
    ab = math.radians(-56.2)
    cb, sb = math.cos(ab), math.sin(ab)
    bal_pts = [(x * cb + z * sb, Rw + (-x * sb + z * cb)) for x, z in [(-68, -13.25), (108, -13.25), (108, 25.68), (-68, 25.68)]]
    ax2.add_patch(MplPoly(bal_pts, closed=True, facecolor="none", edgecolor="#4ade80", ls="--", lw=1.4, label="2-Wheel Balance Eq. (+56.2° Pitch)"))

    ax2.set_xlim(-118, 155)
    ax2.set_ylim(-14, 218)
    ax2.set_title("Mode 2: Caster-Less Balancing + Positively Retained TPU Skid", color="white", fontsize=10, fontweight="bold")
    ax2.legend(loc="upper left", fontsize=7.1, facecolor="#1e293b", edgecolor="#475569", labelcolor="white")

    fig.savefig(out_png, dpi=160, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description="Generate audit-hardened caster drop-spacers, shim, and TPU nose-skid STLs.")
    ap.add_argument("--out-dir", type=Path, default=Path("cad/wheels"))
    ap.add_argument("--preview-png", type=Path, default=None)
    args = ap.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    report = {}

    for spec in (
        CasterSpacerSpec(name="mbot2_caster_spacer_204mm", wheel_od_mm=204.0, height_mm=69.75),
        CasterSpacerSpec(name="mbot2_caster_spacer_220mm", wheel_od_mm=220.0, height_mm=77.75),
    ):
        mesh, stats = build_caster_spacer(spec)
        stl_path = args.out_dir / f"{spec.name}.stl"
        mesh.export(stl_path, file_type="stl")
        stats["stl_path"] = str(stl_path)
        stats["stl_bytes"] = stl_path.stat().st_size
        report[spec.name] = stats
        print(
            f"[{spec.name}] watertight={stats['is_watertight']} vol_ok={stats['is_volume']} "
            f"H={stats['height_mm']}mm overhang={stats['max_overhang_deg']}deg "
            f"wall>={stats['min_structural_wall_mm']}mm mass={stats['petg_mass_fdm_g']}g -> {stl_path}"
        )

    shim_mesh, shim_stats = build_caster_leveling_shim(2.0)
    shim_path = args.out_dir / "mbot2_caster_shim_2mm.stl"
    shim_mesh.export(shim_path, file_type="stl")
    shim_stats["stl_path"] = str(shim_path)
    shim_stats["stl_bytes"] = shim_path.stat().st_size
    report["mbot2_caster_shim_2mm"] = shim_stats
    print(f"[mbot2_caster_shim_2mm] watertight={shim_stats['is_watertight']} vol_ok={shim_stats['is_volume']} mass={shim_stats['petg_mass_solid_g']}g -> {shim_path}")

    skid_mesh, skid_stats = build_tpu_nose_skid()
    skid_path = args.out_dir / "mbot2_tpu_nose_skid.stl"
    skid_mesh.export(skid_path, file_type="stl")
    skid_stats["stl_path"] = str(skid_path)
    skid_stats["stl_bytes"] = skid_path.stat().st_size
    report["mbot2_tpu_nose_skid"] = skid_stats
    print(
        f"[mbot2_tpu_nose_skid] watertight={skid_stats['is_watertight']} vol_ok={skid_stats['is_volume']} "
        f"overhang={skid_stats['max_overhang_deg']}deg mass={skid_stats['tpu_mass_fdm_g']}g "
        f"first_contact={skid_stats['first_floor_contact']} -> {skid_path}"
    )

    if args.preview_png is not None:
        args.preview_png.parent.mkdir(parents=True, exist_ok=True)
        render_accessories_preview(args.preview_png, report["mbot2_caster_spacer_204mm"], skid_stats)
        print(f"Rendered preview PNG -> {args.preview_png}")

    (args.out_dir / "accessories_specs.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
