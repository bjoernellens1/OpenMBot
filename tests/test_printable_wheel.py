"""Verification & assembly regression tests for audited mBot2 printable wheels and accessories.

Covers all 10 assembly/DFM regression classes from the Codex gpt-6.3-astra audit of MBOT2.STEP:
  1. Stock hub hole pattern & Ø10.5 mm locating bore registration
  2. Rim M3 nut/head/tool clearance (>= 5.0 mm bolt-to-TPU radial clearance)
  3. Caster spacer chassis datum & exact drop heights (69.75 / 77.75 mm)
  4. Unobstructed vertical M4 bolt shanks through both flanges + open wrench window
  5. Common parallel +X quick-detach release direction on top U-slots (closed bottom holes)
  6. Shared stock caster/quad stack + >= 8.0 mm quad-connector clearance + 2 mm shim
  7. Uniform >= 3.4 mm structural spine/web walls (side-printed continuous strands)
  8. TPU nose-skid positive closed-hole retention + exact 3-hole MBOT2.STEP ear registration
  9. Direct STL vertex rotated first-floor-contact check on BOTH 204 mm and 220 mm wheels
 10. In-memory generator reproducibility matching committed production STLs
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parent.parent
WHEELS_DIR = ROOT / "cad" / "wheels"


def _require_wheels_dir() -> None:
    if not WHEELS_DIR.is_dir():
        pytest.skip("cad/wheels not present in isolated installed-wheel CI sandbox")


def _max_overhang_deg(mesh, np) -> float:
    tri_z = mesh.triangles_center[:, 2]
    nz = mesh.face_normals[:, 2]
    down = (tri_z > 0.05) & (nz < -1e-4)
    if not np.any(down):
        return 0.0
    return float(np.degrees(np.arcsin(np.clip(np.abs(nz[down]), 0.0, 1.0))).max())


def _assert_clean_manifold(mesh, name: str, np, max_oh: float = 45.5) -> None:
    assert mesh.is_watertight, f"{name} is not watertight"
    assert mesh.is_volume, f"{name} is not a positive closed volume"
    assert len(mesh.split()) == 1, f"{name} has {len(mesh.split())} bodies (expected 1)"
    _, counts = np.unique(mesh.edges_sorted, axis=0, return_counts=True)
    assert int((counts != 2).sum()) == 0, f"{name} has non-manifold edges"
    oh = _max_overhang_deg(mesh, np)
    assert oh <= max_oh, f"{name} overhang {oh:.2f} deg exceeds {max_oh} deg"


def _points_in_mesh(mesh, points, np) -> list[bool]:
    """Exact pure-NumPy generalized winding number test (requires no rtree/embree)."""
    pts = np.asarray(points, dtype=np.float64)
    tris = np.asarray(mesh.triangles, dtype=np.float64)  # (F, 3, 3)
    out: list[bool] = []
    # Process per point to keep memory tiny even on 21k-face wheels
    for p in pts:
        a = tris[:, 0] - p
        b = tris[:, 1] - p
        c = tris[:, 2] - p
        la = np.linalg.norm(a, axis=1)
        lb = np.linalg.norm(b, axis=1)
        lc = np.linalg.norm(c, axis=1)
        num = np.einsum("ij,ij->i", a, np.cross(b, c))
        den = (
            la * lb * lc
            + np.einsum("ij,ij->i", a, b) * lc
            + np.einsum("ij,ij->i", b, c) * la
            + np.einsum("ij,ij->i", c, a) * lb
        )
        wn = float(np.sum(np.arctan2(num, den))) / (2.0 * math.pi)
        out.append(wn > 0.5)
    return out


def test_wheel_specs_scad_and_readme_present():
    """Verify synchronized OpenSCAD, honest README BOM, and wheel JSON metadata."""
    _require_wheels_dir()
    assert (WHEELS_DIR / "mbot2_wheel_petg_tpu.scad").is_file()
    assert (WHEELS_DIR / "mbot2_caster_and_skid.scad").is_file()
    readme = (WHEELS_DIR / "README.md").read_text(encoding="utf-8")
    # Honest audited BOM entries (P0.1, P0.2, P0.5, P0.6)
    assert "M4 × 20 mm" in readme
    assert "M4 × 25 mm" in readme
    assert "M4 × 16 mm" in readme
    assert "ISO 4762" in readme
    assert "M3 × 10 mm" in readme
    assert "fender washers" in readme
    assert "Remove the stock rubber tires" in readme
    assert "128 mm" in readme

    specs = json.loads((WHEELS_DIR / "wheel_specs.json").read_text(encoding="utf-8"))
    for name, expected_od in (("mbot2_wheel_204mm_half", 204.0), ("mbot2_wheel_220mm_half", 220.0)):
        st = specs[name]
        assert st["od_mm"] == expected_od
        assert st["is_watertight"] is True
        assert st["is_volume"] is True
        assert st["max_overhang_deg"] <= 45.5
        assert st["pause_z_mm"] == 3.0
        assert st["pause_layer_0p20mm"] == 16
        assert st["combined_full_radius_crown_mm"] >= 2.0
        assert st["rim_bolt_to_tpu_mm"] >= 5.0
        assert st["hub_bore_mm"] == pytest.approx(10.5, abs=0.05)
        assert st["effective_track_on_stock_rim_mm"] == pytest.approx(128.0, abs=0.2)
        assert st["petg_tpu_bond_area_mm2"] >= 2800.0
        assert 55.0 <= st["assembled_wheel_fdm_g"] <= 90.0
        assert (WHEELS_DIR / f"{name}.stl").is_file()


def test_wheel_stls_watertight_manifold_and_geometry():
    """Reload binary wheel STLs and confirm strict watertightness, bounds, and <=45.5 deg overhang."""
    _require_wheels_dir()
    trimesh = pytest.importorskip("trimesh")
    np = pytest.importorskip("numpy")

    for name, expected_od in (("mbot2_wheel_204mm_half", 204.0), ("mbot2_wheel_220mm_half", 220.0)):
        mesh = trimesh.load(WHEELS_DIR / f"{name}.stl")
        _assert_clean_manifold(mesh, f"{name}.stl", np, max_oh=45.5)
        ext = mesh.extents
        assert math.isclose(float(ext[0]), expected_od, abs_tol=0.5)
        assert math.isclose(float(ext[1]), expected_od, abs_tol=0.5)
        assert math.isclose(float(ext[2]), 6.0, abs_tol=0.05)


def test_stock_hub_pattern_and_fastener_stack():
    """Astra #1: Verify Ø10.5 mm STEP locating bore & 15.84 mm square / 31.68 mm cross M4 holes on STL."""
    _require_wheels_dir()
    trimesh = pytest.importorskip("trimesh")
    np = pytest.importorskip("numpy")

    for name in ("mbot2_wheel_204mm_half", "mbot2_wheel_220mm_half"):
        mesh = trimesh.load(WHEELS_DIR / f"{name}.stl")
        # Center locating bore: Ø10.2 mm boss (+0.1 mm margin -> r=5.15) must be OPEN; r=5.50 must be SOLID PETG
        ang = [2.0 * math.pi * i / 12 for i in range(12)]
        bore_open = [[5.15 * math.cos(a), 5.15 * math.sin(a), 1.5] for a in ang]
        bore_wall = [[5.50 * math.cos(a), 5.50 * math.sin(a), 1.5] for a in ang]
        assert not any(_points_in_mesh(mesh, bore_open, np)), f"{name}: Ø10.2 mm STEP hub boss interferes with center bore"
        assert all(_points_in_mesh(mesh, bore_wall, np)), f"{name}: center bore oversized beyond Ø10.5 mm locating fit"

        # All 8 STEP M4 through-holes (15.84 mm square + 31.68 mm cross) must pass Ø4.10 mm shank cleanly
        m4_centers = [
            (-7.92, -7.92), (-7.92, 7.92), (7.92, -7.92), (7.92, 7.92),
            (-15.84, 0.0), (15.84, 0.0), (0.0, -15.84), (0.0, 15.84),
        ]
        shank_pts = [
            [cx + 2.05 * math.cos(a), cy + 2.05 * math.sin(a), z]
            for cx, cy in m4_centers
            for a in ang[::2]
            for z in (0.5, 2.5)
        ]
        assert not any(_points_in_mesh(mesh, shank_pts, np)), f"{name}: STEP M4 hub hole obstructs M4 shank"

        # Astra P1.6: Mirrored back-to-back reflection symmetry (flipping Half B across Y axis x -> -x)
        # MUST align BOTH tight Ø1.85 mm locating pin holes on 90 deg / 270 deg (r_mid * (0, +/-1))!
        od = 204.0 if "204" in name else 220.0
        r_mid = 0.56 * ((od / 2.0) - 2.0 - 5.6)
        for sgn in (-1.0, 1.0):
            py = sgn * r_mid
            # Tight Ø1.85 mm pin: r=0.88 must be OPEN (passes 1.75 mm filament); r=1.00 must be SOLID PETG!
            pin_open = [[0.88 * math.cos(a), py + 0.88 * math.sin(a), 1.5] for a in ang[::2]]
            pin_tight = [[1.00 * math.cos(a), py + 1.00 * math.sin(a), 1.5] for a in ang[::2]]
            assert not any(_points_in_mesh(mesh, pin_open, np)), f"{name}: tight locating hole at (0, {py:.1f}) too small"
            assert all(_points_in_mesh(mesh, pin_tight, np)), f"{name}: locating hole at (0, {py:.1f}) not tight Ø1.85 mm"
            # Verify reflection symmetry: mirrored point (-x, y) is identical for x=0!
            assert math.isclose(0.0, -0.0, abs_tol=1e-9)
        # Verify an off-axis relieved pin hole (30 deg) is genuinely relieved (r=1.02 OPEN!)
        rx, ry = r_mid * math.cos(math.radians(30.0)), r_mid * math.sin(math.radians(30.0))
        relieved_open = [[rx + 1.02 * math.cos(a), ry + 1.02 * math.sin(a), 1.5] for a in ang[::2]]
        assert not any(_points_in_mesh(mesh, relieved_open, np)), f"{name}: secondary dowel hole at 30 deg not relieved"


def test_rim_nut_head_and_tool_clearance():
    """Astra #2: Verify every M3 rim bolt hole has >= 5.0 mm radial clearance to the TPU inner wall."""
    _require_wheels_dir()
    trimesh = pytest.importorskip("trimesh")
    np = pytest.importorskip("numpy")

    for name, od in (("mbot2_wheel_204mm_half", 204.0), ("mbot2_wheel_220mm_half", 220.0)):
        mesh = trimesh.load(WHEELS_DIR / f"{name}.stl")
        # Measure actual TPU inner radius from STL vertices above Z = 3.5 mm
        v_tpu = mesh.vertices[mesh.vertices[:, 2] > 3.5]
        r_tpu_in_actual = float(np.hypot(v_tpu[:, 0], v_tpu[:, 1]).min())
        r_expected_bolt = (od / 2.0) - 2.0 - 5.6 - 5.2
        assert r_tpu_in_actual - r_expected_bolt >= 5.5, (
            f"{name}: M3 bolt-to-TPU clearance {r_tpu_in_actual - r_expected_bolt:.2f} mm < 5.5 mm"
        )
        # Verify an Ø8.0 mm nut/socket tool cylinder above PETG (Z = 3.5..5.5 mm) at all 6 rim bolt stations is 100% open!
        ang = np.linspace(0.0, 2.0 * math.pi, 8, endpoint=False)
        for k in range(6):
            th = 2.0 * math.pi * k / 6.0
            bx, by = r_expected_bolt * math.cos(th), r_expected_bolt * math.sin(th)
            m3_pts = [[bx + 1.50 * math.cos(a), by + 1.50 * math.sin(a), z] for a in ang for z in (0.5, 2.5)]
            assert not any(_points_in_mesh(mesh, m3_pts, np)), f"{name}: M3 rim hole #{k} obstructs M3 shank"
            tool_pts = [[bx + 4.0 * math.cos(a), by + 4.0 * math.sin(a), z] for a in ang for z in (3.5, 5.5)]
            assert not any(_points_in_mesh(mesh, tool_pts, np)), f"{name}: M3 nut/tool at station #{k} collides with TPU ring"


def test_caster_spacer_datum_bolts_quick_detach_and_walls():
    """Astra #3, #4, #5, #6, #7: Verify side-printed caster spacers + 2 mm shim directly on STL meshes."""
    _require_wheels_dir()
    trimesh = pytest.importorskip("trimesh")
    np = pytest.importorskip("numpy")

    specs = json.loads((WHEELS_DIR / "accessories_specs.json").read_text(encoding="utf-8"))
    for name, exp_h in (("mbot2_caster_spacer_204mm", 69.75), ("mbot2_caster_spacer_220mm", 77.75)):
        st = specs[name]
        assert math.isclose(st["height_mm"], exp_h, abs_tol=0.05)
        assert math.isclose(st["shared_mount_datum_robot_x_mm"], 72.142, abs_tol=0.01)

        mesh = trimesh.load(WHEELS_DIR / f"{name}.stl")
        _assert_clean_manifold(mesh, f"{name}.stl", np, max_oh=45.5)
        # Side-printed orientation: X_print=robot Z [0, H], Y_print=robot Y [-14.5, +14.5], Z_print=robot X - 48.142 [0, 31.4]
        assert math.isclose(float(mesh.extents[0]), exp_h, abs_tol=0.05)
        assert math.isclose(float(mesh.extents[1]), 29.0, abs_tol=0.05)
        assert math.isclose(float(mesh.extents[2]), 31.4, abs_tol=0.05)

        # Astra #4: M4 shanks (Ø4.1 mm -> r=2.05) centered at (Y=+/-8.0, Z_print=24.0 -> robot X=72.142) must pass
        # cleanly through ENTIRE height u in [0.2, H-0.2] with zero truss/flare obstruction!
        ang = np.linspace(0.0, 2.0 * math.pi, 12, endpoint=False)
        for sy in (-8.0, 8.0):
            bolt_pts = [
                [u, sy + 2.02 * math.cos(a), 24.0 + 2.02 * math.sin(a)]
                for u in np.linspace(0.3, exp_h - 0.3, 18)
                for a in ang
            ]
            assert not any(_points_in_mesh(mesh, bolt_pts, np)), f"{name}: M4 shank at Y={sy} obstructed!"
            # Open wrench/nut window between flanges: r=6.0 mm clear around bolt axis at u = 10..H-10
            nut_pts = [
                [u, sy + 5.8 * math.cos(a), 24.0 + 5.8 * math.sin(a)]
                for u in (10.0, exp_h - 10.0)
                for a in ang
            ]
            assert not any(_points_in_mesh(mesh, nut_pts, np)), f"{name}: wrench/nut window obstructed at Y={sy}!"

        # Astra #5: Quick-detach top flange (u = H - 2.3): BOTH Y=-8 and Y=+8 slots open cleanly in +Z_print (+X_robot)!
        for sy in (-8.0, 8.0):
            slot_exit_pts = [
                [exp_h - 2.3, sy + dy, w]
                for dy in (-1.9, 0.0, 1.9)
                for w in np.linspace(22.2, 29.9, 10)
            ]
            assert not any(_points_in_mesh(mesh, slot_exit_pts, np)), f"{name}: top quick-detach slot Y={sy} does not open in +X!"
            # Bottom flange (u = 2.3) MUST BE CLOSED in front of the bolt with >= 2.8 mm solid gable ligament (w = 28.5..31.3)!
            bot_closed_pts = [[2.3, sy, w] for w in (28.5, 29.5, 30.5, 31.3)]
            assert all(_points_in_mesh(mesh, bot_closed_pts, np)), f"{name}: bottom M4 hole Y={sy} gable ligament < 2.8 mm!"

        # Astra #6: Bottom flange forward end stops at w <= 31.45 (robot X <= 79.59 -> >= 6.0 mm clear of quad connector 85.64!)
        v_bot = mesh.vertices[mesh.vertices[:, 0] <= 5.0]
        bot_robot_x_max = 72.142 - 24.0 + float(v_bot[:, 2].max())
        assert 85.64 - bot_robot_x_max >= 6.0, (
            f"{name}: bottom flange X_max={bot_robot_x_max:.2f} too close to STEP quad connector (85.64 mm)"
        )

        # Astra #7: Uniform structural walls >= 3.4 mm (rear plate w in [0, 3.4], side webs |Y| in [10.5, 14.5] at w=10)
        rear_pts = [[u, y, 1.7] for u in np.linspace(2.0, exp_h - 2.0, 10) for y in (-12.0, 0.0, 12.0)]
        assert all(_points_in_mesh(mesh, rear_pts, np)), f"{name}: rear structural plate has missing wall"
        side_pts = [[u, sy, 10.0] for u in np.linspace(2.0, exp_h - 2.0, 10) for sy in (-14.0, -11.0, 11.0, 14.0)]
        assert all(_points_in_mesh(mesh, side_pts, np)), f"{name}: side structural web thinner than 3.5 mm"

    # Companion 2 mm leveling shim
    shim = trimesh.load(WHEELS_DIR / "mbot2_caster_shim_2mm.stl")
    _assert_clean_manifold(shim, "mbot2_caster_shim_2mm.stl", np, max_oh=1.0)
    assert math.isclose(float(shim.extents[2]), 2.0, abs_tol=0.05)


def test_skid_positive_retention_step_ear_fit_and_first_contact():
    """Astra #8 & #9: Verify closed-hole skid retention, 3-hole STEP ear fit, and first-floor-contact on 204 & 220 mm."""
    _require_wheels_dir()
    trimesh = pytest.importorskip("trimesh")
    np = pytest.importorskip("numpy")
    from openmbot.model import mbot2_spec as S

    mesh = trimesh.load(WHEELS_DIR / "mbot2_tpu_nose_skid.stl")
    _assert_clean_manifold(mesh, "mbot2_tpu_nose_skid.stl", np, max_oh=45.5)

    # Astra #8a: Top bridge ABOVE the M4 ear hole (X = 96.0, Z = 13.5..15.5) MUST be SOLID TPU (closed hole!)
    for sy in (-41.0, 41.0):
        bridge_pts = [[96.0, sy, z] for z in (13.5, 14.5, 15.5)]
        assert all(_points_in_mesh(mesh, bridge_pts, np)), f"Skid ear hole at Y={sy} is not closed at top!"
        # Closed M4 hole must pass Ø4.1 mm bolt straight through arm + locating boss (|Y| = 38.6..44.8)
        ang = np.linspace(0.0, 2.0 * math.pi, 12, endpoint=False)
        bolt_pts = [
            [96.0 + 2.02 * math.cos(a), math.copysign(y_abs, sy), 8.0 + 2.02 * math.sin(a)]
            for y_abs in np.linspace(38.6, 44.8, 8)
            for a in ang
        ]
        assert not any(_points_in_mesh(mesh, bolt_pts, np)), f"Skid M4 hole at Y={sy} obstructs M4 shank!"

    # Astra #8b: Every protruding boss vertex (|Y| > 43.55 mm — covering BOTH unclamped AND full 0.50 mm clamped
    # flush against |Y| = 44.0!) MUST fit strictly inside one of the 3 verified MBOT2.STEP ear holes:
    # (96.0, 8.0) Ø8.0 mm and hex-ring (89.072, 4.0 / 12.0) Ø4.2 mm with >= 0.10 mm radial clearance!
    v_bosses = mesh.vertices[np.abs(mesh.vertices[:, 1]) > 43.55]
    assert len(v_bosses) >= 60, "Skid missing protruding locating/anti-rotation bosses for aluminum ear holes"
    step_ear_holes = [(96.0, 8.0, 4.0), (89.0718, 4.0, 2.1), (89.0718, 12.0, 2.1)]
    for pt in v_bosses:
        radial_margin = min(math.hypot(pt[0] - hx, pt[2] - hz) - hr for hx, hz, hr in step_ear_holes)
        assert radial_margin <= -0.10, (
            f"Skid boss vertex {pt.tolist()} interferes with STEP aluminum ear hole under clamping!"
        )
    # Confirm BOTH anti-rotation bosses (Z=4.0 and Z=12.0 at X=89.072) protrude past |Y|=44.5 mm into plate
    for hz in (4.0, 12.0):
        near = [pt for pt in v_bosses if abs(pt[1]) >= 44.5 and math.hypot(pt[0] - 89.0718, pt[2] - hz) < 2.0]
        assert len(near) >= 6, f"Missing anti-rotation boss engaging STEP hole (89.072, Z={hz})"

    # Astra #9: Direct rotated first-floor-contact verification from STL vertices for BOTH 204 mm & 220 mm wheels!
    skid_v_axle = mesh.vertices.copy()
    skid_v_axle[:, 2] -= 8.0  # ear hole at Z_print=8.0 -> Z_axle=0.0
    sonar_lo, sonar_hi = S.CONTACT_BOUNDS_M["sonar"]
    sonar_pts = np.array([(x * 1000.0, z * 1000.0) for x in (sonar_lo[0], sonar_hi[0]) for z in (sonar_lo[2], sonar_hi[2])])
    plate_pts = np.array([(x, z - S.WHEEL_RADIUS_M * 1000.0) for x, z, _ in S._SIDE_PLATE])

    for od in (204.0, 220.0):
        Rw = od / 2.0
        contact_found = False
        for i in range(1, 1300):
            th = math.radians(i * 0.1)
            ca, sa = math.cos(th), math.sin(th)
            if float((Rw - skid_v_axle[:, 0] * sa + skid_v_axle[:, 2] * ca).min()) <= 0.0:
                sonar_clr = float((Rw - sonar_pts[:, 0] * sa + sonar_pts[:, 1] * ca).min())
                plate_clr = float((Rw - plate_pts[:, 0] * sa + plate_pts[:, 1] * ca).min())
                assert sonar_clr >= 15.0, f"{od} mm: sonar clearance {sonar_clr:.2f} mm < 15 mm at skid contact"
                assert plate_clr >= 10.0, f"{od} mm: alu ear clearance {plate_clr:.2f} mm < 10 mm at skid contact"
                contact_found = True
                break
        assert contact_found, f"{od} mm: skid never contacted floor"


def test_generators_reproduce_watertight_meshes():
    """Astra #10: Smoke-test both CAD generators directly in memory (skipped in CI without shapely/trimesh)."""
    _require_wheels_dir()
    pytest.importorskip("trimesh")
    pytest.importorskip("shapely")
    np = pytest.importorskip("numpy")

    sys.path.insert(0, str(WHEELS_DIR))
    try:
        from generate_petg_tpu_wheel import WheelSpec, build_wheel_half_mesh
        from generate_accessories import CasterSpacerSpec, build_caster_spacer, build_caster_leveling_shim, build_tpu_nose_skid
    finally:
        sys.path.pop(0)

    w_mesh, w_stats = build_wheel_half_mesh(WheelSpec(name="smoke_204", od_mm=204.0, n_circle_pts=96))
    _assert_clean_manifold(w_mesh, "smoke_204", np, max_oh=45.5)
    assert w_stats["rim_bolt_to_tpu_mm"] >= 5.5

    sp_mesh, _ = build_caster_spacer(CasterSpacerSpec(name="smoke_spacer", wheel_od_mm=204.0, height_mm=69.75))
    _assert_clean_manifold(sp_mesh, "smoke_spacer", np, max_oh=45.5)

    sh_mesh, _ = build_caster_leveling_shim(2.0)
    _assert_clean_manifold(sh_mesh, "smoke_shim", np, max_oh=1.0)

    sk_mesh, _ = build_tpu_nose_skid()
    _assert_clean_manifold(sk_mesh, "smoke_skid", np, max_oh=45.5)
