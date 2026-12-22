"""Audit the sliced ball-caster geometry without FreeCAD, the vendor STEP, or an R-tree."""

import importlib.util
import json
from pathlib import Path
import re

import pytest

CAD = Path(__file__).resolve().parents[1] / "cad" / "wheels"


@pytest.fixture(scope="module")
def assembly():
    if not CAD.is_dir():
        pytest.skip("host archive excludes CAD")
    np = pytest.importorskip("numpy")
    tm = pytest.importorskip("trimesh")
    pytest.importorskip("shapely")
    spec = importlib.util.spec_from_file_location(
        "caster", CAD / "generate_ball_caster.py"
    )
    gen = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gen)
    data = json.loads((CAD / "ball_caster_specs.json").read_text())
    meshes = [
        tm.load(CAD / f"mbot2_ball_caster_{hand}.stl") for hand in ("right", "left")
    ]
    return np, tm, gen, data, meshes


def test_print_pair_and_scad_syntax(assembly):
    np, _, gen, data, meshes = assembly
    scad_txt = (CAD / "mbot2_ball_caster.scad").read_text()
    assert gen.scad() == scad_txt
    # Opus P0 regression check: OpenSCAD polygon() must use nested brackets [[x, y], ...], never Python tuples!
    for poly_body in re.findall(r"polygon\(([^)]+)\)", scad_txt):
        assert "(" not in poly_body, f"Invalid OpenSCAD tuple syntax in polygon({poly_body})"

    for hand, mesh in zip(("right", "left"), meshes):
        stl = CAD / f"mbot2_ball_caster_{hand}.stl"
        assert stl.stat().st_size == 84 + 50 * len(mesh.faces)
        assert len(mesh.faces) == data["triangles_per_half"]
        assert mesh.is_volume and mesh.body_count == 1 and mesh.is_winding_consistent
        assert mesh.volume == pytest.approx(data["half_volume_mm3"], abs=0.02)
        assert np.all(np.bincount(mesh.edges_unique_inverse) == 2)
        # Main cup is 12 mm deep; stepped M4 mounting ear rises to 14 mm (2.8 mm wall over M4 gable!)
        assert mesh.bounds[:, 2].tolist() == pytest.approx([0, gen.FLANGE_DEPTH])
        down = mesh.face_normals[mesh.triangles_center[:, 2] > 0.001, 2].min()
        angle = np.degrees(np.arcsin(-down))
        assert angle <= 45.0 and angle == pytest.approx(
            data["max_overhang_deg"], abs=0.001
        )
    reflected = meshes[1].vertices * [-1, 1, 1]
    assert set(map(tuple, reflected)) == set(map(tuple, meshes[0].vertices))


def test_ball_sweep_clearance_capture_and_gym_ball(assembly):
    np, tm, g, data, meshes = assembly
    assert data["center_mm"] == [g.X, 0, g.Z] and data["diameter_mm"] == 25.0
    assert data["bearing_radial_clearance_mm"] == pytest.approx(0.15, abs=1e-4)
    mesh = meshes[0]

    # Slide the sphere along the seam normal into one half; verify +0.15 mm radial running clearance on bearing facets!
    centers = [[g.X, g.Z, h] for h in np.linspace(-13, 0, 66)]
    _, dist, _ = tm.proximity.closest_point_naive(mesh, centers)
    assert min(dist) >= g.R_CAVITY - 2e-4
    assert dist[-1] == pytest.approx(g.R_CAVITY, abs=2e-4)

    # Both exits must remain strictly narrower than Ø25 mm ball for positive bolted retention
    assert mesh.bounds[0, 1] == pytest.approx(g.Z_LIP, abs=1e-4)
    assert data["bottom_opening_max_mm"] < 23.5
    assert data["side_opening_max_mm"] < 20.0
    for axis, value, key in [
        (1, g.Z_LIP, "bottom_opening_max_mm"),
        (2, g.DEPTH, "side_opening_max_mm"),
    ]:
        vertices = mesh.vertices
        widest = (
            np.isclose(vertices[:, 2], 0)
            if axis == 1
            else (abs(vertices[:, 1] - g.Z) < 3) & (vertices[:, 0] < 60.0)
        )
        rim = vertices[np.isclose(vertices[:, axis], value) & widest, 0]
        width = min(rim[rim > g.X]) - max(rim[rim < g.X])
        assert width == pytest.approx(data[key], abs=0.01)

    # Opus P0 regression check: exact 3D curved gym-ball clearance (including |Y|=57 mm lateral wheel bulge)
    # must stay >= 2.5 mm on BOTH Ø600 mm and Ø650 mm rigid spheres!
    for diam in (600.0, 650.0):
        res = g.curved_gym_ball_clearance_mm(mesh, diam)
        assert res["min_housing_clearance_mm"] >= 2.5, (
            f"Housing too close to Ø{diam:.0f} mm gym ball: {res}"
        )


def test_mount_gable_wall_and_fastener_paths(assembly):
    np, tm, g, data, meshes = assembly
    mesh = meshes[0]
    assert data["mount_mm"] == pytest.approx([72.14159265, 8, -12.32081114])
    assert data["m4_gable_outer_wall_mm"] >= 2.5
    assert data["step_mm"]["gearbox"]["cup"] == pytest.approx(1.0, abs=0.01)
    assert data["step_mm"]["motor"]["cup"] >= 1.5
    assert data["step_mm"]["connector"]["cup"] > 7.0

    flange = mesh.vertices[mesh.vertices[:, 0] > 67, 1]
    assert [min(flange), max(flange)] == pytest.approx([g.TOP - 2, g.TOP])
    # Both M3 clamshell bolt holes (Ø3.4 mm -> r=1.7 mm) clear across full 12 mm half depth
    for x in g.PINS:
        _, gap, _ = tm.proximity.closest_point_naive(
            mesh, [[x, g.Z_PIN, h] for h in range(int(g.DEPTH) + 1)]
        )
        assert np.all((gap > 1.68) & (gap < 1.72))
    # Shared M4 mounting hole (Ø4.4 mm -> r=2.2 mm) clear across 2 mm flange thickness
    _, gap, _ = tm.proximity.closest_point_naive(
        mesh, [[g.BOLT, z, 8.0] for z in np.linspace(g.TOP - 2, g.TOP, 11)]
    )
    assert np.all((gap > 2.18) & (gap < 2.22))


@pytest.mark.parametrize("size", [204, 220])
def test_unmodified_spacer_exclusion(assembly, size):
    _, tm, g, _, _ = assembly
    spacer = tm.load(CAD / f"mbot2_caster_spacer_{size}mm.stl")
    _, gap, _ = tm.proximity.closest_point_naive(
        spacer, [[g.Z - g.TOP, 0, g.X - (g.BOLT - 24)]]
    )
    assert gap[0] < g.R
