"""Verification tests for the single-pause printable PETG + TPU 95A mBot2 wheel STLs."""
from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
WHEELS_DIR = ROOT / "cad" / "wheels"


def test_wheel_specs_and_scad_present():
    """Verify parametric OpenSCAD, README, and generated JSON metadata exist and meet mass/overhang limits."""
    if not WHEELS_DIR.is_dir():
        pytest.skip("cad/wheels not present in isolated installed-wheel CI sandbox")
    assert (WHEELS_DIR / "mbot2_wheel_petg_tpu.scad").is_file()
    assert (WHEELS_DIR / "README.md").is_file()
    specs_path = WHEELS_DIR / "wheel_specs.json"
    assert specs_path.is_file()
    specs = json.loads(specs_path.read_text(encoding="utf-8"))
    for name, expected_od in (("mbot2_wheel_204mm_half", 204.0), ("mbot2_wheel_220mm_half", 220.0)):
        st = specs[name]
        assert st["od_mm"] == expected_od
        assert st["is_watertight"] is True
        assert st["is_volume"] is True
        assert st["max_overhang_deg"] <= 45.5
        assert st["pause_z_mm"] == 3.0
        assert st["pause_layer_0p20mm"] == 16
        assert st["petg_tpu_bond_area_mm2"] >= 2800.0
        # Must remain ultralight (< 85 g per assembled twin-half wheel) for flat-floor looping
        assert 45.0 <= st["assembled_wheel_fdm_g"] <= 85.0
        # Radius must clear stock rear bracket at 54.9 deg balance equilibrium (> 70 mm)
        assert st["od_mm"] / 2.0 >= 100.0
        assert (WHEELS_DIR / f"{name}.stl").is_file()


def test_wheel_stls_watertight_manifold_and_geometry():
    """Reload binary STLs with trimesh and confirm strict watertightness, bounds, and 45-deg overhang ceiling."""
    trimesh = pytest.importorskip("trimesh")
    np = pytest.importorskip("numpy")

    for name, expected_od in (("mbot2_wheel_204mm_half", 204.0), ("mbot2_wheel_220mm_half", 220.0)):
        mesh = trimesh.load(WHEELS_DIR / f"{name}.stl")
        assert mesh.is_watertight, f"{name}.stl is not watertight"
        assert mesh.is_volume, f"{name}.stl is not a valid positive volume"
        ext = mesh.extents
        assert math.isclose(float(ext[0]), expected_od, abs_tol=1.0)
        assert math.isclose(float(ext[1]), expected_od, abs_tol=1.0)
        assert math.isclose(float(ext[2]), 5.4, abs_tol=0.05)

        # Every downward-facing triangle above the build plate must stay <= 45.5 deg (support-free)
        tri_z = mesh.triangles_center[:, 2]
        nz = mesh.face_normals[:, 2]
        down = (tri_z > 0.05) & (nz < -1e-4)
        assert np.any(down)
        max_oh = float(np.degrees(np.arcsin(np.clip(np.abs(nz[down]), 0.0, 1.0))).max())
        assert max_oh <= 45.5, f"{name}.stl overhang {max_oh:.2f} deg exceeds 45.5 deg"


def test_wheel_generator_reproduces_watertight_mesh():
    """Smoke-test the Python CAD generator directly (skipped in CI without shapely/trimesh)."""
    pytest.importorskip("trimesh")
    pytest.importorskip("shapely")
    import sys

    sys.path.insert(0, str(WHEELS_DIR))
    try:
        from generate_petg_tpu_wheel import WheelSpec, build_wheel_half_mesh
    finally:
        sys.path.pop(0)

    mesh, stats = build_wheel_half_mesh(WheelSpec(name="smoke_204", od_mm=204.0, n_circle_pts=96))
    assert mesh.is_watertight and mesh.is_volume
    assert stats["max_overhang_deg"] <= 45.5
    assert stats["assembled_wheel_fdm_g"] <= 85.0
