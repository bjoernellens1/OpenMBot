"""The procedural mBot2 meshes exist, match the URDF dimensions and are served by the dashboard."""
import importlib.util
import sys
import urllib.error
import urllib.request
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
MESH_DIR = ROOT / "ros" / "openmbot_ros" / "meshes"
sys.path.insert(0, str(ROOT / "scripts"))
dashboard = importlib.import_module("dashboard")
trimesh = pytest.importorskip("trimesh")

HALF_TRACK, WHEEL_RADIUS, WHEEL_WIDTH = 0.056, 0.0325, 0.02


def _robot_bounds(name):
    """Bounds in the robot frame (X forward, Y left, Z up); GLB files are Y-up (z_robot = -file_z...)."""
    bounds = trimesh.load(MESH_DIR / name).bounds
    (x0, y0, z0), (x1, y1, z1) = bounds  # file: x, up, -left
    return (x0, -z1, y0), (x1, -z0, y1)


def _close(value, expected, tol=0.15):
    return abs(value - expected) <= tol * expected


@pytest.mark.parametrize("name,limit_kib", [("mbot2_body.glb", 1000), ("mbot2_wheel.glb", 500)])
def test_meshes_exist_and_are_small(name, limit_kib):
    path = MESH_DIR / name
    assert path.is_file() and path.stat().st_size < limit_kib * 1024
    scene = trimesh.load(path)
    assert len(scene.geometry) >= 3  # several PBR materials


def test_wheel_matches_urdf_cylinder():
    (x0, y0, z0), (x1, y1, z1) = _robot_bounds("mbot2_wheel.glb")
    assert _close(x1 - x0, 2 * WHEEL_RADIUS) and _close(z1 - z0, 2 * WHEEL_RADIUS)
    assert _close(y1 - y0, WHEEL_WIDTH)  # axis along Y like the joint
    assert abs(x0 + x1) < 1e-3 and abs(z0 + z1) < 1e-3  # centred on the axle


def test_body_with_wheels_matches_urdf_box():
    (x0, y0, z0), (x1, y1, z1) = _robot_bounds("mbot2_body.glb")
    assert _close(x1 - x0, 0.17)
    assert _close(2 * (HALF_TRACK + WHEEL_WIDTH / 2), 0.13, 0.05) and y1 <= HALF_TRACK  # axle stubs end inside the hubs
    assert _close(z1, 0.045, 0.15)          # top of the controller, base_link frame
    assert z0 == pytest.approx(-WHEEL_RADIUS, abs=0.002)  # caster touches the ground plane


def test_generator_is_deterministic(tmp_path):
    spec = importlib.util.spec_from_file_location("gen_robot_mesh", ROOT / "scripts" / "gen_robot_mesh.py")
    gen = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gen)
    gen.export(gen.build_wheel(), tmp_path / "wheel.glb")
    assert (tmp_path / "wheel.glb").read_bytes() == (MESH_DIR / "mbot2_wheel.glb").read_bytes()


def test_robot_model_scene_embeds_glb_on_the_three_frames():
    scene = dashboard.robot_model_scene(1)
    frames = {e["id"]: e["frame_id"] for e in scene["entities"]}
    assert frames == {"robot_body": "base_link", "robot_wheel_left": "left_wheel",
                      "robot_wheel_right": "right_wheel"}
    for entity in scene["entities"]:
        model = entity["models"][0]
        assert model["media_type"] == "model/gltf-binary" and model["data"][:4] == b"glTF"
        assert model["override_color"] is False


def test_model_server_serves_urdf_and_meshes():
    server = dashboard.serve_robot_model(0)
    port = server.server_address[1]
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/mbot2.urdf") as reply:
            assert b"<robot" in reply.read()
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/meshes/mbot2_wheel.glb") as reply:
            assert reply.headers["Content-Type"] == "model/gltf-binary"
            assert reply.headers["Access-Control-Allow-Origin"] == "*"
            assert reply.read(4) == b"glTF"
        for bad in ("/meshes/missing.glb", "/meshes/../dashboard.py", "/meshes/a/b.glb"):
            with pytest.raises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(f"http://127.0.0.1:{port}{bad}")
            assert error.value.code == 404
    finally:
        server.shutdown()


def test_sim_battery_drains_on_diagnostics():
    source = dashboard.SimSource()
    source.sample(0.05)
    first = source.diagnostics.snapshot()["battery_percent"]
    for _ in range(200):
        source.sample(0.05)
    assert 5 <= source.diagnostics.snapshot()["battery_percent"] < first <= 90
