import math

import numpy as np

from openmbot import terrain_map as tm
from openmbot.sim_terrain import Drive, flat_world, reference_world


def _run(world=None, **kw):
    world = world or reference_world()
    return world, Drive(world, tm.TerrainMap(), **kw).run()


def _truth_cells(m, world, x0, x1, name):
    got = [c for c in m.cells() if x0 <= (c[0] + 0.5) * m.res < x1]
    return got, [c for c in got if c[2]["floor"] == name]


def test_ramp_slope_within_one_degree_and_heights_follow_ground():
    world, m = _run()
    mid = [c for c in m.cells() if 1.12 <= (c[0] + 0.5) * m.res <= 1.5 or 2.1 <= (c[0] + 0.5) * m.res <= 2.5]
    assert len(mid) > 10
    assert all(abs(c[2]["slope_deg"] - 5.0) <= 1.0 for c in mid)
    for cx, cy, s in m.cells():
        assert abs(s["height_m"] - world.ground((cx + 0.5) * m.res)) < 0.008


def test_threshold_detected_within_3cm():
    world, m = _run()
    near = [e for e in m.events if abs(e["x"] - 3.0) <= 0.03 and e["kind"] == "step"]
    assert near and near[0]["mag"] >= 0.004
    assert not [e for e in m.events if e["x"] < 2.8]          # no events on ramps or flat floor
    flagged = [c for c in m.cells() if c[2]["flags"] & tm.CELL_STEP]
    assert flagged


def test_carpet_classified_and_tiles_found():
    world, m = _run()
    got, ok = _truth_cells(m, world, 4.95, 6.05, "carpet")
    assert len(got) >= 20 and len(ok) / len(got) >= 0.85
    got, ok = _truth_cells(m, world, 3.5, 4.5, "tile")
    assert len(ok) / len(got) >= 0.7
    got, ok = _truth_cells(m, world, 0.2, 0.9, "smooth")
    assert len(ok) / len(got) >= 0.7


def test_no_height_drift_on_flat_floor():
    world, m = _run(flat_world(), length=3.0)
    heights = [c[2]["height_m"] for c in m.cells()]
    assert len(heights) > 40 and max(abs(h) for h in heights) <= 0.005
    assert all(c[2]["slope_deg"] <= 1.5 for c in m.cells())


def test_gating_skips_stuck_lifted_and_stationary():
    _, m = _run(flat_world(), length=1.0, flags_fn=lambda t: tm.FLAG_LIFTED)
    assert m.stats()["cells"] == 0 and m.stats()["integrated"] == 0
    _, m = _run(flat_world(), length=1.0, flags_fn=lambda t: tm.FLAG_STUCK)
    assert m.stats()["cells"] == 0
    m = tm.TerrainMap()
    for i in range(50):
        m.add_state(i * 0.02, None, 0.0, 0.0, 0)
        assert not m.add_pose(i * 0.02, 0.0, 0.0, 0.0319, (1, 0, 0, 0))
    assert m.stats()["cells"] == 0


def test_traversability_blocks_steep_edge_and_high_step():
    world, m = _run()
    mid = [c for c in m.cells() if 1.2 <= (c[0] + 0.5) * m.res <= 1.4]
    assert all(c[2]["trav"] >= 2 for c in mid)                 # 5 deg < 15 deg limit
    flat = m.sample(0.5, 0.0)
    m.mark_edge(0.5, 0.0)
    assert m.sample(0.5, 0.0)["trav"] == tm.TRAV_BLOCKED and flat["trav"] > 200
    steep = tm.TerrainMap(slope_limit_deg=4.0)
    Drive(reference_world(), steep, length=1.6).run()
    assert steep.sample(1.3, 0.0)["trav"] == tm.TRAV_BLOCKED


def test_transport_roundtrip_diff_and_snapshot():
    world, m = _run()
    snap = m.snapshot()
    assert snap["kind"] == "terrain" and snap["block"] == 16 and snap["blocks"] and snap["events"]
    assert m.take_diff() and m.take_diff() == []
    key, planes = tm.decode_block(snap["blocks"][0])
    assert set(planes) == set(tm.PLANES) and len(planes["height"]) == 256
    by_key = {tuple(b["b"]): b for b in snap["blocks"]}
    cx, cy = m.cell_of(1.3, 0.0)
    _, p = tm.decode_block(by_key[(cx // 16, cy // 16)])
    k = (cy % 16) * 16 + cx % 16
    assert abs(p["height"][k] / 1000 - m.sample(1.3, 0.0)["height_m"]) < 1e-9
    assert abs(p["slope"][k] / tm.SLOPE_SCALE - 5.0) <= 1.0
    # an update dirties only the touched blocks again
    m.add_state(100.0, [200] * 4, 0.2, 0.2, 0)
    m.add_pose(99.0, 0.5, 0.0, 0.0319, (1, 0, 0, 0))
    assert len(m.take_diff()) <= 2


def test_layer_description_is_json_and_events_drain():
    import json
    m = tm.TerrainMap()
    d = json.loads(json.dumps(m.layer_description()))
    assert d["plane_order"] == list(tm.PLANES) and set(d["render"]["floor_colors"]) == set(tm.FLOOR_NAMES)
    _, m = _run()
    ev = m.take_events()
    assert ev and m.take_events() == []
    json.dumps(snap_events := [{k: float(v) if hasattr(v, "dtype") else v for k, v in e.items()} for e in ev])
    assert snap_events


def test_frd_conversion_matches_flu_pose():
    x, y, z, q = tm.frd_to_flu(1.0, 2.0, -0.5, (0.9, 0.1, 0.2, 0.3))
    assert (x, y, z) == (1.0, -2.0, 0.5) and q == (0.9, 0.1, -0.2, -0.3)
    m = tm.TerrainMap()
    assert m.add_odometry(0.0, 0.0, 0.0, -0.0319, (1, 0, 0, 0)) is False       # first pose: no dt yet
    R = tm.quat_to_rot(*q)
    assert abs(np.linalg.det(R) - 1) < 1e-9
