"""Map quality against the sim arena's ground truth over a scripted, deterministic drive."""

import importlib.util
import math
import os
from pathlib import Path

import numpy as np
import pytest

from openmbot import sparse_map
from openmbot.sim_arena import ArenaRobot, SENSOR_FORWARD_M

DT = 0.05
# (linear m/s, angular rad/s, seconds): approach the box at (1, 0), turn in front of it, loop the room
DRIVE = [(0.3, 0, 2.0), (0, 0.9, 1.5), (0, -0.9, 3.0), (0, 0.9, 1.5), (0.25, 0, 1.5), (0, 0.9, 1.7),
         (0.3, 0, 2.5), (0, 0.9, 1.7), (0.3, 0, 3.0), (0, 0.9, 1.7), (0.3, 0, 3.5), (0, 0.9, 1.7),
         (0.3, 0, 3.0), (0, -0.9, 1.7), (0.3, 0, 2.0)]


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


def box_distance(arena, x, y):
    """Distance from a point to the nearest true surface (box boundary, outside or inside; room walls)."""
    best = math.inf
    for b in arena.boxes:
        dx, dy = abs(x - b.x_m) - b.half_x_m, abs(y - b.y_m) - b.half_y_m
        best = min(best, math.hypot(max(dx, 0), max(dy, 0)) if max(dx, dy) > 0 else -max(dx, dy))
    r = arena._room
    return min(best, x - r.min_x_m, r.max_x_m - x, y - r.min_y_m, r.max_y_m - y)


def drive(feed, seed=0):
    """Run the scripted drive; feed(t, sx, sy, yaw, range_m) integrates one sample.
    Returns (arena, observed truth cells, max pose error between pose and ground truth)."""
    clock = Clock()
    arena = ArenaRobot(clock=clock)
    arena.sync()
    seen = set()
    for lin, ang, secs in DRIVE:
        arena.command_velocity(lin, ang, secs)
        for _ in range(round(secs / DT)):
            clock.t += DT
            arena.sync()
            x, y, yaw = arena.pose
            sx, sy = x + SENSOR_FORWARD_M * math.cos(yaw), y + SENSOR_FORWARD_M * math.sin(yaw)
            feed(arena._time, sx, sy, yaw, arena.sonar_range(), (x, y))
            best = None                                              # the true surface point the echo came from
            for off in np.radians(np.linspace(-15, 15, 31)):
                a = yaw + off
                dist = min(arena._room._ray_distance(sx, sy, a),
                           *(b.ray_distance(sx, sy, math.cos(a), math.sin(a)) for b in arena.boxes))
                if dist <= 2.5 and (best is None or dist < best[0]):
                    best = (dist, a)
            if best:
                seen.add((math.floor((sx + best[0] * math.cos(best[1])) / 0.04), math.floor((sy + best[0] * math.sin(best[1])) / 0.04)))
    return arena, seen


def metrics(cells, arena, seen, res=0.04):
    """cells: iterable of occupied cell indices. Precision: the cell (a res x res square, so its centre
    may be half a cell further out) lies within 5 cm of a true surface;
    recall: share of observable surface cells with a mapped occupied cell within one cell."""
    cells = set(cells)
    good = sum(1 for cx, cy in cells if box_distance(arena, (cx + 0.5) * res, (cy + 0.5) * res) <= 0.05 + res / 2)
    hit = sum(1 for c in seen if any((c[0] + i, c[1] + j) in cells for i in (-1, 0, 1) for j in (-1, 0, 1)))
    return good / max(1, len(cells)), hit / max(1, len(seen)), len(cells)


def occupied_cells(m, thresh=6):
    out = []
    for (bx, by), block in m.blocks.items():
        for i in np.flatnonzero(np.asarray(block[0]) >= thresh):
            out.append((bx * 16 + int(i) % 16, by * 16 + int(i) // 16))
    return out


def run_new():
    m = sparse_map.SparseMap()
    arena, seen = drive(lambda t, sx, sy, yaw, r, pv: m.add_sample(t, sx, sy, yaw, r, pv))
    return metrics(occupied_cells(m), arena, seen), m, arena


def run_old():
    spec = importlib.util.spec_from_file_location("old_sparse_map", os.environ["OLD_SPARSE_MAP"])
    old = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(old)
    m = old.SparseMap()
    arena, seen = drive(lambda t, sx, sy, yaw, r, pv: m.integrate(sx, sy, yaw, r))
    return metrics(occupied_cells(m), arena, seen), m, arena


@pytest.mark.skipif("OLD_SPARSE_MAP" not in os.environ, reason="baseline comparison needs OLD_SPARSE_MAP=<old sparse_map.py>")
def test_baseline_print():
    print("old (precision, recall, cells):", run_old()[0])


def test_precision_and_recall_after_scripted_drive():
    (precision, recall, n), m, arena = run_new()
    print("precision %.3f recall %.3f cells %d" % (precision, recall, n))
    assert precision >= 0.9
    assert recall >= 0.1


def test_no_phantom_blocks_in_free_space():
    _, m, arena = run_new()
    far = [c for c in occupied_cells(m) if box_distance(arena, (c[0] + 0.5) * 0.04, (c[1] + 0.5) * 0.04) > 0.10]
    assert not far


def test_wall_band_at_most_two_cells_thick():
    """A straight wall seen from several poses is one thin surface, not a smeared band."""
    m = sparse_map.SparseMap()
    t = 0.0
    for px, py, yaw in [(0.0, 0.0, 0.0), (0.0, 0.3, 0.1), (0.0, -0.3, -0.1), (0.2, 0.15, 0.0), (0.0, 0.5, 0.25),
                        (-0.2, -0.1, 0.0), (0.1, -0.45, -0.2), (0.3, 0.0, 0.0)]:
        for _ in range(4):
            t += 0.12
            # wall is the plane x = 1.0; the fan echo is the nearest wall point inside +-15 deg
            best = min(((1.0 - px) / math.cos(yaw + o)) * 1.0 for o in np.radians(np.linspace(-15, 15, 31))
                       if math.cos(yaw + o) > 0.05)
            m.add_sample(t, px, py, yaw, best)
    cols = {}
    for cx, cy in occupied_cells(m):
        cols.setdefault(cy, []).append(cx)
    assert cols
    thickness = max(max(v) - min(v) + 1 for v in cols.values())
    assert thickness <= 2
    assert all(abs((cx + 0.5) * 0.04 - 1.0) <= 0.08 for cs in cols.values() for cx in cs)


def test_straight_sonar_approach_confirms_wall_while_stationary_scan_stays_tentative():
    moving = sparse_map.SparseMap()
    stationary = sparse_map.SparseMap()
    for i in range(32):
        x = i * 0.018
        moving.add_sample(i * 0.15, x, 0.02, 0.0, 1.02 - x)
        stationary.add_sample(i * 0.15, 0.0, 0.02, 0.0, 1.02)
    assert moving.sample(1.02, 0.02)[0] >= sparse_map.OCC_SHOW
    assert max(int(block[0].max()) for block in stationary.blocks.values()) < sparse_map.OCC_SHOW


def test_spin_in_place_draws_tentative_walls_without_confirming_them():
    m = sparse_map.SparseMap()
    # One full turn at the Normal preset (2.2 rad/s), with usable returns near each wall normal.
    for i in range(math.ceil(math.tau / 0.22) + 2):
        yaw = i * 0.22
        dx, dy = math.cos(yaw), math.sin(yaw)
        near_normal = abs(math.remainder(yaw, math.pi / 2)) <= math.radians(13)
        echo = 1.0 / max(abs(dx), abs(dy)) - SENSOR_FORWARD_M if near_normal else None
        m.add_sample(i * 0.1, SENSOR_FORWARD_M * dx, SENSOR_FORWARD_M * dy, yaw, echo, pivot=(0.0, 0.0))
    cells = [((x + 0.5) * m.res, (y + 0.5) * m.res) for x, y in occupied_cells(m, thresh=3)]
    for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1)):
        assert any(abs(dx * x + dy * y - 1.0) < 0.08 for x, y in cells)
    assert not occupied_cells(m)
