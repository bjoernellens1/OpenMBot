"""Regression tests for sonar bugfixes, Hampel spike filtering, Huber IRLS, and SparseMap.tuned()."""
from __future__ import annotations

import math
import numpy as np

from openmbot.nav.grid import InflatedGrid
from openmbot.slam import GridSlam
from openmbot.slam_lines import LineSlam, ekf_update, extract_walls, wall_model, wrap
from openmbot.sparse_map import BEAM_HALF_RAD, SparseMap


def test_sparse_map_sanitizes_nan_inf_and_sub_min_ranges():
    """NaN, Inf, zero, and negative ranges must fail closed without creating occupied cells."""
    m = SparseMap.tuned()
    for i, bad in enumerate((float("nan"), float("inf"), float("-inf"), -0.5, 0.0, 0.01, 10.0)):
        m.add_sample(i * 0.05, 0.0, 0.0, 0.0, bad, pivot=(0.0, 0.0))
        m.integrate(0.0, 0.0, 0.0, bad, t=1.0 + i * 0.05, pivot=(0.0, 0.0))
    for blk in m.blocks.values():
        assert np.all(np.isfinite(blk[4]))
        assert int(blk[5].max()) == 0


def test_sparse_map_rejects_isolated_short_crosstalk_spike_during_turn():
    """Turning > 7.5 deg/sample must not stamp an isolated < 0.35 m crosstalk spike."""
    m = SparseMap.tuned()
    m.add_sample(0.0, 0.0, 0.0, 0.0, 1.50, pivot=(0.0, 0.0))
    # Large heading jump with isolated 0.20 m crosstalk spike (> 0.60 m drop from 1.50 m)
    updated = m.add_sample(0.05, 0.0, 0.0, 0.35, 0.20, pivot=(0.0, 0.0))
    assert updated == 0


def test_sparse_map_tuned_reduces_false_positives_under_multipath_outliers():
    """SparseMap.tuned() must achieve higher precision and fewer false cells than default under 8% outliers."""
    room = (-0.5, 2.2, -1.0, 1.0)
    boxes = ((0.80, 0.15, 0.06, 0.06), (1.35, -0.35, 0.05, 0.32))

    def _sim_echo(sx, sy, yaw, rng):
        x0, x1, y0, y1 = room
        min_r = 3.0
        for off in np.linspace(-BEAM_HALF_RAD, BEAM_HALF_RAD, 11):
            a = yaw + off
            dx, dy = math.cos(a), math.sin(a)
            for tx in ((x0 - sx) / dx if abs(dx) > 1e-9 else -1, (x1 - sx) / dx if abs(dx) > 1e-9 else -1):
                if 0.03 < tx < min_r and y0 <= sy + tx * dy <= y1:
                    min_r = tx
            for ty in ((y0 - sy) / dy if abs(dy) > 1e-9 else -1, (y1 - sy) / dy if abs(dy) > 1e-9 else -1):
                if 0.03 < ty < min_r and x0 <= sx + ty * dx <= x1:
                    min_r = ty
            for cx, cy, hx, hy in boxes:
                tmin, tmax, ok = 0.03, min_r, True
                for p, d, lo, hi in ((sx, dx, cx - hx, cx + hx), (sy, dy, cy - hy, cy + hy)):
                    if abs(d) < 1e-9:
                        if p < lo or p > hi:
                            ok = False
                            break
                    else:
                        t1, t2 = (lo - p) / d, (hi - p) / d
                        if t1 > t2:
                            t1, t2 = t2, t1
                        tmin, tmax = max(tmin, t1), min(tmax, t2)
                        if tmin > tmax:
                            ok = False
                            break
                if ok and 0.03 < tmin < min_r:
                    min_r = tmin
        r = None if min_r >= 2.99 else float(min_r + rng.normal(0.0, 0.004 + 0.005 * min_r))
        if rng.random() < 0.08:
            u = rng.random()
            if u < 0.5 and r is not None:
                r = min(3.0, r * float(rng.uniform(1.6, 2.4)))
            elif u < 0.8:
                r = float(rng.uniform(0.18, 0.45))
            else:
                r = None
        return r

    def _run(smap):
        rng = np.random.default_rng(77)
        dt = 1.0 / 32.0
        t = x = y = yaw = 0.0
        for step in range(280):
            if step < 48:
                yaw += math.radians(100.0) * dt * (1.0 if step < 24 else -1.0)
            elif step < 180:
                x += 0.24 * dt * math.cos(yaw)
                y += 0.24 * dt * math.sin(yaw)
                yaw = 0.30 * math.sin(step * 0.07)
            else:
                yaw += math.radians(70.0) * dt
            sx, sy = x + 0.106 * math.cos(yaw), y + 0.106 * math.sin(yaw)
            smap.add_sample(t, sx, sy, yaw, _sim_echo(sx, sy, yaw, rng), pivot=(x, y))
            t += dt
        g = InflatedGrid(room, res=0.04, inflate_m=0.0, occ_logodds=1.2, min_hits=2)
        g.update_from_map(smap)
        iy, ix = np.nonzero(g.core)
        tp = fp = 0
        for r_i, c_i in zip(iy, ix):
            wx, wy = g.centre(r_i, c_i)
            d_wall = min(abs(wx - room[0]), abs(wx - room[1]), abs(wy - room[2]), abs(wy - room[3]))
            d_box = min(math.hypot(max(0.0, abs(wx - cx) - hx), max(0.0, abs(wy - cy) - hy)) for cx, cy, hx, hy in boxes)
            if min(d_wall, d_box) <= 0.08:
                tp += 1
            else:
                fp += 1
        return tp, fp, tp / max(tp + fp, 1)

    _, fp_base, prec_base = _run(SparseMap())
    tp_tuned, fp_tuned, prec_tuned = _run(SparseMap.tuned())
    assert tp_tuned >= 10
    assert fp_tuned <= fp_base
    assert prec_tuned >= prec_base


def test_ekf_update_singular_covariance_fails_closed():
    """Zero/singular innovation covariance must return None without NaN corruption."""
    x = np.array([1.0, 2.0, 0.3, 0.0, 0.0, 1.5], dtype=np.float32)
    P = np.zeros((6, 6), dtype=np.float32)
    H = np.array([[1.0, 0.0]], dtype=np.float32)
    y = np.array([0.1], dtype=np.float32)
    R = np.array([[0.0]], dtype=np.float32)
    res = ekf_update(x, P, [0, 1], H, y, R, gate=9.0)
    assert res is None
    assert np.all(np.isfinite(x))
    assert np.all(np.isfinite(P))


def test_line_slam_fast_sweep_under_10pct_outliers_recovers_all_walls():
    """LineSlam with 3-point Hampel sweep filter recovers walls at 90 deg/s (~4 s) under 10% multipath spikes."""
    true_walls = ((0.0, 1.35), (math.pi / 2, 1.05), (math.pi, 0.95), (-math.pi / 2, 1.20))
    rng = np.random.default_rng(1234)
    dt = 1.0 / 32.0
    rate = math.radians(90.0)
    n_samp = int(round((math.radians(366.0) / rate) / dt))
    slam = LineSlam(project_first_sweep=True)
    slam.add_sample(0.0, (0.0, 0.0, 0.0), None)
    slam.begin_sweep()
    for i in range(n_samp):
        t = (i + 1) * dt
        yaw = wrap(i * rate * dt)
        px = slam.sonar_forward_m * math.cos(yaw)
        py = slam.sonar_forward_m * math.sin(yaw)
        best = 3.5
        for al, d in true_walls:
            pred, ok, _, _ = wall_model(al, d, np.array([yaw]), np.array([px]), np.array([py]))
            if bool(ok[0]) and 0.03 < float(pred[0]) < best:
                best = float(pred[0])
        r = best + float(rng.normal(0.0, 0.004 + 0.005 * best))
        if rng.random() < 0.10:
            r = r * 1.8 if rng.random() < 0.5 else 0.25
        slam.add_sample(t, (0.0, 0.0, yaw), r)
    slam.end_sweep()
    assert slam.n == 4
    # Forward-echo causal spike rejection while driving
    gated_before = slam.gated
    slam.add_sample(5.00, (0.0, 0.0, 0.0), 1.24)
    slam.add_sample(5.05, (0.01, 0.0, 0.0), 1.23)
    slam.add_sample(5.10, (0.02, 0.0, 0.0), 2.85)  # isolated multipath spike
    assert slam.gated == gated_before + 1


def test_grid_slam_ignores_zero_and_negative_ranges():
    """GridSlam._loglik and _integrate must treat r <= 0 or NaN as non-hits, not obstacles at 0 m."""
    g = GridSlam(particles=8, seed=7, bounds=(-1.0, -1.0, 2.0, 2.0), res=0.05)
    g.begin_sweep()
    for i, r in enumerate((0.0, -0.2, float("nan"), 1.2, 1.2, 1.2)):
        g.add_sample(i * 0.05, (0.0, 0.0, 0.0), r if (r == r and r > 0) else r)
    g.end_sweep()
    assert np.all(np.isfinite(g.poses))
    assert np.all(np.isfinite(g.logw))
