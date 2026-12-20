"""Tests for probabilistic wide-beam sonar + virtual-bumper mapping methods (Refs #127)."""
from __future__ import annotations

import math
import numpy as np

from openmbot.probabilistic_map import (
    CausalHampelFilter,
    EvidentialSonarMap,
    ForwardModelEMMap,
    default_probabilistic_benchmark_rooms,
    run_probabilistic_mapping_benchmark,
)


def test_causal_hampel_filter_heals_single_multipath_spike_and_preserves_clean_echoes():
    f = CausalHampelFilter()
    assert f.push(0.00, 0.0, 0.0, 0.0, 1.20) is None
    assert f.push(0.03, 0.0, 0.0, 0.0, 2.75) is None  # multipath spike
    out = f.push(0.06, 0.0, 0.0, 0.0, 1.19)
    assert out is not None
    # Replaced spike with median of agreeing neighbors (~1.20 m)
    assert abs(out[4] - 1.20) < 0.02
    # Clean next sample passes untouched
    out2 = f.push(0.09, 0.0, 0.0, 0.0, 1.18)
    assert out2 is not None and abs(out2[4] - 1.19) < 1e-6


def test_evidential_map_separates_unexplored_from_conflicting_clutter_and_fuses_tactile():
    m = EvidentialSonarMap((-0.5, 1.8, -0.8, 0.8), res=0.04, use_hampel=False)
    # 1. Unexplored cell has high m_unknown and zero conflict
    assert float(m.m_unknown[0, 0]) == 1.0
    assert float(m.conflict[0, 0]) == 0.0

    # 2. Repeated conflicting observations at (0.80, 0.0) (alternating occupied at 0.80 m & free pass-through to 1.50 m)
    for _ in range(5):
        m.integrate(0.0, 0.0, 0.0, 0.80, pivot=(0.0, 0.0))
        m.integrate(0.0, 0.0, 0.0, 1.50, pivot=(0.0, 0.0))
    iy = int(math.floor((0.0 - m.y0) / m.res))
    ix = int(math.floor((0.80 - m.x0) / m.res))
    assert float(m.conflict[iy, ix]) > 0.15
    # Mass conservation invariant everywhere
    total = m.m_occ + m.m_free + m.m_unknown
    assert np.allclose(total, 1.0, atol=1e-5)

    # 3. Tactile virtual-bumper static contact creates confirmed occupied evidence
    m.add_tactile_contact(0.40, 0.30, confidence=0.85, radius_m=0.06)
    ty = int(math.floor((0.30 - m.y0) / m.res))
    tx = int(math.floor((0.40 - m.x0) / m.res))
    assert float(m.m_occ[ty, tx]) >= 0.55
    assert bool(m.occupied_mask()[ty, tx]) is True

    # 4. Non-finite inputs fail closed
    m.add_tactile_contact(float("nan"), 0.0, confidence=0.9)
    m.integrate(0.0, 0.0, 0.0, float("nan"))
    assert np.all(np.isfinite(m.m_occ)) and np.all(np.isfinite(m.m_free))


def test_forward_model_em_map_fuses_walls_tactile_and_stays_bounded():
    m = ForwardModelEMMap((-0.5, 2.0, -1.0, 1.0), res=0.04, use_hampel=False)
    for i in range(12):
        yaw = math.radians(-18.0 + 3.0 * i)
        r = 1.0 / math.cos(max(0.0, abs(yaw) - math.radians(15.0)))
        m.integrate(0.0, 0.0, yaw, r)
    m.add_line_slam_walls([(1.0, -0.8, 1.0, 0.8)], strength=2.0)
    m.add_tactile_contact(0.45, -0.25, confidence=0.82, radius_m=0.06)
    p = m.solve_em(n_iters=4)
    assert p.shape == (m.ny, m.nx)
    assert np.all(np.isfinite(p)) and float(p.min()) >= 0.0 and float(p.max()) <= 1.0
    occ = m.occupied_mask()
    # Both wall at x=1.0 and tactile curb at (0.45, -0.25) are occupied
    wy = int(math.floor((0.0 - m.y0) / m.res))
    wx = int(math.floor((1.0 - m.x0) / m.res))
    ty = int(math.floor((-0.25 - m.y0) / m.res))
    tx = int(math.floor((0.45 - m.x0) / m.res))
    assert bool(occ[wy, wx]) is True
    assert bool(occ[ty, tx]) is True


def test_probabilistic_mapping_benchmark_forward_em_and_evidential_beat_baseline():
    rooms = default_probabilistic_benchmark_rooms()[:2]
    res = run_probabilistic_mapping_benchmark(outlier_rates=(0.08,), rooms=rooms)
    r8 = res["results_by_outlier_rate"]["8pct"]
    assert r8["M2_evidential_ds"]["mean_precision"] > r8["M0_sparse_default"]["mean_precision"]
    assert r8["M3_forward_em"]["mean_f1"] > r8["M0_sparse_default"]["mean_f1"] + 0.20
    assert r8["M3_forward_em"]["mean_precision"] >= 0.90
    assert r8["M4_multimodal_fusion"]["mean_f1"] >= 0.90
