"""Tests for probabilistic wide-beam sonar + virtual-bumper mapping methods (Refs #127)."""
from __future__ import annotations

import math
import numpy as np
import pytest

from openmbot.probabilistic_map import (
    CausalHampelFilter,
    EvidentialSonarMap,
    ForwardModelEMMap,
    ProbMapRoom,
    _ray_cone_echo,
    default_probabilistic_benchmark_rooms,
    extract_clear_path_view,
    run_near_far_clear_path_benchmark,
    run_probabilistic_mapping_benchmark,
)
from sim.gazebo.procedural_clutter import (
    generate_small_objects,
    object_surface_distance,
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


def test_map_conditioned_echo_localization_beats_naive_beam_center():
    m = ForwardModelEMMap((-0.4, 2.0, -1.0, 1.0), res=0.04, use_hampel=False)
    # Existing map knows an off-axis object at (0.65, +0.16) (angle ~+13.8 deg inside +-15 deg cone)
    m.add_tactile_contact(0.65, 0.16, confidence=0.85, radius_m=0.05)
    # Center path is carved free by a deeper echo
    m.integrate(0.0, 0.0, -math.radians(10.0), 1.80)
    m.solve_em(n_iters=4)

    loc = m.localize_echo_on_map(0.0, 0.0, 0.0, 0.67)
    assert loc is not None
    map_err = math.hypot(loc.map_x_m - 0.65, loc.map_y_m - 0.16)
    naive_err = math.hypot(0.67 - 0.65, 0.0 - 0.16)
    assert map_err < 0.06
    assert map_err < 0.4 * naive_err
    assert loc.map_ang_rad > math.radians(6.0)


def test_kinematic_forward_vanish_suppresses_center_ghost_and_detects_turn_edges():
    room = ProbMapRoom("side", (-0.20, 2.80, -0.80, 0.80), ((0.65, 0.16, 0.03, 0.03),), (), 801)
    p_centers = {}
    events = {}
    for kin in (False, True):
        em = ForwardModelEMMap(room.bounds, res=0.04, near_far_stratified=True, kinematic_cone_edge=kin, use_hampel=False)
        rng = np.random.default_rng(801)
        for sx in np.arange(0.0, 0.37, 0.03):
            r = _ray_cone_echo(float(sx), 0.0, 0.0, room, rng, outlier_prob=0.0)
            em.integrate(float(sx), 0.0, 0.0, r)
        p = em.solve_em(5)
        ix_p = int(math.floor((0.65 - room.bounds[0]) / 0.04))
        iy_c = int(math.floor((0.0 - room.bounds[2]) / 0.04))
        p_centers[kin] = float(p[iy_c, ix_p])
        events[kin] = dict(em.kinematic_events)

    assert events[True]["forward_vanish_side"] >= 1
    assert p_centers[True] < p_centers[False] - 0.08


def test_near_far_clear_path_benchmark_improves_horizon_far_detection_and_gaps():
    res = run_near_far_clear_path_benchmark()
    s = res["summary_by_method"]
    m0 = s["M0_sparse_default"]
    v1 = s["M3_forward_em_v1"]
    v2 = s["M3_forward_em_near_far"]
    assert v2["mean_clear_horizon_ratio"] >= 0.88
    assert v2["mean_max_verified_clear_m"] > v1["mean_max_verified_clear_m"] + 0.8
    assert v2["mean_max_verified_clear_m"] > m0["mean_max_verified_clear_m"] + 1.5
    assert v2["far_wall_detection_rate"] == 1.0
    assert v2["passable_gap_recall"] == 1.0
    assert v2["mean_near_wall_preservation"] >= 0.85


def test_procedural_small_objects_generator_respects_spawn_and_pair_clearance():
    objs = generate_small_objects(seed=101, n_objects=24)
    assert len(objs) == 24
    for o in objs:
        assert math.hypot(o.x, o.y) >= 0.52 + o.radius_m - 1e-6
    # Deterministic across calls
    assert generate_small_objects(seed=101, n_objects=24) == objs
    # Surface distance at spawn is strictly clear
    obj_dicts = [
        {"kind": o.kind, "x": o.x, "y": o.y, "radius_m": o.radius_m, "w_m": o.w_m, "d_m": o.d_m, "yaw": o.yaw}
        for o in objs
    ]
    assert object_surface_distance(0.0, 0.0, obj_dicts) >= 0.50


def test_mujoco_open_space_clutter_smoke():
    pytest.importorskip("mujoco")
    from sim.mujoco.open_space_clutter import run_mujoco_open_space_world

    out = run_mujoco_open_space_world(seed=101, n_objects=16, duration_s=10.0, outlier_prob=0.05)
    assert out["n_objects_total"] == 16
    assert out["contact_steps"] == 0
    m3 = out["methods"]["M3_forward_em_kinematic_nf"]
    assert m3["mean_max_verified_clear_m"] >= 2.0
    assert m3["clear_horizon_ratio"] >= 0.65
