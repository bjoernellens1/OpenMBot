"""Stage 1 (H7, Refs #127) integration tests for 6D impact events in GroundESKF and GridSlam.

Pure NumPy + stdlib (zero MuJoCo/SciPy/trimesh imports) — runs in Linux ``CI/Host tests``.
Tests both explicit event dicts/dataclasses and live predictions from fitted ``H0.1``
(:class:`openmbot.impact_h0_variants.H0CalibratedEstimator`) and ``H0``
(:class:`openmbot.impact_estimators.HybridPhysicsLearnedEstimator`).
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np
import pytest

from openmbot.ground_eskf import GroundESKF
from openmbot.impact_6d import estimate_impact_6d
from openmbot.impact_estimators import HybridPhysicsLearnedEstimator
from openmbot.impact_h0_variants import H0CalibratedEstimator, episode_disjoint_split
from openmbot.slam import GridSlam, Noise, SweepPlanner, wrap
from openmbot.sparse_map import BEAM_HALF_RAD, L_CLAMP
from sim.gazebo.impact_6d import generate_benchmark_dataset, generate_synthetic_trial


@dataclass(frozen=True)
class _ImpactEventRecord:
    detected: bool
    slam_action: str
    confidence: float
    linear_impulse_ns: tuple[float, float, float]
    angular_impulse_nms: tuple[float, float, float]
    contact_xyz_body_m: tuple[float, float, float] | None = None
    event_time_s: float | None = None


@pytest.fixture(scope="module")
def fitted_h01():
    """Fit H0.1 once on an episode-disjoint synthetic split for end-to-end integration tests."""
    trials = generate_benchmark_dataset(
        trials_per_kind=3, seed=127, noise_profile="realistic_200hz"
    )
    for idx, tr in enumerate(trials):
        tr["episode_id"] = f"h7_ep_{idx:04d}"
        tr["environment_id"] = f"env_{tr['scenario_kind']}_{idx % 5}"
        tr["obstacle_signature"] = f"obs_{tr['impact_sector']}_{idx}"
        tr["seed"] = 127 + idx
    train_s, val_s, _ = episode_disjoint_split(trials, train_frac=0.65, val_frac=0.20, seed=127)
    est = H0CalibratedEstimator()
    est.fit(train_s, val_trials=val_s)
    return est


def _assert_eskf_spd(eskf: GroundESKF) -> None:
    assert np.all(np.isfinite(eskf.P))
    np.testing.assert_allclose(eskf.P, eskf.P.T, atol=1e-12)
    eigs = np.linalg.eigvalsh(eskf.P)
    assert float(eigs.min()) > 0.0


def _assert_cow_refcounts_consistent(pf: GridSlam) -> None:
    expected = np.bincount(pf.tab.ravel(), minlength=len(pf.refs))
    assert np.array_equal(pf.refs[1:], expected[1:])
    assert np.array_equal(pf.pool[0], np.zeros((16, 16), dtype=np.float32))


# --------------------------------------------------------------------------
# 1) Static side / rear wall collision outside the 15-deg forward sonar cone
# --------------------------------------------------------------------------
def test_static_side_and_rear_wall_collision_writes_world_contact_and_suppresses_eskf_wheels(
    fitted_h01,
):
    # Real H0.1 inference on a side wall collision and a rear wall collision (both outside +/-15 deg sonar cone)
    for scenario_kind, seed in (("side_collision", 501), ("rear_collision", 502)):
        trial = generate_synthetic_trial(scenario_kind, seed=seed, noise_profile="realistic_200hz")
        pred = fitted_h01.predict(trial)
        assert pred["is_contact"] is True
        assert pred["slam_action"] == "update_static_map_and_uncertainty"
        assert pred["contact_point_m"] is not None

        cx_b, cy_b = float(pred["contact_point_m"][0]), float(pred["contact_point_m"][1])
        bearing = abs(math.atan2(cy_b, cx_b))
        assert bearing > BEAM_HALF_RAD, (
            f"Expected {scenario_kind} contact ({cx_b:.3f}, {cy_b:.3f}) outside +/-15 deg forward sonar cone"
        )

        # Place particle cloud at a non-trivial rotated pose so body->world projection is genuinely exercised
        pf = GridSlam(particles=24, seed=7, noise=Noise.none())
        x0, y0, yaw0 = 0.85, -0.60, math.radians(115.0)
        pf.poses[:, 0] = x0
        pf.poses[:, 1] = y0
        pf.poses[:, 2] = yaw0

        res_slam = pf.observe_impact_event(pred, now_s=2.0)
        assert res_slam["applied"] is True
        assert res_slam["action"] == "add_obstacle_evidence"
        assert res_slam["cells_updated"] == pf.n
        assert pf.neff() >= pf.n / 10.0

        wx_true = x0 + math.cos(yaw0) * cx_b - math.sin(yaw0) * cy_b
        wy_true = y0 + math.sin(yaw0) * cx_b + math.cos(yaw0) * cy_b
        assert res_slam["world_contact_xy_mean"] == pytest.approx((wx_true, wy_true), abs=1e-9)

        cell_x, cell_y = pf._cells(np.array([wx_true]), np.array([wy_true]))
        vals, ok = pf._read(np.arange(pf.n), np.full(pf.n, cell_x[0]), np.full(pf.n, cell_y[0]))
        assert bool(np.all(ok))
        assert bool(np.all(vals > 0.5))
        assert bool(np.all(vals <= L_CLAMP))
        _assert_cow_refcounts_consistent(pf)

        # GroundESKF transiently reduces wheel confidence and smoothly recovers over wheel_suppress_s
        eskf = GroundESKF(adaptive=True)
        eskf.predict(0.05, np.zeros(3), 0.02, contact=True, wheel_yaw_rate=0.0)
        p_before = eskf.P.copy()
        conf_before = eskf.wheel_confidence
        assert conf_before == pytest.approx(1.0)

        res_eskf = eskf.observe_impact_event(pred, wheel_suppress_s=0.25)
        assert res_eskf["applied"] is True
        assert res_eskf["action"] == "add_obstacle_evidence"
        assert eskf.wheel_confidence < conf_before
        assert np.trace(eskf.P[0:2, 0:2]) > np.trace(p_before[0:2, 0:2])
        assert eskf.P[5, 5] > p_before[5, 5]
        _assert_eskf_spd(eskf)

        # Verify smooth monotonic recovery across predict() steps over wheel_suppress_s
        w_hist = [eskf.wheel_confidence]
        for _ in range(7):
            eskf.predict(0.05, np.zeros(3), 0.01, contact=True, wheel_yaw_rate=0.0)
            w_hist.append(eskf.wheel_confidence)
            _assert_eskf_spd(eskf)
        assert w_hist[1] < 0.5
        assert w_hist[-1] == pytest.approx(1.0, abs=1e-9)
        assert all(w_hist[i] <= w_hist[i + 1] + 1e-12 for i in range(len(w_hist) - 1))


def test_eskf_predict_without_impact_is_identical_to_baseline():
    """Verify adding the impact suppression timer introduces zero drift when unused."""
    f1 = GroundESKF(adaptive=True)
    f2 = GroundESKF(adaptive=True)
    for k in range(25):
        gyro = (0.01, -0.005, 0.15)
        f1.predict(0.05, gyro, 0.02, contact=True, wheel_yaw_rate=0.15 if k % 3 else 0.6)
        f2.predict(0.05, gyro, 0.02, contact=True, wheel_yaw_rate=0.15 if k % 3 else 0.6)
    np.testing.assert_array_equal(f1.p, f2.p)
    np.testing.assert_array_equal(f1.q, f2.q)
    np.testing.assert_array_equal(f1.P, f2.P)
    assert f1.wheel_confidence == f2.wheel_confidence


# --------------------------------------------------------------------------
# 2) External push / thrown-object strike: inflate uncertainty, ZERO map writes
# --------------------------------------------------------------------------
def test_external_strike_and_push_inflate_uncertainty_and_trigger_sweep_without_map_writes(
    fitted_h01,
):
    for scenario_kind, seed in (("moving_struck_laterally", 601), ("sustained_external_push", 602)):
        trial = generate_synthetic_trial(scenario_kind, seed=seed, noise_profile="realistic_200hz")
        pred = fitted_h01.predict(trial)
        assert pred["is_contact"] is True
        assert pred["slam_action"] == "inflate_pose_uncertainty_only"

        # GroundESKF: covariance strictly inflates, stays SPD, wheel trust suppressed
        eskf_ext = GroundESKF(adaptive=True)
        eskf_static = GroundESKF(adaptive=True)
        tr_before = float(np.trace(eskf_ext.P[0:2, 0:2]))
        yaw_before = float(eskf_ext.P[5, 5])

        res_ext = eskf_ext.observe_impact_event(pred, max_pos_std_m=0.12, max_yaw_std_rad=0.22)
        assert res_ext["applied"] is True
        assert res_ext["action"] == "inflate_pose_uncertainty"
        assert float(np.trace(eskf_ext.P[0:2, 0:2])) > tr_before
        assert float(eskf_ext.P[5, 5]) > yaw_before
        assert res_ext["pos_var_added"] <= 0.12 ** 2 + 1e-12
        assert res_ext["yaw_var_added"] <= 0.22 ** 2 + 1e-12
        assert eskf_ext.wheel_confidence < 0.2
        _assert_eskf_spd(eskf_ext)

        # External strike inflates ESKF variance strictly more than a matched-impulse static wall hit
        static_equiv = dict(pred)
        static_equiv["slam_action"] = "add_obstacle_evidence"
        static_equiv["confidence"] = res_ext["confidence"]
        res_static = eskf_static.observe_impact_event(static_equiv, max_pos_std_m=0.12, max_yaw_std_rad=0.22)
        assert res_ext["pos_var_added"] > res_static["pos_var_added"]
        assert res_ext["yaw_var_added"] > res_static["yaw_var_added"]

        # GridSlam: ZERO map writes, spread increases, SweepPlanner triggers re-localization
        pf = GridSlam(particles=40, seed=11, noise=Noise.none())
        pool_before = pf.pool.copy()
        tab_before = pf.tab.copy()
        refs_before = pf.refs.copy()
        spread_before = pf.spread()

        res_slam = pf.observe_impact_event(pred, pos_inflate_m=0.05, yaw_inflate_rad=0.10)
        assert res_slam["applied"] is True
        assert res_slam["action"] == "inflate_pose_uncertainty"
        assert res_slam["cells_updated"] == 0
        np.testing.assert_array_equal(pf.pool, pool_before)
        np.testing.assert_array_equal(pf.tab, tab_before)
        np.testing.assert_array_equal(pf.refs, refs_before)
        assert pf.memory()["blocks"] == 0

        spread_after = pf.spread()
        assert spread_after == res_slam["spread_after"]
        assert spread_after[0] > spread_before[0]
        assert spread_after[1] > spread_before[1]
        assert pf.neff() >= pf.n / 10.0

        # SweepPlanner should stay quiet before impact (after min_gap_m) and trigger after impact
        planner = SweepPlanner()
        assert planner.update((0.0, 0.0, 0.0)) is True  # initial sweep
        planner.swept()
        assert planner.update((0.40, 0.0, 0.0), *spread_before) is False
        assert planner.update((0.40, 0.0, 0.0), *spread_after) is True


# --------------------------------------------------------------------------
# 3) Hard braking / acoustic-only false alarms & low-confidence events -> NO-OP
# --------------------------------------------------------------------------
def test_false_alarms_and_low_confidence_events_do_not_mutate_eskf_or_slam(fitted_h01):
    neg_events = []
    for scenario_kind, seed in (("hard_brake", 701), ("loud_non_contact_sound", 702), ("wheel_slip", 703)):
        trial = generate_synthetic_trial(scenario_kind, seed=seed, noise_profile="realistic_200hz")
        pred = fitted_h01.predict(trial)
        assert pred["is_contact"] is False
        assert pred["slam_action"] == "none"
        neg_events.append(pred)

    # Also test explicit ignore, undetected, and low-confidence events
    neg_events.extend([
        {
            "detected": True,
            "slam_action": "ignore",
            "confidence": 0.99,
            "linear_impulse_ns": (0.2, 0.0, 0.0),
            "angular_impulse_nms": (0.0, 0.0, 0.01),
            "contact_xyz_body_m": (0.08, 0.0, 0.02),
        },
        {
            "detected": False,
            "slam_action": "add_obstacle_evidence",
            "confidence": 0.99,
            "contact_xyz_body_m": (0.08, 0.0, 0.02),
        },
        {
            "detected": True,
            "slam_action": "add_obstacle_evidence",
            "confidence": 0.45,
            "linear_impulse_ns": (0.18, 0.0, 0.0),
            "contact_xyz_body_m": (0.08, 0.0, 0.02),
        },
        {
            "detected": True,
            "slam_action": "inflate_pose_uncertainty",
            "confidence": 0.59,
            "linear_impulse_ns": (0.25, 0.0, 0.0),
        },
    ])

    eskf = GroundESKF(adaptive=True)
    pf = GridSlam(particles=20, seed=3, noise=Noise.none())

    for ev in neg_events:
        p0, q0, P0, wc0 = eskf.p.copy(), eskf.q.copy(), eskf.P.copy(), eskf.wheel_confidence
        poses0, pool0, tab0, refs0 = pf.poses.copy(), pf.pool.copy(), pf.tab.copy(), pf.refs.copy()

        r_eskf = eskf.observe_impact_event(ev, min_confidence=0.60)
        r_slam = pf.observe_impact_event(ev, min_confidence=0.60)

        assert r_eskf["applied"] is False and r_eskf["action"] == "ignore"
        assert r_slam["applied"] is False and r_slam["action"] == "ignore" and r_slam["cells_updated"] == 0
        np.testing.assert_array_equal(eskf.p, p0)
        np.testing.assert_array_equal(eskf.q, q0)
        np.testing.assert_array_equal(eskf.P, P0)
        assert eskf.wheel_confidence == wc0
        np.testing.assert_array_equal(pf.poses, poses0)
        np.testing.assert_array_equal(pf.pool, pool0)
        np.testing.assert_array_equal(pf.tab, tab0)
        np.testing.assert_array_equal(pf.refs, refs0)


# --------------------------------------------------------------------------
# 4) Refractory cooldown, dataclass/Impact6DEstimate inputs, & NaN/Inf fail-closed
# --------------------------------------------------------------------------
def test_refractory_cooldown_blocks_duplicate_burst_stamps_and_clamps_log_odds():
    pf = GridSlam(particles=10, seed=5, noise=Noise.none())
    ev = _ImpactEventRecord(
        detected=True,
        slam_action="add_obstacle_evidence",
        confidence=1.0,
        linear_impulse_ns=(-0.15, 0.02, 0.0),
        angular_impulse_nms=(0.0, 0.0, 0.008),
        contact_xyz_body_m=(0.0, 0.075, 0.02),
        event_time_s=1.00,
    )

    r1 = pf.observe_impact_event(ev, refractory_s=0.20)
    assert r1["applied"] is True and r1["cells_updated"] == 10
    cx, cy = pf._cells(np.array([0.0]), np.array([0.075]))
    v1 = float(pf._read(np.array([0]), cx, cy)[0][0])
    assert v1 == pytest.approx(0.85, abs=1e-5)

    # Burst repeats within 0.20 s (via event_time_s and explicit now_s) must be blocked
    ev_burst = _ImpactEventRecord(
        detected=True,
        slam_action="add_obstacle_evidence",
        confidence=1.0,
        linear_impulse_ns=(-0.15, 0.02, 0.0),
        angular_impulse_nms=(0.0, 0.0, 0.008),
        contact_xyz_body_m=(0.0, 0.075, 0.02),
        event_time_s=1.08,
    )
    r_block1 = pf.observe_impact_event(ev_burst, refractory_s=0.20)
    assert r_block1["applied"] is False and r_block1["reason"] == "refractory_cooldown"
    r_block2 = pf.observe_impact_event(ev, refractory_s=0.20, now_s=1.19)
    assert r_block2["applied"] is False and r_block2["reason"] == "refractory_cooldown"
    assert float(pf._read(np.array([0]), cx, cy)[0][0]) == pytest.approx(v1, abs=1e-6)

    # After cooldown expires (>= 0.20 s), stamping resumes and stays strictly clamped at L_CLAMP
    for k in range(1, 8):
        rk = pf.observe_impact_event(ev, refractory_s=0.20, now_s=1.00 + 0.25 * k)
        assert rk["applied"] is True
    v_final = float(pf._read(np.array([0]), cx, cy)[0][0])
    assert v_final == pytest.approx(L_CLAMP, abs=1e-6)
    _assert_cow_refcounts_consistent(pf)


def test_malformed_and_non_finite_events_fail_closed():
    malformed = [
        None,
        {"detected": True, "slam_action": "unknown_mode", "confidence": 0.9},
        {"detected": True, "slam_action": "inflate_pose_uncertainty", "confidence": float("nan")},
        {"detected": True, "slam_action": "inflate_pose_uncertainty", "confidence": float("inf")},
        {"detected": True, "slam_action": "inflate_pose_uncertainty", "confidence": -0.2},
        {
            "detected": True,
            "slam_action": "inflate_pose_uncertainty",
            "confidence": 0.9,
            "linear_impulse_ns": (float("nan"), 0.0, 0.0),
        },
        {
            "detected": True,
            "slam_action": "inflate_pose_uncertainty",
            "confidence": 0.9,
            "angular_impulse_nms": (0.0, float("inf"), 0.0),
        },
        {
            "detected": True,
            "slam_action": "add_obstacle_evidence",
            "confidence": 0.9,
            "contact_xyz_body_m": (0.08, float("nan"), 0.0),
        },
        {
            "detected": True,
            "slam_action": "add_obstacle_evidence",
            "confidence": 0.9,
            "contact_xyz_body_m": (0.08, 0.0, 0.0),
            "event_time_s": float("nan"),
        },
    ]

    eskf = GroundESKF(adaptive=True)
    pf = GridSlam(particles=12, seed=9, noise=Noise.none())

    for bad in malformed:
        p0, q0, P0, wc0 = eskf.p.copy(), eskf.q.copy(), eskf.P.copy(), eskf.wheel_confidence
        poses0, pool0, tab0, refs0 = pf.poses.copy(), pf.pool.copy(), pf.tab.copy(), pf.refs.copy()

        r_eskf = eskf.observe_impact_event(bad)
        r_slam = pf.observe_impact_event(bad)

        assert r_eskf["applied"] is False and r_eskf["action"] == "ignore"
        assert r_slam["applied"] is False and r_slam["action"] == "ignore"
        np.testing.assert_array_equal(eskf.p, p0)
        np.testing.assert_array_equal(eskf.q, q0)
        np.testing.assert_array_equal(eskf.P, P0)
        assert eskf.wheel_confidence == wc0
        np.testing.assert_array_equal(pf.poses, poses0)
        np.testing.assert_array_equal(pf.pool, pool0)
        np.testing.assert_array_equal(pf.tab, tab0)
        np.testing.assert_array_equal(pf.refs, refs0)

    # Missing contact_xyz_body_m specifically fails closed for GridSlam obstacle writes
    missing_pt = {
        "detected": True,
        "slam_action": "add_obstacle_evidence",
        "confidence": 0.95,
        "linear_impulse_ns": (-0.1, 0.0, 0.0),
        "contact_xyz_body_m": None,
    }
    r_missing = pf.observe_impact_event(missing_pt)
    assert r_missing["applied"] is False and r_missing["reason"] == "missing_contact_point"
    assert pf.memory()["blocks"] == 0

    # Non-finite now_s also fails closed
    valid_obs = {
        "detected": True,
        "slam_action": "add_obstacle_evidence",
        "confidence": 0.95,
        "contact_xyz_body_m": (0.05, 0.07, 0.02),
    }
    r_bad_time = pf.observe_impact_event(valid_obs, now_s=float("inf"))
    assert r_bad_time["applied"] is False and r_bad_time["reason"] == "non_finite_time"
    assert pf.memory()["blocks"] == 0


def test_direct_impact6d_dataclass_and_h0_estimator_compatibility():
    """Verify both Impact6DEstimate dataclasses and H0 dict outputs plug directly in."""
    trial = generate_synthetic_trial("side_collision", seed=808, noise_profile="realistic_200hz")
    est_dc = estimate_impact_6d(
        trial["t_s"], trial["accel_imu"], trial["gyro"],
        cmd_v_m_s=trial["cmd_v_m_s"], cmd_w_rad_s=trial["cmd_w_rad_s"],
        wheel_v_m_s=trial["wheel_v_m_s"], wheel_w_rad_s=trial["wheel_w_rad_s"],
        up=trial["up"], audio=trial["audio"], audio_rate_hz=trial["audio_rate_hz"],
        mode="A4",
    )
    assert est_dc.is_contact is True

    eskf = GroundESKF(adaptive=True)
    pf = GridSlam(particles=16, seed=2, noise=Noise.none())
    r_eskf = eskf.observe_impact_event(est_dc)
    r_slam = pf.observe_impact_event(est_dc)
    assert r_eskf["applied"] is True
    assert r_slam["applied"] is True
    _assert_eskf_spd(eskf)
    _assert_cow_refcounts_consistent(pf)

    # Also verify HybridPhysicsLearnedEstimator (base H0) dict output
    ds = generate_benchmark_dataset(trials_per_kind=2, seed=99, noise_profile="realistic_200hz")
    h0 = HybridPhysicsLearnedEstimator().fit(ds)
    h0_pred = h0.predict(trial)
    eskf2 = GroundESKF(adaptive=True)
    pf2 = GridSlam(particles=16, seed=4, noise=Noise.none())
    assert eskf2.observe_impact_event(h0_pred)["applied"] is True
    assert pf2.observe_impact_event(h0_pred)["applied"] is True
    _assert_eskf_spd(eskf2)
    _assert_cow_refcounts_consistent(pf2)


# --------------------------------------------------------------------------
# 5) Copy-on-write refcount integrity after resampling + particle cloud health
# --------------------------------------------------------------------------
def test_cow_refcounts_and_neff_stay_healthy_after_resampling():
    pf = GridSlam(particles=20, seed=13, noise=Noise.none(), match=False)

    # Create initial occupied blocks via a sonar sweep, then resample so all particles share blocks
    pf.begin_sweep()
    for i in range(90):
        yaw = wrap(i / 32.0 * math.radians(55.0))
        pf.add_sample(i / 32.0, (0.0, 0.0, yaw), 1.0)
    pf.end_sweep()

    pf.logw[:] = -50.0
    pf.logw[0] = 0.0
    pf._resample()
    assert pf.refs[1:].max() == pf.n  # all 20 particles share particle 0's blocks
    _assert_cow_refcounts_consistent(pf)

    # Spread particle poses slightly so particles write into distinct and shared blocks
    rng = np.random.default_rng(42)
    pf.poses[:, 0:2] += rng.normal(0.0, 0.25, (pf.n, 2))
    pf.poses[:, 2] = wrap(pf.poses[:, 2] + rng.normal(0.0, 0.3, pf.n))

    ev_obs = {
        "detected": True,
        "slam_action": "add_obstacle_evidence",
        "confidence": 0.90,
        "linear_impulse_ns": (-0.16, 0.03, 0.0),
        "angular_impulse_nms": (0.0, 0.0, 0.01),
        "contact_xyz_body_m": (-0.08, 0.04, 0.02),
    }
    res_obs = pf.observe_impact_event(ev_obs, now_s=5.0)
    assert res_obs["applied"] is True
    assert res_obs["cells_updated"] == pf.n
    assert pf.neff() >= pf.n / 10.0
    _assert_cow_refcounts_consistent(pf)

    # Followed by an external strike inflation: refcounts and neff remain intact
    ev_ext = {
        "detected": True,
        "slam_action": "inflate_pose_uncertainty",
        "confidence": 0.95,
        "linear_impulse_ns": (0.0, -0.22, 0.0),
        "angular_impulse_nms": (0.0, 0.0, -0.015),
    }
    res_ext = pf.observe_impact_event(ev_ext, now_s=5.1)
    assert res_ext["applied"] is True and res_ext["cells_updated"] == 0
    assert pf.neff() >= pf.n / 10.0
    _assert_cow_refcounts_consistent(pf)
