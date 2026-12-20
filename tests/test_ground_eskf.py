"""Tests for the offline ground-constrained 3D ESKF reference (openmbot.ground_eskf).

All motion checks compare the filter against *known synthetic truth* generated
in-test; nothing here is or claims to be hardware evidence.
"""
import numpy as np
import pytest

from openmbot.ground_eskf import (GroundESKF, error_from_pair, q_exp, q_mul,
                                  q_normalize, rot_from_q, skew)

DT = 0.05


def _zrot(angle):
    return np.array([np.cos(angle / 2), 0.0, 0.0, np.sin(angle / 2)])


def make_filter(**kw):
    return GroundESKF(sigma_gyro=0.005, sigma_bg_rw=0.005, sigma_wheel=0.01,
                      sigma_wheel0=0.002, sigma_lift=0.5, sigma_grav=0.02,
                      gate=9.0, **kw)


# --------------------------------------------------------------------------
# 1) Ramp reference: constant straight wheel motion tracks synthetic truth.
# --------------------------------------------------------------------------
@pytest.mark.parametrize("grade_deg", [0.0, 12.0, -12.0])
def test_ramp_reference_tracks_truth(grade_deg):
    grade = np.deg2rad(grade_deg)
    ramp_q = q_exp(np.array([0.0, -grade, 0.0]))
    f = make_filter(q0=ramp_q)
    v, t_end = 0.6, 10.0
    n = int(t_end / DT)
    rng = np.random.default_rng(1)
    for _ in range(n):
        ds = v * DT * (1.0 + 0.005 * rng.standard_normal())
        f.predict(DT, np.zeros(3), ds, contact=True)
    p_true = v * t_end * np.array([np.cos(grade), 0.0, np.sin(grade)])
    assert np.linalg.norm(f.p - p_true) < 0.05          # metres, synthetic truth
    assert abs(f.q @ ramp_q) > 1 - 1e-9
    assert np.all(np.linalg.eigvalsh(f.P) > -1e-12)


# --------------------------------------------------------------------------
# 2) 360-degree pickup: orientation continuity with held position.
# --------------------------------------------------------------------------
def test_full_rotation_pickup_q_continuity():
    f = make_filter()
    q0 = f.q.copy()
    p0 = f.p.copy()
    rate = 2 * np.pi / 2.0 * np.array([0.0, 1.0, 0.0])   # pass vertical and inverted
    q_prev = f.q.copy()
    for _ in range(int(2.0 / DT)):
        f.predict(DT, rate, 0.07, contact=False)         # spinning wheels in the air
        assert np.linalg.norm(f.p - p0) < 1e-9            # zero displacement
        assert float(f.q @ q_prev) > 0.99                 # step-wise continuity,
        q_prev = f.q.copy()                               # no sign flip / wrap
    # after exactly 360 deg the attitude error angle is tiny (exact for fixed-axis rate)
    err = rot_from_q(f.q).T @ rot_from_q(q0)
    ang = np.arccos(np.clip((np.trace(err) - 1) / 2, -1, 1))
    assert ang < 1e-6
    assert np.linalg.norm(f.q) == pytest.approx(1.0, abs=1e-12)
    assert np.linalg.norm(f.p - p0) < 1e-12


# --------------------------------------------------------------------------
# 3) Invalid-sensing rejection: innovation gate + lift/slip handling.
# --------------------------------------------------------------------------
def test_gravity_gate_rejects_inconsistent_measurement():
    f = make_filter(q0=_zrot(0.4))
    P_before = f.P.copy()
    good = rot_from_q(f.q).T @ np.array([0.0, 0.0, -1.0])
    assert f.observe_gravity(good) is True                 # consistent: accepted
    assert not np.array_equal(f.P, P_before)
    outlier = np.array([np.sin(0.5), 0.0, -np.cos(0.5)])   # ~29 deg off, unit
    applied = f.observe_gravity(outlier)
    assert applied is False                                 # gated out
    assert f.last_gravity_gated is True
    P_before = f.P.copy()
    assert f.observe_gravity(-good) is False
    assert f.observe_gravity(np.zeros(3)) is False
    assert np.array_equal(f.P, P_before)


def test_gravity_corrects_small_tilt_without_solving_for_yaw():
    f = make_filter(q0=q_exp(np.array([0.0, 0.10, 0.0])))
    assert f.observe_gravity([0.0, 0.0, -1.0])
    assert abs(f.q[2]) < 0.005
    np.testing.assert_allclose(f.q[[1, 3]], 0.0, atol=1e-12)
    assert np.all(np.linalg.eigvalsh(f.P) > 0.0)


def test_lift_holds_position_and_inflates_covariance():
    f = make_filter()
    f.predict(DT, np.zeros(3), 0.1, contact=True)
    p_before, P_before = f.p.copy(), f.P[0:3, 0:3].copy()
    f.predict(DT, np.zeros(3), 0.1, contact=False)          # lifted / slip
    assert np.array_equal(f.p, p_before)                    # zero displacement
    dP = f.P[0:3, 0:3] - P_before
    assert np.allclose(dP, f.sigma_lift ** 2 * DT * np.eye(3), atol=1e-12)


@pytest.mark.parametrize("contact", [True, False])
def test_position_process_noise_scales_with_time_and_distance(contact):
    f = make_filter()
    coarse = f._process_noise(0.1, 0.04, contact)
    fine = f._process_noise(0.01, 0.004, contact)
    np.testing.assert_allclose(coarse, 10 * fine)


def test_adaptive_slip_holds_translation_and_reacquires_wheel_trust():
    f = GroundESKF(adaptive=True)
    base = GroundESKF()
    gyro = (0.0, 0.0, 0.1)
    for _ in range(10):
        f.predict(DT, gyro, 0.04, wheel_yaw_rate=1.2)
        base.predict(DT, gyro, 0.04, wheel_yaw_rate=1.2)
    np.testing.assert_array_equal(f.p, [0.0, 0.0, 0.0])
    assert f.wheel_confidence == 0.0
    assert np.linalg.norm(base.p) > 0.39
    assert f.P[0, 0] > base.P[0, 0]
    np.testing.assert_array_equal(f.q, base.q)

    f.predict(DT, gyro, 0.04, wheel_yaw_rate=0.1)
    assert 0.0 < f.wheel_confidence < 0.2
    assert 0.0 < np.linalg.norm(f.p) < 0.008
    for _ in range(45):
        f.predict(DT, gyro, 0.04, wheel_yaw_rate=0.1)
    assert f.wheel_confidence > 0.99


def test_adaptive_partial_disagreement_lowers_travel_and_raises_uncertainty():
    f = GroundESKF(adaptive=True)
    baseline = GroundESKF()
    f.predict(DT, (0.0, 0.0, 0.1), -0.02, wheel_yaw_rate=0.48)
    baseline.predict(DT, (0.0, 0.0, 0.1), -0.02)
    assert 0.0 < f.wheel_confidence < 1.0
    assert baseline.p[0] < f.p[0] < 0
    assert f.P[0, 0] > baseline.P[0, 0]


@pytest.mark.parametrize("gyro", [None, (0.0, float("nan"), 0.0)])
def test_adaptive_missing_gyro_holds_the_pose_and_inflates_covariance(gyro):
    f = GroundESKF(adaptive=True)
    f.predict(DT, (0.1, 0.2, 0.4), 0.04)
    p, q, variance = f.p.copy(), f.q.copy(), f.P.diagonal()
    f.predict(DT, gyro, 0.04, wheel_yaw_rate=0.4)
    assert not f.gyro_available
    assert f.wheel_confidence == 0.0
    np.testing.assert_array_equal(f.p, p)
    np.testing.assert_array_equal(f.q, q)
    assert np.all(f.P.diagonal() > variance)


def test_adaptive_gravity_softens_acceleration_and_rejects_jolt_or_dropout():
    fixed, adaptive = GroundESKF(), GroundESKF(adaptive=True)
    observation = np.array([0.11, 0.0, -1.15])
    assert fixed.observe_gravity(observation) and adaptive.observe_gravity(observation)
    assert adaptive.gravity_r_scale > 10
    assert abs(adaptive.q[2]) < abs(fixed.q[2])
    assert adaptive.last_gravity_nis is not None
    q, P = adaptive.q.copy(), adaptive.P.copy()
    for body_down in ([1.0, 0.0, -1.3], [0.0, 0.0, 1.0], None):
        assert adaptive.observe_gravity(body_down) is False
        assert adaptive.last_gravity_nis is None
        np.testing.assert_array_equal(adaptive.q, q)
        np.testing.assert_array_equal(adaptive.P, P)


def test_rejected_nis_does_not_inflate_future_gravity_weight():
    f = GroundESKF(adaptive=True, P0=np.eye(9) * 1e-4)
    f.predict(DT, (0.0, 0.0, 0.0), 0.0)
    for _ in range(10):
        assert not f.observe_gravity([0.3, 0.0, -np.sqrt(0.91)])
        assert f.last_gravity_nis > f.gate
        f.predict(DT, (0.0, 0.0, 0.0), 0.0)
    assert f.observe_gravity([0.0, 0.0, -1.0])
    assert f.gravity_r_scale == 1.0


def test_lift_jacobian_has_zero_translation_orientation_block():
    f = make_filter()
    F = f._jacobian(DT, np.array([0.3, 0.0, 0.0]), 0.0, contact=False,
                    q_post=f.q)
    assert np.allclose(F[0:3, 3:6], 0.0)


# --------------------------------------------------------------------------
# 4) Zero-motion gyro-bias convergence.
# --------------------------------------------------------------------------
def test_rest_gyro_bias_convergence():
    b_true = np.array([0.02, -0.015, 0.01])
    f = make_filter(bg0=np.zeros(3))
    rng = np.random.default_rng(2)
    err0 = float(np.linalg.norm(f.bg - b_true))             # initial bias error
    for _ in range(int(30.0 / DT)):
        gyro = b_true + 0.01 * rng.standard_normal(3)
        f.predict(DT, gyro, 0.0, contact=True)
        observation = b_true + 0.003 * rng.standard_normal(3)
        f.update_gyro_bias(observation)
    err = float(np.linalg.norm(f.bg - b_true))
    assert err < 0.35 * err0                                # clear convergence
    assert err < 0.01                                       # rad/s


# --------------------------------------------------------------------------
# 5) Analytic 9x9 Jacobian vs central numerical Jacobian (bias coupling).
# --------------------------------------------------------------------------
def test_analytic_jacobian_matches_numeric():
    dt = 0.05
    p0 = np.array([0.3, -0.2, 0.05])
    q0 = q_normalize(q_mul(_zrot(0.7), q_exp(np.array([0.1, 0.0, 0.0]))))
    bg0 = np.array([0.01, -0.02, 0.03])
    gyro = np.array([0.2, 0.5, -0.3])
    ds = 0.07

    def propagate(e):
        p, q, bg = p0, q0, bg0
        if np.any(e):
            p, q, bg = (p0 + e[0:3],
                        q_normalize(q_mul(q0, q_exp(e[3:6]))),
                        bg0 + e[6:9])
        f = GroundESKF(p0=p, q0=q, bg0=bg)
        f.predict(dt, gyro, ds, contact=True)
        return f.p, f.q, f.bg

    eps = 1e-6
    F_num = np.zeros((9, 9))
    for i in range(9):
        e = np.zeros(9)
        e[i] = eps
        pp, qp, bp = propagate(+e)
        pm, qm, bm = propagate(-e)
        F_num[:, i] = error_from_pair(pp, qp, bp, pm, qm, bm) / (2 * eps)

    f = GroundESKF(p0=p0, q0=q0, bg0=bg0)
    rate = gyro - bg0
    q_post = q_normalize(q_mul(q0, q_exp(rate * dt)))    # propagated attitude
    F = f._jacobian(dt, rate, ds, contact=True, q_post=q_post)
    assert np.allclose(F, F_num, atol=1e-5)
    # focused checks: exact discrete orientation transport and the
    # orientation-bias coupling (small-rotation limit of -dt J_l^T is -dt I)
    Ftt = rot_from_q(q_exp(rate * dt)).T
    assert np.allclose(F[3:6, 3:6], Ftt, atol=1e-12)
    assert np.allclose(F[3:6, 6:9], -dt * np.eye(3), atol=1e-3)
    xt = np.array([1.0, 0.0, 0.0])
    assert np.allclose(F[0:3, 3:6],
                       -ds * rot_from_q(q_post) @ skew(xt) @ Ftt, atol=1e-9)
    # lifted case: no translation/orientation or translation/bias coupling
    Fl = f._jacobian(dt, rate, 0.0, contact=False, q_post=q_post)
    assert np.allclose(Fl[0:3, 3:9], 0.0)


# --------------------------------------------------------------------------
# 6) Finite / symmetric / PSD covariance under noise + updates.
# --------------------------------------------------------------------------
def test_covariance_stays_finite_symmetric_psd():
    f = make_filter()
    rng = np.random.default_rng(3)
    for k in range(1500):
        gyro = 0.3 * rng.standard_normal(3)
        f.predict(DT, gyro, 0.05 * rng.standard_normal(),
                  contact=(k % 17) != 0)
        if k % 50 == 0:
            f.observe_gravity(rot_from_q(f.q).T @ np.array([0.0, 0.0, -1.0])
                              + 0.01 * rng.standard_normal(3))
        if k % 311 == 0:
            f.update_gyro_bias(gyro)
        if k % 401 == 0:
            f.update_position(f.p + 0.02 * rng.standard_normal(3),
                              0.01 * np.eye(3))
        assert np.all(np.isfinite(f.P))
        assert np.allclose(f.P, f.P.T, atol=1e-12)
        assert np.all(np.linalg.eigvalsh(f.P) > -1e-9)


# --------------------------------------------------------------------------
# 7) Full synthetic-truth ground run: straight, pivot, rest, straight, pivot.
#    Compares filter pose to the known synthetic ground truth (not hardware).
# --------------------------------------------------------------------------
def test_synthetic_ground_run_vs_truth():
    b_true = np.array([0.004, -0.002, 0.003])
    f = make_filter(bg0=np.zeros(3))
    rng = np.random.default_rng(7)

    # truth generator: phases of (velocity m/s, yaw rate rad/s, at-rest)
    phases = [(0.5, 0.0, False, 10.0), (0.0, 0.4, False, 5.0),
              (0.0, 0.0, True, 6.0), (0.4, 0.0, False, 8.0),
              (0.0, -0.4, False, 5.0)]
    q_t, p_t = np.array([1.0, 0.0, 0.0, 0.0]), np.zeros(3)
    dt = DT
    for v, wz, rest, dur in phases:
        n = int(round(dur / dt))
        for _ in range(n):
            w_true = np.array([0.0, 0.0, wz])
            gyro = w_true + b_true + 0.005 * rng.standard_normal(3)
            ds = 0.0 if rest else v * dt * (1 + 0.01 * rng.standard_normal())
            f.predict(dt, gyro, ds, contact=True)   # wheels stay on ground
            if rest and f.note_motion(gyro, 0.0):
                f.update_gyro_bias(gyro)
            # advance synthetic truth
            q_t = q_normalize(q_mul(q_t, q_exp(w_true * dt)))
            p_t = p_t + v * dt * rot_from_q(q_t)[:, 0]
    assert np.linalg.norm(f.p - p_t) < 0.3                  # metres, synthetic truth
    dq = q_mul(q_normalize(f.q), np.array([q_t[0], -q_t[1], -q_t[2], -q_t[3]]))
    yaw_err = 2 * np.arctan2(abs(dq[3]), abs(dq[0]))
    assert yaw_err < 0.15                                   # rad, bounded drift
    assert np.all(np.isfinite(f.P))


def test_longitudinal_aiding_rejects_equal_wheel_spin_and_preserves_dropout_rejection():
    from openmbot.ground_eskf import WheelFusionTuning

    tuning = WheelFusionTuning(longitudinal_agree=0.08)
    aided = GroundESKF(adaptive=True, wheel_tuning=tuning)
    baseline = GroundESKF(adaptive=True)
    still = (0.0, 0.0, 9.81)
    for filt in (aided, baseline):
        filt.predict(DT, np.zeros(3), 0.0, wheel_yaw_rate=0.0, specific_force=still)
        for _ in range(10):
            filt.predict(DT, np.zeros(3), 0.5 * DT, wheel_yaw_rate=0.0, specific_force=still)

    assert baseline.p[0] > 0.0
    assert aided.wheel_confidence == 0.0
    assert aided.p[0] == pytest.approx(0.0)
    assert aided.P[0, 0] > baseline.P[0, 0]
    aided.predict(DT, np.zeros(3), 0.5 * DT, wheel_yaw_rate=0.0)
    assert aided.wheel_confidence == 0.0
    assert aided.p[0] == pytest.approx(0.0)


def test_longitudinal_inertial_travel_stops_after_the_configured_horizon():
    from openmbot.ground_eskf import WheelFusionTuning

    tuning = WheelFusionTuning(longitudinal_agree=0.08, longitudinal_horizon_s=0.15)
    filt = GroundESKF(adaptive=True, wheel_tuning=tuning)
    still = (0.0, 0.0, 9.81)
    for _ in range(40):
        filt.predict(DT, np.zeros(3), 0.5 * DT, wheel_yaw_rate=0.0, specific_force=still)

    before = filt.p[0]
    filt.predict(DT, np.zeros(3), 0.0, wheel_yaw_rate=0.0, specific_force=still)
    assert filt.wheel_confidence == 0.0
    assert filt.p[0] > before
    for _ in range(40):
        filt.predict(DT, np.zeros(3), 0.0, wheel_yaw_rate=0.0, specific_force=still)
    stopped = filt.p[0]
    assert before < stopped < before + 0.5 * (tuning.longitudinal_horizon_s + DT)
    for _ in range(10):
        filt.predict(DT, np.zeros(3), 0.0, wheel_yaw_rate=0.0, specific_force=still)
    assert filt.p[0] == pytest.approx(stopped)


# --------------------------------------------------------------------------
# Gravity update must not move yaw (regression for the Gazebo fused-odometry
# defect: an acceleration-corrupted tilt innovation was explained as yaw).
# --------------------------------------------------------------------------
def _spun_filter(bias_sigma=0.01, pitch=-0.02, roll=0.01):
    """Filter that spun for 20 s (yaw variance ~0.06 rad^2 from bias uncertainty)
    and now sits slightly tilted, so tilt axes correlate with yaw in the body frame."""
    f = GroundESKF(adaptive=True, P0=np.diag([1e-2] * 6 + [bias_sigma ** 2] * 3))
    for _ in range(400):
        f.predict(0.05, [0.0, 0.0, 0.5], 0.0, contact=True)
    f.q = q_normalize(q_mul(f.q, q_exp([roll, pitch, 0.0])))
    return f


def _world_rotation_vector(q_before, q_after):
    dq = q_mul(q_after, np.array([q_before[0], *(-q_before[1:])]))
    return 2.0 * dq[1:4]


def test_gravity_update_does_not_change_yaw_or_yaw_bias_or_position():
    f = _spun_filter()
    f.P[3:6, 3:6] += 1e-4 * np.eye(3)
    assert f.P[5, 5] > 0.05
    # Tilt-correlated yaw covariance, as the SO(3) reset produces it.
    h0 = rot_from_q(f.q).T @ np.array([0.0, 0.0, -1.0])
    f.P[3:6, 3:6] += 0.05 * 0.2 * (np.outer(h0, [0, 0, 1]) + np.outer([0, 0, 1], h0))
    f.P = 0.5 * (f.P + f.P.T)
    p0, bg0, q0 = f.p.copy(), f.bg.copy(), f.q.copy()
    # 0.1 g forward acceleration read as gravity direction (norm stays ~1 g).
    measured = h0 + np.array([-0.1, 0.0, 0.0])
    assert f.observe_gravity(measured) is True
    assert np.linalg.norm(_world_rotation_vector(q0, f.q)) > 1e-3          # tilt did move
    assert abs(_world_rotation_vector(q0, f.q)[2]) < 1e-9                  # vertical axis untouched
    assert abs((f.bg - bg0) @ h0) < 1e-9                                   # no bias about the vertical
    assert np.allclose(f.p, p0, atol=1e-12)


def test_gravity_update_yaw_stays_put_over_a_manoeuvre_with_acceleration():
    with_gravity, without = _spun_filter(), _spun_filter()
    for k in range(200):
        a_x = 1.0 * (k % 40 < 20)                       # m/s^2 start/stop pulses
        for f in (with_gravity, without):
            f.predict(0.005, [0.0, 0.0, 0.3], 0.001, contact=True)
        h = rot_from_q(with_gravity.q).T @ np.array([0.0, 0.0, -1.0])
        with_gravity.observe_gravity(-(np.array([a_x, 0.0, 9.81]) / 9.81) + 0.0 * h)
    heading = lambda q: np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
    dyaw = heading(with_gravity.q) - heading(without.q)
    assert abs(np.arctan2(np.sin(dyaw), np.cos(dyaw))) < 0.01
    assert np.linalg.norm((with_gravity.p - without.p)[:2]) < 0.005


def test_gravity_update_still_corrects_roll_and_pitch():
    f = GroundESKF(adaptive=True)
    truth = q_exp([0.12, -0.08, 0.0])
    g_body = rot_from_q(truth).T @ np.array([0.0, 0.0, -1.0])
    err0 = np.linalg.norm(error_from_pair([0] * 3, truth, [0] * 3, [0] * 3, f.q, [0] * 3)[3:6])
    for _ in range(40):
        f.predict(0.005, np.zeros(3), 0.0, contact=True)
        f.observe_gravity(g_body)
    err1 = np.linalg.norm(error_from_pair([0] * 3, truth, [0] * 3, [0] * 3, f.q, [0] * 3)[3:6])
    assert err1 < 0.1 * err0
