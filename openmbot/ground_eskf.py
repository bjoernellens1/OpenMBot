"""Offline ground-constrained 3D ESKF reference (C5 vertical slice).

Nominal state: position ``p`` (world FLU metres, z up), body-to-world unit
quaternion ``q = (w, x, y, z)``, gyro bias ``b_g`` (rad/s).
Error state (9): ``e = [d_p (3), d_theta (3), d_b_g (3)]`` with a
right-multiplicative orientation error ``q_true ~= q_hat (*) [1, d_theta/2]``
(Sola-style local/body error), so the retraction is ``q_hat <- q_hat (*) exp(d_theta/2)``.

Propagation uses gyro-corrected rates and a *trusted wheel distance* projected
along the predicted body +x axis. Missing gyro data or ground contact holds
translation and inflates its covariance. In adaptive mode, inconsistent
wheel yaw reduces the trusted portion of wheel distance. Process noise
accounts for gyro white noise, bias random walk and wheel displacement.

Measurements use Joseph covariance updates and reset the attitude error
coordinates after quaternion injection:
  * optional 2D tangent-space gravity (tilt) observation with a Mahalanobis
    innovation gate,
  * at-rest gyro-bias update (raw gyro reading observes ``b_g`` directly),
  * optional gated position correction from an independent position source.

The gravity update is tilt-only: its gain is computed with the vertical
(yaw / yaw-rate bias) and position parts of the covariance decoupled, so it
can never move yaw, the vertical gyro bias or planar position (see
:meth:`GroundESKF.observe_gravity`).

Observability limits (documented, not fixed here): with only wheels + gravity,
yaw is unobservable (no absolute heading reference); gravity constrains only
2 of 3 orientation DOF. The wheel displacement models forward travel only
while traction is reliable. At validated rest, gyro measurements observe bias.

numpy is optional *in this module*: importing the module never requires it,
but constructing :class:`GroundESKF` does (clear error otherwise).  No other
openmbot module imports this file; there is no production wiring here.
"""
from __future__ import annotations

from collections import deque
from collections.abc import Mapping
from dataclasses import dataclass
import math

try:  # numpy is optional for import; required only when the filter is used
    import numpy as np
except ImportError:  # pragma: no cover - exercised only without numpy
    np = None

__all__ = ["GroundESKF", "WheelFusionTuning", "retract_state", "error_from_pair", "skew",
           "q_mul", "q_normalize", "q_exp", "rot_from_q"]

_WORLD_DOWN = (0.0, 0.0, -1.0)  # FLU: z up, gravity points along -z
_I3 = np.eye(3) if np is not None else None
_I9 = np.eye(9) if np is not None else None
_SKEW_X = np.array(((0.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))) if np is not None else None
# Initial gravity replay settings. Acceleration norm thresholds are in g.
_GRAVITY_FULL_G = 0.02
_GRAVITY_REJECT_G = 0.30
_GRAVITY_CONTEXT_R_MAX = 25.0
_GRAVITY_NIS_R_MAX = 9.0
_MISSING_GYRO_Q_SCALE = 100.0


def _require_np():
    if np is None:  # pragma: no cover
        raise ImportError("openmbot.ground_eskf requires numpy for GroundESKF "
                          "(numpy is optional for importing this module)")


def skew(v):
    """3x3 skew-symmetric matrix of a 3-vector (numpy array)."""
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def q_mul(a, b):
    """Hamilton product of wxyz quaternions."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def q_normalize(q):
    n = float(np.linalg.norm(q))
    if n == 0.0 or not np.isfinite(n):
        raise ValueError("degenerate quaternion")
    return q / n


def q_exp(v):
    """Exponential map: body-rate vector (rad) -> unit quaternion wxyz."""
    a = float(np.linalg.norm(v))
    if a < 1e-12:
        return np.array([1.0, 0.5 * v[0], 0.5 * v[1], 0.5 * v[2]])
    s = np.sin(a / 2.0) / a
    return np.array([np.cos(a / 2.0), s * v[0], s * v[1], s * v[2]])


def _so3_right_jacobian(v):
    """J_r(v) maps an additive perturbation of v to the right of exp(v)."""
    v = np.asarray(v, float)
    th = float(np.linalg.norm(v))
    K = skew(v)
    if th < 1e-4:
        return _I3 - 0.5 * K + (K @ K) / 6.0
    return (_I3 - (1.0 - np.cos(th)) / th ** 2 * K
            + (th - np.sin(th)) / th ** 3 * (K @ K))


def q_inv(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def rot_from_q(q):
    """Rotation matrix mapping body vectors to world (FLU) for wxyz q."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def retract_state(p, q, bg, err):
    """Nominal state (p, q, bg) with a 9-error-state injected (truth ~ nom (x) err)."""
    p2 = np.asarray(p, float) + err[0:3]
    q2 = q_normalize(q_mul(np.asarray(q, float), q_exp(err[3:6])))
    bg2 = np.asarray(bg, float) + err[6:9]
    return p2, q2, bg2


def error_from_pair(p_p, q_p, bg_p, p_n, q_n, bg_n):
    """Error state mapping a perturbed state back onto a nominal state."""
    dp = np.asarray(p_p, float) - np.asarray(p_n, float)
    dq = q_mul(q_inv(np.asarray(q_n, float)), np.asarray(q_p, float))
    if dq[0] < 0.0:  # keep the short rotation branch for continuity
        dq = -dq
    dth = 2.0 * dq[1:4]
    db = np.asarray(bg_p, float) - np.asarray(bg_n, float)
    return np.concatenate([dp, dth, db])


@dataclass(frozen=True)
class WheelFusionTuning:
    """Wheel consistency thresholds in rad/s, m/s and seconds."""

    yaw_agree: float = 0.18
    yaw_reject: float = 0.80
    yaw_recovery_s: float = 0.35
    longitudinal_agree: float | None = None
    longitudinal_reject: float = 0.30
    longitudinal_horizon_s: float = 0.44

    def __post_init__(self):
        if not (0 <= self.yaw_agree < self.yaw_reject < math.inf and
                0 < self.yaw_recovery_s < math.inf):
            raise ValueError("invalid wheel yaw thresholds or recovery")
        if self.longitudinal_agree is not None and not (
            0 <= self.longitudinal_agree < self.longitudinal_reject < math.inf and
            0 < self.longitudinal_horizon_s < math.inf
        ):
            raise ValueError("invalid longitudinal wheel thresholds or horizon")


class _LongitudinalTravel:
    """Compare encoder forward speed with a short, rolling inertial reference."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.speed = None
        self.filtered_accel = 0.0
        self.age = 0.0
        self.agreement_time = 0.0
        self.loss = 0.0

    def predict(self, dt, wheel_speed, acceleration, gyro_yaw_rate, tuning):
        if self.speed is None:
            self.speed = wheel_speed
        self.filtered_accel += dt / (0.022 + dt) * (acceleration - self.filtered_accel)
        self.speed = max(-1.0, min(1.0, self.speed + self.filtered_accel * dt))
        residual = abs(wheel_speed - self.speed)
        agree = tuning.longitudinal_agree
        target_loss = max(0.0, min(1.0, (residual - agree) / (tuning.longitudinal_reject - agree)))
        self.age += dt
        if residual < agree and abs(gyro_yaw_rate) < 1.0:
            self.speed += dt / (0.07 + dt) * (wheel_speed - self.speed)
            self.agreement_time += dt
            if self.agreement_time >= 0.045:
                self.age = 0.0
        else:
            self.agreement_time = 0.0
        if target_loss >= self.loss:
            self.loss = target_loss
        else:
            self.loss += dt / (0.12 + dt) * (target_loss - self.loss)
        inertial_distance = self.speed * dt if self.age < tuning.longitudinal_horizon_s else 0.0
        return 1.0 - self.loss, self.loss * inertial_distance


class GroundESKF:
    """Compact offline 9-error-state ground-constrained ESKF (reference only).

    Units: p [m], q unit quaternion wxyz (body->world), b_g [rad/s].
    Noise parameters: ``sigma_gyro`` [rad/sqrt(s)], ``sigma_bg_rw``
    [(rad/s)/sqrt(s)] (bias random walk), ``sigma_wheel`` [m/sqrt(m)] plus
    ``sigma_wheel0`` [m/sqrt(s)] odometry floor, ``sigma_lift`` [m/sqrt(s)]
    while lifted/slipping, ``sigma_rest_gyro`` [rad/s] for the independent
    averaged rest observation, ``sigma_grav`` [-] tangent gravity
    direction noise, ``gate`` (squared Mahalanobis threshold).

    Set ``adaptive=True`` to use wheel/gyro disagreement and gravity quality.
    The default gives a fixed-noise comparison under the same motion model.
    """

    def __init__(self, p0=(0.0, 0.0, 0.0), q0=(1.0, 0.0, 0.0, 0.0),
                 bg0=(0.0, 0.0, 0.0), P0=None, *, sigma_gyro=0.01,
                 sigma_bg_rw=0.002, sigma_wheel=0.01, sigma_wheel0=0.002,
                 sigma_lift=0.5, sigma_rest_gyro=0.005, sigma_grav=0.02, gate=9.0,
                 rest_window=20, rest_rate=0.02, rest_wheel=0.01, adaptive=False,
                 wheel_tuning=None):
        _require_np()
        self.p = np.array(p0, float)
        self.q = q_normalize(np.array(q0, float))
        self.bg = np.array(bg0, float)
        if P0 is None:
            P0 = np.diag([0.01, 0.01, 0.01, 0.01, 0.01, 0.01,
                          1e-4, 1e-4, 1e-4])
        self.P = np.array(P0, float)
        self._symmetrize()
        self.sigma_gyro = float(sigma_gyro)
        self.sigma_bg_rw = float(sigma_bg_rw)
        self.sigma_wheel = float(sigma_wheel)
        self.sigma_wheel0 = float(sigma_wheel0)
        self.sigma_lift = float(sigma_lift)
        self.sigma_rest_gyro = float(sigma_rest_gyro)
        self.sigma_grav = float(sigma_grav)
        self.gate = float(gate)
        self._gyro_win = deque(maxlen=int(rest_window))
        self._wheel_win = deque(maxlen=int(rest_window))
        self.rest_rate = float(rest_rate)
        self.rest_wheel = float(rest_wheel)
        self.adaptive = bool(adaptive)
        self.wheel_tuning = WheelFusionTuning() if wheel_tuning is None else wheel_tuning
        self._yaw_confidence = 1.0
        self._longitudinal_travel = (_LongitudinalTravel() if self.adaptive
                                    and self.wheel_tuning.longitudinal_agree is not None else None)
        self.gyro_available = True
        self.wheel_confidence = 1.0
        self.gravity_r_scale = 1.0
        self.last_gravity_nis = None
        self.last_gravity_gated = None
        self._gravity_elapsed = 0.0
        self._gravity_nis_scale = 1.0
        self._impact_wheel_suppress_remaining_s = 0.0
        self._impact_wheel_suppress_total_s = 0.0
        self._impact_wheel_floor = 1.0

    # -- state helpers ---------------------------------------------------
    def _symmetrize(self):
        self.P = 0.5 * (self.P + self.P.T)

    # -- prediction ------------------------------------------------------
    def predict(self, dt, gyro, wheel_distance, contact=True, *, wheel_yaw_rate=None,
                specific_force=None):
        """Propagate nominal state and covariance by ``dt`` seconds.

        ``gyro`` is the raw body rate [rad/s]; ``wheel_distance`` the trusted
        signed distance along body +x [m].  With ``contact=False`` (or a
        non-finite distance) the position is held and its covariance inflated
        by ``sigma_lift``. In adaptive mode a fresh ``wheel_yaw_rate`` (body
        +z rad/s) is a consistency check against the bias-corrected gyro.
        Disagreement can reduce trusted travel and increase process noise.
        A tuned longitudinal cue can additionally take a fresh body-FLU
        accelerometer sample in m/s² (including gravity at rest). It bridges
        temporary wheel inconsistency with bounded, gyro-projected acceleration.
        This does not observe steady slip or unconstrained translation.
        Pass ``gyro=None`` for a missing gyro sample. Both position
        and orientation are held while uncertainty grows.
        """
        dt = float(dt)
        if not np.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        self.gyro_available = gyro is not None and bool(np.isfinite(gyro).all())
        usable = self.gyro_available and bool(contact) and wheel_distance is not None and np.isfinite(wheel_distance)
        wheel_ds = float(wheel_distance) if usable else 0.0
        forward_accel = None
        if self._longitudinal_travel is not None and usable and specific_force is not None:
            force_x = float(specific_force[0])
            if math.isfinite(force_x):
                w, x, y, z = self.q
                forward_accel = force_x - 9.81 * (2 * (x * z - w * y))
        step_q = None
        if self.gyro_available:
            rate = np.asarray(gyro, float) - self.bg
            step_q = q_exp(rate * dt)
            self.q = q_normalize(q_mul(self.q, step_q))
        else:
            rate = np.zeros(3)
        self._yaw_confidence = (self._wheel_quality(dt, rate[2], wheel_yaw_rate, usable)
                                if self.adaptive else float(usable))
        longitudinal_confidence = 1.0
        inertial_ds = 0.0
        if self._longitudinal_travel is not None:
            if not usable:
                self._longitudinal_travel.reset()
            elif forward_accel is None:
                # A missing accelerometer sample must neither supply inertial
                # travel nor release the last observed wheel rejection.
                self._longitudinal_travel.age += dt
                self._longitudinal_travel.agreement_time = 0.0
                longitudinal_confidence = 1.0 - self._longitudinal_travel.loss
            else:
                longitudinal_confidence, inertial_ds = self._longitudinal_travel.predict(
                    dt, wheel_ds / dt, forward_accel, rate[2], self.wheel_tuning
                )
        self.wheel_confidence = longitudinal_confidence * self._yaw_confidence
        if self._impact_wheel_suppress_remaining_s > 0.0:
            total_s = max(self._impact_wheel_suppress_total_s, 1e-9)
            frac_rem = min(1.0, self._impact_wheel_suppress_remaining_s / total_s)
            impact_scale = 1.0 - frac_rem * (1.0 - self._impact_wheel_floor)
            self.wheel_confidence *= impact_scale
            self._impact_wheel_suppress_remaining_s = max(0.0, self._impact_wheel_suppress_remaining_s - dt)
            if self._impact_wheel_suppress_remaining_s <= 0.0:
                self._impact_wheel_suppress_total_s = 0.0
                self._impact_wheel_floor = 1.0
        self._gravity_elapsed = min(0.1, self._gravity_elapsed + dt)
        ds = self.wheel_confidence * wheel_ds + self._yaw_confidence * inertial_ds
        rotation = rot_from_q(self.q) if ds != 0.0 else None
        if rotation is not None:
            self.p = self.p + ds * rotation[:, 0]
        F = self._jacobian(dt, rate, ds, ds != 0.0, self.q, step_q=step_q, rotation=rotation)
        Q = self._process_noise(dt, wheel_ds, usable, self.wheel_confidence)
        if not self.gyro_available:
            F[3:6, 6:9] = 0.0
            Q[3:6, 3:6] *= _MISSING_GYRO_Q_SCALE
        self.P = F @ self.P @ F.T + Q
        self._symmetrize()

    def _wheel_quality(self, dt, gyro_yaw_rate, wheel_yaw_rate, usable):
        if not usable:
            return 0.0
        target = 1.0
        if wheel_yaw_rate is not None:
            if not np.isfinite(wheel_yaw_rate):
                return self._yaw_confidence
            disagreement = abs(float(wheel_yaw_rate) - gyro_yaw_rate)
            agree, reject = self.wheel_tuning.yaw_agree, self.wheel_tuning.yaw_reject
            target = min(1.0, max(0.0, (reject - disagreement) / (reject - agree)))
        # Reduce trust immediately. Recover gradually to avoid a pose jump
        # when contact or sensor consistency returns.
        if target <= self._yaw_confidence:
            return target
        return self._yaw_confidence + dt / (self.wheel_tuning.yaw_recovery_s + dt) * (target - self._yaw_confidence)

    def _jacobian(self, dt, rate, ds, contact, q_post, *, step_q=None, rotation=None):
        """Analytic discrete 9x9 error transition F for e = [dp, dth, dbg].

        ``q_post`` is the *propagated* nominal attitude (the wheel distance is
        projected along the post-rotation body x).  Blocks (truth-minus-nominal
        error convention).  ``Ftt`` is the exact discrete transport of the
        local orientation error by the nominal step rotation R(exp(rate dt)).
        The wheel projection depends on both attitude and bias through that
        step's post-propagation orientation error.
        """
        F = _I9.copy()
        turn = np.asarray(rate, float) * dt
        Ftt = rot_from_q(q_exp(turn) if step_q is None else step_q).T
        Ftb = -dt * _so3_right_jacobian(turn)
        F[3:6, 3:6] = Ftt
        F[3:6, 6:9] = Ftb
        if contact:
            Rp = -ds * (rot_from_q(q_post) if rotation is None else rotation) @ _SKEW_X
            F[0:3, 3:6] = Rp @ Ftt
            F[0:3, 6:9] = Rp @ Ftb
        return F

    def _process_noise(self, dt, ds, contact, wheel_confidence=1.0):
        """Analytic Q.  Units: position m^2, orientation rad^2, bias (rad/s)^2."""
        Q = np.zeros((9, 9))
        if contact:
            variance = self.sigma_wheel ** 2 * abs(ds) + self.sigma_wheel0 ** 2 * dt
            if wheel_confidence < 1.0:
                # Blend the wheel variance toward the no-contact variance.
                unknown = max(variance, self.sigma_lift ** 2 * dt)
                variance += (1.0 - wheel_confidence) * (unknown - variance)
        else:
            variance = self.sigma_lift ** 2 * dt
        gyro_var = self.sigma_gyro ** 2 * dt
        bias_var = self.sigma_bg_rw ** 2 * dt
        Q.flat[::10] = (variance, variance, variance, gyro_var, gyro_var, gyro_var, bias_var, bias_var, bias_var)
        return Q

    # -- generic gated Joseph update --------------------------------------
    def _joseph(self, nu, H, R, *, gravity=False, gain_cov=None):
        """Gated Joseph update. ``gain_cov`` replaces P only in the gain K = P H^T S^-1.

        Any K keeps the Joseph covariance valid; a restricted gain just refuses
        corrections the measurement cannot support. S and the gate use the full P."""
        S = H @ self.P @ H.T + R
        cross = (self.P if gain_cov is None else gain_cov) @ H.T
        try:
            chol = np.linalg.cholesky(S)
            whitened = np.linalg.solve(chol, nu)
            nis = float(whitened @ whitened)
            if gravity and np.isfinite(nis):
                self.last_gravity_nis = nis
            if not np.isfinite(nis) or nis > self.gate:
                return False
            K = np.linalg.solve(chol.T, np.linalg.solve(chol, cross.T)).T
        except np.linalg.LinAlgError:  # pragma: no cover
            return False
        # nominal-state injection with e = truth - nominal convention:
        # x_hat+ = x_hat retracted by K nu, matching A = I - K H in P.
        d = K @ nu
        self.p = self.p + d[0:3]
        self.q = q_normalize(q_mul(self.q, q_exp(d[3:6])))
        self.bg = self.bg + d[6:9]
        A = _I9 - K @ H
        posterior = A @ self.P @ A.T + K @ R @ K.T
        reset = _I9.copy()
        reset[3:6, 3:6] = _so3_right_jacobian(d[3:6])
        self.P = reset @ posterior @ reset.T
        self._symmetrize()
        return True

    # -- measurements ------------------------------------------------------
    def observe_gravity(self, body_down):
        """Optional 2D tangent-space gravity (tilt) observation, gated.

        ``body_down`` is the measured direction of world-down expressed in the
        body frame, in g for adaptive mode. Pass None for a missing reading.
        The measurement is projected onto the
        2D tangent plane orthogonal to the *predicted* body down direction and
        compared with the same projection of the nominal prediction.  Returns
        True if the update was applied (False = innovation-gated out).
        """
        elapsed, self._gravity_elapsed = self._gravity_elapsed, 0.0
        self.last_gravity_nis = None
        self.last_gravity_gated = True
        self.gravity_r_scale = 1.0
        if body_down is None:
            return False
        h0 = rot_from_q(self.q).T @ np.array(_WORLD_DOWN)
        measured = np.asarray(body_down, float)
        magnitude = float(np.linalg.norm(measured))
        # A tangent-plane residual alone also vanishes at the antipode.
        if not np.isfinite(magnitude) or magnitude == 0.0 or measured @ h0 <= 0.0:
            return False
        norm_error = abs(magnitude - 1.0)
        if self.adaptive:
            if norm_error >= _GRAVITY_REJECT_G:
                return False
            excess = max(0.0, norm_error - _GRAVITY_FULL_G)
            context_scale = min(_GRAVITY_CONTEXT_R_MAX, 1.0 + (excess / 0.035) ** 2)
            self.gravity_r_scale = max(context_scale, self._gravity_nis_scale)
        u1, u2 = _tangent_basis(h0)
        Pi = np.vstack([u1, u2])
        nu = Pi @ (measured / magnitude - h0)
        H = np.zeros((2, 9))
        H[0:2, 3:6] = Pi @ skew(h0)
        R = (self.sigma_grav ** 2 * self.gravity_r_scale) * np.eye(2)
        # Gravity says nothing about rotation about the vertical (yaw). With a
        # small body tilt tau the body-frame error of a large yaw uncertainty
        # sigma_yaw^2 shows up in the tilt axes as P_tilt,yaw ~ sigma_yaw^2 * tau
        # (the SO(3) reset adds the same term after every tilt correction), so
        # an unmodelled linear acceleration in the tilt innovation would be
        # explained as a yaw error with gain P_tilt,yaw / S (~0.7 per step at
        # sigma_yaw 0.24 rad, tau 0.02 rad). Gain from a covariance with the
        # vertical component of the orientation error and of the gyro bias
        # (a bias about the vertical is the same unobservable yaw drift)
        # decoupled: corrections then stay in the tilt plane (horizontal world
        # axes) and cannot move yaw or the yaw-rate bias. Position is decoupled
        # too: the planar position error correlates with orientation only through
        # heading (unobservable here), so tilt innovations must not shift it.
        tilt = _I3 - np.outer(h0, h0)
        T = _I9.copy()
        T[0:3, 0:3] = 0.0
        T[3:6, 3:6] = tilt
        T[6:9, 6:9] = tilt
        applied = self._joseph(nu, H, R, gravity=True, gain_cov=T @ self.P @ T.T)
        self.last_gravity_gated = not applied
        if applied and self.adaptive and norm_error <= _GRAVITY_FULL_G:
            # Use two-dimensional NIS from accepted, independently quiet
            # samples to adjust future updates. An outlier cannot loosen its
            # own innovation gate or train away a rejection.
            target = min(_GRAVITY_NIS_R_MAX, max(1.0, self.last_gravity_nis / 2.0))
            self._gravity_nis_scale += elapsed / (0.4 + elapsed) * (target - self._gravity_nis_scale)
        return applied

    def update_gyro_bias(self, gyro_meas):
        """At-rest gyro-bias update: raw gyro observes b_g directly (rad/s).

        Use a bias observation from a validated rest window. An average from
        disjoint samples avoids treating a gyro prediction input as a second
        independent measurement.
        """
        z = np.asarray(gyro_meas, float)
        H = np.zeros((3, 9))
        H[0:3, 6:9] = _I3
        R = (self.sigma_rest_gyro ** 2) * _I3
        return self._joseph(z - self.bg, H, R)

    def update_position(self, p_meas, cov):
        """Optional short independent position correction (gated, H = [I 0 0])."""
        H = np.zeros((3, 9))
        H[0:3, 0:3] = _I3
        z = np.asarray(p_meas, float)
        return self._joseph(z - self.p, H, np.asarray(cov, float))

    def observe_impact_event(
        self,
        event,
        *,
        min_confidence=0.60,
        max_pos_std_m=0.12,
        max_yaw_std_rad=0.22,
        wheel_suppress_s=0.25,
    ):
        """Apply a bounded, fail-closed ESKF response to a 6D impact event.

        Accepts either an explicit impact-event dict/dataclass (``detected``,
        ``slam_action`` in ``{"add_obstacle_evidence", "inflate_pose_uncertainty", "ignore"}``,
        ``confidence``, ``linear_impulse_ns``, ``angular_impulse_nms``,
        ``contact_xyz_body_m``, optional ``event_time_s``) or a direct prediction
        from :mod:`openmbot.impact_estimators` / :mod:`openmbot.impact_h0_variants` /
        :mod:`openmbot.impact_6d` (``is_contact``, ``slam_action`` in
        ``{"update_static_map_and_uncertainty", "inflate_pose_uncertainty_only", "none"}``,
        ``hypothesis_probabilities``, ``impulse_6d``, ``contact_point_m``).

        Never mutates ``p``, ``q``, ``P``, or ``wheel_confidence`` when an event
        is ignored, below ``min_confidence``, or malformed / non-finite.
        """
        min_confidence = float(min_confidence)
        max_pos_std_m = float(max_pos_std_m)
        max_yaw_std_rad = float(max_yaw_std_rad)
        wheel_suppress_s = float(wheel_suppress_s)
        if (
            not math.isfinite(min_confidence) or not (0.0 <= min_confidence <= 1.0)
            or not math.isfinite(max_pos_std_m) or max_pos_std_m < 0.0
            or not math.isfinite(max_yaw_std_rad) or max_yaw_std_rad < 0.0
            or not math.isfinite(wheel_suppress_s) or wheel_suppress_s < 0.0
        ):
            raise ValueError("impact observation tuning parameters must be finite and non-negative")

        parsed, reason = _parse_impact_event(event, min_confidence=min_confidence)
        if parsed is None:
            return {"applied": False, "action": "ignore", "reason": reason}

        action = parsed["action"]
        conf = parsed["confidence"]
        j_norm = parsed["linear_impulse_norm"]
        l_norm = parsed["angular_impulse_norm"]

        # Smooth, bounded impulse-magnitude scaling in [0.25, 1.0]
        lin_scale = 0.25 + 0.75 * min(1.0, j_norm / 0.25)
        ang_scale = 0.25 + 0.75 * min(1.0, (l_norm / 0.02) + 0.5 * (j_norm / 0.25))

        if action == "add_obstacle_evidence":
            # Self-induced static collision: modest bounded process-noise kick + transient wheel suppression
            pos_std = min(max_pos_std_m, 0.25 * max_pos_std_m * conf * lin_scale)
            yaw_std = min(max_yaw_std_rad, 0.25 * max_yaw_std_rad * conf * ang_scale)
            target_wheel_floor = max(0.0, 1.0 - 0.85 * conf)
        else:
            # External strike / sustained external push: stronger planar + yaw covariance inflation
            pos_std = min(max_pos_std_m, max_pos_std_m * conf * lin_scale)
            yaw_std = min(max_yaw_std_rad, max_yaw_std_rad * conf * ang_scale)
            target_wheel_floor = max(0.0, 1.0 - 1.0 * conf)

        pos_var = min(max_pos_std_m ** 2, pos_std ** 2)
        yaw_var = min(max_yaw_std_rad ** 2, yaw_std ** 2)

        # Diagonal PSD injection strictly preserves symmetry and positive definiteness.
        self.P[0, 0] += pos_var
        self.P[1, 1] += pos_var
        self.P[5, 5] += yaw_var
        self._symmetrize()

        self.wheel_confidence = min(self.wheel_confidence, target_wheel_floor)
        if wheel_suppress_s > 0.0:
            if self._impact_wheel_suppress_remaining_s <= 0.0:
                self._impact_wheel_floor = target_wheel_floor
                self._impact_wheel_suppress_total_s = wheel_suppress_s
                self._impact_wheel_suppress_remaining_s = wheel_suppress_s
            else:
                self._impact_wheel_floor = min(self._impact_wheel_floor, target_wheel_floor)
                self._impact_wheel_suppress_remaining_s = max(
                    self._impact_wheel_suppress_remaining_s, wheel_suppress_s
                )
                self._impact_wheel_suppress_total_s = max(
                    self._impact_wheel_suppress_total_s, self._impact_wheel_suppress_remaining_s
                )

        return {
            "applied": True,
            "action": action,
            "confidence": conf,
            "pos_var_added": float(pos_var),
            "yaw_var_added": float(yaw_var),
            "wheel_confidence": float(self.wheel_confidence),
            "wheel_suppress_s": wheel_suppress_s,
        }

    # -- rest detection helper ---------------------------------------------
    def note_motion(self, gyro, wheel_rate):
        """Record |gyro| and |wheel rate| samples; True when all recent samples
        are quiet (a cheap at-rest trigger for :meth:`update_gyro_bias`)."""
        self._gyro_win.append(float(np.linalg.norm(gyro)))
        self._wheel_win.append(abs(float(wheel_rate)))
        if len(self._gyro_win) < self._gyro_win.maxlen:
            return False
        return (max(self._gyro_win) < self.rest_rate
                and max(self._wheel_win) < self.rest_wheel)


def _tangent_basis(unit_v):
    """Two orthonormal vectors spanning the plane orthogonal to ``unit_v``."""
    a = np.array([1.0, 0.0, 0.0]) if abs(unit_v[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u1 = a - unit_v * float(a @ unit_v)
    u1 /= np.linalg.norm(u1)
    u2 = np.cross(unit_v, u1)
    return u1, u2 / np.linalg.norm(u2)


_MISSING = object()
_IMPACT_ACTION_ALIASES = {
    "add_obstacle_evidence": "add_obstacle_evidence",
    "update_static_map_and_uncertainty": "add_obstacle_evidence",
    "inflate_pose_uncertainty": "inflate_pose_uncertainty",
    "inflate_pose_uncertainty_only": "inflate_pose_uncertainty",
    "ignore": "ignore",
    "none": "ignore",
}


def _event_field(event, key):
    if isinstance(event, Mapping):
        return event.get(key, _MISSING)
    return getattr(event, key, _MISSING)


def _finite_norm(val):
    """Return L2 norm of a scalar or 1D sequence, or None if invalid/non-finite."""
    try:
        arr = np.asarray(val, dtype=float)
    except (TypeError, ValueError):
        return None
    if arr.size == 0 or not bool(np.all(np.isfinite(arr))):
        return None
    return float(np.linalg.norm(arr))


def _parse_impact_event(event, *, min_confidence):
    """Normalize and validate an impact event dict/dataclass; fail closed on any issue."""
    if event is None:
        return None, "missing_event"

    detected = _event_field(event, "detected")
    if detected is _MISSING:
        detected = _event_field(event, "is_contact")
    if detected is _MISSING or not bool(detected):
        return None, "not_detected"

    raw_action = _event_field(event, "slam_action")
    if raw_action is _MISSING or raw_action is None:
        return None, "ignore_action"
    if not isinstance(raw_action, str):
        return None, "invalid_action"
    action = _IMPACT_ACTION_ALIASES.get(raw_action)
    if action is None:
        return None, "unknown_action"
    if action == "ignore":
        return None, "ignore_action"

    raw_conf = _event_field(event, "confidence")
    if raw_conf is _MISSING:
        hyp_probs = _event_field(event, "hypothesis_probabilities")
        top_hyp = _event_field(event, "top_hypothesis")
        if isinstance(hyp_probs, Mapping):
            if action == "add_obstacle_evidence" and "stationary_obstacle" in hyp_probs:
                raw_conf = hyp_probs["stationary_obstacle"]
            elif action == "inflate_pose_uncertainty" and (
                "moving_external_object" in hyp_probs or "sustained_external_push" in hyp_probs
            ):
                p_mov = hyp_probs.get("moving_external_object", 0.0)
                p_sus = hyp_probs.get("sustained_external_push", 0.0)
                try:
                    raw_conf = float(p_mov) + float(p_sus)
                except (TypeError, ValueError):
                    return None, "invalid_confidence"
            elif top_hyp is not _MISSING and top_hyp in hyp_probs:
                raw_conf = hyp_probs[top_hyp]
        if raw_conf is _MISSING:
            raw_conf = _event_field(event, "contact_probability")
    if raw_conf is _MISSING or raw_conf is None:
        return None, "missing_confidence"
    try:
        conf = float(raw_conf)
    except (TypeError, ValueError):
        return None, "invalid_confidence"
    if not math.isfinite(conf) or conf < 0.0 or conf > 1.0 + 1e-6:
        return None, "non_finite_confidence"
    conf = min(1.0, conf)
    if conf < min_confidence:
        return None, "low_confidence"

    lin_raw = _event_field(event, "linear_impulse_ns")
    ang_raw = _event_field(event, "angular_impulse_nms")
    imp6 = _event_field(event, "impulse_6d")
    if lin_raw is _MISSING and imp6 is not _MISSING and imp6 is not None:
        try:
            imp6_arr = np.asarray(imp6, dtype=float)
            if imp6_arr.ndim != 1 or imp6_arr.size < 6 or not bool(np.all(np.isfinite(imp6_arr))):
                return None, "non_finite_impulse"
            lin_raw = imp6_arr[:3]
            if ang_raw is _MISSING:
                ang_raw = imp6_arr[3:6]
        except (TypeError, ValueError):
            return None, "invalid_impulse"

    if lin_raw is _MISSING or lin_raw is None:
        j_norm = 0.0
    else:
        j_norm = _finite_norm(lin_raw)
        if j_norm is None:
            return None, "non_finite_impulse"

    if ang_raw is _MISSING or ang_raw is None:
        l_norm = 0.0
    else:
        l_norm = _finite_norm(ang_raw)
        if l_norm is None:
            return None, "non_finite_impulse"

    pt_raw = _event_field(event, "contact_xyz_body_m")
    if pt_raw is _MISSING:
        pt_raw = _event_field(event, "contact_point_m")
    if pt_raw is _MISSING:
        pt_raw = _event_field(event, "contact_point_map_m")
    if pt_raw is not _MISSING and pt_raw is not None:
        try:
            pt_arr = np.asarray(pt_raw, dtype=float)
        except (TypeError, ValueError):
            return None, "invalid_contact_point"
        if pt_arr.ndim != 1 or pt_arr.size < 2 or not bool(np.all(np.isfinite(pt_arr))):
            return None, "non_finite_contact_point"

    t_raw = _event_field(event, "event_time_s")
    if t_raw is _MISSING:
        t_raw = _event_field(event, "detection_time_s")
    if t_raw is _MISSING:
        t_raw = _event_field(event, "onset_s")
    if t_raw is not _MISSING and t_raw is not None:
        try:
            t_val = float(t_raw)
        except (TypeError, ValueError):
            return None, "invalid_event_time"
        if not math.isfinite(t_val):
            return None, "non_finite_event_time"

    return {
        "action": action,
        "confidence": conf,
        "linear_impulse_norm": j_norm,
        "angular_impulse_norm": l_norm,
    }, None
