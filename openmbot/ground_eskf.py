"""Offline ground-constrained 3D ESKF reference (C5 vertical slice).

Nominal state: position ``p`` (world FLU metres, z up), body-to-world unit
quaternion ``q = (w, x, y, z)``, gyro bias ``b_g`` (rad/s).
Error state (9): ``e = [d_p (3), d_theta (3), d_b_g (3)]`` with a
right-multiplicative orientation error ``q_true ~= q_hat (*) [1, d_theta/2]``
(Sola-style local/body error), so the retraction is ``q_hat <- q_hat (*) exp(d_theta/2)``.

Propagation uses gyro-corrected rates and a *trusted wheel distance* projected
along the predicted body +x axis (never IMU double integration).  If the wheel
is lifted / slipping, position is held and the position covariance is inflated.
Process noise is analytic (no samples): gyro white noise, gyro-bias random
walk, wheel odometry noise proportional to distance.

Measurements use Joseph covariance updates and reset the attitude error
coordinates after quaternion injection:
  * optional 2D tangent-space gravity (tilt) observation with a Mahalanobis
    innovation gate,
  * at-rest gyro-bias update (raw gyro reading observes ``b_g`` directly),
  * optional gated position correction from an independent position source.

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

try:  # numpy is optional for import; required only when the filter is used
    import numpy as np
except ImportError:  # pragma: no cover - exercised only without numpy
    np = None

__all__ = ["GroundESKF", "retract_state", "error_from_pair", "skew",
           "q_mul", "q_normalize", "q_exp", "rot_from_q"]

_WORLD_DOWN = (0.0, 0.0, -1.0)  # FLU: z up, gravity points along -z
_X_BODY = (1.0, 0.0, 0.0)       # trusted wheel distance acts along body +x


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
        return np.eye(3) - 0.5 * K + (K @ K) / 6.0
    return (np.eye(3) - (1.0 - np.cos(th)) / th ** 2 * K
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


class GroundESKF:
    """Compact offline 9-error-state ground-constrained ESKF (reference only).

    Units: p [m], q unit quaternion wxyz (body->world), b_g [rad/s].
    Noise parameters: ``sigma_gyro`` [rad/sqrt(s)], ``sigma_bg_rw``
    [(rad/s)/sqrt(s)] (bias random walk), ``sigma_wheel`` [m/sqrt(m)] plus
    ``sigma_wheel0`` [m/sqrt(s)] odometry floor, ``sigma_lift`` [m/sqrt(s)]
    while lifted/slipping, ``sigma_rest_gyro`` [rad/s] for the independent
    averaged rest observation, ``sigma_grav`` [-] tangent gravity
    direction noise, ``gate`` (squared Mahalanobis threshold).
    """

    def __init__(self, p0=(0.0, 0.0, 0.0), q0=(1.0, 0.0, 0.0, 0.0),
                 bg0=(0.0, 0.0, 0.0), P0=None, *, sigma_gyro=0.01,
                 sigma_bg_rw=0.002, sigma_wheel=0.01, sigma_wheel0=0.002,
                 sigma_lift=0.5, sigma_rest_gyro=0.005, sigma_grav=0.02, gate=9.0,
                 rest_window=20, rest_rate=0.02, rest_wheel=0.01):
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
        self.last_gravity_gated = None  # diagnostics only

    # -- state helpers ---------------------------------------------------
    def _symmetrize(self):
        self.P = 0.5 * (self.P + self.P.T)

    # -- prediction ------------------------------------------------------
    def predict(self, dt, gyro, wheel_distance, contact=True):
        """Propagate nominal state and covariance by ``dt`` seconds.

        ``gyro`` is the raw body rate [rad/s]; ``wheel_distance`` the trusted
        signed distance along body +x [m].  With ``contact=False`` (or a
        non-finite distance) the position is held and its covariance inflated
        by ``sigma_lift``.
        """
        dt = float(dt)
        if not np.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        gyro = np.asarray(gyro, float)
        rate = gyro - self.bg                      # nominal body rate
        self.q = q_normalize(q_mul(self.q, q_exp(rate * dt)))
        usable = bool(contact) and np.isfinite(wheel_distance)
        ds = float(wheel_distance) if usable else 0.0
        if usable:
            self.p = self.p + ds * rot_from_q(self.q)[:, 0]
        F = self._jacobian(dt, rate, ds, usable, self.q)
        Q = self._process_noise(dt, ds, usable)
        self.P = F @ self.P @ F.T + Q
        self._symmetrize()

    def _jacobian(self, dt, rate, ds, contact, q_post):
        """Analytic discrete 9x9 error transition F for e = [dp, dth, dbg].

        ``q_post`` is the *propagated* nominal attitude (the wheel distance is
        projected along the post-rotation body x).  Blocks (truth-minus-nominal
        error convention).  ``Ftt`` is the exact discrete transport of the
        local orientation error by the nominal step rotation R(exp(rate dt)).
        The wheel projection depends on both attitude and bias through that
        step's post-propagation orientation error.
        """
        F = np.eye(9)
        turn = np.asarray(rate, float) * dt
        Ftt = rot_from_q(q_exp(turn)).T
        Ftb = -dt * _so3_right_jacobian(turn)
        F[3:6, 3:6] = Ftt
        F[3:6, 6:9] = Ftb
        if contact:
            Rp = -ds * rot_from_q(q_post) @ skew(np.array(_X_BODY))
            F[0:3, 3:6] = Rp @ Ftt
            F[0:3, 6:9] = Rp @ Ftb
        return F

    def _process_noise(self, dt, ds, contact):
        """Analytic Q.  Units: position m^2, orientation rad^2, bias (rad/s)^2."""
        Q = np.zeros((9, 9))
        if contact:
            variance = self.sigma_wheel ** 2 * abs(ds) + self.sigma_wheel0 ** 2 * dt
        else:
            variance = self.sigma_lift ** 2 * dt
        Q[0:3, 0:3] = variance * np.eye(3)
        Q[3:6, 3:6] = (self.sigma_gyro ** 2) * dt * np.eye(3)
        Q[6:9, 6:9] = (self.sigma_bg_rw ** 2) * dt * np.eye(3)
        return Q

    # -- generic gated Joseph update --------------------------------------
    def _joseph(self, nu, H, R):
        S = H @ self.P @ H.T + R
        cross = self.P @ H.T
        try:
            chol = np.linalg.cholesky(S)
            whitened = np.linalg.solve(chol, nu)
            nis = float(whitened @ whitened)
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
        A = np.eye(9) - K @ H
        posterior = A @ self.P @ A.T + K @ R @ K.T
        reset = np.eye(9)
        reset[3:6, 3:6] = _so3_right_jacobian(d[3:6])
        self.P = reset @ posterior @ reset.T
        self._symmetrize()
        return True

    # -- measurements ------------------------------------------------------
    def observe_gravity(self, body_down):
        """Optional 2D tangent-space gravity (tilt) observation, gated.

        ``body_down`` is the measured direction of world-down expressed in the
        body frame (approximately unit).  The measurement is projected onto the
        2D tangent plane orthogonal to the *predicted* body down direction and
        compared with the same projection of the nominal prediction.  Returns
        True if the update was applied (False = innovation-gated out).
        """
        h0 = rot_from_q(self.q).T @ np.array(_WORLD_DOWN)
        measured = np.asarray(body_down, float)
        magnitude = float(np.linalg.norm(measured))
        # A tangent-plane residual alone also vanishes at the antipode.
        if not np.isfinite(magnitude) or magnitude == 0.0 or measured @ h0 <= 0.0:
            self.last_gravity_gated = True
            return False
        u1, u2 = _tangent_basis(h0)
        Pi = np.vstack([u1, u2])
        nu = Pi @ (measured / magnitude - h0)
        H = np.zeros((2, 9))
        H[0:2, 3:6] = Pi @ skew(h0)
        R = (self.sigma_grav ** 2) * np.eye(2)
        applied = self._joseph(nu, H, R)
        self.last_gravity_gated = not applied
        return applied

    def update_gyro_bias(self, gyro_meas):
        """At-rest gyro-bias update: raw gyro observes b_g directly (rad/s).

        Use a bias observation from a validated rest window. An average from
        disjoint samples avoids treating a gyro prediction input as a second
        independent measurement.
        """
        z = np.asarray(gyro_meas, float)
        H = np.zeros((3, 9))
        H[0:3, 6:9] = np.eye(3)
        R = (self.sigma_rest_gyro ** 2) * np.eye(3)
        return self._joseph(z - self.bg, H, R)

    def update_position(self, p_meas, cov):
        """Optional short independent position correction (gated, H = [I 0 0])."""
        H = np.zeros((3, 9))
        H[0:3, 0:3] = np.eye(3)
        z = np.asarray(p_meas, float)
        return self._joseph(z - self.p, H, np.asarray(cov, float))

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
