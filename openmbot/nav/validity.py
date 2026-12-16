"""Localization validity: dead-reckoning covariance, sonar-vs-map consistency and a stall/contact detector.

Every threshold below is derived from a sensor noise figure or from the robot/planner geometry (derivations in the docstrings and
in sim/gazebo/README.md). None was fitted to trial outcomes.
"""

import math
from dataclasses import dataclass

import numpy as np

from ..slam_lines import sigma_range
from ..sparse_map import BEAM_HALF_RAD, MAX_RANGE_M

ROBOT_RADIUS_M = 0.127            # circumscribed radius (mbot2_spec footprint)


def wrap(a):
    return math.remainder(a, math.tau)


# -- 1. covariance since the last accepted correction ----------------------------------------------------------------
@dataclass
class OdometryNoise:
    """The fused-odometry error model, taken from the estimator (GroundESKF parameters and its current gyro-bias variance)."""

    sigma_gyro: float = 0.01          # rad / sqrt(s)    heading random walk
    sigma_bias_rw: float = 0.002      # (rad/s) / sqrt(s) gyro-bias random walk
    sigma_wheel: float = 0.01         # m / sqrt(m)      travel noise
    sigma_wheel0: float = 0.002       # m / sqrt(s)      odometry floor
    bias_var: float = 1e-4            # (rad/s)^2        current gyro-bias variance (estimator P[8, 8])
    tilt_sigma: float = 0.0072        # rad              roll/pitch error of the fused attitude while driving (measured against Gazebo truth: 0.0072 rad rms, 0.4 deg)


@dataclass
class ValidityConfig:
    """Planning geometry the bounds are derived from."""

    inflate_m: float = 0.17           # occupied-cell inflation
    lookahead_m: float = 0.30         # pure-pursuit lookahead
    sigma_k: float = 2.0              # 2-sigma bound
    # sonar-vs-map consistency
    consistency_k: float = 3.0        # innovation gate in sigma
    consistency_run: int = 5          # consecutive unexplained innovations
    # stall / contact
    command_min: float = 0.10         # commanded forward speed below which no stall is declared
    stall_window_s: float = 1.0
    stall_progress: float = 0.25
    tau_s: float = 0.5                # inertial-speed anchoring time constant
    mismatch_run_s: float = 0.25

    @property
    def margin_m(self):
        """Planning margin: the inflation clearance beyond the circumscribed radius."""
        return self.inflate_m - ROBOT_RADIUS_M

    @property
    def pos_limit_m(self):
        """Position sigma at which sigma_k * sigma equals the margin."""
        return self.margin_m / self.sigma_k

    @property
    def yaw_limit_rad(self):
        """Heading sigma at which the lateral error at the lookahead point, sigma_k * sigma * lookahead, equals the margin."""
        return self.margin_m / (self.sigma_k * self.lookahead_m)


class UncertaintyTracker:
    """Error covariance of the corrected pose, propagated from the last accepted correction by the odometry error model.

    State e = [ex, ey, e_yaw, e_bias]. A step of travel ds at heading psi moves the position error by -ds sin(psi) e_yaw and
    ds cos(psi) e_yaw (a heading error becomes a lateral one), the heading error integrates the gyro-bias error, and the
    estimator's noise terms enter Q. An accepted correction resets (ex, ey, e_yaw) to `reset(pos_std, yaw_std)`.

    The stack resets to zero, not to the SLAM spread: obstacle clearance depends on the pose relative to the map that was built with
    the same corrected odometry, i.e. on the growth since the correction, whereas SLAM's reported spread is the absolute pose
    uncertainty in the building frame (it was 0.024 m after the first sweep, i.e. 2 sigma = 0.048 m, already above the 0.043 m margin,
    although the accepted innovations were 1-2 mm). The SLAM spread is still logged and still gated (`GateConfig.max_pos_std_m`).
    """

    def __init__(self, noise=None, config=None):
        self.cfg = config or ValidityConfig()
        self.noise = noise or OdometryNoise()
        self.P = np.zeros((4, 4))
        self.P[3, 3] = self.noise.bias_var
        self._last = None

    def set_noise(self, noise):
        """Track the estimator's current model; its gyro-bias variance can only lower the tracker's."""
        self.noise = noise
        self.P[3, 3] = min(self.P[3, 3], noise.bias_var)

    def reset(self, pos_std=0.0, yaw_std=0.0):
        self.P = np.zeros((4, 4))
        self.P[0, 0] = self.P[1, 1] = pos_std ** 2
        self.P[2, 2] = yaw_std ** 2
        self.P[3, 3] = self.noise.bias_var

    def propagate(self, t, ds, yaw):
        """One odometry step: `ds` travelled at heading `yaw` since the previous call."""
        if self._last is None:
            self._last = t
            return
        dt, self._last = max(t - self._last, 0.0), t
        n = self.noise
        F = np.eye(4)
        F[0, 2], F[1, 2], F[2, 3] = -ds * math.sin(yaw), ds * math.cos(yaw), -dt
        Q = np.zeros((4, 4))
        Q[0, 0] = Q[1, 1] = n.sigma_wheel ** 2 * abs(ds) + n.sigma_wheel0 ** 2 * dt
        Q[2, 2] = n.sigma_gyro ** 2 * dt
        Q[3, 3] = n.sigma_bias_rw ** 2 * dt
        self.P = F @ self.P @ F.T + Q

    @property
    def pos_sigma(self):
        return math.sqrt(max(float(np.linalg.eigvalsh(self.P[:2, :2])[-1]), 0.0))

    @property
    def yaw_sigma(self):
        return math.sqrt(max(float(self.P[2, 2]), 0.0))

    def would_exceed(self, horizon_s, speed, yaw=0.0):
        """True if driving straight at `speed` along heading `yaw` for `horizon_s` more would break the bound
        (used to relocalize before the bound; the heading matters because the covariance is anisotropic)."""
        saved = self.P.copy(), self._last
        steps = max(1, int(horizon_s / 0.05))
        self._last = 0.0
        for k in range(1, steps + 1):
            self.propagate(k * horizon_s / steps, speed * horizon_s / steps, yaw)
        bad = self.check() is not None
        self.P, self._last = saved
        return bad

    def check(self):
        """None while valid, else the reason: the 2-sigma bound exceeds the planning margin."""
        cfg = self.cfg
        if self.pos_sigma > cfg.pos_limit_m:
            return f"position {cfg.sigma_k:g}-sigma {cfg.sigma_k * self.pos_sigma:.3f} m exceeds the {cfg.margin_m:.3f} m planning margin"
        if self.yaw_sigma > cfg.yaw_limit_rad:
            return (f"heading {cfg.sigma_k:g}-sigma {math.degrees(cfg.sigma_k * self.yaw_sigma):.1f} deg moves the "
                    f"{cfg.lookahead_m:g} m lookahead by more than the {cfg.margin_m:.3f} m planning margin")
        return None


# -- 2. sonar versus map ------------------------------------------------------------------------------------------------
WALL_SIGMA_M = 0.01               # SLAM wall offset accuracy from one sweep (slam_lines.py: "distance (to ~1 cm)")
INCIDENCE_MAX = math.radians(15.0)   # an echo needs the surface normal within this angle of the ray
INCIDENCE_BAND = math.radians(3.0)   # +-band around it: uncertain prediction
AMBIGUOUS = -1.0
CONE_RAYS = 15                    # rays across the +-15 deg beam (same as the simulated sonar)


class SonarMapConsistency:
    """Expected range from the SLAM wall map along the sonar beam versus the measured echo.

    The expected range is the nearest intersection of the +-15 deg beam with a mapped wall segment, from the corrected sensor
    pose (a wide-beam sonar reports the nearest surface in its cone). The sparse occupancy map is not used for this: its cells
    sit on the beam axis at the echo range, so an echo from a cone edge leaves a phantom cell that no other viewpoint reproduces.
    Only walls the beam can see are predicted: the ray must be within 15 deg of the wall normal (12-18 deg is uncertain, not judged).
    An echo LONGER than the expected one by more than `consistency_k` sigma says a mapped wall is not where the pose puts it.
    Shorter echoes are not evidence (an unmapped obstacle looks the same, the planner's normal replan case) and a missing echo is
    not either (range faults drop echoes).

    sigma^2 = sigma_range(r)^2 (sonar: 4 mm + 0.6 % of r)
            + WALL_SIGMA_M^2 (the wall offset from the SLAM fit)
            + sigma_pos^2 (pose position error, from the tracker)
            + (tan(15 deg) r sigma_yaw)^2 (heading error shifts the foot of the perpendicular along an oblique surface).
    `consistency_run` consecutive unexplained echoes (0.25 s at the 20 Hz sonar) are only a DEBOUNCE: echoes of one wall over time are
    strongly correlated (same wall, same pose error), so no probability is claimed for the run, and a persistent model error shorter than
    0.25 s of beam time is ignored while a real pose error that persists is not.
    """

    def __init__(self, config=None):
        self.cfg = config or ValidityConfig()
        self.streak = 0
        self.max_streak = 0
        self.last = None
        self._walls = np.zeros((0, 4))
        self._offsets = np.linspace(-BEAM_HALF_RAD, BEAM_HALF_RAD, CONE_RAYS)

    def set_walls(self, segments):
        """Wall segments [(x0, y0, x1, y1), ...] in the corrected (map) frame."""
        self._walls = np.array([s[:4] for s in segments], float).reshape(-1, 4)

    def expected(self, sx, sy, yaw):
        """Nearest certain wall hit of the beam, None when no wall is visible, or AMBIGUOUS when the nearest hit lies in the 12-18 deg
        incidence band (or is the only one): that echo is not evaluated."""
        w = self._walls
        if len(w) == 0:
            return None
        a = yaw + self._offsets
        dx, dy = np.cos(a)[:, None], np.sin(a)[:, None]                       # rays x segments
        ex, ey = (w[:, 2] - w[:, 0])[None, :], (w[:, 3] - w[:, 1])[None, :]
        length = np.hypot(ex, ey)
        den = dx * ey - dy * ex
        qx, qy = (w[:, 0] - sx)[None, :], (w[:, 1] - sy)[None, :]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (qx * ey - qy * ex) / den                                     # distance along the ray
            along = (qx * dy - qy * dx) / den * length                        # metres along the segment from its first end
        # Incidence: the sonar (and the Gazebo model of it, bench.echo) returns an echo only from a surface patch whose normal is within
        # 15 deg of the ray. |cross(ray, segment direction)| is the cosine of that angle. 12-18 deg is a band where a prediction is
        # uncertain (neither consistent nor inconsistent evidence): possible, not certain.
        cos_inc = np.abs(den) / np.maximum(length, 1e-12)
        ok = (np.abs(den) > 1e-9) & (t > 0.05) & (t <= MAX_RANGE_M) & (cos_inc >= math.cos(INCIDENCE_MAX + INCIDENCE_BAND))
        near_normal = cos_inc >= math.cos(INCIDENCE_MAX - INCIDENCE_BAND)
        on_segment = (along >= 0.0) & (along <= length)
        possible = ok & on_segment
        certain = possible & near_normal
        if not possible.any():
            return None
        nearest_possible = float(t[possible].min())
        if not certain.any() or nearest_possible < float(t[certain].min()) - 1e-9:
            return AMBIGUOUS
        return float(t[certain].min())

    def sigma(self, r, pos_sigma, yaw_sigma):
        return math.sqrt(float(sigma_range(r)) ** 2 + WALL_SIGMA_M ** 2 + pos_sigma ** 2
                         + (math.tan(BEAM_HALF_RAD) * r * yaw_sigma) ** 2)

    def update(self, sx, sy, yaw, rng, pos_sigma, yaw_sigma):
        """Feed one echo at the corrected sensor pose. Returns the reason once the run is complete, else None."""
        cfg = self.cfg
        exp = None if rng is None else self.expected(sx, sy, yaw)
        if rng is None or exp is None or exp == AMBIGUOUS:
            self.last = None
            self.streak = 0
            return None
        z = (rng - exp) / self.sigma(exp, pos_sigma, yaw_sigma)
        self.last = (exp, rng, z)
        self.streak = self.streak + 1 if z > cfg.consistency_k else 0
        self.max_streak = max(self.max_streak, self.streak)
        if self.streak >= cfg.consistency_run:
            return (f"{self.streak} consecutive echoes {cfg.consistency_k:g}+ sigma beyond a mapped wall "
                    f"(expected {exp:.2f} m, measured {rng:.2f} m)")
        return None


# -- 3. stall / contact -----------------------------------------------------------------------------------------------
class StallDetector:
    """Commanded forward motion that the chassis does not follow.

    (a) progress: over `stall_window_s` the fused path is below `stall_progress` of the travel the commanded speed implies
        (fused velocity near zero while commanded).
    (b) wheel vs IMU: an inertial speed v_i integrates the gravity-compensated forward acceleration and is anchored to the wheel
        speed with time constant tau. A stall with spinning wheels leaves the wheel speed up while the IMU sees the chassis stop,
        so v_wheel - v_i jumps and decays as exp(-t/tau). Under normal driving the difference is the accelerometer's tilt error
        times tau: g * tilt_sigma * tau = 9.81 * 0.0072 * 0.5 = 0.035 m/s per sigma, so the limit is 3 sigma = 0.106 m/s (the
        accelerometer's own noise, 0.017 m/s^2 white at 200 Hz, adds only 0.001 m/s). It must hold `mismatch_run_s` continuously.
        The tilt error is the fused attitude's error WHILE DRIVING: linear acceleration leaks into the gravity update, so it is
        larger than the filter's at-rest covariance (1.4e-5 rad^2 = 0.2 deg).
    The reasons are reported once per episode; `reset` is called when motion is no longer commanded.
    """

    def __init__(self, noise=None, config=None):
        self.cfg = config or ValidityConfig()
        self.noise = noise or OdometryNoise()
        self.reset()
        self._last_t = None

    @property
    def limit(self):
        return 3.0 * 9.81 * self.noise.tilt_sigma * self.cfg.tau_s

    def reset(self):
        self.window = []                     # (t, commanded v, fused path increment)
        self.v_i = None
        self.mismatch_since = None
        self.mismatch = 0.0

    def update(self, t, v_cmd, ds, wheel_speed=None, forward_accel=None):
        """`ds`: fused path increment this tick (m, signed); returns a stall reason or None."""
        cfg = self.cfg
        dt = 0.0 if self._last_t is None else max(t - self._last_t, 0.0)
        self._last_t = t
        if v_cmd < cfg.command_min:
            self.reset()
            return None
        self.window.append((t, v_cmd, ds, dt))
        while self.window and t - self.window[0][0] > cfg.stall_window_s:
            self.window.pop(0)
        if wheel_speed is not None and forward_accel is not None and dt > 0.0:
            if self.v_i is None:
                self.v_i = wheel_speed
            self.v_i += forward_accel * dt
            self.v_i += dt / (cfg.tau_s + dt) * (wheel_speed - self.v_i)
            self.mismatch = wheel_speed - self.v_i
            # While the command ramps, the wheels lead the chassis (traction, drivetrain lag) by up to the commanded change, and the
            # inertial speed needs ~2 tau (e^-2 = 14 %) to settle after it: no verdict until the command has been steady that long.
            recent = [v for tt, v, _, _ in self.window if t - tt <= 2.0 * cfg.tau_s]
            ramping = max(recent) - min(recent) > self.limit if recent else False
            if ramping:
                self.mismatch_since = None
            elif abs(self.mismatch) > self.limit:
                self.mismatch_since = t if self.mismatch_since is None else self.mismatch_since
                if t - self.mismatch_since >= cfg.mismatch_run_s:
                    return f"wheel speed {wheel_speed:.2f} m/s but the IMU says {self.v_i:.2f} m/s for {t - self.mismatch_since:.2f} s"
            else:
                self.mismatch_since = None
        if t - self.window[0][0] >= cfg.stall_window_s - 1e-6 and len(self.window) > 1:
            commanded = sum(v * d for _, v, _, d in self.window)
            moved = sum(d for _, _, d, _ in self.window)
            if commanded > 0.0 and moved < cfg.stall_progress * commanded:
                return f"commanded {commanded:.2f} m in {cfg.stall_window_s:g} s, fused travel {moved:.2f} m"
        return None
