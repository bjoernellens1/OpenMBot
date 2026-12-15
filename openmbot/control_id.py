"""System identification of the mBot2 motion chain from commanded versus measured speed (docs/CONTROL.md).

Pure numpy, no robot access: it takes a `Trace` (the shape the hardware recorder and the simulator both
produce, openmbot.control_sim.Trace) and returns an `Identification` whose `to_params()` are the firmware
control parameters (control_params.h, PARAM ids "CTL_*").

Model of one wheel, in encoder rpm per commanded rpm (the shield runs its own speed PID):

    u_d(t)  = u(t - L)                          dead time L (includes the link latency)
    y_ss    = K * u_d  if |u_d| >= d else 0     steady-state gain K, minimum commanded speed d
    dy/dt   = clip((y_ss - y) / tau, +-a_up when speeding up, +-a_down when slowing down)   lag tau, slew limits
    angle   = integral of 6 * y  [deg]          what the encoder sees (1 degree quantisation)

The wheel fit works on the encoder angle (never differentiates the quantised signal). The body fit uses the
gyro as the truth for rotation and a tape distance for the wheel radius (docs/CONTROL.md "Calibration").
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

RPM_PER_RAD_S = 9.549296585513720
NOMINAL_RADIUS_M = 0.0325          # legacy conversion of motion.c, used to turn a setpoint into the commanded rpm
NOMINAL_HALF_TRACK_M = 0.056
GRID_S = 0.005
INF = float("inf")


@dataclass
class Trace:
    """What a recording of one session holds, in the shape the hardware recorder produces: encoder angles
    (device time, wheel degrees), the estimator pose (device time; yaw is the fused gyro yaw, x and y integrate
    the wheels with the estimator's nominal geometry), the gyro rate, and the commanded setpoint. The `truth_*`
    arrays only exist in the simulator (ground truth of the plant, 10 ms)."""
    t_wheel: np.ndarray
    left_deg: np.ndarray
    right_deg: np.ndarray
    t_pose: np.ndarray
    x: np.ndarray
    y: np.ndarray
    yaw: np.ndarray
    t_gyro: np.ndarray
    gyro: np.ndarray
    t_cmd: np.ndarray
    cmd_v: np.ndarray
    cmd_w: np.ndarray
    t_rpm: np.ndarray | None = None      # controller output (simulator and debugging only)
    rpm_left: np.ndarray | None = None
    rpm_right: np.ndarray | None = None
    t_truth: np.ndarray | None = None
    truth_x: np.ndarray | None = None
    truth_y: np.ndarray | None = None
    truth_yaw: np.ndarray | None = None
    truth_v: np.ndarray | None = None
    truth_w: np.ndarray | None = None
    truth_pitch: np.ndarray | None = None


def save_trace(trace: Trace, path) -> None:
    np.savez_compressed(path, **{k: v for k, v in trace.__dict__.items() if v is not None})


def load_trace(path) -> Trace:
    with np.load(path) as data:
        return Trace(**{k: data[k] for k in data.files})


# --------------------------------------------------------------------------------------------- test plan
@dataclass(frozen=True)
class Segment:
    """One supervised test segment. `pieces` are (duration_s, v_mps, w_rps) setpoints at 50 ms resolution;
    `role` says what the fit uses it for: linear (small steps, chirp), big (rate limits), creep (minimum
    speed), turn (body), straight (tape distance), rest."""
    name: str
    role: str
    pieces: tuple
    t0: float = 0.0

    @property
    def duration(self):
        return sum(p[0] for p in self.pieces)


def _hold(duration, v=0.0, w=0.0):
    return [(duration, v, w)]


def _ramp(duration, v0, v1, w0=0.0, w1=0.0, step=0.05):
    n = max(1, int(round(duration / step)))
    return [(duration / n, v0 + (v1 - v0) * (i + 0.5) / n, w0 + (w1 - w0) * (i + 0.5) / n) for i in range(n)]


def make_plan(mode: str = "floor", speeds=(0.06, 0.12, 0.24, 0.40), turn_rates=(0.5, 1.0),
              straight_m: float = 2.0, straight_speed: float = 0.20) -> list[Segment]:
    """The supervised test sequence. mode "stand" (wheels raised: wheel-only, no turns by yaw, no tape) or
    "floor" (adds the straight line for the tape and 360 degree turns for the gyro). Every motion segment
    alternates direction so the robot stays on a small area."""
    segs: list[Segment] = []
    sign = 1.0

    def add(name, role, pieces):
        segs.append(Segment(name, role, tuple(pieces)))

    add("rest0", "rest", _hold(1.0))
    # Slow ramp: where does the wheel start to move (minimum commanded speed).
    add("creep", "creep", _ramp(8.0, 0.0, 0.08))
    add("rest1", "rest", _hold(1.0))
    for v in speeds:
        big = v >= 0.24
        dur = 1.6 if v < 0.3 else 1.2
        add(f"step_up_{v:.2f}", "big" if big else "linear", _hold(0.5) + _hold(dur, sign * v))
        # A large downward step must exercise the deceleration limit. Keep the
        # command nonzero so it does not drop the motion lease.
        down = v / 4 if big else v / 2
        add(f"step_down_{v:.2f}", "big" if big else "linear", _hold(dur, sign * down))
        add(f"rest_{v:.2f}", "rest", _hold(0.8))
        sign = -sign
    # Chirp 0.3 -> 3 Hz around 0.15 m/s (the setpoint stream is 20 Hz).
    chirp, t, phase = [], 0.0, 0.0
    while t < 7.0:
        f = 0.3 + (3.0 - 0.3) * t / 7.0
        phase += 2 * math.pi * f * 0.05
        chirp.append((0.05, 0.15 + 0.08 * math.sin(phase), 0.0))
        t += 0.05
    add("chirp", "linear", chirp)
    add("rest_chirp", "rest", _hold(1.0))
    # Differential and rotation steps (stand: both wheels counter-rotate; floor: spin in place).
    for w in (0.8,):
        add(f"w_step_{w:.1f}", "linear", _hold(0.5) + _hold(1.6, 0.0, w))
        add(f"w_down_{w:.1f}", "linear", _hold(1.6, 0.0, w / 2))
        add(f"rest_w_{w:.1f}", "rest", _hold(0.8))
    if mode == "floor":
        add("straight", "straight", _hold(0.5) + _hold(straight_m / straight_speed, straight_speed))
        add("rest_straight", "rest", _hold(1.0))
        for rate in turn_rates:
            for direction in (1.0, -1.0):
                dur = 2 * math.pi / rate
                add(f"turn_{direction * rate:+.1f}", "turn", _hold(0.5) + _hold(dur, 0.0, direction * rate))
                add(f"rest_turn_{direction * rate:+.1f}", "rest", _hold(1.0))
    out, t = [], 0.0
    for seg in segs:
        out.append(Segment(seg.name, seg.role, seg.pieces, t))
        t += seg.duration
    return out


def plan_setpoints(plan, chunk_s: float = 0.1) -> list[tuple[float, float, float]]:
    """Flat setpoint list; long holds are split so every piece can be sent with a short lease (<= 0.25 s)."""
    out = []
    for seg in plan:
        for duration, v, w in seg.pieces:
            n = max(1, int(math.ceil(duration / chunk_s - 1e-9)))
            out.extend((duration / n, v, w) for _ in range(n))
    return out


def plan_duration(plan) -> float:
    return sum(seg.duration for seg in plan)


# --------------------------------------------------------------------------------------------- signals
def commanded_rpm(t_cmd, cmd_v, cmd_w):
    """Commanded wheel rpm of the legacy conversion (what the shield receives while the controller is off)."""
    v, w = np.asarray(cmd_v, float), np.asarray(cmd_w, float)
    left = (v - w * NOMINAL_HALF_TRACK_M) / NOMINAL_RADIUS_M * RPM_PER_RAD_S
    right = (v + w * NOMINAL_HALF_TRACK_M) / NOMINAL_RADIUS_M * RPM_PER_RAD_S
    return left, right


def ls_speed(t, x, n: int = 5):
    """Least-squares slope of x(t) over the newest n samples at each sample (the same estimate as the firmware's
    ctl_wheel_slope). Returns an array aligned with t (NaN until n samples exist)."""
    t, x = np.asarray(t, float), np.asarray(x, float)
    out = np.full(len(t), np.nan)
    for i in range(n - 1, len(t)):
        tt, xx = t[i - n + 1:i + 1], x[i - n + 1:i + 1]
        tt = tt - tt.mean()
        out[i] = float(np.dot(tt, xx - xx.mean()) / np.dot(tt, tt))
    return out


def _simulate(u_d, dt, gain, tau, a_up, a_dn, d):
    """Wheel speed (rpm) for the delayed command u_d on a grid of step dt."""
    y = np.empty(len(u_d))
    cur = 0.0
    inv_tau = 1.0 / tau
    for k, u in enumerate(u_d.tolist()):
        target = gain * u if abs(u) >= d else 0.0
        rate = (target - cur) * inv_tau
        # Slew limits act on the magnitude: speeding up (away from zero) or slowing down (toward zero).
        limit = a_up if (rate * cur > 0.0 or cur == 0.0) else a_dn
        if rate > limit:
            rate = limit
        elif rate < -limit:
            rate = -limit
        cur += rate * dt
        y[k] = cur
        # note: y[k] is the state after the step
    return y


def _delayed(u, grid, dead):
    return np.interp(grid - dead, grid, u, left=0.0)


def _lm(residual, x0, lo, hi, iterations=40):
    """Small Levenberg-Marquardt with numerical Jacobian and box bounds (numpy only)."""
    x = np.clip(np.array(x0, float), lo, hi)
    r = residual(x)
    cost = float(r @ r)
    lam = 1e-2
    for _ in range(iterations):
        jac = np.empty((len(r), len(x)))
        for j in range(len(x)):
            step = max(1e-4 * abs(x[j]), 1e-5)
            xp = x.copy()
            xp[j] = min(x[j] + step, hi[j]) if x[j] + step <= hi[j] else x[j] - step
            jac[:, j] = (residual(xp) - r) / (xp[j] - x[j])
        a, g = jac.T @ jac, jac.T @ r
        improved = False
        for _ in range(8):
            try:
                dx = -np.linalg.solve(a + lam * np.diag(np.diag(a) + 1e-12), g)
            except np.linalg.LinAlgError:
                lam *= 10
                continue
            xn = np.clip(x + dx, lo, hi)
            rn = residual(xn)
            cn = float(rn @ rn)
            if cn < cost:
                converged = abs(cost - cn) < 1e-9 * max(cost, 1e-9)
                x, r, cost, lam, improved = xn, rn, cn, max(lam / 3, 1e-7), True
                if converged:
                    return x, cost
                break
            lam *= 4
        if not improved:
            break
    return x, cost


@dataclass
class _Windows:
    """Time windows (start, end) used for the cost; every window starts from rest."""
    spans: list = field(default_factory=list)

    def mask(self, t):
        m = np.zeros(len(t), bool)
        for a, b in self.spans:
            m |= (t >= a) & (t < b)
        return m


def _window_residual(t_meas, meas, model_at, spans):
    """Residuals of (meas - meas[w0]) - (model - model[w0]) inside each window, w0 = first sample of the window."""
    parts = []
    for a, b in spans:
        idx = np.nonzero((t_meas >= a) & (t_meas < b))[0]
        if len(idx) < 3:
            continue
        parts.append((meas[idx] - meas[idx[0]]) - (model_at[idx] - model_at[idx[0]]))
    return np.concatenate(parts) if parts else np.zeros(1)


@dataclass
class WheelFit:
    gain: float
    tau_s: float
    dead_s: float
    min_rpm: float
    rate_up: float        # rpm/s, inf = not limited
    rate_down: float
    rmse_deg: float

    def as_dict(self):
        return {k: (None if isinstance(v, float) and math.isinf(v) else v) for k, v in self.__dict__.items()}


def _fit_first_order(t_cmd, u_cmd, t_meas, meas, lin_spans, big_spans, creep_spans, *, angle_deg=True):
    """K, tau, L from the linear windows, then slew limits from the big windows, then the minimum command from
    the creep windows. `meas` is the encoder angle in degrees (angle_deg) or a rate in the unit of u."""
    t0, t1 = float(t_cmd[0]), float(t_meas[-1]) + 0.2
    grid = np.arange(t0, t1, GRID_S)
    u = u_cmd[np.clip(np.searchsorted(t_cmd, grid, side="right") - 1, 0, len(u_cmd) - 1)]
    meas = np.asarray(meas, float) + (0.5 if angle_deg else 0.0)   # floor() quantisation has mean -0.5 degree
    scale = 6.0 * GRID_S if angle_deg else 1.0

    def predicted(gain, tau, dead, a_up, a_dn, d):
        y = _simulate(_delayed(u, grid, dead), GRID_S, gain, tau, a_up, a_dn, d)
        model = np.cumsum(y) * scale if angle_deg else y
        return np.interp(t_meas, grid, model)

    def residual_lin(x):
        return _window_residual(t_meas, meas, predicted(x[0], x[1], x[2], INF, INF, 0.0), lin_spans)

    # Starting point: gain from the ratio of travelled angle to commanded angle in the linear windows.
    x0 = [0.9, 0.12, 0.06]
    best = None
    for gain0, tau0, dead0 in ((0.9, 0.12, 0.06), (1.0, 0.3, 0.15), (0.8, 0.05, 0.02)):
        x, cost = _lm(residual_lin, [gain0, tau0, dead0], [0.2, 0.01, 0.0], [2.0, 1.5, 0.5])
        if best is None or cost < best[1]:
            best = (x, cost)
    gain, tau, dead = best[0]

    a_up = a_dn = INF
    if big_spans:
        def cost_with(up, dn):
            r = _window_residual(t_meas, meas, predicted(gain, tau, dead, up, dn, 0.0), big_spans)
            return float(r @ r)
        base = cost_with(INF, INF)

        def best_rate(cost):
            coarse = [4000 / 1.25 ** k for k in range(14)]            # 4000 ... 60 rpm/s
            c0 = min(coarse, key=cost)
            fine = [c0 * 1.025 ** k for k in range(-9, 10)]
            return min(fine, key=cost)
        up = best_rate(lambda a: cost_with(a, INF))
        if cost_with(up, INF) < 0.8 * base:
            a_up = float(up)
        base_dn = cost_with(a_up, INF)
        dn = best_rate(lambda a: cost_with(a_up, a))
        if cost_with(a_up, dn) < 0.8 * base_dn:
            a_dn = float(dn)

    d = 0.0
    if creep_spans:
        def cost_d(dv):
            r = _window_residual(t_meas, meas, predicted(gain, tau, dead, a_up, a_dn, dv), creep_spans)
            return float(r @ r)
        grid_d = np.arange(0.0, 30.5, 0.5)
        costs = [cost_d(dv) for dv in grid_d]
        k = int(np.argmin(costs))
        d = float(grid_d[k]) if costs[k] < 0.7 * costs[0] else 0.0
    all_spans = list(lin_spans) + list(big_spans)
    r = _window_residual(t_meas, meas, predicted(gain, tau, dead, a_up, a_dn, d), all_spans)
    rmse = float(math.sqrt(np.mean(r ** 2)))
    return WheelFit(float(gain), float(tau), float(dead), d, a_up, a_dn, rmse)


# --------------------------------------------------------------------------------------------- body
@dataclass
class BodyFit:
    radius_m: float | None          # tape calibrated, None without a tape distance
    half_track_m: float | None
    w_gain: float | None            # gyro yaw rate per commanded yaw rate (open loop)
    w_tau_s: float | None
    w_dead_s: float | None
    slip_straight: float | None     # 1 - fused path / wheel path on the straight line
    slip_turn_std: float | None     # spread of the per-turn gyro / wheel yaw ratio
    turns: list = field(default_factory=list)


@dataclass
class Identification:
    left: WheelFit
    right: WheelFit
    body: BodyFit
    jitter: dict
    slope_k: float | None = None
    notes: list = field(default_factory=list)

    def to_params(self, defaults: dict | None = None) -> dict:
        """Firmware parameters (PARAM ids) from the fit. Only what was identified is returned."""
        p = {}
        lw, rw = self.left, self.right
        p["CTL_GAIN_L"] = round(lw.gain, 4)
        p["CTL_GAIN_R"] = round(rw.gain, 4)
        p["CTL_LAG_S"] = round(min(0.5, max(0.0, 0.5 * (lw.tau_s + rw.tau_s))), 4)
        dmin = max(lw.min_rpm, rw.min_rpm)
        p["CTL_RPM_MIN"] = round(min(40.0, dmin * 1.05), 3) if dmin > 0 else 0.0
        radius = self.body.radius_m if self.body.radius_m else (defaults or {}).get("CTL_RADIUS_M", 0.0319)
        if self.body.radius_m:
            p["CTL_RADIUS_M"] = round(self.body.radius_m, 5)
        if self.body.half_track_m:
            p["CTL_HTRACK_M"] = round(self.body.half_track_m, 5)
        # Acceleration limits: 70 % of what the shield slews (rpm/s of the encoder -> m/s^2 at the radius).
        to_mps2 = 0.10471975511965977 * radius
        up = min(lw.rate_up, rw.rate_up)
        dn = min(lw.rate_down, rw.rate_down)
        a_up = min(1.0, 0.7 * up * to_mps2) if math.isfinite(up) else 1.0
        a_dn = min(1.5, 0.7 * dn * to_mps2) if math.isfinite(dn) else 1.5
        p["CTL_A_LIN"] = round(a_up, 3)
        p["CTL_A_LIN_DEC"] = round(max(a_dn, a_up), 3)
        dead = max(lw.dead_s, rw.dead_s)
        p["CTL_J_LIN"] = round(min(60.0, max(3.0, p["CTL_A_LIN"] / min(0.15, max(0.05, dead)))), 2)
        # Yaw loop: integral-dominant around the dead time left after the lag lead.
        theta = dead + 0.02
        p["CTL_KI_W"] = round(min(6.0, max(0.5, 0.45 / theta)), 3)
        p["CTL_KP_W"] = round(min(1.0, max(0.1, 0.12 / theta * 0.5)), 3)
        p["CTL_KH"] = round(min(4.0, max(0.5, 0.2 / theta)), 3)
        if self.slope_k is not None:
            p["CTL_SLOPE_K"] = round(max(0.0, min(2.0, self.slope_k)), 4)
        return p


def _spans(plan, roles, pad_end=0.3):
    return [(s.t0, s.t0 + s.duration + pad_end) for s in plan if s.role in roles]


def jitter_report(t, deg, n=5, window=None):
    """Relative spread of the two-sample derivative and of the n-sample least-squares fit of the encoder angle
    at constant speed inside `window` = (t0, t1): the quantisation jitter the fit removes."""
    t, deg = np.asarray(t, float), np.asarray(deg, float)
    m = (t >= window[0]) & (t < window[1]) if window else np.ones(len(t), bool)
    tt, dd = t[m], deg[m]
    if len(tt) < n + 3:
        return {"two_sample_cv": None, "ls_cv": None}
    two = np.diff(dd) / np.diff(tt)
    ls = ls_speed(tt, dd, n)
    ls = ls[~np.isnan(ls)]
    mean = float(np.mean(two))
    return {"two_sample_cv": float(np.std(two) / abs(mean)) if mean else None,
            "ls_cv": float(np.std(ls) / abs(np.mean(ls))) if len(ls) and np.mean(ls) else None}


def fit_body(trace, plan, tape_m: float | None = None, *, half_track_ratio_only_radius: float = 0.0319):
    """Radius from the straight line against the tape, half track from the turns against the fused gyro yaw,
    open-loop yaw response from the gyro. Needs a floor plan; returns what the plan allows."""
    t_w, left, right = trace.t_wheel, np.asarray(trace.left_deg, float), np.asarray(trace.right_deg, float)
    radius = half = None
    slip_straight = slip_turn_std = None
    turns = []
    straight = [s for s in plan if s.role == "straight"]

    def at(t_arr, v_arr, t):
        return float(np.interp(t, t_arr, v_arr))

    if straight:
        s = straight[0]
        a, b = s.t0 + 0.4, s.t0 + s.duration + 1.0
        mean_deg = 0.5 * ((at(t_w, left, b) - at(t_w, left, a)) + (at(t_w, right, b) - at(t_w, right, a)))
        wheel_rad = abs(mean_deg) * math.pi / 180
        if tape_m is not None and wheel_rad > 0:
            # The tape measures the chord between start and end mark. An uncorrected robot curves: the fused
            # (gyro) heading change psi turns the chord into the arc length the wheels travelled.
            psi = at(trace.t_pose, trace.yaw, b) - at(trace.t_pose, trace.yaw, a)
            arc = tape_m * (psi / 2) / math.sin(psi / 2) if abs(psi) > 1e-6 and abs(psi) < 2.5 else tape_m
            radius = arc / wheel_rad
        # Fused path length (nominal geometry) against the wheel path at the same nominal radius: slip proxy.
        x, y = trace.x, trace.y
        path = math.hypot(at(trace.t_pose, x, b) - at(trace.t_pose, x, a), at(trace.t_pose, y, b) - at(trace.t_pose, y, a))
        psi_f = at(trace.t_pose, trace.yaw, b) - at(trace.t_pose, trace.yaw, a)
        if 1e-6 < abs(psi_f) < 2.5:
            path *= (psi_f / 2) / math.sin(psi_f / 2)
        wheel_path = wheel_rad * NOMINAL_RADIUS_M
        slip_straight = 1.0 - path / wheel_path if wheel_path > 0 else None
    r_for_track = radius if radius else half_track_ratio_only_radius
    ratios = []
    for s in plan:
        if s.role != "turn":
            continue
        a, b = s.t0 + 0.4, s.t0 + s.duration + 1.2
        dtheta = ((at(t_w, right, b) - at(t_w, right, a)) - (at(t_w, left, b) - at(t_w, left, a))) * math.pi / 180
        dyaw = at(trace.t_pose, trace.yaw, b) - at(trace.t_pose, trace.yaw, a)
        if abs(dyaw) < 0.5:
            continue
        # yaw = r * dtheta / (2 h)  ->  h = r * dtheta / (2 yaw)
        h = r_for_track * dtheta / (2 * dyaw)
        ratio = dyaw / (NOMINAL_RADIUS_M * dtheta / (2 * NOMINAL_HALF_TRACK_M))
        ratios.append(ratio)
        turns.append({"segment": s.name, "wheel_rad": dtheta, "gyro_rad": dyaw, "half_track_m": h, "ratio": ratio})
    if turns:
        half = float(np.mean([t["half_track_m"] for t in turns]))
        slip_turn_std = float(np.std(ratios) / abs(np.mean(ratios))) if len(ratios) > 1 else 0.0
    # Open-loop yaw response from the gyro on the rotation steps (floor) or the differential steps.
    w_gain = w_tau = w_dead = None
    w_spans = [(s.t0, s.t0 + s.duration + 0.3) for s in plan if s.name.startswith("w_") and trace.t_gyro is not None]
    if w_spans and len(trace.t_gyro) > 10 and plan and any(s.role == "turn" for s in plan):
        t_cmd = np.asarray(trace.t_cmd, float)
        u = np.asarray(trace.cmd_w, float)
        sub = [(a, b) for a, b in w_spans]
        grid = np.arange(t_cmd[0], trace.t_gyro[-1] + 0.2, GRID_S)
        ug = u[np.clip(np.searchsorted(t_cmd, grid, side="right") - 1, 0, len(u) - 1)]
        g = np.asarray(trace.gyro, float)

        def res(x):
            y = _simulate(_delayed(ug, grid, x[2]), GRID_S, x[0], x[1], INF, INF, 0.0)
            return _rate_residual(trace.t_gyro, g, np.interp(trace.t_gyro, grid, y), sub)
        x, _ = _lm(res, [1.0, 0.12, 0.06], [0.2, 0.01, 0.0], [3.0, 1.5, 0.5])
        w_gain, w_tau, w_dead = (float(v) for v in x)
    return BodyFit(radius, half, w_gain, w_tau, w_dead, slip_straight, slip_turn_std, turns)


def _rate_residual(t, meas, model, spans):
    parts = []
    for a, b in spans:
        m = (t >= a) & (t < b)
        if m.sum() >= 3:
            parts.append(meas[m] - model[m])
    return np.concatenate(parts) if parts else np.zeros(1)


def identify(trace, plan, *, tape_m: float | None = None, n_fit: int = 5) -> Identification:
    """Fit both wheels and (floor plans) the body."""
    t_cmd = np.asarray(trace.t_cmd, float)
    left_cmd, right_cmd = commanded_rpm(t_cmd, trace.cmd_v, trace.cmd_w)
    lin = _spans(plan, {"linear"})
    big = _spans(plan, {"big"})
    creep = _spans(plan, {"creep"})
    fits = []
    for deg, cmd in ((trace.left_deg, left_cmd), (trace.right_deg, right_cmd)):
        fits.append(_fit_first_order(t_cmd, cmd, np.asarray(trace.t_wheel, float), np.asarray(deg, float),
                                     lin, big, creep))
    body = fit_body(trace, plan, tape_m)
    step = [s for s in plan if s.name.startswith("step_up_0.12")]
    jitter = {}
    if step:
        s = step[0]
        jitter = jitter_report(trace.t_wheel, trace.left_deg, n_fit, (s.t0 + 1.0, s.t0 + s.duration))
    notes = []
    if body.radius_m is None:
        notes.append("no tape distance: wheel radius left at its current value")
    if body.half_track_m is None:
        notes.append("no turn segments: track width left at its current value")
    return Identification(fits[0], fits[1], body, jitter, None, notes)


def fit_slope_droop(v_flat_mps: float, v_slope_mps: float, pitch_rad: float) -> float:
    """CTL_SLOPE_K from a constant-command run on the flat and on a slope: speed lost per unit sin(pitch)."""
    return (v_flat_mps - v_slope_mps) / math.sin(pitch_rad)


# --------------------------------------------------------------------------------------------- metrics
@dataclass
class StepMetrics:
    rise_10_90_s: float
    delay_s: float
    steady_mps: float
    steady_error_pct: float
    overshoot_pct: float
    ripple_pct: float


def step_metrics(t, y, t_step: float, target: float, t_hold_end: float, *, y0: float = 0.0) -> StepMetrics:
    """Metrics of a measured speed y(t) after a setpoint step at t_step from y0 to `target`, held until t_hold_end.
    Rise time and delay are taken against the settled value (the speed error is reported on its own), overshoot
    against the settled value, steady error against the target."""
    t, y = np.asarray(t, float), np.asarray(y, float)
    m = (t >= t_step) & (t <= t_hold_end)
    tt, yy = t[m], y[m]
    tail = tt >= t_hold_end - 0.5
    steady = float(np.mean(yy[tail]))
    span = steady - y0
    ys = (yy - y0) * (1.0 if span >= 0 else -1.0)
    ref = abs(span)

    def crossing(level):
        idx = np.nonzero(ys >= level * ref)[0]
        return float(tt[idx[0]] - t_step) if len(idx) else float("nan")
    t10, t90, t_any = crossing(0.1), crossing(0.9), crossing(0.02)
    overshoot = max(0.0, (float(np.max(ys)) - ref) / ref * 100.0)
    ripple = float(np.std(yy[tail]) / ref * 100.0)
    return StepMetrics(t90 - t10, t_any, steady, (steady - target) / abs(target) * 100.0, overshoot, ripple)


def straight_metrics(trace, distance_m: float):
    """Straight-line result from ground truth (simulator): lateral error and heading error at `distance_m`."""
    x, y, yaw = trace.truth_x, trace.truth_y, trace.truth_yaw
    i = int(np.argmax(np.abs(x) >= distance_m)) if np.any(np.abs(x) >= distance_m) else len(x) - 1
    return {"lateral_m": float(y[i]), "heading_deg": math.degrees(float(yaw[i])), "x_m": float(x[i])}


def fused_straight_metrics(trace, distance_m: float):
    """The same from the fused pose (what the hardware recording has)."""
    i = int(np.argmax(np.abs(trace.x) >= distance_m)) if np.any(np.abs(trace.x) >= distance_m) else len(trace.x) - 1
    return {"lateral_m": float(trace.y[i]), "heading_deg": math.degrees(float(trace.yaw[i])), "x_m": float(trace.x[i])}


def turn_metrics(trace, commanded_rad: float, t0: float, t1: float):
    """Turn angle error: fused yaw change (gyro) and ground truth over [t0, t1] against the commanded angle."""
    fused = float(np.interp(t1, trace.t_pose, trace.yaw) - np.interp(t0, trace.t_pose, trace.yaw))
    out = {"fused_deg": math.degrees(fused), "error_fused_deg": math.degrees(fused - commanded_rad)}
    if trace.truth_yaw is not None:
        tr = float(np.interp(t1, trace.t_truth, np.unwrap(trace.truth_yaw)) - np.interp(t0, trace.t_truth, np.unwrap(trace.truth_yaw)))
        out["truth_deg"] = math.degrees(tr)
        out["error_truth_deg"] = math.degrees(tr - commanded_rad)
    return out
