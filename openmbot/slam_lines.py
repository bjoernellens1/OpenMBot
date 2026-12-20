"""Feature SLAM v3: Manhattan wall lines from sonar sweeps in a small EKF, with loop closure by re-association.

Why (see docs/SLAM.md, "Design v3"): a wide-beam sonar returns the *perpendicular* distance to a wall whenever the
wall normal lies inside the +-15 deg cone, so a 360 deg sweep gives each wall a flat range plateau with 1/cos
shoulders; fitting that model gives a wall's normal bearing (to < 1 deg) and distance (to ~1 cm) from one sweep.
Walls are landmarks with ONE degree of freedom each (Manhattan prior: normal direction k * 90 deg in the map frame,
offset c), the map frame is the building's frame (fixed by the first sweep). Re-observed walls are associated by
Mahalanobis gating, which is the loop closure; false closures are refused by the gate, an extent check and a
two-axis rule for large jumps. Duplicates are merged with an equality constraint.

State x = [px, py, theta, kappa, bias, c_0 .. c_{n-1}] (float32 or float64):
  kappa  wheel scale error (true distance = measured * (1 + kappa)),  bias  gyro bias (true dtheta = measured - bias dt).
Portable style: fixed arrays (max_lines), no growth in the update, O(N^2) per update with N = 5 + n.
The numerical kernels (`ekf_predict`, `ekf_update`, `fit_wall`) are mirrored in firmware/core/slam/slam_core.c.
"""

import math

import numpy as np

from .model import mbot2_spec

SENSOR_FORWARD_M = mbot2_spec.FRAME["sonar_link"].xyz[0]
SENSOR_HEIGHT_M = mbot2_spec.FRAME["sonar_link"].xyz[2] + mbot2_spec.WHEEL_RADIUS_M    # above the floor
VHALF = math.radians(0.5)          # pitch uncertainty added to the beam axis in the floor test (the beam fan itself is treated as flat:
                                   # a level robot would otherwise see the floor beyond 0.7 m; real floor echoes come with a tilted nose)
TILT_MAX = math.radians(3.0)       # no RCD / line samples above this roll or pitch
Z_FLAT_M = 0.05                    # |z - z at start| above this contradicts the flat-floor assumption
HALF = math.radians(15.0)                  # sonar cone half angle
MAX_INC = math.radians(38.0)               # no echo beyond this incidence
HALF_PI = 0.5 * math.pi
TWO_PI = 2.0 * math.pi
POSE = 5


def wrap(a):
    return (a + math.pi) % TWO_PI - math.pi


def sigma_range(r):
    """Std of a sonar range including a small model margin (sensor 3 mm + 0.5 %)."""
    return 0.004 + 0.006 * r


# -- numerical kernels (portable) -------------------------------------------------------------------------------
def ekf_predict(x, P, fwd, dyaw, dt, q):
    """Odometry step: measured forward distance fwd [m] and yaw increment dyaw [rad] over dt. In place."""
    th, kap, b = x[2], x[3], x[4]
    dth = dyaw - b * dt
    thm = th + 0.5 * dth
    c, s = math.cos(thm), math.sin(thm)
    fe = fwd * (1.0 + kap)
    x[0] += fe * c
    x[1] += fe * s
    x[2] = wrap(th + dth)
    F = np.eye(POSE, dtype=P.dtype)
    F[0, 2], F[1, 2] = -fe * s, fe * c
    F[0, 3], F[1, 3] = fwd * c, fwd * s
    F[0, 4], F[1, 4] = fe * s * 0.5 * dt, -fe * c * 0.5 * dt
    F[2, 4] = -dt
    P[:POSE, POSE:] = F @ P[:POSE, POSE:]
    P[POSE:, :POSE] = P[:POSE, POSE:].T
    P[:POSE, :POSE] = F @ P[:POSE, :POSE] @ F.T
    d = abs(fwd)
    P[0, 0] += (q["pos"] * d) ** 2 + q["jit"] ** 2 * dt
    P[1, 1] += (q["pos"] * d) ** 2 + q["jit"] ** 2 * dt
    P[2, 2] += (q["rot"] * abs(dyaw)) ** 2 + q["yaw_rw"] ** 2 * dt
    P[3, 3] += q["kappa_rw"] ** 2 * d
    P[4, 4] += q["bias_rw"] ** 2 * dt


def ekf_update(x, P, idx, H, y, R, gate=None):
    """Update with innovation y (m,), Jacobian H (m, len(idx)) over the state entries idx and noise R (m, m).
    Returns the squared Mahalanobis distance, or None when it exceeds `gate` (state untouched)."""
    A = P[:, idx] @ H.T                                   # N x m
    S = H @ A[idx] + R
    if S.shape[0] > 1:
        det = float(S[0, 0] * S[1, 1] - S[0, 1] * S[1, 0])
        if not math.isfinite(det) or abs(det) <= 1e-12:
            return None
        Si = np.linalg.inv(S)
        m2 = float(y @ Si @ y)
    else:
        s0 = float(S[0, 0])
        if not math.isfinite(s0) or s0 <= 1e-12:
            return None
        Si = np.array([[1.0 / s0]], dtype=S.dtype)
        m2 = float(y[0] * y[0] * Si[0, 0])
    if not math.isfinite(m2) or (gate is not None and m2 > gate):
        return None
    K = A @ Si
    x += K @ y
    P -= K @ A.T
    P += P.T.copy()
    P *= 0.5
    x[2] = wrap(x[2])
    return m2


def wall_model(al, d, beta, px, py):
    """Predicted range of a wall (normal bearing al, distance d from the origin) for sensor headings beta at
    sensor positions (px, py), plus validity (an echo exists) and the sample's angular offset past the cone edge."""
    D = d - math.cos(al) * px - math.sin(al) * py
    off = np.abs((beta - al + math.pi) % TWO_PI - math.pi)
    e = np.maximum(off - HALF, 0.0)
    return D / np.cos(np.minimum(e, 1.5)), e < MAX_INC, e, D


def fit_wall(al, d, beta, r, px, py, iters=10):
    """Robust Gauss-Newton fit of one wall (al, d) to the samples, starting from (al, d). Returns
    (al, d, inlier mask, 2x2 covariance of (al, d))."""
    sig = sigma_range(r)
    gate = np.maximum(3.0 * sig, 0.012)
    cov = None
    for _ in range(iters):
        pred, ok, e, D = wall_model(al, d, beta, px, py)
        res = r - pred
        inl = ok & (np.abs(res) < gate)
        if inl.sum() < 8:
            return al, d, inl, None
        sgn = -np.sign((beta - al + math.pi) % TWO_PI - math.pi)       # d(offset)/d(al)
        ce = np.cos(np.minimum(e, 1.5))
        Jd = 1.0 / ce
        Ja = (math.sin(al) * px - math.cos(al) * py) / ce + np.where(e > 0, D * np.sin(np.minimum(e, 1.5)) / ce ** 2 * sgn, 0.0)
        w = 1.0 / sig[inl]
        # Huber IRLS downweighting on borderline outliers above 2.5 sigma (mirrors slam_core.c)
        u_hub = np.abs(res[inl]) / (2.5 * sig[inl])
        w = np.where(u_hub > 1.0, w / np.sqrt(np.maximum(u_hub, 1.0)), w)
        J = np.stack([Ja[inl] * w, Jd[inl] * w], axis=1)
        JtJ = J.T @ J + 1e-9 * np.eye(2)
        det = float(JtJ[0, 0] * JtJ[1, 1] - JtJ[0, 1] * JtJ[1, 0])
        if not math.isfinite(det) or abs(det) <= 1e-12:
            return al, d, inl, None
        step = np.linalg.solve(JtJ, J.T @ (res[inl] * w))
        al += float(np.clip(step[0], -0.1, 0.1))
        d += float(np.clip(step[1], -0.3, 0.3))
        cov = np.linalg.inv(JtJ)
        if abs(step[0]) < 1e-4 and abs(step[1]) < 1e-4:
            break
    pred, ok, e, D = wall_model(al, d, beta, px, py)
    inl = ok & (np.abs(r - pred) < gate)
    return al, d, inl, cov


def contiguous(beta, al, inl, gap=math.radians(5.0)):
    """Inliers that form an unbroken run in bearing around the wall's normal (gaps up to `gap`): samples that merely
    agree by coincidence with the model, e.g. another surface at a similar range, are dropped."""
    idx = np.flatnonzero(inl)
    off = wrap_arr(beta[idx] - al)
    order = np.argsort(off)
    o = off[order]
    c = int(np.argmin(np.abs(o)))
    lo = hi = c
    while hi + 1 < len(o) and o[hi + 1] - o[hi] <= gap:
        hi += 1
    while lo > 0 and o[lo] - o[lo - 1] <= gap:
        lo -= 1
    out = np.zeros(len(beta), bool)
    out[idx[order[lo:hi + 1]]] = True
    return out


def _starts(beta, r, px, py, prior, project_first_sweep):
    """Initial (al, d, tolerance) guesses. Without a prior: a ring of bearings with the median range of their
    neighbourhood. With the Manhattan prior (expected wall bearings): a Hough vote on the implied distance
    D = r cos(offset past the cone edge) of the samples around each bearing, so walls behind clutter are found too."""
    out = []
    if prior is None:
        for a0 in np.radians(np.arange(-180.0, 180.0, 5.0)):
            near = np.abs(wrap_arr(beta - a0)) < math.radians(12.0)
            if near.sum() >= 5:
                ranges = r[near]
                if project_first_sweep:
                    # The range starts at the sensor, while the wall distance starts at the axle.
                    ranges = ranges + math.cos(a0) * px[near] + math.sin(a0) * py[near]
                out.append((a0, float(np.median(ranges)), None))
        return out
    for a0 in prior:
        e = np.maximum(np.abs(wrap_arr(beta - a0)) - HALF, 0.0)
        m = e < math.radians(40.0)
        if m.sum() < 8:
            continue
        D = r[m] * np.cos(e[m]) + math.cos(a0) * px[m] + math.sin(a0) * py[m]
        cnt, edges = np.histogram(D, bins=np.arange(D.min() - 0.03, D.max() + 0.06, 0.03))
        sm = cnt + np.r_[cnt[1:], 0] + np.r_[0, cnt[:-1]]
        for j in np.argsort(-sm)[:6]:
            if sm[j] < 8 or (j > 0 and sm[j - 1] > sm[j]) or (j + 1 < len(sm) and sm[j + 1] > sm[j]):
                continue
            c = 0.5 * (edges[j] + edges[j + 1])
            out.append((a0, float(np.median(D[np.abs(D - c) < 0.05])), math.radians(6.0)))
    return out


def extract_walls(beta, r, px, py, prior=None, *, gap=math.radians(5.0), project_first_sweep=False):
    """RCD / wall extraction from one sweep: samples (sensor heading beta [rad], range r, sensor position px, py in
    the robot frame). `prior`: expected wall-normal bearings (Manhattan) or None. Returns walls sorted by support:
    dict(al, d, cov, n, tau (along-wall extent in the robot frame))."""
    walls, used, cands = [], np.zeros(len(r), bool), []
    for a0, d0, tol in _starts(beta, r, px, py, prior, project_first_sweep):
        al, d, inl, cov = fit_wall(a0, d0, beta, r, px, py)
        if cov is None:
            continue
        al = wrap(al)
        if tol is not None and abs(wrap(al - a0)) > tol:
            continue
        for _ in range(2):                                     # refit on the contiguous run only
            run = contiguous(beta, al, inl, gap)
            if run.sum() < 8:
                break
            al2, d2, inl2, cov2 = fit_wall(al, d, beta[run], r[run], px[run], py[run])
            if cov2 is None:
                break
            al, d, cov = wrap(al2), d2, cov2
            inl = np.zeros(len(r), bool)
            inl[np.flatnonzero(run)[inl2]] = True
        inl = contiguous(beta, al, inl, gap) if inl.any() else inl
        pred, _, e, _ = wall_model(al, d, beta, px, py)
        off = e[inl]
        n_pl, n_sh = int((off == 0).sum()), int((off > math.radians(3.0)).sum())
        if n_pl < 6 or not (n_sh >= (4 if prior is not None else 6) or (prior is not None and inl.sum() >= 18)):
            continue
        res = (r - pred)[inl] / sigma_range(r[inl])
        if float(np.sqrt(np.mean(res ** 2))) > 1.6:
            continue
        cands.append((int(inl.sum()), al, d, cov, inl))
    for n, al, d, cov, inl in sorted(cands, key=lambda c: -c[0]):
        if any(abs(wrap(al - w["al"])) < math.radians(8.0) and abs(d - w["d"]) < 0.08 for w in walls):
            continue
        if (inl & used).sum() > 0.5 * inl.sum():
            continue
        used |= inl
        # surface points: the foot of the perpendicular on the plateau, the cone-edge ray on the shoulders
        off = np.abs(wrap_arr(beta[inl] - al))
        ray = np.where(off <= HALF, al, beta[inl] + np.sign(wrap_arr(al - beta[inl])) * HALF)
        hx, hy = px[inl] + r[inl] * np.cos(ray), py[inl] + r[inl] * np.sin(ray)
        tau = -math.sin(al) * hx + math.cos(al) * hy
        walls.append({"al": al, "d": d, "cov": cov, "n": n, "tau": (float(tau.min()), float(tau.max())),
                      "edge": bool(tau.min() > -0.05 or tau.max() < 0.05)})   # the foot of the perpendicular is at the end of the surface
    return walls


def quat_to_ypr(w, x, y, z):
    """(yaw, pitch, roll) [rad] of a unit quaternion, ZYX order."""
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    return yaw, pitch, roll


def wrap_arr(a):
    return (a + math.pi) % TWO_PI - math.pi


# -- the SLAM -----------------------------------------------------------------------------------------------------
_SPARSE_SWEEP_STEP = math.radians(3.5)


class LineSlam:
    """EKF over the robot pose, odometry calibration and Manhattan wall offsets; same sample interface as GridSlam."""

    def __init__(self, max_lines=64, dtype=np.float64, marks=None, noise=None, *, project_first_sweep=False,
                 forward_updates=True, sonar_geometry=(SENSOR_FORWARD_M, SENSOR_HEIGHT_M)):
        self.project_first_sweep = project_first_sweep
        self.sonar_forward_m, self.sonar_height_m = sonar_geometry
        self.dt = dtype
        self.forward_updates = forward_updates               # False: no single-echo EKF updates while driving (NavStack variant)
        self.max = max_lines
        N = POSE + max_lines
        self.x = np.zeros(N, dtype)
        self.P = np.zeros((N, N), dtype)
        self.P[2, 2] = math.radians(5.0) ** 2
        self.P[3, 3], self.P[4, 4] = 0.05 ** 2, 0.004 ** 2
        self.n = 0
        self.k = np.zeros(max_lines, np.int8)                  # look direction index: wall normal = k * 90 deg
        self.ext = np.zeros((max_lines, 2), dtype)               # observed extent along the wall (map frame)
        self.last_path = np.zeros(max_lines)                     # path length when last observed
        self.obs = np.zeros(max_lines, np.int32)
        # Additive bookkeeping, never read by the filter: stable landmark identities (slots move on merge/removal) and a summary of
        # the accepted associations of the last processed sweep (see `sweep_summary`).
        self.wall_id = np.zeros(max_lines, np.int64)
        self._next_id = 1
        self.sweep_summary = {"sweep": 0, "associations": [], "rejected": 0, "skipped": 0, "merges": [], "first_new_id": 1}
        self.q = {"pos": 0.01, "jit": 0.002, "rot": 0.02, "yaw_rw": 0.003, "kappa_rw": 0.003, "bias_rw": 3e-4}
        if noise:
            self.q.update(noise)
        self.marks = marks or []
        self.frame_set = False
        self.theta0 = 0.0
        self.path = 0.0
        self._odo = None
        self._t = 0.0
        self._yaw = 0.0                                          # unwrapped odometry yaw
        self.sweeping = False
        self._sweep_step = self._previous_sweep_yaw = 0.0
        self._buf = []
        self.events = []                                         # loop closures
        self.rejected = 0
        self.merged = 0
        self.sweeps = 0
        self.skipped = 0
        self.fwd_updates = 0
        self.mark_updates = 0
        self.last_range = None
        self._joint = True
        self._z0 = None
        self.gated = 0
        self.floor_rejects = 0
        self._fwd_hist = []     # last up to 2 (t, range_m) for causal forward-echo spike rejection

    # -- interface of GridSlam ------------------------------------------------------------------------------------
    def pose(self):
        """(x, y, yaw) in the building (Manhattan) frame, origin at the start position; `theta0` is the start heading in it."""
        return float(self.x[0]), float(self.x[1]), float(self.x[2])

    def spread(self):
        """(position std [m], heading std [rad]) for the sweep planner."""
        P = self.P
        w = np.linalg.eigvalsh(P[:2, :2].astype(np.float64))
        return math.sqrt(max(float(w[-1]), 0.0)), math.sqrt(max(float(P[2, 2]), 0.0))

    def begin_sweep(self):
        self.sweeping, self._buf = True, []
        self._sweep_step, self._previous_sweep_yaw = 0.0, self._yaw

    def end_sweep(self):
        if self.sweeping:
            self.sweeping = False
            self._process_sweep()

    def add_sample(self, t, odo_pose, range_m, att=None):
        """One sonar sample at odometry pose (x, y, yaw). att = (roll, pitch[, z[, jolt]]) from the fused 6D pose (pitch > 0 nose
        up, rad; z m above the start; jolt: truthy while the chassis is jolted) or None for a level robot. With att the ray is
        projected in 3D (slant range r -> horizontal r cos(pitch), sensor offset rotated), echoes the beam axis +- VHALF could only
        have got from the floor are dropped, and samples at |roll|, |pitch| > TILT_MAX, in a jolt or with z off the flat floor are
        dropped for the wall map (the pose still predicts)."""
        self._predict(t, odo_pose)
        self.last_range = range_m
        if self.sweeping:
            gap = abs(wrap(self._yaw - self._previous_sweep_yaw))
            if 0.0 < gap < math.radians(10.0):
                self._sweep_step = 0.9 * self._sweep_step + 0.1 * gap if self._sweep_step > 0.0 else gap
            self._previous_sweep_yaw = self._yaw
        if range_m is None or not math.isfinite(range_m) or range_m < 0.03 or range_m > 4.0:
            return
        cp = 1.0
        if att is not None:
            roll, pitch = att[0], att[1]
            z = att[2] if len(att) > 2 else 0.0
            if len(att) > 3 and att[3]:
                self.gated += 1
                return
            if self._z0 is None:
                self._z0 = z
            low = pitch - VHALF                                   # elevation of the lowest ray of the beam axis
            if low < 0.0 and range_m * math.sin(-low) >= self.sonar_height_m - 0.01:       # it reaches the floor before range_m
                self.floor_rejects += 1
                return
            if abs(roll) > TILT_MAX or abs(pitch) > TILT_MAX or abs(z - self._z0) > Z_FLAT_M:
                self.gated += 1
                return
            cp = math.cos(pitch)
        if self.sweeping:
            self._buf.append((t, self._odo[0], self._odo[1], self._yaw, range_m * cp, cp))
        elif self.n:
            rc = range_m * cp
            spike = False
            if len(self._fwd_hist) >= 2:
                (t0, r0), (t1, r1) = self._fwd_hist[-2], self._fwd_hist[-1]
                if 0.0 <= (t - t1) <= 0.25 and 0.0 <= (t1 - t0) <= 0.25:
                    if abs(r1 - r0) <= max(0.15, 0.12 * r0) and abs(rc - r1) > max(0.25, 0.20 * r1):
                        spike = True
            self._fwd_hist.append((t, rc))
            if len(self._fwd_hist) > 2:
                self._fwd_hist.pop(0)
            if spike:
                self.gated += 1
            else:
                self._forward(rc)

    def add_odometry6(self, t, x, y, z, quat, range_m, jolt=False):
        """MAVLink ODOMETRY input: position, quaternion (w, x, y, z; ZYX, yaw CCW) and the sonar range of the same instant."""
        yaw, pitch, roll = quat_to_ypr(*quat)
        self.add_sample(t, (x, y, yaw), range_m, (roll, pitch, z, jolt))

    # -- prediction --------------------------------------------------------------------------------------------------
    def _predict(self, t, odo):
        if self._odo is None:
            self._odo, self._t, self._yaw, self._yaw0 = (odo[0], odo[1]), t, odo[2], odo[2]
            return
        dx, dy = odo[0] - self._odo[0], odo[1] - self._odo[1]
        dyaw = wrap(odo[2] - self._yaw)
        ym = self._yaw + 0.5 * dyaw
        fwd = dx * math.cos(ym) + dy * math.sin(ym)
        dt = max(t - self._t, 1e-6)
        ekf_predict(self.x, self.P, fwd, dyaw, dt, self.q)
        self.path += abs(fwd)
        self._odo, self._t, self._yaw = (odo[0], odo[1]), t, self._yaw + dyaw

    # -- forward range update (driving) ------------------------------------------------------------------------------
    def _forward(self, r, gate_deg=9.0):
        """A forward echo whose beam axis is within ~9 deg of a wall normal IS the perpendicular distance to that wall
        (the cone contains the foot): update position along the travel direction against the associated landmark."""
        if not self.forward_updates:
            return
        th = float(self.x[2])
        k0 = int(round(th / HALF_PI)) % 4
        if abs(wrap(th - k0 * HALF_PI)) > math.radians(gate_deg) or r < 0.1:
            return
        a = k0 * HALF_PI
        ca, sa = math.cos(a), math.sin(a)
        sx = self.x[0] + self.sonar_forward_m * math.cos(th)
        sy = self.x[1] + self.sonar_forward_m * math.sin(th)
        tau = -sa * sx + ca * sy
        best, second = None, None
        for i in np.flatnonzero(self.k[:self.n] == k0):
            lo, hi = self.ext[i]
            if not lo - 0.1 <= tau <= hi + 0.1:
                continue
            y = r - (self.x[POSE + i] - ca * sx - sa * sy)
            if abs(y) < 0.3 and (best is None or abs(y) < abs(best[1])):
                best, second = (i, y), best
        if best is None or (second is not None and abs(second[1]) < 0.15):
            return
        i, y = best
        idx = [0, 1, 2, POSE + i]
        H = np.array([[-ca, -sa, self.sonar_forward_m * math.sin(th - a), 1.0]], self.dt)
        if ekf_update(self.x, self.P, idx, H, np.array([y], self.dt), np.array([[sigma_range(r) ** 2]], self.dt), gate=9.0) is not None:
            self.fwd_updates += 1
            self.last_path_touch(i)

    def last_path_touch(self, i):
        self.last_path[i] = self.path

    # -- sweep ---------------------------------------------------------------------------------------------------------
    def _process_sweep(self):
        buf = self._buf
        self._buf = []
        sparse = self._sweep_step > _SPARSE_SWEEP_STEP
        if len(buf) < (45 if sparse else 60):
            return
        t, ox, oy, yaw, r, cp = (np.array(c, np.float64) for c in zip(*buf))
        t1, ox1, oy1, yaw1 = self._t, self._odo[0], self._odo[1], self._yaw
        bias, kap = float(self.x[4]), float(self.x[3])
        psi = (yaw - yaw1) + bias * (t1 - t)                     # sensor heading in the end frame
        c1, s1 = math.cos(yaw1), math.sin(yaw1)
        cx = ((ox - ox1) * c1 + (oy - oy1) * s1) * (1 + kap)
        cy = (-(ox - ox1) * s1 + (oy - oy1) * c1) * (1 + kap)
        px, py = cx + self.sonar_forward_m * cp * np.cos(psi), cy + self.sonar_forward_m * cp * np.sin(psi)
        # 3-point Hampel spike-only filter on sweep ranges (mirrors firmware/core/slam/slam_pipeline.c)
        if len(r) >= 3:
            r_raw = r.copy()
            for i in range(1, len(r) - 1):
                if abs(wrap(float(psi[i] - psi[i - 1]))) > math.radians(10.0) or abs(wrap(float(psi[i + 1] - psi[i]))) > math.radians(10.0):
                    continue
                med = sorted((float(r_raw[i - 1]), float(r_raw[i]), float(r_raw[i + 1])))[1]
                if abs(float(r_raw[i]) - med) > max(0.10, 0.08 * med):
                    r[i] = med
        prior = [k * HALF_PI - float(self.x[2]) for k in range(4)] if self.frame_set else None
        gap = min(math.radians(11.0), 2.2 * self._sweep_step) if sparse else math.radians(5.0)
        walls = extract_walls(psi, r, px, py, prior, gap=gap, project_first_sweep=self.project_first_sweep)
        self.sweeps += 1
        self.sweep_summary = {"sweep": self.sweeps, "associations": [], "rejected": 0, "skipped": 0, "merges": [],
                              "first_new_id": self._next_id}
        if not self.frame_set:
            self._set_frame(walls)
        pose_before = self.x[:3].copy()
        self._heading_update(walls)
        revisits, applied = 0, 0
        for w in walls:
            res = self._integrate_wall(w)
            if res == "revisit":
                revisits, applied = revisits + 1, applied + 1
            elif res == "ok":
                applied += 1
        self._merge_duplicates()
        shift = math.hypot(self.x[0] - pose_before[0], self.x[1] - pose_before[1])
        if revisits and (shift > 0.02 or abs(wrap(self.x[2] - pose_before[2])) > math.radians(0.7)):
            self.events.append({"t": self._t, "shift_m": shift, "dyaw_deg": math.degrees(wrap(self.x[2] - pose_before[2])),
                                "lines": revisits, "sweep": self.sweeps})

    def _heading_update(self, walls):
        """Manhattan heading correction: every wall normal must be a multiple of 90 deg in the building frame, so each fitted
        bearing measures the heading directly. The offsets of all walls of the sweep must agree (consensus within 2.5 deg + their
        own sigma) before any is used, which also admits large offsets (after a long blind drive) without false k assignments."""
        self._joint = True
        if not walls:
            return
        th = float(self.x[2])
        gate = min(max(3.0 * math.sqrt(max(float(self.P[2, 2]), 0.0)), math.radians(8.0)), math.radians(35.0))
        if gate <= math.radians(8.0):          # heading well known: the heading rides along with each matched wall (below)
            return
        self._joint = False
        ry = [wrap(th + w["al"] - round((th + w["al"]) / HALF_PI) * HALF_PI) for w in walls]
        cand = [i for i, v in enumerate(ry) if abs(v) <= gate]
        if not cand:
            return
        med = sorted(ry[i] for i in cand)[len(cand) // 2]
        for i in cand:
            if walls[i]["edge"]:
                continue
            sig = max(math.sqrt(walls[i]["cov"][0, 0]), math.radians(0.8)) * 1.3
            if abs(ry[i] - med) > math.radians(2.5) + 3.0 * sig:
                continue
            th = float(self.x[2])
            y = wrap(th + walls[i]["al"] - round((th + walls[i]["al"]) / HALF_PI) * HALF_PI)
            ekf_update(self.x, self.P, [2], np.array([[-1.0]], self.dt), np.array([y], self.dt), np.array([[sig ** 2]], self.dt), gate=25.0)

    def _set_frame(self, walls):
        """The first sweep fixes the Manhattan frame: mean wall-normal offset (mod 90 deg) rotates the heading."""
        self.frame_set = True
        off = sorted((wrap(self.x[2] + w["al"] - round((self.x[2] + w["al"]) / HALF_PI) * HALF_PI), w["n"]) for w in walls)
        if not off:
            return
        half, acc = 0.5 * sum(n for _, n in off), 0
        for o, n in off:                                         # weighted median: robust to one bad fit
            acc += n
            if acc >= half:
                break
        self.x[2] = wrap(self.x[2] - o)
        self.theta0 = float(self.x[2]) - (self._yaw - self._yaw0)
        self.P[2, 2] = math.radians(3.0) ** 2

    def _integrate_wall(self, w):
        """Associate one fitted wall (al, d in the robot frame) and update, or add it as a new landmark."""
        th = float(self.x[2])
        k = int(round((th + w["al"]) / HALF_PI)) % 4
        a = k * HALF_PI
        ry = wrap(th + w["al"] - a)
        tol = math.radians(8.0) if not self._joint else math.radians(2.0) + 3.0 * math.sqrt(max(float(self.P[2, 2]), 0.0) + math.radians(1.0) ** 2)
        if abs(ry) > min(tol, math.radians(8.0)):                    # not a Manhattan wall (a box corner, a skewed object)
            self.skipped += 1
            self.sweep_summary["skipped"] += 1
            return "skip"
        ca, sa = math.cos(a), math.sin(a)
        px, py = float(self.x[0]), float(self.x[1])
        ext = self._map_extent(w, a)
        sig_d = max(math.sqrt(w["cov"][1, 1]), 0.008) * 1.3
        sig_a = max(math.sqrt(w["cov"][0, 0]), math.radians(0.8)) * 1.3
        if w["edge"]:                      # a surface edge / box corner next to the robot biases the bearing: distance only
            sig_a = math.radians(6.0)
        R = np.array([[sig_d ** 2]], self.dt) if not self._joint else np.array([[sig_a ** 2, 0.0], [0.0, sig_d ** 2]], self.dt)
        d_pred_base = -ca * px - sa * py
        best = None
        for i in np.flatnonzero(self.k[:self.n] == k):
            lo, hi = self.ext[i]
            if ext[1] < lo - 0.3 or ext[0] > hi + 0.3:
                continue
            idx = [0, 1, POSE + int(i)]
            H = np.array([[-ca, -sa, 1.0]], self.dt)
            y = np.array([w["d"] - (self.x[POSE + i] + d_pred_base)], self.dt)
            if self._joint:
                idx = [0, 1, 2, POSE + int(i)]
                H = np.array([[0.0, 0.0, -1.0, 0.0], [-ca, -sa, 0.0, 1.0]], self.dt)
                y = np.array([ry, y[0]], self.dt)
            S = H @ self.P[np.ix_(idx, idx)] @ H.T + R
            m2 = float(y @ np.linalg.inv(S) @ y)
            if best is None or m2 < best[0]:
                best = (m2, int(i), idx, H, y, abs(y[-1]))
        if best is not None:
            m2, i, idx, H, y, ad = best
            old = self.path - self.last_path[i] > 2.5
            if m2 <= 9.0 and ekf_update(self.x, self.P, idx, H, y, R, gate=9.0) is not None:
                self._touch(i, ext)
                self.sweep_summary["associations"].append({"id": int(self.wall_id[i]), "k": k, "axis": k % 2, "new": False,
                                                           "revisit": bool(old), "d_innovation": float(y[-1])})
                return "revisit" if old else "ok"
            # gate failed: a different surface (pose well known) or an ambiguous revisit (pose uncertain)
            if self.spread()[0] > 0.12 or ad < 0.12:
                self.rejected += 1
                self.sweep_summary["rejected"] += 1
                return "reject"
        return self._add(w, k, ext)

    def _map_extent(self, w, a):
        """Extent of the wall's surface points along the map tangent of direction a (robot-frame tau rotated)."""
        th = float(self.x[2])
        # robot-frame tangent of the wall is at bearing al + 90 deg, in the map frame at th + al + 90 = a + ry + 90
        c, s = math.cos(th), math.sin(th)
        px, py = float(self.x[0]), float(self.x[1])
        # robot-frame point on the wall at tangent coordinate tau: p = d n + tau t, n = (cos al, sin al), t = (-sin al, cos al)
        pts = []
        for tau in w["tau"]:
            lx = w["d"] * math.cos(w["al"]) - tau * math.sin(w["al"])
            ly = w["d"] * math.sin(w["al"]) + tau * math.cos(w["al"])
            mx, my = px + c * lx - s * ly, py + s * lx + c * ly
            pts.append(-math.sin(a) * mx + math.cos(a) * my)
        return min(pts), max(pts)

    def _touch(self, i, ext):
        self.ext[i, 0] = min(self.ext[i, 0], ext[0])
        self.ext[i, 1] = max(self.ext[i, 1], ext[1])
        self.last_path[i] = self.path
        self.obs[i] += 1

    def _add(self, w, k, ext):
        if self.n >= self.max:
            return "full"
        a = k * HALF_PI
        ca, sa = math.cos(a), math.sin(a)
        th, px, py = float(self.x[2]), float(self.x[0]), float(self.x[1])
        i, j = self.n, POSE + self.n
        c = ca * px + sa * py + w["d"]
        # landmark c = n.p + d: Jacobian w.r.t. (px, py) is (ca, sa); d independent with variance sig_d^2
        sig_d = max(math.sqrt(w["cov"][1, 1]), 0.008) * 1.3
        G = np.zeros(self.x.shape[0], self.dt)
        G[0], G[1] = ca, sa
        gP = G @ self.P
        self.x[j] = c
        self.P[j, :] = gP
        self.P[:, j] = gP
        self.P[j, j] = float(gP @ G) + sig_d ** 2
        self.k[i], self.ext[i], self.last_path[i], self.obs[i] = k, ext, self.path, 1
        self.wall_id[i] = self._next_id
        self.sweep_summary["associations"].append({"id": self._next_id, "k": int(k), "axis": int(k) % 2, "new": True,
                                                   "revisit": False, "d_innovation": None})
        self._next_id += 1
        self.n += 1
        return "new"

    def _merge_duplicates(self):
        """Merge landmark pairs that are the same wall (same side, same offset within 3 sigma, extents touching)."""
        n = self.n
        i = 0
        while i < n:
            for j in range(i + 1, n):
                if self.k[i] != self.k[j]:
                    continue
                gap = max(self.ext[i, 0], self.ext[j, 0]) - min(self.ext[i, 1], self.ext[j, 1])
                if gap > 0.3:
                    continue
                si, sj = POSE + i, POSE + j
                diff = float(self.x[si] - self.x[sj])
                var = float(self.P[si, si] + self.P[sj, sj] - 2 * self.P[si, sj]) + 0.02 ** 2
                if diff * diff > 9.0 * var:
                    continue
                H = np.array([[1.0, -1.0]], self.dt)
                ekf_update(self.x, self.P, [si, sj], H, np.array([diff], self.dt), np.array([[1e-6]], self.dt))
                self.ext[i] = (min(self.ext[i, 0], self.ext[j, 0]), max(self.ext[i, 1], self.ext[j, 1]))
                self.obs[i] += self.obs[j]
                self.last_path[i] = max(self.last_path[i], self.last_path[j])
                self.sweep_summary["merges"].append({"removed": int(self.wall_id[j]), "survivor": int(self.wall_id[i])})
                self._remove(j)
                self.merged += 1
                n = self.n
                break
            else:
                i += 1

    def _remove(self, j):
        """Delete landmark j by moving the last one into its slot (fixed arrays, no reallocation)."""
        last = self.n - 1
        sj, sl = POSE + j, POSE + last
        if j != last:
            self.x[sj] = self.x[sl]
            self.P[sj, :] = self.P[sl, :]
            self.P[:, sj] = self.P[:, sl]
            self.P[sj, sj] = self.P[sl, sl]
            self.k[j], self.ext[j], self.last_path[j], self.obs[j] = self.k[last], self.ext[last].copy(), self.last_path[last], self.obs[last]
            self.wall_id[j] = self.wall_id[last]
        self.x[sl] = 0.0
        self.P[sl, :] = 0.0
        self.P[:, sl] = 0.0
        self.n -= 1

    # -- colour marks (optional absolute fixes) -------------------------------------------------------------------------
    def update_colors(self, colors):
        """Straight painted lines of known colour and position (marks: dict axis 'x'|'y', value, half_width, lo, hi,
        rgb) bound the spot position across the line: used only when the colour is unique among the marks."""
        if not self.marks or not self.frame_set:
            return
        th = float(self.x[2])
        c, s = math.cos(th), math.sin(th)
        for spot, rgb in zip(mbot2_spec.QUAD_SPOT_Y, colors):
            hit = [m for m in self.marks if max(abs(rgb[j] - m["rgb"][j]) for j in range(3)) < 45]
            if len(hit) != 1:
                continue
            m = hit[0]
            # spot position in the building frame (marks are given there)
            px, py, yaw = self.pose()
            sx = px + mbot2_spec.QUAD_X * math.cos(yaw) - spot * math.sin(yaw)
            sy = py + mbot2_spec.QUAD_X * math.sin(yaw) + spot * math.cos(yaw)
            along, across = (sx, sy) if m["axis"] == "y" else (sy, sx)
            if not m["lo"] <= along <= m["hi"]:
                continue
            err = across - m["value"]
            if abs(err) <= m["half_width"]:
                continue
            y = -(err - math.copysign(m["half_width"], err))
            if abs(y) > 0.35:                                    # too far to be this mark with certainty: ignore
                continue
            gx, gy = (0.0, 1.0) if m["axis"] == "y" else (1.0, 0.0)
            H = np.array([[gx, gy, 0.0]], self.dt)
            if ekf_update(self.x, self.P, [0, 1, 2], H, np.array([y], self.dt), np.array([[0.012 ** 2]], self.dt), gate=9.0) is not None:
                self.mark_updates += 1

    # -- output ---------------------------------------------------------------------------------------------------------
    def segments(self, min_obs=1):
        """Wall map in the building frame: [(x0, y0, x1, y1, k, obs)]."""
        out = []
        for i in range(self.n):
            if self.obs[i] < min_obs or self.ext[i, 1] - self.ext[i, 0] < 0.04:
                continue
            a = self.k[i] * HALF_PI
            ca, sa = math.cos(a), math.sin(a)
            c = float(self.x[POSE + i])
            pts = []
            for tau in self.ext[i]:
                mx, my = c * ca - tau * sa, c * sa + tau * ca
                pts.append((mx, my))
            out.append((pts[0][0], pts[0][1], pts[1][0], pts[1][1], int(self.k[i]), int(self.obs[i])))
        return out

    def calibration(self):
        """Learned odometry calibration: wheel distance scale factor and gyro bias [rad/s]."""
        return {"wheel_scale": 1.0 + float(self.x[3]), "gyro_bias_rps": float(self.x[4])}

    def to_sparse_map(self, res=0.04):
        """Occupancy view of the wall lines as a SparseMap (same 16x16 blocks / snapshot / take_diff encoding)."""
        from .sparse_map import MIN_HITS, SparseMap
        sm = SparseMap(resolution_m=res)
        keys = set()
        for x0, y0, x1, y1, _, _ in self.segments():
            m = max(2, int(math.hypot(x1 - x0, y1 - y0) / (0.5 * res)))
            for f in np.linspace(0.0, 1.0, m):
                cx, cy = math.floor((x0 + f * (x1 - x0)) / res), math.floor((y0 + f * (y1 - y0)) / res)
                key = (cx // 16, cy // 16)
                block = sm._block(key)
                j = (cy % 16) * 16 + cx % 16
                block[4][j], block[5][j], block[2][j] = 4.0, MIN_HITS, 4
                keys.add(key)
        sm._export(keys)
        sm.rev += 1
        return sm
