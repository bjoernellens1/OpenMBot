"""Sparse-sensing SLAM prototype: sweep planner, multi-scan assembly and a Rao-Blackwellised grid particle filter.

Sensors: fused odometry (wheels + gyro), ONE forward ultrasonic cone (15 deg half angle) and, optionally,
the quad floor-colour sensor. One echo says little, so the robot stops about every metre and turns on the spot
(`SweepPlanner`): the echoes of a sweep, placed with the odometry of their own timestamps, form one
360 degree "multi-scan" (Beevers and Huang, SLAM with sparse sensing, ICRA 2006) that is matched against
each particle's map as a whole. Short driving stretches become small scans that only update the maps.

`GridSlam` keeps N particles, each a pose plus its own occupancy log-odds grid (Rao-Blackwellisation: the map is
conditioned on the particle's trajectory):
  * motion: odometry deltas (rot1, trans, rot2) with noise proportional to the motion, plus a small yaw random
    walk that lets the cloud follow a gyro bias;
  * measurement: per beam, the occupancy the particle's map holds at the echo surface (3x3 tolerance, over the
    beam cone), with a penalty when the beam would pass through a wall the map already knows;
  * map update: wide-beam inverse sensor model like sparse_map (free evidence inside the cone, occupied arc at
    the range weighted by angle), vectorised over particles and beams, clipped per scan;
  * resampling when the effective sample size falls under N/2, with a little roughening;
  * optional colour prior (`FloorMarks`): the particle's predicted floor colours under the quad spots must
    match the observed ones (a known floor mark pins the pose, a loop closure without data association).
Memory is bounded by construction: every particle owns one dense float32 window of H x W cells
(`bytes_per_particle`); resampling copies the survivors' grids, nothing grows with the drive.
`to_sparse_map` exports a particle's map in the exact block format of `sparse_map.SparseMap`.
"""

import math
from dataclasses import dataclass

import numpy as np

from .model import mbot2_spec
from .sparse_map import BEAM_HALF_RAD, L_CLAMP, MAX_RANGE_M, MIN_HITS, SparseMap

SENSOR_FORWARD_M = mbot2_spec.FRAME["sonar_link"].xyz[0]
SWEEP_RATE_RPS = math.radians(55.0)         # 32 Hz sonar -> 0.58 samples per degree
TWO_PI = 2.0 * math.pi


def wrap(a):
    return (a + math.pi) % TWO_PI - math.pi


# -- sweep planner -------------------------------------------------------------------------------------------
class SweepPlanner:
    """Decides when to stop and turn once around, and what that turn looks like."""

    def __init__(self, distance_m=1.0, min_gap_m=0.3, sigma_m=0.06, sigma_yaw_rad=math.radians(3.0),
                 rate_rps=SWEEP_RATE_RPS, overlap_rad=math.radians(6.0), ramp_s=0.3, step_s=0.1):
        if rate_rps > math.radians(60.0):
            raise ValueError("a sweep faster than 60 deg/s leaves less than 0.5 sonar samples per degree")
        self.distance_m, self.min_gap_m = distance_m, min_gap_m
        self.sigma_m, self.sigma_yaw_rad = sigma_m, sigma_yaw_rad
        self.rate, self.overlap, self.ramp_s, self.step_s = rate_rps, overlap_rad, ramp_s, step_s
        self.travelled = distance_m          # a fresh robot sweeps first: nothing is mapped yet
        self._last = None

    def update(self, pose, sigma_m=0.0, sigma_yaw_rad=0.0):
        """Feed the odometry pose; True when a sweep is due: distance travelled since the last one, or an
        uncertain cloud (position / heading spread) after at least min_gap_m."""
        if self._last is not None:
            self.travelled += math.hypot(pose[0] - self._last[0], pose[1] - self._last[1])
        self._last = pose
        if self.travelled >= self.distance_m:
            return True
        return self.travelled >= self.min_gap_m and (sigma_m > self.sigma_m or sigma_yaw_rad > self.sigma_yaw_rad)

    def profile(self, direction=1.0):
        """(linear, angular, seconds) steps for one in-place turn of 360 deg + overlap: trapezoid with soft ramps."""
        total = TWO_PI + self.overlap
        ramp_n = max(1, round(self.ramp_s / self.step_s))
        out, done = [], 0.0
        while done < total:
            k = len(out)
            w = self.rate * min(1.0, (k + 1) / ramp_n)
            w = min(w, max(self.rate * 0.15, (total - done) / self.step_s))
            out.append((0.0, direction * w, self.step_s))
            done += w * self.step_s
        return out

    def swept(self):
        self.travelled = 0.0


# -- odometry with injected error (simulation) ------------------------------------------------------------------
class DriftOdometry:
    """Dead reckoning from true pose increments with a wheel scale error and a gyro bias: stands in for the
    device odometry in tests and the demo (the arena's own gyro drift is only 0.7 deg/min)."""

    def __init__(self, scale=1.03, gyro_bias_rps=0.004):
        self.scale, self.bias = scale, gyro_bias_rps
        self.pose = None
        self._truth = None
        self._t = 0.0

    def update(self, t, truth):
        if self._truth is None:
            self.pose, self._truth, self._t = tuple(truth), tuple(truth), t
            return self.pose
        dx, dy = truth[0] - self._truth[0], truth[1] - self._truth[1]
        c, s = math.cos(self._truth[2]), math.sin(self._truth[2])
        fwd, left = (dx * c + dy * s) * self.scale, (-dx * s + dy * c) * self.scale
        x, y, yaw = self.pose
        yaw_mid = yaw + 0.5 * wrap(truth[2] - self._truth[2])
        cm, sm = math.cos(yaw_mid), math.sin(yaw_mid)
        self.pose = (x + fwd * cm - left * sm, y + fwd * sm + left * cm,
                     yaw + wrap(truth[2] - self._truth[2]) + self.bias * (t - self._t))
        self._truth, self._t = tuple(truth), t
        return self.pose


# -- floor marks ----------------------------------------------------------------------------------------------
class FloorMarks:
    """Known floor colours: lookup(x, y) -> (r, g, b) in the map frame (e.g. sim_arena.floor_rgb)."""

    def __init__(self, lookup, tol=45.0, penalty=0.8):
        self.lookup, self.tol, self.penalty = lookup, tol, penalty

    def log_weights(self, poses, colors):
        """Per particle: -penalty for every quad spot whose predicted colour differs from the observed one."""
        out = np.zeros(len(poses))
        for n, (x, y, yaw) in enumerate(poses):
            c, s = math.cos(yaw), math.sin(yaw)
            for side, seen in zip(mbot2_spec.QUAD_SPOT_Y, colors):
                px = x + mbot2_spec.QUAD_X * c - side * s
                py = y + mbot2_spec.QUAD_X * s + side * c
                if math.dist(self.lookup(px, py), seen) > self.tol:
                    out[n] -= self.penalty
        return out


@dataclass
class Noise:
    trans_per_m: float = 0.05           # translation noise per metre
    trans_per_rad: float = 0.02         # translation noise per radian turned (m)
    rot_per_rad: float = 0.05           # rotation noise per radian turned
    rot_per_m: float = 0.03             # rotation noise per metre driven (rad)
    yaw_walk: float = 0.01              # yaw random walk (rad / sqrt(s)): lets the cloud follow a gyro bias
    rough_m: float = 0.008              # roughening after resampling
    rough_rad: float = 0.004

    @classmethod
    def none(cls):
        return cls(0, 0, 0, 0, 0, 0, 0)


class GridSlam:
    def __init__(self, particles=100, seed=0, bounds=(-4.5, -4.5, 2.5, 4.5), res=0.04, noise=None, temperature=0.3,
                 weigh_travel=True, floor_marks=None, l_free=0.15, l_occ=3.0, rays=7, min_beams=6, beam_deg=3.0,
                 travel_scan_m=0.5, occ_thresh=0.8):
        self.n, self.res, self.noise = particles, res, noise or Noise()
        self.rng = np.random.default_rng(seed)
        self.temperature, self.weigh_travel, self.floor_marks = temperature, weigh_travel, floor_marks
        self.l_free, self.l_occ, self.min_beams, self.occ_thresh = l_free, l_occ, min_beams, occ_thresh
        self.beam_rad, self.travel_scan_m = math.radians(beam_deg), travel_scan_m
        self.cx0, self.cy0 = math.floor(bounds[0] / res), math.floor(bounds[1] / res)
        self.w = math.ceil(bounds[2] / res) - self.cx0
        self.h = math.ceil(bounds[3] / res) - self.cy0
        self.grids = np.zeros((particles, self.h, self.w), np.float32)
        self.poses = np.zeros((particles, 3))
        self.logw = np.zeros(particles)
        self.offs = np.linspace(-BEAM_HALF_RAD, BEAM_HALF_RAD, rays)
        g = np.exp(-0.5 * (self.offs / (BEAM_HALF_RAD / 2)) ** 2)
        self.fang, self.gocc = np.exp(-0.5 * (self.offs / BEAM_HALF_RAD) ** 2), g / g.sum()
        self.steps = np.arange(1, round(MAX_RANGE_M / res) + 1) * res
        self.best, self.scans, self.resamples = 0, 0, 0
        self._odom = None
        self._t = None
        self._scan = None
        self._sweeping = False

    @property
    def bytes_per_particle(self):
        return self.grids[0].nbytes + self.poses[0].nbytes

    # -- estimate ----------------------------------------------------------------------------------------------
    def weights(self):
        w = np.exp(self.logw - self.logw.max())
        return w / w.sum()

    def pose(self):
        """Weighted mean pose (x, y, yaw) of the cloud."""
        w, p = self.weights(), self.poses
        return float(w @ p[:, 0]), float(w @ p[:, 1]), math.atan2(float(w @ np.sin(p[:, 2])), float(w @ np.cos(p[:, 2])))

    def spread(self):
        """(position std m, yaw std rad) of the weighted cloud."""
        w, p, m = self.weights(), self.poses, self.pose()
        pos = math.sqrt(float(w @ ((p[:, 0] - m[0]) ** 2 + (p[:, 1] - m[1]) ** 2)))
        yaw = math.sqrt(float(w @ wrap(p[:, 2] - m[2]) ** 2))
        return pos, yaw

    def neff(self):
        return 1.0 / float(np.sum(self.weights() ** 2))

    # -- input -------------------------------------------------------------------------------------------------
    def begin_sweep(self):
        self._close_scan()
        self._sweeping = True

    def end_sweep(self):
        self._close_scan(weigh=True)
        self._sweeping = False

    def add_sample(self, t, odom_pose, range_m):
        """One sonar sample (device time t, odometry pose of the robot reference point, range or None)."""
        self._move(t, odom_pose)
        if self._scan is None:
            self._scan = {"origin": odom_pose, "start": self.poses.copy(), "beams": [], "last": None, "sweep": self._sweeping,
                          "path": 0.0}
        sc = self._scan
        x, y, yaw = odom_pose
        last = sc["last"]
        if last is not None:
            sc["path"] += math.hypot(x - last[0], y - last[1])
            if abs(wrap(yaw - last[2])) < self.beam_rad and math.hypot(x - last[0], y - last[1]) < 0.04:
                return
        sc["last"] = odom_pose
        ox, oy, oyaw = sc["origin"]
        c, s = math.cos(oyaw), math.sin(oyaw)
        sx, sy = x + SENSOR_FORWARD_M * math.cos(yaw) - ox, y + SENSOR_FORWARD_M * math.sin(yaw) - oy
        r = float("nan") if range_m is None else float(range_m)
        sc["beams"].append((sx * c + sy * s, -sx * s + sy * c, wrap(yaw - oyaw), r))
        if not self._sweeping and (sc["path"] >= self.travel_scan_m or len(sc["beams"]) >= 60):
            self._close_scan()

    def update_colors(self, colors):
        """Four floor colours (r, g, b) under the quad sensor, at the current odometry pose."""
        if self.floor_marks is None or self._odom is None:
            return
        self.logw += self.floor_marks.log_weights(self.poses, colors)
        self._normalise()
        if self.neff() < self.n / 2:
            self._resample()

    # -- motion ------------------------------------------------------------------------------------------------
    def _move(self, t, odom):
        if self._odom is not None:
            dx, dy = odom[0] - self._odom[0], odom[1] - self._odom[1]
            trans = math.hypot(dx, dy)
            rot1 = wrap(math.atan2(dy, dx) - self._odom[2]) if trans > 1e-4 else 0.0
            rot2 = wrap(odom[2] - self._odom[2] - rot1)
            if abs(rot1) > math.pi / 2:                       # reversing: express as a negative translation
                trans, rot1 = -trans, wrap(rot1 + math.pi)
                rot2 = wrap(odom[2] - self._odom[2] - rot1 - math.pi)
            nz, rng, n = self.noise, self.rng, self.n
            turned = abs(rot1) + abs(rot2)
            st = nz.trans_per_m * abs(trans) + nz.trans_per_rad * turned
            sr = nz.rot_per_rad * turned + nz.rot_per_m * abs(trans) + nz.yaw_walk * math.sqrt(max(t - self._t, 0.0))
            a1 = rot1 + rng.normal(0, sr, n) if sr else np.full(n, rot1)
            d = trans + rng.normal(0, st, n) if st else np.full(n, trans)
            a2 = rot2 + rng.normal(0, sr, n) if sr else np.full(n, rot2)
            th = self.poses[:, 2] + a1
            self.poses[:, 0] += d * np.cos(th)
            self.poses[:, 1] += d * np.sin(th)
            self.poses[:, 2] = wrap(th + a2)
        self._odom, self._t = odom, t

    # -- scans -------------------------------------------------------------------------------------------------
    def _close_scan(self, weigh=False):
        sc, self._scan = self._scan, None
        if sc is None or len(sc["beams"]) < self.min_beams:
            return
        lx, ly, lh, r = np.array(sc["beams"]).T
        p0 = sc["start"]
        c, s = np.cos(p0[:, 2])[:, None], np.sin(p0[:, 2])[:, None]
        wx, wy = p0[:, 0:1] + c * lx - s * ly, p0[:, 1:2] + s * lx + c * ly
        wh = p0[:, 2:3] + lh
        if weigh or (self.weigh_travel and not sc["sweep"]):
            self.logw += self.temperature * self._loglik(wx, wy, wh, r)
            self._normalise()
        self._integrate(wx, wy, wh, r)
        self.scans += 1
        if self.neff() < self.n / 2:
            self._resample()

    def _cells(self, x, y):
        return np.floor(x / self.res).astype(np.int64) - self.cx0, np.floor(y / self.res).astype(np.int64) - self.cy0

    def _predict(self, wx, wy, wh, chunk=10):
        """Echo range each particle's map predicts for every beam: nearest occupied cell inside the cone
        (inf where the map holds none) -- the same nearest-surface rule the sonar follows."""
        out = np.full(wx.shape, np.inf)
        for c0 in range(0, self.n, chunk):
            sl = slice(c0, min(self.n, c0 + chunk))
            ang = wh[sl, :, None] + self.offs
            ix, iy = self._cells(wx[sl, :, None, None] + np.cos(ang)[..., None] * self.steps,
                                 wy[sl, :, None, None] + np.sin(ang)[..., None] * self.steps)
            ok = (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
            l = self.grids[sl][np.arange(sl.stop - sl.start)[:, None, None, None], np.clip(iy, 0, self.h - 1), np.clip(ix, 0, self.w - 1)]
            occ = ok & (l > self.occ_thresh)
            first = np.where(occ.any(axis=3), self.steps[occ.argmax(axis=3)], np.inf)
            out[sl] = first.min(axis=2)
        return out

    def _loglik(self, wx, wy, wh, r):
        """Log-likelihood per particle of a scan (N x B beam poses) against that particle's own map: Gaussian on
        the difference between the echo and the range the map predicts, in a mixture with a uniform outlier term."""
        if not np.any(self.grids > self.occ_thresh):
            return np.zeros(self.n)
        pred = self._predict(wx, wy, wh)
        hit = np.isfinite(r)[None, :]
        sig = 0.04 + 0.03 * np.where(hit, r[None, :], MAX_RANGE_M)
        known = np.isfinite(pred)
        diff = np.where(hit & known, np.nan_to_num(r)[None, :] - pred, 0.0)
        lik = np.where(hit & known, 0.85 * np.exp(-0.5 * (diff / sig) ** 2) + 0.15 / MAX_RANGE_M * 0.3, 0.15 / MAX_RANGE_M * 0.3 + 0.05)
        lik = np.where(~hit & known & (pred < MAX_RANGE_M - 0.1), 0.02, lik)
        return np.log(lik).sum(axis=1)

    def _integrate(self, wx, wy, wh, r, chunk=10):
        """Wide-beam inverse sensor model for all particles: free along the cone, occupied arc at the range."""
        hit = np.isfinite(r)
        rr = np.where(hit, r, MAX_RANGE_M)
        tol = 0.03 + 0.01 * rr
        lf = np.where(hit, self.l_free, 0.1)                                # B
        lo = self.l_occ / (1.0 + (rr / 3.0) ** 2)
        hw, size = self.h * self.w, self.h * self.w
        for c0 in range(0, self.n, chunk):
            sl = slice(c0, min(self.n, c0 + chunk))
            n = sl.stop - sl.start
            ang = wh[sl, :, None] + self.offs                               # n x B x K
            ca, sa = np.cos(ang), np.sin(ang)
            px = wx[sl, :, None, None] + ca[..., None] * self.steps
            py = wy[sl, :, None, None] + sa[..., None] * self.steps
            free = self.steps < (rr - tol)[None, :, None, None]
            ix, iy = self._cells(px, py)
            ok = free & (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
            base = np.arange(n)[:, None, None, None] * size
            wgt = np.broadcast_to((-lf[:, None] * self.fang)[None, :, :, None], ok.shape)
            delta = np.bincount((base + iy * self.w + ix)[ok], weights=wgt[ok], minlength=n * size)
            # occupied arc at the range (hits only), spread over the cone by the angular Gaussian
            ex, ey = wx[sl, hit, None] + rr[hit][None, :, None] * ca[:, hit], wy[sl, hit, None] + rr[hit][None, :, None] * sa[:, hit]
            jx, jy = self._cells(ex, ey)
            ok2 = (jx >= 0) & (jx < self.w) & (jy >= 0) & (jy < self.h)
            base2 = np.arange(n)[:, None, None] * size
            w2 = np.broadcast_to((lo[hit][:, None] * self.gocc)[None], ok2.shape)
            occ = np.bincount((base2 + jy * self.w + jx)[ok2], weights=w2[ok2], minlength=n * size)
            d = np.clip(delta + occ, -1.0, 1.5).reshape(n, self.h, self.w)
            self.grids[sl] = np.clip(self.grids[sl] + d, -L_CLAMP, L_CLAMP)

    # -- resampling --------------------------------------------------------------------------------------------
    def _normalise(self):
        self.logw -= self.logw.max()
        self.logw -= math.log(np.exp(self.logw).sum())
        self.best = int(np.argmax(self.logw))

    def _resample(self):
        w = self.weights()
        idx = np.searchsorted(np.cumsum(w), (self.rng.random() + np.arange(self.n)) / self.n)
        idx = np.minimum(idx, self.n - 1)
        self.poses, self.grids = self.poses[idx], self.grids[idx]
        if self._scan is not None:
            self._scan["start"] = self._scan["start"][idx]
        nz = self.noise
        if nz.rough_m:
            self.poses[:, :2] += self.rng.normal(0, nz.rough_m, (self.n, 2))
            self.poses[:, 2] = wrap(self.poses[:, 2] + self.rng.normal(0, nz.rough_rad, self.n))
        self.logw[:] = -math.log(self.n)
        self.best = int(np.argmax(idx == self.best))        # a survivor of the best particle
        self.resamples += 1

    # -- output ------------------------------------------------------------------------------------------------
    def to_sparse_map(self, index=None):
        """The map of one particle (default: the best) as a sparse_map.SparseMap in the same 16x16 block format,
        so `.snapshot()` / `.take_diff()` can feed the existing 3D teleop view unchanged."""
        l = self.grids[self.best if index is None else index]
        sm = SparseMap(resolution_m=self.res)
        b = 16
        bx0, by0 = self.cx0 // b, self.cy0 // b
        nbx, nby = (self.cx0 + self.w - 1) // b - bx0 + 1, (self.cy0 + self.h - 1) // b - by0 + 1
        pad = np.zeros((nby * b, nbx * b), np.float32)
        oy, ox = self.cy0 - by0 * b, self.cx0 - bx0 * b
        pad[oy:oy + self.h, ox:ox + self.w] = l
        keys = set()
        for j in range(nby):
            for i in range(nbx):
                tile = pad[j * b:(j + 1) * b, i * b:(i + 1) * b].reshape(-1)
                if not np.any(np.abs(tile) > 0.05):
                    continue
                block = sm._block((bx0 + i, by0 + j))
                block[4][:] = tile
                block[5][:] = np.where(tile > 0.5, MIN_HITS, 0)
                block[2][:] = np.where(np.abs(tile) > 0.05, 4, 0)
                keys.add((bx0 + i, by0 + j))
        sm._export(keys)
        sm.rev += 1
        return sm
