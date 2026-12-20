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
  * improved proposal (as in GMapping): before a multi-scan weighs the particles, every particle's pose is
    refined by a small coarse-to-fine correlative search over x / y / yaw against the likelihood field of its OWN
    map, so the weights compare well aligned particles instead of rewarding lucky noise;
  * resampling when the effective sample size falls under N/2, with a little roughening; a collapse (N_eff under
    N/10) triples the roughening so the cloud can find its way back (recovery rule);
  * optional colour prior (`FloorMarks`), gated: used only when one mark colour is seen and the cloud is near it.
Maps are 16 x 16 cell blocks in one shared pool; a particle holds a table of block slots, resampling shares
blocks between survivors (reference counted) and a particle copies a block only when it writes into a shared one
(copy-on-write), so memory scales with the explored area and the history the particles really differ in
(`memory()`). `to_sparse_map` exports a particle's map in the exact block format of `sparse_map.SparseMap`.
"""

import math
from collections.abc import Mapping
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
    """Known floor colours: lookup(x, y) -> (r, g, b) in the map frame (e.g. sim_arena.floor_rgb).

    Conservative prior: it only acts when (1) at least one quad spot sees a mark (a colour away from the plain floor,
    so "no mark seen" never penalises anybody), (2) all marks seen share one colour (identity unambiguous), (3) the
    cloud is compact (position std <= gate_m) and (4) at least min_mass of it already predicts exactly the observed
    colours, i.e. the mark is within the cloud's reach. Otherwise it stays silent: a wrong prior pulls a good cloud off."""

    def __init__(self, lookup, tol=45.0, penalty=0.8, gate_m=0.35, min_mass=0.05):
        self.lookup, self.tol, self.penalty, self.gate_m, self.min_mass = lookup, tol, penalty, gate_m, min_mass
        self.base = lookup(1e6, 1e6)                  # the plain floor colour

    def mismatches(self, poses, colors):
        """Per particle: the number of quad spots whose predicted colour differs from the observed one."""
        out = np.zeros(len(poses))
        for n, (x, y, yaw) in enumerate(poses):
            c, s = math.cos(yaw), math.sin(yaw)
            for side, seen in zip(mbot2_spec.QUAD_SPOT_Y, colors):
                px = x + mbot2_spec.QUAD_X * c - side * s
                py = y + mbot2_spec.QUAD_X * s + side * c
                if math.dist(self.lookup(px, py), seen) > self.tol:
                    out[n] += 1
        return out

    def gate(self, poses, colors, w):
        """True when the prior may be applied to a cloud (poses N x 3, weights w) that observed `colors`."""
        marks = [c for c in colors if math.dist(c, self.base) > self.tol]
        if not marks or any(math.dist(c, marks[0]) > self.tol for c in marks):
            return False
        m = w @ poses[:, :2]
        if math.sqrt(float(w @ np.sum((poses[:, :2] - m) ** 2, axis=1))) > self.gate_m:
            return False
        return float(w[self.mismatches(poses, colors) == 0].sum()) >= self.min_mass

    def log_weights(self, poses, colors, w=None):
        """Per particle: -penalty for every quad spot whose predicted colour differs from the observed one, or
        zeros when the gate is closed (w: the cloud weights, default uniform)."""
        poses = np.asarray(poses)
        w = np.full(len(poses), 1.0 / len(poses)) if w is None else w
        if not self.gate(poses, colors, w):
            return np.zeros(len(poses))
        return -self.penalty * self.mismatches(poses, colors)


@dataclass
class Noise:
    trans_per_m: float = 0.05           # translation noise per metre
    trans_per_rad: float = 0.02         # translation noise per radian turned (m)
    rot_per_rad: float = 0.05           # rotation noise per radian turned
    rot_per_m: float = 0.03             # rotation noise per metre driven (rad)
    yaw_walk: float = 0.01              # yaw random walk (rad / sqrt(s)): lets the cloud follow a gyro bias
    rough_m: float = 0.008              # roughening after resampling
    rough_rad: float = 0.004
    scale_prior: float = 0.03           # odometry scale error carried per particle: initial std ...
    bias_prior: float = 0.003           # ... and gyro bias (rad/s) std; both are estimated by the filter
    scale_rough: float = 0.002          # their roughening after resampling
    bias_rough: float = 0.0003

    @classmethod
    def none(cls):
        return cls(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)


BLOCK = 16
BLOCK_CELLS = BLOCK * BLOCK
ZERO = 0                                    # pool slot 0: the shared, never written empty block
_PINNED = 1 << 40                           # its reference count: always "shared"


class GridSlam:
    def __init__(self, particles=100, seed=0, bounds=(-4.5, -4.5, 2.5, 4.5), res=0.04, noise=None, temperature=0.3,
                 weigh_travel=True, floor_marks=None, l_free=0.15, l_occ=3.0, rays=7, min_beams=6, beam_deg=3.0,
                 travel_scan_m=0.5, occ_thresh=0.8, keep_neff=0.3, match=True, match_margin=0.0,
                 match_xy_m=0.03, match_yaw_deg=6.0, match_prior=3.0, turn_scan_deg=None,
                 sonar_offset=(SENSOR_FORWARD_M, 0.0), beam_half_rad=BEAM_HALF_RAD,
                 max_range_m=MAX_RANGE_M, range_noise_m=0.04):
        self.n, self.res, self.noise = particles, res, noise or Noise()
        self.rng = np.random.default_rng(seed)
        self.temperature, self.weigh_travel, self.floor_marks = temperature, weigh_travel, floor_marks
        self.l_free, self.l_occ, self.min_beams, self.occ_thresh = l_free, l_occ, min_beams, occ_thresh
        self.beam_rad, self.travel_scan_m = math.radians(beam_deg), travel_scan_m
        self.turn_scan = None if turn_scan_deg is None else math.radians(turn_scan_deg)
        self.sonar_offset = sonar_offset
        self.max_range_m = max_range_m
        self.range_noise_m = range_noise_m
        self.keep_neff, self.match_margin = keep_neff, match_margin
        self.match_arc = [1, 3, 5] if rays == 7 else list(range(rays))
        self.match, self.match_xy, self.match_yaw, self.match_prior = match, match_xy_m, math.radians(match_yaw_deg), match_prior
        cx0, cy0 = math.floor(bounds[0] / res), math.floor(bounds[1] / res)
        self.bx0, self.by0 = cx0 // BLOCK, cy0 // BLOCK                 # block table window (cells outside it are not mapped)
        self.nbx = (math.ceil(bounds[2] / res) - 1) // BLOCK - self.bx0 + 1
        self.nby = (math.ceil(bounds[3] / res) - 1) // BLOCK - self.by0 + 1
        self.tab = np.zeros((particles, self.nby, self.nbx), np.int32)  # block slot per particle and block (0 = empty)
        self.pool = np.zeros((max(64, 4 * particles), BLOCK, BLOCK), np.float32)
        self.refs = np.zeros(len(self.pool), np.int64)
        self.refs[ZERO] = _PINNED
        self.poses = np.zeros((particles, 3))
        self.scale = 1.0 + self.rng.normal(0, self.noise.scale_prior, particles)     # per-particle odometry error model
        self.bias = self.rng.normal(0, self.noise.bias_prior, particles)
        self.logw = np.zeros(particles)
        self.offs = np.linspace(-beam_half_rad, beam_half_rad, rays)
        g = np.exp(-0.5 * (self.offs / (beam_half_rad / 2)) ** 2)
        self.fang, self.gocc = np.exp(-0.5 * (self.offs / beam_half_rad) ** 2), g / g.sum()
        self.steps = np.arange(1, round(max_range_m / res) + 1) * res
        k = np.arange(-3, 4)
        self.stamp = (k[None, :] * np.ones((7, 1), int), k[:, None] * np.ones((1, 7), int),
                      np.exp(-0.5 * ((k[None, :] ** 2 + k[:, None] ** 2) / 1.5 ** 2)))   # likelihood-field kernel (6 cm)
        self.best, self.scans, self.resamples, self.recoveries, self.matched = 0, 0, 0, 0, 0
        self._odom = None
        self._t = None
        self._scan = None
        self._sweeping = False
        self._last_impact_obstacle_s = None

    # -- memory --------------------------------------------------------------------------------------------------
    def memory(self):
        """Bytes held: the block pool in use, the tables and the poses; `dense_equivalent` is what the same maps
        would take as one dense window per particle; `shared` the fraction of block references that are shared."""
        used = int(np.count_nonzero(self.refs[1:] > 0))
        refs = int(np.count_nonzero(self.tab))
        fixed = self.tab.nbytes + self.poses.nbytes + self.logw.nbytes
        total = used * BLOCK_CELLS * 4 + fixed
        return {"blocks": used, "block_refs": refs, "total": total, "per_particle": total / self.n,
                "dense_per_particle": self.nbx * self.nby * BLOCK_CELLS * 4 + 3 * 8,
                "shared": 1.0 - used / refs if refs else 0.0}

    @property
    def bytes_per_particle(self):
        return self.memory()["per_particle"]

    def _alloc(self, k):
        free = np.flatnonzero(self.refs[1:] == 0) + 1
        if len(free) < k:
            cap = max(2 * len(self.pool), len(self.pool) + k - len(free))
            self.pool = np.concatenate([self.pool, np.zeros((cap - len(self.pool), BLOCK, BLOCK), np.float32)])
            self.refs = np.concatenate([self.refs, np.zeros(cap - len(self.refs), np.int64)])
            free = np.flatnonzero(self.refs[1:] == 0) + 1
        return free[:k]

    def _read(self, pn, cx, cy):
        """Log-odds of absolute cells (cx, cy) in the maps of particles pn (broadcast arrays), and the in-window mask."""
        bx, by = (cx >> 4) - self.bx0, (cy >> 4) - self.by0
        ok = (bx >= 0) & (bx < self.nbx) & (by >= 0) & (by < self.nby)
        index = np.where(ok, by * self.nbx + bx, 0)
        slot = self.tab.reshape(self.n, -1)[pn, index]
        return np.where(ok, self.pool[slot, cy & 15, cx & 15], 0.0), ok

    def _own(self, pid, bx, by):
        """Copy-on-write: make the blocks (particle pid, block bx, by) private to their particle (arrays of pairs)."""
        old = self.tab[pid, by, bx]
        need = self.refs[old] > 1
        if need.any():
            slots = self._alloc(int(need.sum()))
            self.pool[slots] = self.pool[old[need]]
            np.subtract.at(self.refs, old[need], 1)
            self.refs[slots] = 1
            self.tab[pid[need], by[need], bx[need]] = slots

    def particle_grid(self, index):
        """Dense (rows = cell y, cols = cell x) log-odds of one particle over its table window, origin cell (bx0*16, by0*16)."""
        return self.pool[self.tab[index]].transpose(0, 2, 1, 3).reshape(self.nby * BLOCK, self.nbx * BLOCK)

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

    def add_sample(self, t, odom_pose, range_m, sonar_offset=None):
        """One sonar sample (device time t, odometry pose of the robot reference point, range or None)."""
        self._move(t, odom_pose)
        if self._scan is None:
            self._scan = {"origin": odom_pose, "start": self.poses.copy(), "beams": [], "last": None, "sweep": self._sweeping,
                          "path": 0.0}
        sc = self._scan
        x, y, yaw = odom_pose
        last = sc["last"]
        if last is not None:
            baseline = math.hypot(x - last[0], y - last[1])
            sc["path"] += baseline
            if abs(wrap(yaw - last[2])) < self.beam_rad and baseline < 0.04:
                return
        sc["last"] = odom_pose
        ox, oy, oyaw = sc["origin"]
        c, s = math.cos(oyaw), math.sin(oyaw)
        forward, left = self.sonar_offset if sonar_offset is None else sonar_offset
        cy, sy = math.cos(yaw), math.sin(yaw)
        sx, sy = x + forward * cy - left * sy - ox, y + forward * sy + left * cy - oy
        r = float("nan") if range_m is None else float(range_m)
        sc["beams"].append((sx * c + sy * s, -sx * s + sy * c, wrap(yaw - oyaw), r))
        turned = self.turn_scan is not None and abs(wrap(yaw - oyaw)) >= self.turn_scan
        if not self._sweeping and (sc["path"] >= self.travel_scan_m or turned or len(sc["beams"]) >= 60):
            self._close_scan()

    def update_colors(self, colors):
        """Four floor colours (r, g, b) under the quad sensor, at the current odometry pose."""
        if self.floor_marks is None or self._odom is None:
            return
        lw = self.floor_marks.log_weights(self.poses, colors, self.weights())
        if not lw.any():
            return
        self.logw += lw
        self._normalise()
        if self.neff() < self.n / 2:
            self._resample()

    def observe_impact_event(
        self,
        event,
        *,
        min_confidence=0.60,
        occ_log_odds=0.85,
        pos_inflate_m=0.05,
        yaw_inflate_rad=0.10,
        refractory_s=0.20,
        now_s=None,
    ):
        """Apply a fail-closed, bounded particle-filter response to a 6D impact event.

        Supports both explicit H7 event dicts/objects (``detected``, ``slam_action`` in
        ``{"add_obstacle_evidence", "inflate_pose_uncertainty", "ignore"}``,
        ``confidence``, ``contact_xyz_body_m``, ``linear_impulse_ns``,
        ``angular_impulse_nms``, optional ``event_time_s``) and direct outputs from
        :mod:`openmbot.impact_estimators` / :mod:`openmbot.impact_h0_variants` /
        :mod:`openmbot.impact_6d`.

        - ``add_obstacle_evidence``: stamps bounded occupied log-odds evidence at the
          particle-projected world contact cell using copy-on-write ``_own()``, subject
          to a refractory cooldown (``refractory_s``) when timestamps are supplied.
        - ``inflate_pose_uncertainty``: NEVER writes to the map; applies bounded
          zero-mean Gaussian pose roughening so ``spread()`` increases and can trigger
          ``SweepPlanner.update()`` to re-localize.
        - Anything ignored, below ``min_confidence``, missing required fields, or
          containing non-finite scalars fails cleanly closed with zero mutations.
        """
        min_confidence = float(min_confidence)
        occ_log_odds = float(occ_log_odds)
        pos_inflate_m = float(pos_inflate_m)
        yaw_inflate_rad = float(yaw_inflate_rad)
        refractory_s = float(refractory_s)
        if (
            not math.isfinite(min_confidence) or not (0.0 <= min_confidence <= 1.0)
            or not math.isfinite(occ_log_odds) or occ_log_odds < 0.0
            or not math.isfinite(pos_inflate_m) or pos_inflate_m < 0.0
            or not math.isfinite(yaw_inflate_rad) or yaw_inflate_rad < 0.0
            or not math.isfinite(refractory_s) or refractory_s < 0.0
        ):
            raise ValueError("impact observation tuning parameters must be finite and non-negative")

        ts = None
        if now_s is not None:
            try:
                ts = float(now_s)
            except (TypeError, ValueError):
                return {"applied": False, "action": "ignore", "reason": "invalid_time", "cells_updated": 0}
            if not math.isfinite(ts):
                return {"applied": False, "action": "ignore", "reason": "non_finite_time", "cells_updated": 0}

        parsed, reason = _parse_impact_event(event, min_confidence=min_confidence)
        if parsed is None:
            return {"applied": False, "action": "ignore", "reason": reason, "cells_updated": 0}

        if ts is None:
            ts = parsed["event_time_s"]

        action = parsed["action"]
        conf = parsed["confidence"]

        if action == "add_obstacle_evidence":
            pt_xy = parsed["contact_xy_body_m"]
            if pt_xy is None:
                return {"applied": False, "action": "ignore", "reason": "missing_contact_point", "cells_updated": 0}

            if (
                ts is not None
                and refractory_s > 0.0
                and self._last_impact_obstacle_s is not None
                and 0.0 <= (ts - self._last_impact_obstacle_s) < refractory_s
            ):
                return {"applied": False, "action": "ignore", "reason": "refractory_cooldown", "cells_updated": 0}

            cx_b, cy_b = pt_xy
            c = np.cos(self.poses[:, 2])
            s = np.sin(self.poses[:, 2])
            wx = self.poses[:, 0] + c * cx_b - s * cy_b
            wy = self.poses[:, 1] + s * cx_b + c * cy_b
            cx, cy = self._cells(wx, wy)
            ok = self._inside(cx, cy)
            pid_ok = np.flatnonzero(ok)
            if not len(pid_ok):
                return {"applied": False, "action": "ignore", "reason": "out_of_bounds", "cells_updated": 0}

            cx_ok, cy_ok = cx[pid_ok], cy[pid_ok]
            bx_ok, by_ok = (cx_ok >> 4) - self.bx0, (cy_ok >> 4) - self.by0
            # Each pid_ok entry is unique, so (pid_ok, bx_ok, by_ok) pairs are unique for _own().
            self._own(pid_ok, bx_ok, by_ok)
            delta = float(min(0.85, occ_log_odds * conf))
            if delta > 0.0:
                slots = self.tab[pid_ok, by_ok, bx_ok]
                ly, lx = cy_ok & 15, cx_ok & 15
                self.pool[slots, ly, lx] = np.clip(self.pool[slots, ly, lx] + delta, -L_CLAMP, L_CLAMP)

            if ts is not None:
                self._last_impact_obstacle_s = ts

            w = self.weights()
            wx_mean = float(w @ wx)
            wy_mean = float(w @ wy)
            return {
                "applied": True,
                "action": "add_obstacle_evidence",
                "cells_updated": int(len(pid_ok)),
                "delta_log_odds": delta,
                "world_contact_xy_mean": (wx_mean, wy_mean),
            }

        # action == "inflate_pose_uncertainty": NEVER write to the map; roughen poses only.
        pos_std = min(0.08, pos_inflate_m * conf)
        yaw_std = min(0.15, yaw_inflate_rad * conf)
        if pos_std > 0.0:
            dxy = self.rng.normal(0.0, pos_std, (self.n, 2))
            if self.n > 1:
                dxy -= dxy.mean(axis=0, keepdims=True)
            self.poses[:, 0:2] += dxy
        if yaw_std > 0.0:
            dyaw = self.rng.normal(0.0, yaw_std, self.n)
            if self.n > 1:
                dyaw -= dyaw.mean()
            self.poses[:, 2] = wrap(self.poses[:, 2] + dyaw)
        return {
            "applied": True,
            "action": "inflate_pose_uncertainty",
            "cells_updated": 0,
            "spread_after": self.spread(),
        }

    # -- motion ------------------------------------------------------------------------------------------------
    def _move(self, t, odom):
        if self._odom is not None:
            dx, dy = odom[0] - self._odom[0], odom[1] - self._odom[1]
            trans = math.hypot(dx, dy)
            rot1 = wrap(math.atan2(dy, dx) - self._odom[2]) if trans > 1e-4 else 0.0
            if abs(rot1) > math.pi / 2:                       # reversing: express as a negative translation
                trans, rot1 = -trans, wrap(rot1 + math.pi)
            rot2 = wrap(odom[2] - self._odom[2] - rot1)
            nz, rng, n = self.noise, self.rng, self.n
            turned = abs(rot1) + abs(rot2)
            st = nz.trans_per_m * abs(trans) + nz.trans_per_rad * turned
            sr = nz.rot_per_rad * turned + nz.rot_per_m * abs(trans) + nz.yaw_walk * math.sqrt(max(t - self._t, 0.0))
            a1 = rot1 + rng.normal(0, sr, n) if sr else np.full(n, rot1)
            d = trans + rng.normal(0, st, n) if st else np.full(n, trans)
            a2 = rot2 + rng.normal(0, sr, n) if sr else np.full(n, rot2)
            dt = max(t - self._t, 0.0)
            a2 = a2 - self.bias * dt                          # the particle's own gyro bias estimate ...
            d = d / self.scale                                # ... and wheel scale estimate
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
        weighing = weigh or (self.weigh_travel and not sc["sweep"])
        beams = lambda q: ((q[:, 0:1] + np.cos(q[:, 2])[:, None] * lx - np.sin(q[:, 2])[:, None] * ly),
                           (q[:, 1:2] + np.sin(q[:, 2])[:, None] * lx + np.cos(q[:, 2])[:, None] * ly), q[:, 2:3] + lh)
        wx, wy, wh = beams(p0)
        if weighing:
            ll = self._loglik(wx, wy, wh, r)
            if self.match:
                p1 = self._match_scan(p0, lx, ly, lh, r)
                moved = np.any(p1 != p0, axis=1)
                if moved.any():
                    ll1 = self._loglik(*beams(p1), r)
                    better = moved & (ll1 > ll + self.match_margin)          # take the matched pose only where it explains the scan better
                    self._shift(better, p0, p1)
                    p0 = np.where(better[:, None], p1, p0)
                    ll = np.where(better, ll1, ll)
                    self.matched += int(better.sum())
                    wx, wy, wh = beams(p0)
            self._weigh(ll)
        self._integrate(wx, wy, wh, r)
        self.scans += 1
        if self.neff() < self.n / 2:
            self._resample()

    def _weigh(self, loglik):
        """Add a tempered scan log-likelihood. Beams are correlated and the likelihood very peaked, so the temperature
        (at most `temperature`) is lowered until the cloud keeps keep_neff * N effective particles: one scan may
        not wipe out the hypotheses that a later scan could still prefer."""
        lo, hi = 0.0, self.temperature
        base = self.logw
        def neff(t):
            w = np.exp(base + t * loglik - (base + t * loglik).max())
            return w.sum() ** 2 / (w ** 2).sum()
        if neff(hi) < self.keep_neff * self.n:
            for _ in range(12):
                mid = 0.5 * (lo + hi)
                lo, hi = (mid, hi) if neff(mid) >= self.keep_neff * self.n else (lo, mid)
            t = lo
        else:
            t = hi
        self.logw = base + t * loglik
        self._normalise()

    def _cells(self, x, y):
        return np.floor(x / self.res).astype(np.int64), np.floor(y / self.res).astype(np.int64)

    # -- scan-to-map matching (improved proposal) -------------------------------------------------------------------
    def _field(self, index):
        """Likelihood field of one particle's map: Gaussian-smoothed (6 cm) occupied cells, 0..1, over the table window."""
        g = self.particle_grid(index)
        iy, ix = np.nonzero(g > self.occ_thresh)
        h, w = g.shape
        if len(iy) < 12:
            return None
        sx, sy, sw = self.stamp
        fy, fx = (iy[:, None, None] + sy).ravel(), (ix[:, None, None] + sx).ravel()
        ok = (fy >= 0) & (fy < h) & (fx >= 0) & (fx < w)
        ev = np.minimum(g[iy, ix], 3.0)[:, None, None] / 3.0                 # more evidence, more weight
        f = np.bincount((fy * w + fx)[ok], weights=(ev * sw).ravel()[ok], minlength=h * w)
        return np.minimum(f, 1.0).reshape(h, w)

    def _search(self, field, p0, ex, ey, dx, dy, dyaw, rxy, ryaw):
        """Score of every (dx, dy, dyaw) candidate (arrays): summed field value at the shifted scan endpoints (ex, ey in the
        scan frame) minus a prior that keeps the unshifted pose on ties."""
        ang = p0[2] + dyaw
        c, s = np.cos(ang)[:, None, None], np.sin(ang)[:, None, None]
        x = p0[0] + dx[:, None, None] + c * ex
        x -= s * ey
        x /= self.res
        cx = np.floor(x, out=x).astype(np.int64)
        cx -= self.bx0 * BLOCK
        del x
        y = p0[1] + dy[:, None, None] + s * ex
        y += c * ey
        y /= self.res
        cy = np.floor(y, out=y).astype(np.int64)
        cy -= self.by0 * BLOCK
        del y
        h, w = field.shape
        outside = (cx < 0) | (cx >= w) | (cy < 0) | (cy >= h)
        index = cy * w + cx
        index[outside] = 0
        evidence = field.ravel()[index]
        evidence[outside] = 0.0
        val = evidence.max(axis=2).sum(axis=1)
        return val - self.match_prior * ((dx ** 2 + dy ** 2) / rxy ** 2 + (dyaw / ryaw) ** 2)

    def _match_scan(self, p0, lx, ly, lh, r):
        """Candidate start poses: every particle's coarse-to-fine correlative search against its own map around the
        scan's start pose (p0 where the map holds too little to match)."""
        hit = np.isfinite(r)
        if hit.sum() < 12:
            return p0
        ang = lh[hit][:, None] + self.offs[self.match_arc]                  # the echo's range arc across the cone
        ex, ey = lx[hit][:, None] + r[hit][:, None] * np.cos(ang), ly[hit][:, None] + r[hit][:, None] * np.sin(ang)
        out = p0.copy()
        rxy, ryaw = self.match_xy, self.match_yaw
        stages = ((rxy, rxy / 3, ryaw, ryaw / 3), (rxy / 3, rxy / 6, ryaw / 3, ryaw / 6))
        cache = {}
        for n in range(self.n):
            key = self.tab[n].tobytes()
            if key not in cache:
                cache[key] = self._field(n)
            field = cache[key]
            if field is None:
                continue
            best = np.zeros(3)
            for span_xy, step_xy, span_yaw, step_yaw in stages:
                kx = np.arange(-round(span_xy / step_xy), round(span_xy / step_xy) + 1) * step_xy
                kt = np.arange(-round(span_yaw / step_yaw), round(span_yaw / step_yaw) + 1) * step_yaw
                gx, gy, gt = np.meshgrid(kx + best[0], kx + best[1], kt + best[2], indexing="ij")
                gx, gy, gt = gx.ravel(), gy.ravel(), gt.ravel()
                sc = self._search(field, p0[n], ex, ey, gx, gy, gt, rxy, ryaw)
                k = int(np.argmax(sc))
                best = np.array([gx[k], gy[k], gt[k]])
            out[n] = [p0[n, 0] + best[0], p0[n, 1] + best[1], wrap(p0[n, 2] + best[2])]
        return out

    def _shift(self, keep, p0, p1):
        """Move the particles in `keep` from their scan start poses p0 to the matched ones p1; their current poses follow rigidly."""
        for n in np.flatnonzero(keep):
            dth = wrap(p1[n, 2] - p0[n, 2])
            rel = self.poses[n, :2] - p0[n, :2]
            c, s = math.cos(dth), math.sin(dth)
            self.poses[n, 0] += p1[n, 0] - p0[n, 0] + (c - 1) * rel[0] - s * rel[1]
            self.poses[n, 1] += p1[n, 1] - p0[n, 1] + s * rel[0] + (c - 1) * rel[1]
            self.poses[n, 2] = wrap(self.poses[n, 2] + dth)

    def _predict(self, wx, wy, wh, chunk=10):
        """Echo range each particle's map predicts for every beam: nearest occupied cell inside the cone
        (inf where the map holds none) -- the same nearest-surface rule the sonar follows."""
        out = np.full(wx.shape, np.inf)
        for c0 in range(0, self.n, chunk):
            sl = slice(c0, min(self.n, c0 + chunk))
            ang = wh[sl, :, None] + self.offs
            ix, iy = self._cells(wx[sl, :, None, None] + np.cos(ang)[..., None] * self.steps,
                                 wy[sl, :, None, None] + np.sin(ang)[..., None] * self.steps)
            l, ok = self._read(np.arange(sl.start, sl.stop)[:, None, None, None], ix, iy)
            occ = ok & (l > self.occ_thresh)
            first = np.where(occ.any(axis=3), self.steps[occ.argmax(axis=3)], np.inf)
            out[sl] = first.min(axis=2)
        return out

    def _loglik(self, wx, wy, wh, r):
        """Log-likelihood per particle of a scan (N x B beam poses) against that particle's own map: Gaussian on
        the difference between the echo and the range the map predicts, in a mixture with a uniform outlier term."""
        if not np.any(self.pool > self.occ_thresh):
            return np.zeros(self.n)
        pred = self._predict(wx, wy, wh)
        hit = np.isfinite(r)[None, :] & (r[None, :] >= 0.03) & (r[None, :] <= self.max_range_m)
        sig = self.range_noise_m + 0.03 * np.where(hit, r[None, :], self.max_range_m)
        known = np.isfinite(pred)
        diff = np.where(hit & known, np.nan_to_num(r)[None, :] - pred, 0.0)
        floor = 0.15 / self.max_range_m * 0.3
        lik = np.where(hit & known, 0.85 * np.exp(-0.5 * (diff / sig) ** 2) + floor, floor + 0.05)
        lik = np.where(~hit & known & (pred < self.max_range_m - 0.1), 0.02, lik)
        return np.log(lik).sum(axis=1)

    def _integrate(self, wx, wy, wh, r, chunk=10):
        """Wide-beam inverse sensor model for all particles: free along the cone, occupied arc at the range. Writes only
        into blocks the particle owns (copy-on-write)."""
        hit = np.isfinite(r) & (r >= 0.03) & (r <= self.max_range_m)
        rr = np.where(hit, r, self.max_range_m)
        tol = 0.03 + 0.01 * rr
        lf = np.where(hit, self.l_free, 0.1)                                # B
        lo = self.l_occ / (1.0 + (rr / 3.0) ** 2)
        for c0 in range(0, self.n, chunk):
            sl = slice(c0, min(self.n, c0 + chunk))
            ang = wh[sl, :, None] + self.offs                               # n x B x K
            ca, sa = np.cos(ang), np.sin(ang)
            px = wx[sl, :, None, None] + ca[..., None] * self.steps
            py = wy[sl, :, None, None] + sa[..., None] * self.steps
            free = self.steps < (rr - tol)[None, :, None, None]
            cx, cy = self._cells(px, py)
            pid = np.broadcast_to(np.arange(sl.start, sl.stop)[:, None, None, None], cx.shape)
            ok = free & self._inside(cx, cy)
            wgt = np.broadcast_to((-lf[:, None] * self.fang)[None, :, :, None], ok.shape)
            parts = [(pid[ok], cx[ok], cy[ok], wgt[ok])]
            # occupied arc at the range (hits only), spread over the cone by the angular Gaussian
            ex, ey = wx[sl, hit, None] + rr[hit][None, :, None] * ca[:, hit], wy[sl, hit, None] + rr[hit][None, :, None] * sa[:, hit]
            jx, jy = self._cells(ex, ey)
            ok2 = self._inside(jx, jy)
            pid2 = np.broadcast_to(np.arange(sl.start, sl.stop)[:, None, None], jx.shape)
            w2 = np.broadcast_to((lo[hit][:, None] * self.gocc)[None], jx.shape)
            parts.append((pid2[ok2], jx[ok2], jy[ok2], w2[ok2]))
            pid_e, cx_e, cy_e, w_e = (np.concatenate(x) for x in zip(*parts))
            if not len(pid_e):
                continue
            bx, by = (cx_e >> 4) - self.bx0, (cy_e >> 4) - self.by0
            touched = np.zeros(self.n * self.nby * self.nbx, bool)
            touched[(pid_e * self.nby + by) * self.nbx + bx] = True
            t = np.flatnonzero(touched)
            self._own(t // (self.nby * self.nbx), t % self.nbx, (t // self.nbx) % self.nby)
            flat = self.tab[pid_e, by, bx].astype(np.int64) * BLOCK_CELLS + (cy_e & 15) * BLOCK + (cx_e & 15)
            delta = np.bincount(flat, weights=w_e, minlength=self.pool.size)
            idx = np.flatnonzero(delta)
            pool = self.pool.reshape(-1)
            pool[idx] = np.clip(pool[idx] + np.clip(delta[idx], -1.0, 1.5), -L_CLAMP, L_CLAMP)

    def _inside(self, cx, cy):
        bx, by = (cx >> 4) - self.bx0, (cy >> 4) - self.by0
        return (bx >= 0) & (bx < self.nbx) & (by >= 0) & (by < self.nby)

    # -- resampling --------------------------------------------------------------------------------------------
    def _normalise(self):
        self.logw -= self.logw.max()
        self.logw -= math.log(np.exp(self.logw).sum())
        self.best = int(np.argmax(self.logw))

    def _resample(self):
        w = self.weights()
        collapsed = self.neff() < self.n / 10
        idx = np.searchsorted(np.cumsum(w), (self.rng.random() + np.arange(self.n)) / self.n)
        idx = np.minimum(idx, self.n - 1)
        self.poses, self.tab = self.poses[idx], self.tab[idx]
        self.scale, self.bias = self.scale[idx], self.bias[idx]          # survivors share their blocks
        self.refs = np.bincount(self.tab.ravel(), minlength=len(self.refs)).astype(np.int64)
        self.refs[ZERO] = _PINNED
        if self._scan is not None:
            self._scan["start"] = self._scan["start"][idx]
        nz = self.noise
        if nz.rough_m:
            k = 3.0 if collapsed else 1.0                                 # recovery: widen the cloud after a collapse
            self.recoveries += collapsed
            self.poses[:, :2] += self.rng.normal(0, k * nz.rough_m, (self.n, 2))
            self.poses[:, 2] = wrap(self.poses[:, 2] + self.rng.normal(0, k * nz.rough_rad, self.n))
            self.scale += self.rng.normal(0, nz.scale_rough, self.n)
            self.bias += self.rng.normal(0, nz.bias_rough, self.n)
        self.logw[:] = -math.log(self.n)
        self.best = int(np.argmax(idx == self.best))        # a survivor of the best particle
        self.resamples += 1

    # -- output ------------------------------------------------------------------------------------------------
    def to_sparse_map(self, index=None):
        """The map of one particle (default: the best) as a sparse_map.SparseMap in the same 16x16 block format,
        so `.snapshot()` / `.take_diff()` can feed the existing 3D teleop view unchanged."""
        slots = self.tab[self.best if index is None else index]
        sm = SparseMap(resolution_m=self.res)
        keys = set()
        for j, i in zip(*np.nonzero(slots)):
            tile = self.pool[slots[j, i]].reshape(-1)
            if not np.any(np.abs(tile) > 0.05):
                continue
            block = sm._block((self.bx0 + int(i), self.by0 + int(j)))
            block[4][:] = tile
            block[5][:] = np.where(tile > 0.5, MIN_HITS, 0)
            block[2][:] = np.where(np.abs(tile) > 0.05, 4, 0)
            keys.add((self.bx0 + int(i), self.by0 + int(j)))
        sm._export(keys)
        sm.rev += 1
        return sm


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


def _all_finite(val):
    try:
        arr = np.asarray(val, dtype=float)
    except (TypeError, ValueError):
        return False
    return arr.size > 0 and bool(np.all(np.isfinite(arr)))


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

    # Validate optional impulse fields so malformed NaN/Inf inputs fail closed
    for key in ("linear_impulse_ns", "angular_impulse_nms", "impulse_6d"):
        raw_imp = _event_field(event, key)
        if raw_imp is not _MISSING and raw_imp is not None and not _all_finite(raw_imp):
            return None, "non_finite_impulse"

    pt_raw = _event_field(event, "contact_xyz_body_m")
    if pt_raw is _MISSING:
        pt_raw = _event_field(event, "contact_point_m")
    if pt_raw is _MISSING:
        pt_raw = _event_field(event, "contact_point_map_m")
    contact_xy = None
    if pt_raw is not _MISSING and pt_raw is not None:
        try:
            pt_arr = np.asarray(pt_raw, dtype=float)
        except (TypeError, ValueError):
            return None, "invalid_contact_point"
        if pt_arr.ndim != 1 or pt_arr.size < 2 or not bool(np.all(np.isfinite(pt_arr))):
            return None, "non_finite_contact_point"
        contact_xy = (float(pt_arr[0]), float(pt_arr[1]))

    t_raw = _event_field(event, "event_time_s")
    if t_raw is _MISSING:
        t_raw = _event_field(event, "detection_time_s")
    if t_raw is _MISSING:
        t_raw = _event_field(event, "onset_s")
    event_time_s = None
    if t_raw is not _MISSING and t_raw is not None:
        try:
            t_val = float(t_raw)
        except (TypeError, ValueError):
            return None, "invalid_event_time"
        if not math.isfinite(t_val):
            return None, "non_finite_event_time"
        event_time_s = t_val

    return {
        "action": action,
        "confidence": conf,
        "contact_xy_body_m": contact_xy,
        "event_time_s": event_time_s,
    }, None
