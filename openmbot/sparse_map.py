"""Sparse planar map: probabilistic sonar occupancy plus a planar TSDF in 16x16-cell blocks allocated on demand.

Cells live in the odom frame (x forward, y left, metres). A block is created the first time a beam
touches it, so the map has no fixed bounds (VDB-like). Per cell the map keeps internally
  l     float32 log-odds occupancy (prior 0, clamped to +-L_CLAMP),
  hits  uint8   independent occupied observations: echoes whose chassis viewpoint differs in bearing
                or radial distance from the previous counted one. A stationary scan adds no baseline.
and exports (encode_block) three 256-byte planes, base64:
  sdf  int8   signed distance to the nearest echo surface / truncation * 127 (+ = free side),
  w    uint8  TSDF weight in quarter units (running average, capped at W_MAX),
  occ  int8   display log-odds * OCC_SCALE. A cell reads as occupied (>= OCC_SHOW, p ~ 0.73) only
              with >= MIN_HITS independent hits and when it is the local maximum across a thin
              surface (non-maximum suppression); anything else is capped at OCC_SHOW - 1.
              Free (<= -OCC_SHOW) means p(free) >= ~0.73.

Sensor model (wide-beam sonar, Moravec/Elfes style, see mapping.OccupancyGrid for the fixed grid):
the echo is the nearest surface anywhere inside the +-beam_half cone, so
  * cells in the cone closer than range - tol get FREE evidence (heavier near the axis),
  * cells within +-tol of the range get OCCUPIED evidence spread over the arc by a Gaussian in angle
    (sigma = beam_half / 2) and in range, normalised so one echo cannot make the arc certain,
  * cells beyond the range are untouched; a "no echo" carves free space to the maximum range lightly.
Echoes from other poses carve the false arc cells free, so only the true surface survives.
"""

import base64
import math
from collections import deque

import numpy as np

from .mapping import Calibration

BLOCK = 16
CELLS = BLOCK * BLOCK
W_MAX = 60
L_CLAMP = 4.0               # log-odds clamp
OCC_SCALE = 6.0             # exported int8 = floor(log-odds * OCC_SCALE)
OCC_SHOW = 6                # exported value from which JS draws a block / free tint
MIN_HITS = 3
HIT_GAP_S = 0.1
BEAM_HALF_RAD = Calibration().sonar_beam_width_rad / 2      # 15 deg: the real beam (shared constant)
MAX_RANGE_M = Calibration().sonar_max_range_m               # 3 m
MIN_RANGE_M = 0.03


class PoseTrack:
    """Interpolate timestamped poses, including optional height, roll and pitch."""

    def __init__(self, maxlen=96):
        self.h = deque(maxlen=maxlen)

    def add(self, t, x, y, yaw, *spatial):
        sample = (t, x, y, yaw, *spatial)
        if self.h and t <= self.h[-1][0]:
            if t == self.h[-1][0]:
                self.h[-1] = sample
            return
        self.h.append(sample)

    def at(self, t):
        h = self.h
        if not h:
            return None
        if t >= h[-1][0] or len(h) == 1:
            return h[-1][1:]
        if t <= h[0][0]:
            return h[0][1:]
        for before, after in zip(h, list(h)[1:]):
            t0, x0, y0, a0, *sp0 = before
            t1, x1, y1, a1, *sp1 = after
            if t0 <= t <= t1:
                f = (t - t0) / (t1 - t0)
                planar = x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * math.remainder(a1 - a0, math.tau)
                if f == 0:
                    return before[1:]
                if f == 1:
                    return after[1:]
                if sp0 and sp1:
                    z0, roll0, pitch0 = sp0
                    z1, roll1, pitch1 = sp1
                    return (*planar, z0 + f * (z1 - z0), roll0 + f * math.remainder(roll1 - roll0, math.tau),
                            pitch0 + f * math.remainder(pitch1 - pitch0, math.tau))
                return planar
        return h[-1][1:]

    def bracketed_at(self, t, max_delta_s=0.25):
        """Interpolate only when there are nearby poses on both sides of the sample."""
        if not self.h or not max(self.h[0][0], self.h[-1][0] - max_delta_s) <= t <= self.h[-1][0]:
            return None
        preceding = next(stamp for stamp, *_ in reversed(self.h) if stamp <= t)
        if t - preceding > max_delta_s:
            return None
        return self.at(t)


def project_sonar(range_m, mount, axle_height, z, roll, pitch):
    """Return horizontal sensor offset and range in FLU, or None for a likely floor echo."""
    forward, left, up = mount
    c, s = math.cos(roll), math.sin(roll)
    left, up = c * left - s * up, s * left + c * up
    c, s = math.cos(pitch), math.sin(pitch)
    height = z + axle_height - s * forward + c * up
    # Use the beam axis with a small pitch allowance. The full cone touches the floor
    # even when the robot is level, which would discard ordinary wall returns.
    downward = math.sin(pitch + math.radians(0.5))
    if c <= 0 or height <= 0 or (downward > 0 and range_m * downward >= height):
        return None
    return (c * forward + s * up, left), range_m * c


class SparseMap:
    def __init__(self, resolution_m=0.04, truncation_m=0.08, beam_half_rad=BEAM_HALF_RAD,
                 carve_max_m=MAX_RANGE_M, l_occ=10.0, l_free=0.6, l_noecho=0.1, cap_occ=0.7, range_falloff_m=3.0, tol_m=0.03, tol_rel=0.01, free_k=1.0, sigma_div=4.0, hit_bearing_deg=1.5, occ_decay_per_s=0.0,
                 free_decay_per_s=0.01, bucket_m=0.02, occ_hit_min_dl=0.06, hit_gap_s=HIT_GAP_S,
                 sectors_per_turn=None, gentle_damp=False):
        self.res, self.trunc = resolution_m, truncation_m
        self.beam_half, self.carve_max = beam_half_rad, carve_max_m
        self.l_occ, self.l_free, self.l_noecho, self.cap_occ = l_occ, l_free, l_noecho, cap_occ
        self.range_falloff_m, self.tol_m, self.tol_rel, self.free_k = range_falloff_m, tol_m, tol_rel, free_k
        self.sigma_div = sigma_div
        self.hit_bearing_rad = math.radians(hit_bearing_deg)
        self.occ_decay, self.free_decay = occ_decay_per_s, free_decay_per_s
        self.bucket_m = bucket_m
        self.occ_hit_min_dl = occ_hit_min_dl
        self.hit_gap_s = hit_gap_s
        self.sectors_per_turn = sectors_per_turn
        self.gentle_damp = gentle_damp
        self.blocks = {}      # (bx, by) -> [occ, sdf, w, rev, l, hits, last_hit_bearing, last_hit_distance]
        self.rev = 0
        self.epoch = 0
        self.dirty = set()
        self.updates = 0
        self._reset_state()

    @classmethod
    def tuned(cls, resolution_m=0.04, **overrides):
        """High-precision, outlier-resistant sonar profile (sharper occupied core, stronger full-cone free carving, 40 ms gate)."""
        cfg = dict(
            resolution_m=resolution_m,
            sigma_div=5.5,
            l_free=1.05,
            cap_occ=0.85,
            range_falloff_m=1.6,
            hit_bearing_deg=2.0,
            occ_hit_min_dl=0.12,
            hit_gap_s=0.04,
            sectors_per_turn=24,
            gentle_damp=True,
        )
        cfg.update(overrides)
        return cls(**cfg)

    def _reset_state(self):
        self._bucket_pose = None
        self._view_counts = {}
        self._pending = deque(maxlen=3)

    def clear(self):
        self.blocks.clear()
        self.dirty.clear()
        self.rev = 0
        self.epoch += 1
        self.updates = 0
        self._reset_state()

    # -- cell access ---------------------------------------------------------------------------
    def _block(self, key):
        block = self.blocks.get(key)
        if block is None:
            block = self.blocks[key] = [np.zeros(CELLS, np.int8), np.zeros(CELLS, np.int8), np.zeros(CELLS, np.uint8), 0,
                                        np.zeros(CELLS, np.float32), np.zeros(CELLS, np.uint8),
                                        np.full(CELLS, np.nan, np.float32), np.zeros(CELLS, np.float32)]
        return block

    def cell_of(self, x, y):
        return math.floor(x / self.res), math.floor(y / self.res)

    def sample(self, x, y):
        """(occ, sdf_m, weight) at a world point; unknown cells give (0, None, 0)."""
        cx, cy = self.cell_of(x, y)
        block = self.blocks.get((cx // BLOCK, cy // BLOCK))
        if block is None:
            return 0, None, 0
        i = (cy % BLOCK) * BLOCK + (cx % BLOCK)
        w = int(block[2][i])
        return int(block[0][i]), (int(block[1][i]) / 127.0 * self.trunc if w else None), w / 4.0

    def probability(self, x, y):
        cx, cy = self.cell_of(x, y)
        block = self.blocks.get((cx // BLOCK, cy // BLOCK))
        if block is None:
            return 0.5
        return 1.0 / (1.0 + math.exp(-float(block[4][(cy % BLOCK) * BLOCK + (cx % BLOCK)])))

    # -- filtered front end ------------------------------------------------------------------------
    @staticmethod
    def _sanitize_range(range_m):
        if range_m is None:
            return None
        try:
            v = float(range_m)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(v) or v < MIN_RANGE_M or v > MAX_RANGE_M + 1.0:
            return None
        return v

    def add_sample(self, t, sx, sy, yaw, range_m, pivot=None):
        """Use a Hampel/median filter for nearby views and guard turning/gap jumps against isolated spikes."""
        range_m = self._sanitize_range(range_m)
        sample = (t, sx, sy, yaw, range_m, pivot)
        if self._pending:
            previous_t, _, _, previous_yaw, prev_r, _ = self._pending[-1]
            if t - previous_t > 0.25 or abs(math.remainder(yaw - previous_yaw, math.tau)) > self.beam_half / 2:
                self._pending.clear()
                self._pending.append(sample)
                # Guard against isolated short crosstalk/ringing spikes (< 0.35 m) bypassing the filter during turns.
                if range_m is None:
                    return 0
                if range_m < 0.35 and (prev_r is None or abs(range_m - prev_r) > 0.60):
                    return 0
                return self.integrate(sx, sy, yaw, range_m, t=t, pivot=pivot)
        self._pending.append(sample)
        if len(self._pending) < 3:
            return 0
        (_, _, _, _, r0, _), (t1, x1, y1, a1, r1, pv), (_, _, _, _, r2, _) = self._pending
        inf = float("inf")
        vals = sorted(inf if r is None else r for r in (r0, r1, r2))
        med = vals[1]
        tol = 0.03 + 0.01 * med if med != inf else 0.0
        if r1 is not None and med != inf and abs(r1 - med) <= tol:
            med = r1
        return self.integrate(x1, y1, a1, None if med == inf else med, t=t1, pivot=pv)

    # -- integration -----------------------------------------------------------------------------
    def integrate(self, sx, sy, yaw, range_m, t=None, pivot=None):
        """One sonar sample from (sx, sy) heading yaw. range_m None = no echo (light free-space
        carving only, never creates occupied cells). t (s) enables the independent-hit rule and the
        rate gate for a stationary robot. pivot (x, y) is the body reference point used to tell
        a new viewpoint from turning on the spot (default: the sensor itself)."""
        range_m = self._sanitize_range(range_m)
        pose = (sx, sy) if pivot is None else tuple(pivot)
        bp = self._bucket_pose
        # A new heading covers new cells. A new chassis position can also confirm previously seen cells.
        if bp is None or math.hypot(pose[0] - bp[0], pose[1] - bp[1]) > self.bucket_m:
            self._bucket_pose = pose
            self._view_counts.clear()
        sectors = self.sectors_per_turn if self.sectors_per_turn is not None else max(1, round(math.pi / self.beam_half))
        sector = round(yaw * sectors / math.tau) % sectors
        n_rep, last_t = self._view_counts.get(sector, (0, -math.inf))
        if t is not None and t - last_t < self.hit_gap_s:
            return 0
        self._view_counts[sector] = n_rep + 1, t if t is not None else last_t
        damp = (1.0 / (1.0 + 0.5 * n_rep)) if self.gentle_damp else (1.0 / (n_rep + 1) ** 2)

        hit = range_m is not None
        res, half, trunc = self.res, self.beam_half, self.trunc
        tol = self.tol_m + self.tol_rel * range_m if hit else 0.0
        reach = min(range_m + max(tol, trunc), self.carve_max + trunc) if hit else self.carve_max
        cx0, cx1 = math.floor((sx - reach) / res), math.floor((sx + reach) / res)
        cy0, cy1 = math.floor((sy - reach) / res), math.floor((sy + reach) / res)
        if 0.0 <= half < math.pi / 2 and math.ulp(yaw) * reach <= res / 4:
            # A forward cone projects at most reach along its axis and at most
            # reach * sin(half) to either side. Pad the enclosing box by a cell
            # for rounding, then use the same per-cell angular test as before.
            c, s = math.cos(yaw), math.sin(yaw)
            along_x, along_y = reach * c, reach * s
            lateral = reach * math.sin(half)
            pad_x, pad_y = lateral * abs(s), lateral * abs(c)
            cx0 = max(cx0, math.floor((sx + min(0.0, along_x) - pad_x) / res) - 1)
            cx1 = min(cx1, math.floor((sx + max(0.0, along_x) + pad_x) / res) + 1)
            cy0 = max(cy0, math.floor((sy + min(0.0, along_y) - pad_y) / res) - 1)
            cy1 = min(cy1, math.floor((sy + max(0.0, along_y) + pad_y) / res) + 1)
        columns, rows = np.arange(cx0, cx1 + 1), np.arange(cy0, cy1 + 1)
        dx = (columns[None, :] + 0.5) * res - sx
        dy = (rows[:, None] + 0.5) * res - sy
        d = np.hypot(dx, dy)
        ang = np.arctan2(dy, dx) - yaw
        ang = (ang + np.pi) % (2 * np.pi) - np.pi
        cone = (d >= MIN_RANGE_M) & (d <= reach) & (np.abs(ang) <= half)
        if hit:
            cone &= d <= min(self.carve_max, range_m) + max(tol, trunc)
        iy, ix = np.nonzero(cone)
        if not ix.size:
            return 0
        cxs, cys, d, ang = columns[ix], rows[iy], d[iy, ix], ang[iy, ix]
        fang = np.exp(-0.5 * (ang / half) ** 2)                 # 1 on the axis, 0.6 at the edge
        dl = np.zeros(d.shape)
        tw = np.zeros(d.shape)
        sdf = np.ones(d.shape)
        occ_mask = np.zeros(d.shape, bool)
        if hit:
            s = range_m - d
            free = s > self.free_k * tol
            dl[free] = -self.l_free * fang[free] * damp
            occ_mask = np.abs(s) <= tol
            ga = np.exp(-0.5 * (ang / (half / self.sigma_div)) ** 2)
            g = ga * np.exp(-0.5 * (s / max(0.35 * tol, 0.5 * res)) ** 2)
            if occ_mask.any():
                norm = self.l_occ * max(1.0, 2 * tol / res) / max(g[occ_mask].sum(), 1e-9)
                dl[occ_mask] = np.minimum(self.cap_occ, norm * g[occ_mask]) * damp / (1.0 + (range_m / self.range_falloff_m) ** 2)
            near = s >= -trunc
            sdf = np.clip(s / trunc, -1.0, 1.0)
            tw = np.where(free, fang, np.where(near, ga, 0.0))
            keep = free | occ_mask | near
        else:
            dl[:] = -self.l_noecho * fang * damp
            tw = 0.25 * fang
            keep = np.ones(d.shape, bool)
        cxs, cys, dl, tw, sdf, occ_mask = cxs[keep], cys[keep], dl[keep], tw[keep], sdf[keep], occ_mask[keep]
        bx, by = cxs >> 4, cys >> 4
        li = (cys & 15) * BLOCK + (cxs & 15)
        bid = (bx + 32768) * 65536 + (by + 32768)
        touched = set()
        for u in np.unique(bid):
            sel = bid == u
            key = (int(bx[sel][0]), int(by[sel][0]))
            block = self._block(key)
            i = li[sel]
            lg = block[4]
            lg[i] = np.clip(lg[i] + dl[sel], -L_CLAMP, L_CLAMP)
            occ_here = occ_mask[sel] & (dl[sel] > self.occ_hit_min_dl)
            if occ_here.any():
                j = i[occ_here]
                # Use the chassis pivot. Moving the sensor by pivoting on the spot is not a new viewpoint.
                dxs = pose[0] - (cxs[sel][occ_here] + 0.5) * res
                dys = pose[1] - (cys[sel][occ_here] + 0.5) * res
                brg = np.arctan2(dys, dxs).astype(np.float32)
                distance = np.hypot(dxs, dys)
                last, last_distance = block[6][j], block[7][j]
                diff = np.abs((brg - last + np.pi) % (2 * np.pi) - np.pi)
                radial = np.abs(distance - last_distance) >= np.maximum(0.06, 0.04 * distance)
                count = np.isnan(last) | (diff >= self.hit_bearing_rad) | radial
                jj = j[count]
                block[5][jj] = np.minimum(255, block[5][jj].astype(np.int16) + 1).astype(np.uint8)
                block[6][jj] = brg[count]
                block[7][jj] = distance[count]
            w0 = block[2][i] / 4.0
            wt = tw[sel]
            w1 = np.minimum(float(W_MAX), w0 + wt)
            den = np.maximum(w0 + wt, 1e-9)
            blended = (block[1][i] / 127.0 * w0 + sdf[sel] * wt) / den
            upd = wt > 0
            ii = i[upd]
            block[1][ii] = np.clip(np.round(blended[upd] * 127), -127, 127).astype(np.int8)
            block[2][ii] = np.round(w1[upd] * 4).astype(np.uint8)
            block[3] = self.rev + 1
            touched.add(key)
        self._export(touched)
        self.rev += 1
        self.updates += 1
        return len(cxs)

    # -- export (display log-odds with hit count and non-maximum suppression) ---------------------------
    def _patch(self, key):
        """Log-odds of a block with a one-cell border from its neighbours (18x18)."""
        p = np.zeros((BLOCK + 2, BLOCK + 2), np.float32)
        for dxb in (-1, 0, 1):
            for dyb in (-1, 0, 1):
                nb = self.blocks.get((key[0] + dxb, key[1] + dyb))
                if nb is None:
                    continue
                g = nb[4].reshape(BLOCK, BLOCK)
                xs = slice(1 + dxb * BLOCK, 1 + dxb * BLOCK + BLOCK)
                ys = slice(1 + dyb * BLOCK, 1 + dyb * BLOCK + BLOCK)
                x0, x1 = max(xs.start, 0), min(xs.stop, BLOCK + 2)
                y0, y1 = max(ys.start, 0), min(ys.stop, BLOCK + 2)
                if x0 < x1 and y0 < y1:
                    p[y0:y1, x0:x1] = g[y0 - ys.start:y1 - ys.start, x0 - xs.start:x1 - xs.start]
        return p

    def _export(self, keys):
        todo = set(keys)
        for k in keys:
            for dxb, dyb in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nk = (k[0] + dxb, k[1] + dyb)
                if nk in self.blocks:
                    todo.add(nk)
        for key in todo:
            block = self.blocks[key]
            p = self._patch(key)
            c = p[1:-1, 1:-1]
            nbmax = np.maximum.reduce([p[1:-1, :-2], p[1:-1, 2:], p[:-2, 1:-1], p[2:, 1:-1]])
            peak = c >= nbmax - 0.25           # not clearly dominated by a neighbour: thin the band
            e = np.floor(c * OCC_SCALE).astype(np.int32).reshape(-1)
            show = (block[5] >= MIN_HITS) & peak.reshape(-1)
            e = np.where(e >= OCC_SHOW, np.where(show, e, OCC_SHOW - 1), e)
            e = np.clip(e, -127, 127).astype(np.int8)
            if key in keys or not np.array_equal(e, block[0]):
                self.dirty.add(key)
            block[0][:] = e

    def decay(self, dt):
        """Drift every cell's log-odds towards 0 (occupied and free rates are configurable)."""
        if dt <= 0 or (not self.occ_decay and not self.free_decay):
            return
        for key, block in self.blocks.items():
            lg = block[4]
            lg[:] = np.where(lg > 0, np.maximum(0.0, lg - self.occ_decay * dt), np.minimum(0.0, lg + self.free_decay * dt))
        self._export(set(self.blocks))

    # -- transport -------------------------------------------------------------------------------
    def encode_block(self, key):
        block = self.blocks[key]
        raw = block[1].tobytes() + block[2].tobytes() + block[0].tobytes()
        return {"b": [key[0], key[1]], "d": base64.b64encode(raw).decode("ascii")}

    def take_diff(self):
        """Dirty blocks since the last call, as a list of encoded blocks (clears the dirty set)."""
        keys, self.dirty = sorted(self.dirty), set()
        return [self.encode_block(k) for k in keys]

    def snapshot(self):
        return {"epoch": self.epoch, "rev": self.rev, "res": self.res, "trunc": self.trunc,
                "block": BLOCK, "occ_scale": OCC_SCALE, "blocks": [self.encode_block(k) for k in sorted(self.blocks)]}

    def stats(self):
        known = sum(int(np.count_nonzero(b[2])) for b in self.blocks.values())
        return {"blocks": len(self.blocks), "cells": known, "updates": self.updates, "rev": self.rev}


def decode_block(encoded):
    """Inverse of encode_block: ((bx, by), sdf int8 list, w uint8 list, occ int8 list)."""
    raw = base64.b64decode(encoded["d"])
    if len(raw) != 3 * CELLS:
        raise ValueError("bad block length")
    sdf = np.frombuffer(raw[:CELLS], np.int8)
    w = np.frombuffer(raw[CELLS:2 * CELLS], np.uint8)
    occ = np.frombuffer(raw[2 * CELLS:], np.int8)
    return tuple(encoded["b"]), sdf.tolist(), w.tolist(), occ.tolist()
