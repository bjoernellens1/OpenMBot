"""Probabilistic wide-beam ultrasonic + virtual-bumper mapping methods & benchmark (Refs #127).

Compares four mathematically distinct probabilistic occupancy representations for
mBot2's wide-cone (+-15 deg) ultrasonic sensor and H0.4 virtual bumper:
  * **M0 / M1 (Inverse Sensor Log-Odds):** ``SparseMap`` baseline vs tuned profile.
  * **M2 (Evidential / Dempster-Shafer Occupancy Grid):** ``EvidentialSonarMap``
    maintaining explicit belief masses ``(m_occ, m_free, m_unknown)`` plus cumulative
    ``conflict`` mass so unexplored space (``m_unknown ~ 1``) is strictly distinguished
    from conflicting wide-cone arc-horns, multipath echoes, or transient moving clutter.
  * **M3 (Forward-Model Explain-Away EM Sonar Mapper):** ``ForwardModelEMMap``
    (Thrun-style forward wide-cone physics) where each echo is explained away by the
    *nearest* occupied cells on its +-15 deg arc plus an explicit ``p_outlier`` channel,
    collapsing wide sonar arcs into razor-thin walls and crisp pillars while absorbing
    multipath spikes automatically.
  * **M4 (Multi-Modal Probabilistic Fusion):** combines ``ForwardModelEMMap`` with
    ``LineSlam`` wall-line Gaussian priors and ``H0.4`` virtual-bumper tactile static
    contacts (mapping below-sonar curbs with 0 external-push phantom walls).

Pure NumPy; zero extra runtime dependencies; simulation & host-verified only.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Mapping, Sequence

import numpy as np

from .slam_lines import LineSlam, wall_model, wrap
from .sparse_map import BEAM_HALF_RAD, MAX_RANGE_M, MIN_RANGE_M, SparseMap


# ------------------------------------------------------------------ Shared Wide-Cone Geometry & Hampel Filter


def _sanitize_sonar_range(range_m: float | None, max_range_m: float = MAX_RANGE_M) -> float | None:
    if range_m is None:
        return None
    try:
        v = float(range_m)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(v) or v < MIN_RANGE_M or v > max_range_m + 0.5:
        return None
    return v


class CausalHampelFilter:
    """3-sample Hampel spike-only filter preserving clean echoes and rejecting isolated outliers."""

    def __init__(self, abs_tol_m: float = 0.06, rel_tol: float = 0.05, max_yaw_step_rad: float = math.radians(14.0)):
        self.abs_tol_m = float(abs_tol_m)
        self.rel_tol = float(rel_tol)
        self.max_yaw_step_rad = float(max_yaw_step_rad)
        self._buf: list[tuple[float, float, float, float, float | None]] = []

    def push(self, t: float, sx: float, sy: float, yaw: float, range_m: float | None):
        r = _sanitize_sonar_range(range_m)
        if self._buf:
            pt, _, _, pyaw, _ = self._buf[-1]
            if (t - pt) > 0.30 or abs(math.remainder(yaw - pyaw, math.tau)) > self.max_yaw_step_rad:
                self._buf.clear()
        self._buf.append((t, sx, sy, yaw, r))
        if len(self._buf) > 3:
            self._buf.pop(0)
        if len(self._buf) < 3:
            return None
        r0 = self._buf[0][4]
        t1, x1, y1, a1, r1 = self._buf[1]
        r2 = self._buf[2][4]
        inf = float("inf")
        med = sorted((inf if v is None else v for v in (r0, r1, r2)))[1]
        if med == inf:
            return (t1, x1, y1, a1, None)
        tol = max(self.abs_tol_m, self.rel_tol * med)
        if r1 is None or abs(r1 - med) > tol:
            # Isolated spike/dropout: only trust med if BOTH neighbors agree within tol
            if r0 is not None and r2 is not None and abs(r0 - r2) <= 1.5 * tol:
                return (t1, x1, y1, a1, med)
            return None
        return (t1, x1, y1, a1, r1)


# ------------------------------------------------------------------ M2: Evidential (Dempster-Shafer) Occupancy Grid


class EvidentialSonarMap:
    """Dempster-Shafer / Yager evidential occupancy grid for wide-beam ultrasonic + virtual bumper.

    Each cell holds explicit belief masses ``m_occ >= 0``, ``m_free >= 0``,
    ``m_unknown = 1 - m_occ - m_free >= 0``, plus cumulative ``conflict`` mass.
    Dempster's rule of combination naturally separates:
      * **Unexplored space:** high ``m_unknown``, low ``conflict``
      * **Static obstacles:** high ``m_occ``, low ``m_free``
      * **Wide-cone arc horns / multipath / dynamic clutter:** high ``conflict``
    """

    def __init__(
        self,
        bounds: tuple[float, float, float, float],
        *,
        res: float = 0.04,
        beam_half_rad: float = BEAM_HALF_RAD,
        max_range_m: float = MAX_RANGE_M,
        mass_occ_max: float = 0.42,
        mass_free_max: float = 0.36,
        sigma_div: float = 5.0,
        range_falloff_m: float = 1.8,
        use_hampel: bool = True,
    ):
        self.x0, self.x1, self.y0, self.y1 = (float(v) for v in bounds)
        self.res = float(res)
        self.beam_half = float(beam_half_rad)
        self.max_range_m = float(max_range_m)
        self.mass_occ_max = float(mass_occ_max)
        self.mass_free_max = float(mass_free_max)
        self.sigma_div = float(sigma_div)
        self.range_falloff_m = float(range_falloff_m)
        self.nx = int(math.ceil((self.x1 - self.x0) / self.res))
        self.ny = int(math.ceil((self.y1 - self.y0) / self.res))

        self.m_occ = np.zeros((self.ny, self.nx), dtype=np.float32)
        self.m_free = np.zeros((self.ny, self.nx), dtype=np.float32)
        self.conflict = np.zeros((self.ny, self.nx), dtype=np.float32)
        self.hit_views = np.zeros((self.ny, self.nx), dtype=np.uint16)
        self._last_brg = np.full((self.ny, self.nx), np.nan, dtype=np.float32)
        self._hampel = CausalHampelFilter() if use_hampel else None

        # Precompute cell center coordinates once
        xs = self.x0 + (np.arange(self.nx, dtype=np.float32) + 0.5) * self.res
        ys = self.y0 + (np.arange(self.ny, dtype=np.float32) + 0.5) * self.res
        self._gx, self._gy = np.meshgrid(xs, ys)

    @property
    def m_unknown(self) -> np.ndarray:
        return np.clip(1.0 - self.m_occ - self.m_free, 0.0, 1.0)

    def pignistic_occ(self) -> np.ndarray:
        """BetP(occupied) = m_occ + 0.5 * m_unknown."""
        return self.m_occ + 0.5 * self.m_unknown

    def _dempster_combine(self, iy: np.ndarray, ix: np.ndarray, add_occ: np.ndarray, add_free: np.ndarray) -> None:
        mo = self.m_occ[iy, ix]
        mf = self.m_free[iy, ix]
        mu = np.clip(1.0 - mo - mf, 0.0, 1.0)
        ao = np.clip(add_occ, 0.0, 0.95)
        af = np.clip(add_free, 0.0, 0.95)
        au = np.clip(1.0 - ao - af, 0.0, 1.0)

        # Conflict K = m_occ * add_free + m_free * add_occ
        k_conf = mo * af + mf * ao
        denom = np.maximum(1.0 - k_conf, 0.08)
        new_o = (mo * ao + mo * au + mu * ao) / denom
        new_f = (mf * af + mf * au + mu * af) / denom
        # Soft cap below 1.0 so future contradictory evidence can still revise a cell
        total = new_o + new_f
        cap = 0.985
        scale = np.where(total > cap, cap / np.maximum(total, 1e-6), 1.0)
        self.m_occ[iy, ix] = (new_o * scale).astype(np.float32)
        self.m_free[iy, ix] = (new_f * scale).astype(np.float32)
        self.conflict[iy, ix] = (self.conflict[iy, ix] + k_conf).astype(np.float32)

    def add_sample(self, t: float, sx: float, sy: float, yaw: float, range_m: float | None, pivot=None) -> int:
        if self._hampel is not None:
            filt = self._hampel.push(t, sx, sy, yaw, range_m)
            if filt is None:
                return 0
            _, sx, sy, yaw, r_use = filt
        else:
            r_use = _sanitize_sonar_range(range_m, self.max_range_m)
        return self.integrate(sx, sy, yaw, r_use, pivot=pivot)

    def integrate(self, sx: float, sy: float, yaw: float, range_m: float | None, pivot=None) -> int:
        r = _sanitize_sonar_range(range_m, self.max_range_m)
        hit = r is not None
        tol = (0.03 + 0.015 * r) if hit else 0.0
        reach = min(r + tol, self.max_range_m) if hit else self.max_range_m

        ix0 = max(0, int(math.floor((sx - reach - self.x0) / self.res)))
        ix1 = min(self.nx - 1, int(math.floor((sx + reach - self.x0) / self.res)))
        iy0 = max(0, int(math.floor((sy - reach - self.y0) / self.res)))
        iy1 = min(self.ny - 1, int(math.floor((sy + reach - self.y0) / self.res)))
        if ix0 > ix1 or iy0 > iy1:
            return 0

        dx = self._gx[iy0:iy1 + 1, ix0:ix1 + 1] - sx
        dy = self._gy[iy0:iy1 + 1, ix0:ix1 + 1] - sy
        d = np.hypot(dx, dy)
        ang = (np.arctan2(dy, dx) - yaw + math.pi) % (2.0 * math.pi) - math.pi
        cone = (d >= MIN_RANGE_M) & (d <= reach) & (np.abs(ang) <= self.beam_half)
        ly, lx = np.nonzero(cone)
        if not lx.size:
            return 0
        iy, ix = ly + iy0, lx + ix0
        d_c = d[ly, lx]
        ang_c = ang[ly, lx]

        fang_free = np.exp(-0.5 * (ang_c / (0.95 * self.beam_half)) ** 2)
        add_occ = np.zeros_like(d_c)
        add_free = np.zeros_like(d_c)

        if hit:
            assert r is not None
            s = r - d_c
            free_m = s > tol
            add_free[free_m] = self.mass_free_max * fang_free[free_m]
            occ_m = np.abs(s) <= tol
            if occ_m.any():
                ga = np.exp(-0.5 * (ang_c[occ_m] / (self.beam_half / self.sigma_div)) ** 2)
                gr = np.exp(-0.5 * (s[occ_m] / max(0.40 * tol, 0.5 * self.res)) ** 2)
                r_decay = 1.0 / (1.0 + (r / self.range_falloff_m) ** 2)
                add_occ[occ_m] = self.mass_occ_max * ga * gr * r_decay
                # Track angularly diverse hit viewpoints on core arc cells only
                core = occ_m & (add_occ >= 0.08)
                if core.any():
                    px, py = (sx, sy) if pivot is None else (float(pivot[0]), float(pivot[1]))
                    brg = np.arctan2(py - self._gy[iy[core], ix[core]], px - self._gx[iy[core], ix[core]]).astype(np.float32)
                    last_b = self._last_brg[iy[core], ix[core]]
                    diff = np.abs((brg - last_b + math.pi) % (2.0 * math.pi) - math.pi)
                    new_view = np.isnan(last_b) | (diff >= math.radians(2.0))
                    ciy, cix = iy[core][new_view], ix[core][new_view]
                    self.hit_views[ciy, cix] = np.minimum(65535, self.hit_views[ciy, cix].astype(np.int32) + 1).astype(np.uint16)
                    self._last_brg[ciy, cix] = brg[new_view]
        else:
            add_free[:] = 0.08 * fang_free

        self._dempster_combine(iy, ix, add_occ, add_free)
        return int(lx.size)

    def add_tactile_contact(self, wx: float, wy: float, confidence: float = 0.85, radius_m: float = 0.06) -> None:
        """Fuse a confirmed H0.4 virtual-bumper static contact into the evidential grid."""
        if not (math.isfinite(wx) and math.isfinite(wy) and confidence > 0.0):
            return
        r_cells = max(1, int(math.ceil(radius_m / self.res)))
        ix0 = int(math.floor((wx - self.x0) / self.res))
        iy0 = int(math.floor((wy - self.y0) / self.res))
        ys, xs, vals = [], [], []
        for dy in range(-r_cells, r_cells + 1):
            for dx in range(-r_cells, r_cells + 1):
                dist = math.hypot(dx, dy) * self.res
                if dist <= radius_m + 1e-9:
                    iy, ix = iy0 + dy, ix0 + dx
                    if 0 <= iy < self.ny and 0 <= ix < self.nx:
                        ys.append(iy)
                        xs.append(ix)
                        vals.append(min(0.88, confidence * math.exp(-0.5 * (dist / max(0.5 * radius_m, 0.02)) ** 2)))
        if ys:
            iy_a = np.asarray(ys, dtype=np.int64)
            ix_a = np.asarray(xs, dtype=np.int64)
            ao = np.asarray(vals, dtype=np.float32)
            self._dempster_combine(iy_a, ix_a, ao, np.zeros_like(ao))
            self.hit_views[iy_a, ix_a] = np.maximum(self.hit_views[iy_a, ix_a], 2)

    def occupied_mask(self, *, min_m_occ: float = 0.55, min_views: int = 2, max_conflict_ratio: float = 1.6) -> np.ndarray:
        """Return crisp occupied mask suppressing high-conflict arc horns and single-view spikes."""
        # Non-maximum suppression across 4-neighbors to thin wide arcs
        p = np.pad(self.m_occ, 1, mode="constant", constant_values=0.0)
        nbmax = np.maximum.reduce([p[1:-1, :-2], p[1:-1, 2:], p[:-2, 1:-1], p[2:, 1:-1]])
        peak = self.m_occ >= nbmax - 0.12
        low_conflict = self.conflict <= (max_conflict_ratio * np.maximum(self.m_occ, 0.15) + 0.35)
        return (self.m_occ >= min_m_occ) & (self.m_occ > self.m_free) & (self.hit_views >= min_views) & peak & low_conflict


# ------------------------------------------------------------------ M3/M4: Forward-Model Explain-Away EM Sonar Mapper


class ForwardModelEMMap:
    """Thrun-style Forward-Model Explain-Away EM occupancy mapper for wide-cone (+-15 deg) sonar.

    Instead of updating every cell on the wide +-15 deg range arc independently (which
    smears pillars and doorways into thick curved horns), this mapper maintains a rolling
    window of filtered beams and runs fast vectorized EM refinement:
      * **E-step (Explain-Away):** For each beam with echo ``r``, compute posterior
        responsibility ``q_{t,j}`` across candidate cells on its arc using the current
        occupancy map ``p(m_j)`` and an explicit outlier probability ``p_outlier``.
        Cells corroborated by multiple viewpoints absorb responsibility and explain away
        false arc tails; isolated multipath spikes in free space are absorbed by ``p_outlier``.
      * **M-step (MAP Beta-Binomial Update):** Re-estimate cell occupancy ``p(m_j)`` from
        expected hit responsibilities vs full-cone free-space pass-through counts plus
        optional ``LineSlam`` wall priors and ``H0.4`` virtual-bumper static contacts.
    """

    def __init__(
        self,
        bounds: tuple[float, float, float, float],
        *,
        res: float = 0.04,
        beam_half_rad: float = BEAM_HALF_RAD,
        max_range_m: float = MAX_RANGE_M,
        max_beams: int = 600,
        p_outlier: float = 0.12,
        prior_alpha: float = 0.45,
        prior_beta: float = 0.90,
        free_weight: float = 0.65,
        occ_gain: float = 2.6,
        use_hampel: bool = True,
    ):
        self.x0, self.x1, self.y0, self.y1 = (float(v) for v in bounds)
        self.res = float(res)
        self.beam_half = float(beam_half_rad)
        self.max_range_m = float(max_range_m)
        self.max_beams = int(max_beams)
        self.p_outlier = float(p_outlier)
        self.prior_alpha = float(prior_alpha)
        self.prior_beta = float(prior_beta)
        self.free_weight = float(free_weight)
        self.occ_gain = float(occ_gain)
        self.nx = int(math.ceil((self.x1 - self.x0) / self.res))
        self.ny = int(math.ceil((self.y1 - self.y0) / self.res))
        self._hampel = CausalHampelFilter() if use_hampel else None

        xs = self.x0 + (np.arange(self.nx, dtype=np.float32) + 0.5) * self.res
        ys = self.y0 + (np.arange(self.ny, dtype=np.float32) + 0.5) * self.res
        self._gx, self._gy = np.meshgrid(xs, ys)

        # Stored compact per-beam arc & free-space indices for fast EM iterations
        self._beams: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []  # (arc_flat_idx, arc_ang_w, free_flat_idx)
        self.free_counts = np.zeros(self.ny * self.nx, dtype=np.float32)
        self.raw_hit_counts = np.zeros(self.ny * self.nx, dtype=np.float32)
        self.prob = np.full(self.ny * self.nx, 0.35, dtype=np.float32)
        self.wall_prior = np.zeros(self.ny * self.nx, dtype=np.float32)
        self.tactile_prior = np.zeros(self.ny * self.nx, dtype=np.float32)
        self.em_hit_mass = np.zeros(self.ny * self.nx, dtype=np.float32)

    def add_sample(self, t: float, sx: float, sy: float, yaw: float, range_m: float | None, pivot=None) -> int:
        if self._hampel is not None:
            filt = self._hampel.push(t, sx, sy, yaw, range_m)
            if filt is None:
                return 0
            _, sx, sy, yaw, r_use = filt
        else:
            r_use = _sanitize_sonar_range(range_m, self.max_range_m)
        return self.integrate(sx, sy, yaw, r_use)

    def integrate(self, sx: float, sy: float, yaw: float, range_m: float | None) -> int:
        r = _sanitize_sonar_range(range_m, self.max_range_m)
        hit = r is not None
        tol = (0.03 + 0.015 * r) if hit else 0.0
        reach = min(r + tol, self.max_range_m) if hit else self.max_range_m

        ix0 = max(0, int(math.floor((sx - reach - self.x0) / self.res)))
        ix1 = min(self.nx - 1, int(math.floor((sx + reach - self.x0) / self.res)))
        iy0 = max(0, int(math.floor((sy - reach - self.y0) / self.res)))
        iy1 = min(self.ny - 1, int(math.floor((sy + reach - self.y0) / self.res)))
        if ix0 > ix1 or iy0 > iy1:
            return 0

        dx = self._gx[iy0:iy1 + 1, ix0:ix1 + 1] - sx
        dy = self._gy[iy0:iy1 + 1, ix0:ix1 + 1] - sy
        d = np.hypot(dx, dy)
        ang = (np.arctan2(dy, dx) - yaw + math.pi) % (2.0 * math.pi) - math.pi
        cone = (d >= MIN_RANGE_M) & (d <= reach) & (np.abs(ang) <= self.beam_half)
        ly, lx = np.nonzero(cone)
        if not lx.size:
            return 0
        iy, ix = ly + iy0, lx + ix0
        flat = iy * self.nx + ix
        d_c = d[ly, lx]
        ang_c = ang[ly, lx]

        if hit:
            assert r is not None
            s = r - d_c
            free_m = s > tol
            free_idx = flat[free_m]
            fang_free = np.exp(-0.5 * (ang_c[free_m] / self.beam_half) ** 2).astype(np.float32)
            if free_idx.size:
                np.add.at(self.free_counts, free_idx, self.free_weight * fang_free)

            occ_m = np.abs(s) <= tol
            if occ_m.any():
                arc_idx = flat[occ_m].astype(np.int32)
                ga = np.exp(-0.5 * (ang_c[occ_m] / (self.beam_half / 2.2)) ** 2)
                gr = np.exp(-0.5 * (s[occ_m] / max(0.45 * tol, 0.5 * self.res)) ** 2)
                r_w = 1.0 / (1.0 + (r / 2.0) ** 2)
                arc_w = (ga * gr * r_w).astype(np.float32)
                arc_w_sum = float(arc_w.sum())
                if arc_w_sum > 1e-6:
                    # Store normalized angular prior along the arc for EM explain-away
                    np.add.at(self.raw_hit_counts, arc_idx, arc_w / arc_w_sum)
                    self._beams.append((arc_idx, arc_w, free_idx.astype(np.int32)))
                    if len(self._beams) > self.max_beams:
                        self._beams.pop(0)
        else:
            fang = np.exp(-0.5 * (ang_c / self.beam_half) ** 2).astype(np.float32)
            np.add.at(self.free_counts, flat, 0.12 * self.free_weight * fang)
        return int(lx.size)

    def add_line_slam_walls(self, segments: Sequence[tuple[float, float, float, float]], strength: float = 2.5) -> None:
        """Fuse LineSlam millimeter-precision wall segments as Gaussian occupancy priors."""
        for seg in segments:
            x0, y0, x1, y1 = (float(seg[0]), float(seg[1]), float(seg[2]), float(seg[3]))
            length = math.hypot(x1 - x0, y1 - y0)
            n_pts = max(2, int(math.ceil(length / (0.5 * self.res))))
            for f in np.linspace(0.0, 1.0, n_pts):
                wx = x0 + float(f) * (x1 - x0)
                wy = y0 + float(f) * (y1 - y0)
                ix = int(math.floor((wx - self.x0) / self.res))
                iy = int(math.floor((wy - self.y0) / self.res))
                if 0 <= iy < self.ny and 0 <= ix < self.nx:
                    flat = iy * self.nx + ix
                    self.wall_prior[flat] = max(float(self.wall_prior[flat]), strength)

    def add_tactile_contact(self, wx: float, wy: float, confidence: float = 0.85, radius_m: float = 0.06) -> None:
        """Fuse a confirmed H0.4 virtual-bumper static contact into the probabilistic map."""
        if not (math.isfinite(wx) and math.isfinite(wy) and confidence > 0.0):
            return
        r_cells = max(1, int(math.ceil(radius_m / self.res)))
        ix0 = int(math.floor((wx - self.x0) / self.res))
        iy0 = int(math.floor((wy - self.y0) / self.res))
        for dy in range(-r_cells, r_cells + 1):
            for dx in range(-r_cells, r_cells + 1):
                dist = math.hypot(dx, dy) * self.res
                if dist <= radius_m + 1e-9:
                    iy, ix = iy0 + dy, ix0 + dx
                    if 0 <= iy < self.ny and 0 <= ix < self.nx:
                        w = 3.5 * confidence * math.exp(-0.5 * (dist / max(0.5 * radius_m, 0.02)) ** 2)
                        flat = iy * self.nx + ix
                        self.tactile_prior[flat] = max(float(self.tactile_prior[flat]), w)

    def solve_em(self, n_iters: int = 5) -> np.ndarray:
        """Run forward-model explain-away EM iterations and return (ny, nx) occupancy probability grid."""
        # Initialize probability from raw hit counts + free counts + priors
        p = np.clip(
            (self.prior_alpha + self.occ_gain * self.raw_hit_counts + self.wall_prior + self.tactile_prior)
            / (self.prior_alpha + self.prior_beta + self.occ_gain * self.raw_hit_counts + self.free_counts + self.wall_prior + self.tactile_prior),
            0.01,
            0.99,
        ).astype(np.float32)

        hit_mass = np.zeros_like(p)
        for _ in range(max(1, n_iters)):
            hit_mass.fill(0.0)
            # E-step: each beam's echo is explained away by the highest-probability cells on its arc
            # (or absorbed by the outlier channel p_outlier if the entire arc lies in carved free space).
            for arc_idx, arc_w, _ in self._beams:
                p_arc = p[arc_idx]
                # Sharpen responsibility proportional to p^1.5 * angular_prior so corroborated walls
                # explain away false arc horns while uncorroborated spikes lose to p_outlier.
                like = (p_arc ** 1.5) * arc_w
                denom = float(like.sum()) + self.p_outlier * float(arc_w.max())
                if denom > 1e-9:
                    q = like / denom
                    np.add.at(hit_mass, arc_idx, q)
            # M-step: Beta-Binomial MAP update
            alpha_eff = self.prior_alpha + self.occ_gain * hit_mass + self.wall_prior + self.tactile_prior
            beta_eff = self.prior_beta + self.free_counts
            p = np.clip(alpha_eff / np.maximum(alpha_eff + beta_eff, 1e-6), 0.005, 0.995).astype(np.float32)

        self.em_hit_mass = hit_mass
        self.prob = p
        return p.reshape(self.ny, self.nx)

    def occupied_mask(self, *, prob_thresh: float = 0.62, min_em_mass: float = 0.45) -> np.ndarray:
        grid_p = self.prob.reshape(self.ny, self.nx)
        mass_ok = (
            (self.em_hit_mass >= min_em_mass)
            | (self.wall_prior >= 1.0)
            | (self.tactile_prior >= 1.0)
        ).reshape(self.ny, self.nx)
        # Light 4-neighbor non-maximum suppression to keep walls thin (1-2 cells)
        pad = np.pad(grid_p, 1, mode="constant", constant_values=0.0)
        nbmax = np.maximum.reduce([pad[1:-1, :-2], pad[1:-1, 2:], pad[:-2, 1:-1], pad[2:, 1:-1]])
        peak = grid_p >= nbmax - 0.10
        return (grid_p >= prob_thresh) & mass_ok & peak


# ------------------------------------------------------------------ Reproducible Multi-Room Probabilistic Benchmark


@dataclass(frozen=True)
class ProbMapRoom:
    name: str
    bounds: tuple[float, float, float, float]
    tall_boxes: tuple[tuple[float, float, float, float], ...]   # (cx, cy, hx, hy) visible to sonar
    low_curbs: tuple[tuple[float, float, float, float], ...]    # (cx, cy, hx, hy) invisible to sonar (virtual bumper only)
    seed: int


def _ray_cone_echo(sx: float, sy: float, yaw: float, room: ProbMapRoom, rng: np.random.Generator, outlier_prob: float) -> float | None:
    x0, x1, y0, y1 = room.bounds
    min_r = MAX_RANGE_M
    for off in np.linspace(-BEAM_HALF_RAD, BEAM_HALF_RAD, 13):
        a = yaw + float(off)
        dx, dy = math.cos(a), math.sin(a)
        for tx in ((x0 - sx) / dx if abs(dx) > 1e-9 else -1.0, (x1 - sx) / dx if abs(dx) > 1e-9 else -1.0):
            if MIN_RANGE_M < tx < min_r and y0 - 1e-6 <= sy + tx * dy <= y1 + 1e-6:
                min_r = tx
        for ty in ((y0 - sy) / dy if abs(dy) > 1e-9 else -1.0, (y1 - sy) / dy if abs(dy) > 1e-9 else -1.0):
            if MIN_RANGE_M < ty < min_r and x0 - 1e-6 <= sx + ty * dx <= x1 + 1e-6:
                min_r = ty
        for cx, cy, hx, hy in room.tall_boxes:
            tmin, tmax, ok = MIN_RANGE_M, min_r, True
            for p, d, lo, hi in ((sx, dx, cx - hx, cx + hx), (sy, dy, cy - hy, cy + hy)):
                if abs(d) < 1e-9:
                    if p < lo or p > hi:
                        ok = False
                        break
                else:
                    t1, t2 = (lo - p) / d, (hi - p) / d
                    if t1 > t2:
                        t1, t2 = t2, t1
                    tmin = max(tmin, t1)
                    tmax = min(tmax, t2)
                    if tmin > tmax:
                        ok = False
                        break
            if ok and MIN_RANGE_M < tmin < min_r:
                min_r = tmin
    r = None if min_r >= MAX_RANGE_M - 1e-6 else float(min_r + rng.normal(0.0, 0.004 + 0.005 * min_r))
    if outlier_prob > 0.0 and rng.random() < outlier_prob:
        u = rng.random()
        if u < 0.50 and r is not None:
            r = min(MAX_RANGE_M, r * float(rng.uniform(1.55, 2.40)))  # specular multipath
        elif u < 0.82:
            r = float(rng.uniform(0.16, 0.46))                         # short ringing / dynamic clutter
        else:
            r = None                                                    # dropout
    return r


def _surface_distance(wx: float, wy: float, room: ProbMapRoom, include_low_curbs: bool = False) -> float:
    x0, x1, y0, y1 = room.bounds
    d_wall = min(abs(wx - x0), abs(wx - x1), abs(wy - y0), abs(wy - y1))
    boxes = room.tall_boxes + (room.low_curbs if include_low_curbs else ())
    if not boxes:
        return d_wall
    d_box = min(
        math.hypot(max(0.0, abs(wx - cx) - hx), max(0.0, abs(wy - cy) - hy))
        for cx, cy, hx, hy in boxes
    )
    return min(d_wall, d_box)


def default_probabilistic_benchmark_rooms() -> tuple[ProbMapRoom, ...]:
    """Three diverse rooms: pillar gallery, S-baffle maze with low curb, and narrow L-corridor."""
    return (
        ProbMapRoom(
            name="pillar_gallery",
            bounds=(-0.55, 2.35, -1.10, 1.10),
            tall_boxes=((0.75, 0.22, 0.06, 0.06), (1.35, -0.35, 0.05, 0.35), (0.62, -0.58, 0.05, 0.22)),
            low_curbs=((1.00, 0.35, 0.04, 0.22),),
            seed=501,
        ),
        ProbMapRoom(
            name="baffle_maze",
            bounds=(-0.55, 2.35, -1.15, 1.15),
            tall_boxes=((0.68, 0.46, 0.04, 0.44), (1.46, -0.42, 0.04, 0.48)),
            low_curbs=((0.54, -0.10, 0.035, 0.22), (1.32, 0.14, 0.035, 0.20)),
            seed=502,
        ),
        ProbMapRoom(
            name="cluttered_alcove",
            bounds=(-0.65, 2.15, -1.10, 1.10),
            tall_boxes=((0.82, -0.25, 0.06, 0.06), (1.28, 0.38, 0.06, 0.06), (0.35, 0.55, 0.20, 0.05)),
            low_curbs=((0.55, 0.02, 0.035, 0.26),),
            seed=503,
        ),
    )


def _evaluate_occupied_mask(
    occ_mask: np.ndarray,
    bounds: tuple[float, float, float, float],
    res: float,
    room: ProbMapRoom,
    observed_true_cells: set[tuple[int, int]],
    *,
    include_low_curbs: bool = False,
) -> dict[str, float]:
    x0, _, y0, _ = bounds
    iy, ix = np.nonzero(occ_mask)
    pred_cells = set(zip(iy.tolist(), ix.tolist()))
    tp = fp = 0
    errs_cm = []
    for r_i, c_i in pred_cells:
        wx = x0 + (c_i + 0.5) * res
        wy = y0 + (r_i + 0.5) * res
        d = _surface_distance(wx, wy, room, include_low_curbs=include_low_curbs)
        errs_cm.append(d * 100.0)
        if d <= 0.065:
            tp += 1
        else:
            fp += 1
    # Recall against ground-truth observed surface cells (within 1-cell Chebyshev neighborhood)
    recalled = sum(
        1 for (ty, tx) in observed_true_cells
        if any((ty + dy, tx + dx) in pred_cells for dy in (-1, 0, 1) for dx in (-1, 0, 1))
    )
    prec = tp / max(tp + fp, 1)
    rec = recalled / max(len(observed_true_cells), 1)
    f1 = (2.0 * prec * rec / max(prec + rec, 1e-9)) if (prec + rec) > 0 else 0.0
    return {
        "precision": round(prec, 4),
        "recall": round(rec, 4),
        "f1": round(f1, 4),
        "tp_cells": tp,
        "fp_cells": fp,
        "med_err_cm": round(float(np.median(errs_cm)), 2) if errs_cm else 99.0,
        "p90_err_cm": round(float(np.percentile(errs_cm, 90)), 2) if errs_cm else 99.0,
    }


def run_probabilistic_mapping_benchmark(
    *,
    outlier_rates: Sequence[float] = (0.0, 0.08, 0.15),
    rooms: Sequence[ProbMapRoom] | None = None,
    res: float = 0.04,
) -> dict[str, object]:
    """Benchmark M0..M4 probabilistic mapping methods across rooms and outlier levels."""
    rooms = tuple(default_probabilistic_benchmark_rooms() if rooms is None else rooms)
    out: dict[str, object] = {
        "schema_version": "openmbot.probabilistic_mapping.benchmark.v1",
        "simulation_only": True,
        "resolution_m": res,
        "outlier_rates": list(outlier_rates),
        "results_by_outlier_rate": {},
    }

    for out_rate in outlier_rates:
        agg: dict[str, list[dict[str, float]]] = {
            "M0_sparse_default": [],
            "M1_sparse_tuned": [],
            "M2_evidential_ds": [],
            "M3_forward_em": [],
            "M4_multimodal_fusion": [],
        }
        for room in rooms:
            rng = np.random.default_rng(room.seed + int(round(out_rate * 1000)))
            dt = 1.0 / 32.0
            # Generate a rich 32 Hz trajectory: 1 full fast 90 deg/s sweep + exploration weave + mid-room sweep
            samples: list[tuple[float, float, float, float, float | None, tuple[float, float]]] = []
            observed_cells: set[tuple[int, int]] = set()
            x, y, yaw, t = 0.0, 0.0, 0.0, 0.0
            sweep_flags: list[bool] = []
            x0, x1, y0, y1 = room.bounds
            nx = int(math.ceil((x1 - x0) / res))
            ny = int(math.ceil((y1 - y0) / res))

            for step in range(420):
                is_sw = False
                if step < 128:  # 4.0 s fast 90 deg/s initial 360 sweep
                    yaw = wrap(yaw + math.radians(90.0) * dt)
                    is_sw = True
                elif step < 280:
                    # Smooth exploration weave through free space
                    nx_p = x + 0.22 * dt * math.cos(yaw)
                    ny_p = y + 0.22 * dt * math.sin(yaw)
                    if _surface_distance(nx_p, ny_p, room, include_low_curbs=False) > 0.22:
                        x, y = nx_p, ny_p
                    else:
                        yaw = wrap(yaw + math.radians(75.0) * dt)
                    yaw = wrap(yaw + 0.65 * math.sin(step * 0.08) * dt)
                else:  # 4.4 s second sweep at new viewpoint
                    yaw = wrap(yaw + math.radians(82.0) * dt)
                    is_sw = True
                sx, sy = x + 0.1065 * math.cos(yaw), y + 0.1065 * math.sin(yaw)
                r = _ray_cone_echo(sx, sy, yaw, room, rng, out_rate)
                samples.append((t, sx, sy, yaw, r, (x, y)))
                sweep_flags.append(is_sw)

                # Ground-truth observable surface cell for clean recall evaluation
                r_clean = _ray_cone_echo(sx, sy, yaw, room, np.random.default_rng(0), 0.0)
                if r_clean is not None and r_clean < MAX_RANGE_M - 0.05:
                    gx = sx + r_clean * math.cos(yaw)
                    gy = sy + r_clean * math.sin(yaw)
                    if _surface_distance(gx, gy, room, include_low_curbs=False) <= 0.08:
                        ci = int(math.floor((gx - x0) / res))
                        ri = int(math.floor((gy - y0) / res))
                        if 0 <= ri < ny and 0 <= ci < nx:
                            observed_cells.add((ri, ci))
                t += dt

            def _sparse_to_mask(sm: SparseMap, occ_th: float = 1.2, min_h: int = 2) -> np.ndarray:
                mask = np.zeros((ny, nx), dtype=bool)
                for (bx, by), blk in sm.blocks.items():
                    lg = blk[4].reshape(16, 16)
                    hits = blk[5].reshape(16, 16)
                    occ = (lg >= occ_th) & (hits >= min_h)
                    if not occ.any():
                        continue
                    jy, jx = np.nonzero(occ)
                    ix_g = bx * 16 + jx - int(math.floor(x0 / res))
                    iy_g = by * 16 + jy - int(math.floor(y0 / res))
                    ok = (ix_g >= 0) & (ix_g < nx) & (iy_g >= 0) & (iy_g < ny)
                    mask[iy_g[ok], ix_g[ok]] = True
                return mask

            # M0: SparseMap default
            t0 = time.perf_counter()
            m0 = SparseMap(resolution_m=res)
            for ts, sx, sy, yaw, r, pv in samples:
                m0.add_sample(ts, sx, sy, yaw, r, pivot=pv)
            dt_m0 = (time.perf_counter() - t0) * 1e3
            r0 = _evaluate_occupied_mask(_sparse_to_mask(m0, 1.2, 2), room.bounds, res, room, observed_cells)
            r0["runtime_ms"] = round(dt_m0, 2)
            agg["M0_sparse_default"].append(r0)

            # M1: SparseMap tuned
            t0 = time.perf_counter()
            if hasattr(SparseMap, "tuned"):
                m1 = SparseMap.tuned(resolution_m=res)
            else:
                m1 = SparseMap(
                    resolution_m=res,
                    sigma_div=5.5,
                    l_free=1.05,
                    cap_occ=0.85,
                    range_falloff_m=1.6,
                    hit_bearing_deg=2.0,
                )
            for ts, sx, sy, yaw, r, pv in samples:
                m1.add_sample(ts, sx, sy, yaw, r, pivot=pv)
            dt_m1 = (time.perf_counter() - t0) * 1e3
            r1 = _evaluate_occupied_mask(_sparse_to_mask(m1, 1.2, 2), room.bounds, res, room, observed_cells)
            r1["runtime_ms"] = round(dt_m1, 2)
            agg["M1_sparse_tuned"].append(r1)

            # M2: Evidential (Dempster-Shafer)
            t0 = time.perf_counter()
            m2 = EvidentialSonarMap(room.bounds, res=res)
            for ts, sx, sy, yaw, r, pv in samples:
                m2.add_sample(ts, sx, sy, yaw, r, pivot=pv)
            dt_m2 = (time.perf_counter() - t0) * 1e3
            r2 = _evaluate_occupied_mask(m2.occupied_mask(), room.bounds, res, room, observed_cells)
            r2["runtime_ms"] = round(dt_m2, 2)
            r2["mean_conflict_fp_zone"] = round(float(np.mean(m2.conflict)), 4)
            agg["M2_evidential_ds"].append(r2)

            # M3: Forward-Model Explain-Away EM
            t0 = time.perf_counter()
            m3 = ForwardModelEMMap(room.bounds, res=res)
            for ts, sx, sy, yaw, r, pv in samples:
                m3.add_sample(ts, sx, sy, yaw, r, pivot=pv)
            m3.solve_em(n_iters=5)
            dt_m3 = (time.perf_counter() - t0) * 1e3
            r3 = _evaluate_occupied_mask(m3.occupied_mask(), room.bounds, res, room, observed_cells)
            r3["runtime_ms"] = round(dt_m3, 2)
            agg["M3_forward_em"].append(r3)

            # M4: Multi-modal fusion (Forward-Model EM + LineSlam walls + simulated H0.4 low-curb contact)
            t0 = time.perf_counter()
            m4 = ForwardModelEMMap(room.bounds, res=res)
            ls = LineSlam(project_first_sweep=True)
            in_sw = False
            for (ts, sx, sy, yaw, r, pv), sw in zip(samples, sweep_flags):
                if sw and not in_sw:
                    ls.begin_sweep()
                    in_sw = True
                elif not sw and in_sw:
                    ls.end_sweep()
                    in_sw = False
                ls.add_sample(ts, (pv[0], pv[1], yaw), r)
                m4.add_sample(ts, sx, sy, yaw, r, pivot=pv)
            if in_sw:
                ls.end_sweep()
            segs = [(w[0], w[1], w[2], w[3]) for w in ls.segments(min_obs=1)]
            m4.add_line_slam_walls(segs, strength=2.2)
            # Add virtual-bumper static contact on each low curb (1 localized touch per curb)
            for cx, cy, hx, hy in room.low_curbs:
                m4.add_tactile_contact(cx - hx, cy, confidence=0.82, radius_m=0.06)
            m4.solve_em(n_iters=5)
            dt_m4 = (time.perf_counter() - t0) * 1e3
            r4 = _evaluate_occupied_mask(m4.occupied_mask(), room.bounds, res, room, observed_cells, include_low_curbs=True)
            r4["runtime_ms"] = round(dt_m4, 2)
            r4["line_slam_walls"] = len(segs)
            agg["M4_multimodal_fusion"].append(r4)

        summary_rate = {}
        for mid, rows in agg.items():
            summary_rate[mid] = {
                "mean_precision": round(float(np.mean([r["precision"] for r in rows])), 4),
                "mean_recall": round(float(np.mean([r["recall"] for r in rows])), 4),
                "mean_f1": round(float(np.mean([r["f1"] for r in rows])), 4),
                "total_fp_cells": int(sum(r["fp_cells"] for r in rows)),
                "total_tp_cells": int(sum(r["tp_cells"] for r in rows)),
                "mean_med_err_cm": round(float(np.mean([r["med_err_cm"] for r in rows])), 2),
                "mean_p90_err_cm": round(float(np.mean([r["p90_err_cm"] for r in rows])), 2),
                "mean_runtime_ms": round(float(np.mean([r["runtime_ms"] for r in rows])), 2),
            }
        out["results_by_outlier_rate"][f"{int(round(out_rate * 100))}pct"] = summary_rate

    return out
