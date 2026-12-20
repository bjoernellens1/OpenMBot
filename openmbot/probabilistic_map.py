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


@dataclass(frozen=True)
class EchoLocalization:
    """Map-conditioned posterior localization of a single wide-cone (+-15 deg) sonar echo."""

    map_x_m: float
    map_y_m: float
    map_ang_rad: float
    mean_x_m: float
    mean_y_m: float
    map_confidence: float
    outlier_prob: float
    n_arc_cells: int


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
        near_far_stratified: bool = True,
        near_range_m: float = 0.85,
        far_range_m: float = 1.80,
        kinematic_cone_edge: bool = True,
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
        self.near_far_stratified = bool(near_far_stratified)
        self.near_range_m = float(near_range_m)
        self.far_range_m = float(far_range_m)
        self.kinematic_cone_edge = bool(kinematic_cone_edge)
        self.nx = int(math.ceil((self.x1 - self.x0) / self.res))
        self.ny = int(math.ceil((self.y1 - self.y0) / self.res))
        self._hampel = CausalHampelFilter() if use_hampel else None

        xs = self.x0 + (np.arange(self.nx, dtype=np.float32) + 0.5) * self.res
        ys = self.y0 + (np.arange(self.ny, dtype=np.float32) + 0.5) * self.res
        self._gx, self._gy = np.meshgrid(xs, ys)

        # Stored compact per-beam arc & foreground indices for fast EM iterations:
        # [arc_flat_idx, arc_init_w, arc_e_w, arc_ang, r_val, core_fg_idx]
        self._beams: list[list[object]] = []
        self._recent_echoes: list[tuple[float, float | None]] = []  # (yaw, range_m) for specular vs open-corridor no-echo
        self._prev_pose_echo: tuple[float, float, float, float | None, bool] | None = None  # (sx, sy, yaw, r, has_beam)
        self.free_counts = np.zeros(self.ny * self.nx, dtype=np.float32)
        self.raw_hit_counts = np.zeros(self.ny * self.nx, dtype=np.float32)
        self.prob = np.full(self.ny * self.nx, 0.35, dtype=np.float32)
        self.wall_prior = np.zeros(self.ny * self.nx, dtype=np.float32)
        self.tactile_prior = np.zeros(self.ny * self.nx, dtype=np.float32)
        self.em_hit_mass = np.zeros(self.ny * self.nx, dtype=np.float32)
        self.near_hit_mass = np.zeros(self.ny * self.nx, dtype=np.float32)
        self.mid_hit_mass = np.zeros(self.ny * self.nx, dtype=np.float32)
        self.far_hit_mass = np.zeros(self.ny * self.nx, dtype=np.float32)
        self.min_hit_range = np.full(self.ny * self.nx, np.inf, dtype=np.float32)
        self.noecho_open_count = 0
        self.noecho_specular_count = 0
        self.kinematic_events: dict[str, int] = {
            "forward_vanish_side": 0,
            "turn_exit_edge": 0,
            "turn_enter_edge": 0,
            "forward_impossible_appear": 0,
            "forward_approach_center": 0,
        }

    def _classify_noecho_scale(self, yaw: float) -> float:
        """Distinguish confirmed open far corridors (>max_range) from grazing specular dropouts near walls."""
        if not self.near_far_stratified:
            return 0.12
        # Count consecutive trailing open/far readings (current None counts as 1)
        consecutive_open = 1
        for pyaw, pr in reversed(self._recent_echoes):
            if abs(math.remainder(yaw - pyaw, math.tau)) > math.radians(24.0):
                break
            if pr is None or pr >= 2.0:
                consecutive_open += 1
            else:
                break
        if consecutive_open >= 3:
            # Sustained multi-bearing open corridor beyond max range -> carve clear path strongly!
            self.noecho_open_count += 1
            return 0.62
        near_neighbor = any(
            pr is not None and pr <= 1.15 and abs(math.remainder(yaw - pyaw, math.tau)) <= math.radians(16.0)
            for pyaw, pr in self._recent_echoes
        )
        if near_neighbor:
            # Isolated/brief no-echo immediately adjacent to a close angled wall -> specular dropout: protect wall!
            self.noecho_specular_count += 1
            return 0.03
        if consecutive_open == 2:
            self.noecho_open_count += 1
            return 0.36
        return 0.14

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

        # Kinematic cone-edge inference from pose + range transition relative to previous sample
        cur_kin_mode = "normal"  # "normal" | "turn_enter_left" | "turn_enter_right" | "impossible_appear" | "approach_center"
        if self.kinematic_cone_edge and self._prev_pose_echo is not None:
            psx, psy, pyaw, pr, prev_has_beam = self._prev_pose_echo
            dx_p, dy_p = sx - psx, sy - psy
            step_m = math.hypot(dx_p, dy_p)
            dyaw = math.remainder(yaw - pyaw, math.tau)
            # Only apply kinematic transitions on continuous motion steps (not teleported sweeps)
            if step_m <= 0.35 and abs(dyaw) <= math.radians(24.0):
                ds_fwd = dx_p * math.cos(pyaw) + dy_p * math.sin(pyaw)
                vanished = pr is not None and (r is None or (r - pr) >= 0.30)
                appeared = r is not None and (pr is None or (pr - r) >= 0.30)

                if vanished and prev_has_beam and self._beams:
                    if ds_fwd >= 0.004 and abs(dyaw) <= math.radians(6.0):
                        # Driving forward (even at 32 Hz -> ~6-8 mm/sample) and echo vanished ->
                        # the contiguous approaching run exited the outer side edges (+-beam_half), NOT center!
                        prev_r_ref = pr
                        reweighted = 0
                        for b_idx in range(len(self._beams) - 1, max(-1, len(self._beams) - 9), -1):
                            b = self._beams[b_idx]
                            b_r = float(b[4])
                            if abs(b_r - prev_r_ref) > 0.22:
                                break
                            p_ang = b[3]
                            edge_kernel = np.exp(
                                -0.5 * ((np.abs(p_ang) - 0.88 * self.beam_half) / (0.28 * self.beam_half)) ** 2
                            ).astype(np.float32)
                            b[2] = (b[2] * (0.04 + 0.96 * edge_kernel)).astype(np.float32)
                            prev_r_ref = b_r
                            reweighted += 1
                        if reweighted:
                            self.kinematic_events["forward_vanish_side"] += 1
                    elif abs(dyaw) >= math.radians(2.8):
                        # Turning and echo vanished -> reflector exited trailing cone edge!
                        # Turning left (dyaw > 0) -> trailing right edge (-beam_half); turning right -> (+beam_half)
                        prev_beam = self._beams[-1]
                        p_ang = prev_beam[3]
                        exit_ang = (-0.88 * self.beam_half) if dyaw > 0.0 else (0.88 * self.beam_half)
                        edge_kernel = np.exp(
                            -0.5 * ((p_ang - exit_ang) / (0.26 * self.beam_half)) ** 2
                        ).astype(np.float32)
                        prev_beam[2] = (prev_beam[2] * (0.04 + 0.96 * edge_kernel)).astype(np.float32)
                        self.kinematic_events["turn_exit_edge"] += 1

                if appeared:
                    if abs(dyaw) >= math.radians(2.8):
                        # Turning and closer echo appeared -> entered leading cone edge!
                        cur_kin_mode = "turn_enter_left" if dyaw > 0.0 else "turn_enter_right"
                        self.kinematic_events["turn_enter_edge"] += 1
                    elif ds_fwd >= 0.004 and abs(dyaw) <= math.radians(4.0) and r is not None and r < 1.35 and (pr is None or (pr - r) >= 0.45):
                        # Static obstacle cannot enter a strictly straight forward-moving cone laterally!
                        cur_kin_mode = "impossible_appear"
                        self.kinematic_events["forward_impossible_appear"] += 1
                elif (
                    pr is not None
                    and r is not None
                    and ds_fwd >= 0.004
                    and abs(dyaw) <= math.radians(5.0)
                    and r < 0.40
                    and abs((pr - r) - ds_fwd) <= 0.06
                ):
                    # Persistent close approaching echo inside robot half-width cone (r*sin(15 deg) <= 0.10 m)
                    cur_kin_mode = "approach_center"
                    self.kinematic_events["forward_approach_center"] += 1

        added_beam = False
        if hit:
            assert r is not None
            s = r - d_c
            free_m = s > tol
            free_idx = flat[free_m]
            fang_free = np.exp(-0.5 * (ang_c[free_m] / self.beam_half) ** 2).astype(np.float32)
            if free_idx.size:
                np.add.at(self.free_counts, free_idx, self.free_weight * fang_free)

            # Inner-core foreground indices for occlusion consistency check on mid/far echoes
            fg_m = (s > 1.5 * tol) & (np.abs(ang_c) <= 0.38 * self.beam_half)
            core_fg_idx = flat[fg_m].astype(np.int32) if (self.near_far_stratified and r > 1.15 and fg_m.any()) else np.empty(0, dtype=np.int32)

            occ_m = np.abs(s) <= tol
            if occ_m.any():
                arc_idx = flat[occ_m].astype(np.int32)
                arc_ang = ang_c[occ_m].astype(np.float32)
                ga_init = np.exp(-0.5 * (arc_ang / (self.beam_half / 2.2)) ** 2)
                # Range-adaptive E-step angular prior + kinematic cone-edge modulation
                if cur_kin_mode in ("turn_enter_left", "turn_enter_right"):
                    enter_ang = (0.88 * self.beam_half) if cur_kin_mode == "turn_enter_left" else (-0.88 * self.beam_half)
                    ga_e = 0.05 + 0.95 * np.exp(-0.5 * ((arc_ang - enter_ang) / (0.28 * self.beam_half)) ** 2)
                elif cur_kin_mode == "approach_center":
                    ga_e = np.exp(-0.5 * (arc_ang / (0.38 * self.beam_half)) ** 2)
                elif self.near_far_stratified and r <= 1.05:
                    ga_e = np.exp(-0.5 * (arc_ang / (0.72 * self.beam_half)) ** 2)
                else:
                    ga_e = ga_init
                gr = np.exp(-0.5 * (s[occ_m] / max(0.45 * tol, 0.5 * self.res)) ** 2)
                r_w = (1.0 / (1.0 + (r / 2.5) ** 2)) if self.near_far_stratified else (1.0 / (1.0 + (r / 2.0) ** 2))
                kin_scale = 0.35 if cur_kin_mode == "impossible_appear" else 1.0
                arc_w = (ga_init * gr * r_w * kin_scale).astype(np.float32)
                arc_e_w = (ga_e * gr * r_w * kin_scale).astype(np.float32)
                arc_w_sum = float(arc_w.sum())
                if arc_w_sum > 1e-6:
                    # Mild initialization compensation for linear arc length growth on far walls (> 1.4 m)
                    init_gain = (1.0 + 0.22 * max(0.0, r - 1.35) / 0.65) if self.near_far_stratified else 1.0
                    np.add.at(self.raw_hit_counts, arc_idx, init_gain * kin_scale * arc_w / arc_w_sum)
                    self._beams.append([arc_idx, arc_w, arc_e_w, arc_ang, float(r), core_fg_idx])
                    added_beam = True
                    if len(self._beams) > self.max_beams:
                        self._beams.pop(0)
        else:
            noecho_scale = self._classify_noecho_scale(yaw)
            fang = np.exp(-0.5 * (ang_c / self.beam_half) ** 2).astype(np.float32)
            # Protect already-observed walls against grazing specular no-echo dropouts while
            # carving unobserved / free open corridors strongly out to max_range_m.
            if self.near_far_stratified:
                wall_guard = np.where(self.raw_hit_counts[flat] > 0.35, 0.12, 1.0).astype(np.float32)
            else:
                wall_guard = 1.0
            np.add.at(self.free_counts, flat, noecho_scale * self.free_weight * fang * wall_guard)
        self._recent_echoes.append((float(yaw), r))
        if len(self._recent_echoes) > 6:
            self._recent_echoes.pop(0)
        self._prev_pose_echo = (float(sx), float(sy), float(yaw), r, added_beam)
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
        near_mass = np.zeros_like(p)
        mid_mass = np.zeros_like(p)
        far_mass = np.zeros_like(p)
        min_r = np.full_like(p, np.inf)
        n_total = max(1, n_iters)

        for it in range(n_total):
            hit_mass.fill(0.0)
            is_last = it == n_total - 1
            if is_last:
                near_mass.fill(0.0)
                mid_mass.fill(0.0)
                far_mass.fill(0.0)
                min_r.fill(np.inf)

            # Mild 4-neighbor spatial support prior on non-free cells only so existing mapped
            # walls/corners pull grazing echoes onto the real surface without bleeding into carved doorways.
            if self.near_far_stratified and it > 0:
                p2d = p.reshape(self.ny, self.nx)
                ppad = np.pad(p2d, 1, mode="constant", constant_values=0.0)
                nbmax = np.maximum.reduce([ppad[1:-1, :-2], ppad[1:-1, 2:], ppad[:-2, 1:-1], ppad[2:, 1:-1]])
                fc2d = self.free_counts.reshape(self.ny, self.nx)
                p_supp = np.where(fc2d < 1.5, 0.86 * p2d + 0.14 * nbmax, p2d).reshape(-1)
            else:
                p_supp = p

            # E-step: each beam's echo is explained away by the highest-probability cells on its arc
            # (or absorbed by the outlier channel p_outlier if the entire arc lies in carved free space).
            for arc_idx, _arc_w, arc_e_w, _arc_ang, r_val, core_fg_idx in self._beams:
                p_arc = p_supp[arc_idx]
                like = (p_arc ** 1.5) * arc_e_w
                like_sum = float(like.sum())
                if self.near_far_stratified:
                    # Scale-invariant outlier floor so wide far arcs cannot slip free-space spikes
                    # past p_outlier, while corroborated far flat walls are compensated for arc length.
                    out_ref = 0.22 * float(arc_e_w.sum()) + 0.78 * float(arc_e_w.max()) if r_val > 1.35 else float(arc_e_w.max())
                    denom = like_sum + self.p_outlier * out_ref
                    if denom <= 1e-9:
                        continue
                    q = like / denom
                    # Foreground occlusion check: if a confirmed near obstacle sits squarely on the beam axis
                    # ahead of a far echo, attenuate spurious multipath behind it.
                    fg_atten = 1.0
                    if core_fg_idx.size and r_val > 1.25:
                        fg_max = float(p[core_fg_idx].max())
                        if fg_max > 0.80:
                            fg_atten = max(0.25, 1.0 - 0.70 * (fg_max - 0.80) / 0.20)
                    # Compensate corroborated far flat surfaces (> 1.45 m) for wide-cone cell dilution
                    span_gain = 1.0
                    if r_val > 1.45 and like_sum > 1e-6:
                        mean_p = float((p_arc * like).sum()) / like_sum
                        if mean_p >= 0.38:
                            n_eff = (like_sum * like_sum) / max(float((like * like).sum()), 1e-9)
                            r_factor = min(1.0, (r_val - 1.45) / 0.98)
                            span_gain = 1.0 + 0.28 * min(7.5, max(0.0, n_eff - 1.0)) * r_factor
                    q_eff = q * (fg_atten * span_gain)
                else:
                    denom = like_sum + self.p_outlier * float(arc_e_w.max())
                    if denom <= 1e-9:
                        continue
                    q_eff = like / denom

                np.add.at(hit_mass, arc_idx, q_eff)
                if is_last:
                    if r_val <= self.near_range_m:
                        np.add.at(near_mass, arc_idx, q_eff)
                    elif r_val <= self.far_range_m:
                        np.add.at(mid_mass, arc_idx, q_eff)
                    else:
                        np.add.at(far_mass, arc_idx, q_eff)
                    sig = q_eff >= 0.035
                    if sig.any():
                        s_idx = arc_idx[sig]
                        min_r[s_idx] = np.minimum(min_r[s_idx], r_val)

            # M-step: Beta-Binomial MAP update
            alpha_eff = self.prior_alpha + self.occ_gain * hit_mass + self.wall_prior + self.tactile_prior
            beta_eff = self.prior_beta + self.free_counts
            p = np.clip(alpha_eff / np.maximum(alpha_eff + beta_eff, 1e-6), 0.005, 0.995).astype(np.float32)

        self.em_hit_mass = hit_mass
        self.near_hit_mass = near_mass
        self.mid_hit_mass = mid_mass
        self.far_hit_mass = far_mass
        self.min_hit_range = min_r
        self.prob = p
        return p.reshape(self.ny, self.nx)

    def localize_echo_on_map(
        self,
        sx: float,
        sy: float,
        yaw: float,
        range_m: float | None,
    ) -> EchoLocalization | None:
        """Use the existing probabilistic map to localize the highest-probability origin of a single sonar echo."""
        r = _sanitize_sonar_range(range_m, self.max_range_m)
        if r is None:
            return None
        tol = 0.03 + 0.015 * r
        reach = min(r + tol, self.max_range_m)
        ix0 = max(0, int(math.floor((sx - reach - self.x0) / self.res)))
        ix1 = min(self.nx - 1, int(math.floor((sx + reach - self.x0) / self.res)))
        iy0 = max(0, int(math.floor((sy - reach - self.y0) / self.res)))
        iy1 = min(self.ny - 1, int(math.floor((sy + reach - self.y0) / self.res)))
        if ix0 > ix1 or iy0 > iy1:
            return None

        gx_s = self._gx[iy0:iy1 + 1, ix0:ix1 + 1]
        gy_s = self._gy[iy0:iy1 + 1, ix0:ix1 + 1]
        dx = gx_s - sx
        dy = gy_s - sy
        d = np.hypot(dx, dy)
        ang = (np.arctan2(dy, dx) - yaw + math.pi) % (2.0 * math.pi) - math.pi
        occ_m = (d >= MIN_RANGE_M) & (np.abs(r - d) <= tol) & (np.abs(ang) <= self.beam_half)
        ly, lx = np.nonzero(occ_m)
        if not lx.size:
            return None

        iy, ix = ly + iy0, lx + ix0
        flat = iy * self.nx + ix
        ang_c = ang[ly, lx]
        s_c = r - d[ly, lx]
        p2d = self.prob.reshape(self.ny, self.nx)
        ppad = np.pad(p2d, 1, mode="constant", constant_values=0.0)
        nbmax = np.maximum.reduce([ppad[1:-1, :-2], ppad[1:-1, 2:], ppad[:-2, 1:-1], ppad[2:, 1:-1]])
        p_supp = (0.78 * p2d + 0.22 * nbmax).reshape(-1)
        p_arc = p_supp[flat]
        # Mild beam angular prior so map evidence dominates over center-axis bias
        ga = np.exp(-0.5 * (ang_c / (0.85 * self.beam_half)) ** 2)
        gr = np.exp(-0.5 * (s_c / max(0.45 * tol, 0.5 * self.res)) ** 2)
        like = (p_arc ** 1.5) * ga * gr
        out_w = self.p_outlier * (0.20 * float((ga * gr).sum()) + 0.80 * float((ga * gr).max()))
        denom = float(like.sum()) + out_w
        if denom <= 1e-9:
            return None
        q = like / denom
        outlier_prob = out_w / denom

        xs_c = gx_s[ly, lx]
        ys_c = gy_s[ly, lx]
        best_k = int(np.argmax(q))
        bx, by, bang = float(xs_c[best_k]), float(ys_c[best_k]), float(ang_c[best_k])
        q_sum = float(q.sum())
        if q_sum > 1e-9:
            mx = float((q * xs_c).sum() / q_sum)
            my = float((q * ys_c).sum() / q_sum)
        else:
            mx, my = bx, by
        near_map = np.hypot(xs_c - bx, ys_c - by) <= 0.085
        conf = float(q[near_map].sum())
        return EchoLocalization(
            map_x_m=round(bx, 4),
            map_y_m=round(by, 4),
            map_ang_rad=round(bang, 4),
            mean_x_m=round(mx, 4),
            mean_y_m=round(my, 4),
            map_confidence=round(conf, 4),
            outlier_prob=round(float(outlier_prob), 4),
            n_arc_cells=int(lx.size),
        )

    def occupied_mask(self, *, prob_thresh: float = 0.62, min_em_mass: float = 0.45) -> np.ndarray:
        grid_p = self.prob.reshape(self.ny, self.nx)
        mass_ok = (
            (self.em_hit_mass >= min_em_mass)
            | (self.wall_prior >= 1.0)
            | (self.tactile_prior >= 1.0)
        ).reshape(self.ny, self.nx)
        # Range-adaptive 4-neighbor NMS: keep near/mid surfaces crisp (1-2 cells) and collapse
        # wide far-zone arcs (> 1.55 m) tightly onto their peak so isolated small far objects
        # don't smear into banana arcs.
        pad = np.pad(grid_p, 1, mode="constant", constant_values=0.0)
        nbmax = np.maximum.reduce([pad[1:-1, :-2], pad[1:-1, 2:], pad[:-2, 1:-1], pad[2:, 1:-1]])
        if self.near_far_stratified:
            min_r = self.min_hit_range.reshape(self.ny, self.nx)
            nms_margin = np.where(np.isfinite(min_r) & (min_r > 1.55), 0.035, 0.10)
            peak = grid_p >= (nbmax - nms_margin)
        else:
            peak = grid_p >= nbmax - 0.10
        return (grid_p >= prob_thresh) & mass_ok & peak

    def range_stratified_masks(
        self,
        *,
        prob_thresh: float = 0.62,
        min_em_mass: float = 0.45,
        free_prob_max: float = 0.26,
        min_free_counts: float = 0.75,
    ) -> dict[str, np.ndarray]:
        """Decompose the map into near/mid/far occupied layers plus verified-free vs unknown space."""
        occ = self.occupied_mask(prob_thresh=prob_thresh, min_em_mass=min_em_mass)
        min_r = self.min_hit_range.reshape(self.ny, self.nx)
        grid_p = self.prob.reshape(self.ny, self.nx)
        fc = self.free_counts.reshape(self.ny, self.nx)
        near = occ & (min_r <= self.near_range_m)
        mid = occ & (min_r > self.near_range_m) & (min_r <= self.far_range_m)
        far = occ & (min_r > self.far_range_m)
        # Tactile/LineSlam priors without sonar range default to near safety layer
        prior_only = occ & ~np.isfinite(min_r)
        near = near | prior_only
        verified_free = (~occ) & (grid_p <= free_prob_max) & (fc >= min_free_counts)
        unknown = (~occ) & (~verified_free)
        return {
            "occupied": occ,
            "near_objects": near,
            "mid_objects": mid,
            "far_objects": far,
            "verified_free": verified_free,
            "unknown": unknown,
        }


# ------------------------------------------------------------------ Near/Far Polar Clear-Path View Extractor


@dataclass(frozen=True)
class PassableGap:
    """Detected passable opening flanked by near obstacle(s) leading into a deeper clear corridor."""

    center_yaw_rad: float
    angular_span_rad: float
    flank_dist_m: float
    estimated_width_m: float
    verified_clear_m: float
    unblocked_m: float


@dataclass(frozen=True)
class PolarClearPathView:
    """Robot-width swept polar clear-path horizon separating near/mid/far blockers from verified free corridors."""

    bearings_rad: tuple[float, ...]
    verified_clear_m: tuple[float, ...]
    unblocked_m: tuple[float, ...]
    blocker_class: tuple[str, ...]  # "near" | "mid" | "far" | "open_clear" | "unknown_frontier"
    best_clear_heading_rad: float
    max_verified_clear_m: float
    max_unblocked_m: float
    near_blocked_fraction: float
    far_visible_fraction: float
    passable_gaps: tuple[PassableGap, ...]


def _mapper_to_occ_and_free_grids(
    mapper,
    bounds: tuple[float, float, float, float],
    res: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray | None]:
    """Extract (occupied_mask, verified_free_mask, optional_min_range_grid) for any supported mapper."""
    x0, x1, y0, y1 = bounds
    nx = int(math.ceil((x1 - x0) / res))
    ny = int(math.ceil((y1 - y0) / res))
    if isinstance(mapper, ForwardModelEMMap):
        layers = mapper.range_stratified_masks()
        return layers["occupied"], layers["verified_free"], mapper.min_hit_range.reshape(mapper.ny, mapper.nx)
    if isinstance(mapper, EvidentialSonarMap):
        occ = mapper.occupied_mask()
        vfree = (~occ) & (mapper.m_free >= 0.45) & (mapper.m_occ < 0.25)
        return occ, vfree, None
    # SparseMap fallback
    occ = np.zeros((ny, nx), dtype=bool)
    vfree = np.zeros((ny, nx), dtype=bool)
    ox_i = int(math.floor(x0 / res))
    oy_i = int(math.floor(y0 / res))
    for (bx, by), blk in mapper.blocks.items():
        lg = blk[4].reshape(16, 16)
        hits = blk[5].reshape(16, 16)
        for mask_src, dst in (((lg >= 1.2) & (hits >= 2), occ), ((lg <= -0.9), vfree)):
            if not mask_src.any():
                continue
            jy, jx = np.nonzero(mask_src)
            ix_g = bx * 16 + jx - ox_i
            iy_g = by * 16 + jy - oy_i
            ok = (ix_g >= 0) & (ix_g < nx) & (iy_g >= 0) & (iy_g < ny)
            dst[iy_g[ok], ix_g[ok]] = True
    vfree &= ~occ
    return occ, vfree, None


def extract_clear_path_view(
    mapper,
    pose_xyyaw: tuple[float, float, float],
    *,
    bounds: tuple[float, float, float, float] | None = None,
    res: float | None = None,
    robot_radius_m: float = 0.145,
    n_bins: int = 72,
    fov_rad: float = math.tau,
    max_range_m: float = MAX_RANGE_M,
    step_m: float = 0.04,
    near_range_m: float = 0.85,
    far_range_m: float = 1.80,
    goal_xy: tuple[float, float] | None = None,
) -> PolarClearPathView:
    """Compute a robot-width swept polar clear-path horizon separating near/mid/far blockers and open corridors."""
    if bounds is None:
        if hasattr(mapper, "x0"):
            bounds = (mapper.x0, mapper.x1, mapper.y0, mapper.y1)
        else:
            raise ValueError("bounds must be supplied for SparseMap")
    if res is None:
        res = float(getattr(mapper, "res", 0.04))

    occ, vfree, _ = _mapper_to_occ_and_free_grids(mapper, bounds, res)
    ny, nx = occ.shape
    x0, _, y0, _ = bounds
    rx, ry, ryaw = (float(pose_xyyaw[0]), float(pose_xyyaw[1]), float(pose_xyyaw[2]))

    if abs(fov_rad - math.tau) < 1e-6:
        rel_angs = np.linspace(-math.pi, math.pi, n_bins, endpoint=False)
    else:
        rel_angs = np.linspace(-0.5 * fov_rad, 0.5 * fov_rad, n_bins)
    bearings = np.asarray([wrap(ryaw + float(a)) for a in rel_angs], dtype=np.float64)

    dists = np.arange(0.08, max_range_m + 1e-9, step_m, dtype=np.float64)
    lat_offsets = np.asarray(
        [-robot_radius_m, -0.5 * robot_radius_m, 0.0, 0.5 * robot_radius_m, robot_radius_m],
        dtype=np.float64,
    )

    cos_b = np.cos(bearings)[:, None, None]  # (B, 1, 1)
    sin_b = np.sin(bearings)[:, None, None]
    d_grid = dists[None, :, None]            # (1, D, 1)
    lat_grid = lat_offsets[None, None, :]    # (1, 1, L)

    wx = rx + d_grid * cos_b - lat_grid * sin_b
    wy = ry + d_grid * sin_b + lat_grid * cos_b
    ix = np.floor((wx - x0) / res).astype(np.int32)
    iy = np.floor((wy - y0) / res).astype(np.int32)
    inside = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    ix_c = np.clip(ix, 0, nx - 1)
    iy_c = np.clip(iy, 0, ny - 1)

    occ_hit = (~inside) | occ[iy_c, ix_c]
    # Space inside the robot's own starting footprint (d <= robot_radius) does not require external
    # sonar free-carving (still blocked if explicitly occupied).
    in_self_footprint = d_grid <= (robot_radius_m + 0.02)
    free_ok = inside & (vfree[iy_c, ix_c] | (in_self_footprint & ~occ[iy_c, ix_c]))

    # Per (bearing, dist): blocked if ANY lateral robot-width sample hits obstacle; verified_free if ALL are verified free
    step_blocked = occ_hit.any(axis=2)       # (B, D)
    step_vfree = free_ok.all(axis=2)         # (B, D)

    verified_clear = np.zeros(n_bins, dtype=np.float64)
    unblocked = np.zeros(n_bins, dtype=np.float64)
    blocker_cls: list[str] = []
    near_cnt = 0
    far_vis_cnt = 0

    for i in range(n_bins):
        blk_idx = np.nonzero(step_blocked[i])[0]
        ub = float(dists[blk_idx[0]]) if blk_idx.size else float(max_range_m)
        non_free = np.nonzero(~step_vfree[i])[0]
        vc = float(dists[non_free[0]]) if non_free.size else float(max_range_m)
        vc = min(vc, ub)
        unblocked[i] = ub
        verified_clear[i] = vc

        if blk_idx.size:
            if ub <= near_range_m:
                cls_i = "near"
                near_cnt += 1
            elif ub <= far_range_m:
                cls_i = "mid"
            else:
                cls_i = "far"
                far_vis_cnt += 1
        elif vc >= max_range_m - 0.14:
            cls_i = "open_clear"
            far_vis_cnt += 1
        else:
            cls_i = "unknown_frontier"
            if vc >= far_range_m:
                far_vis_cnt += 1
        blocker_cls.append(cls_i)

    # Detect passable doorways/gaps between near blockers opening into far/deep corridors
    is_full_360 = abs(fov_rad - math.tau) < 1e-6
    ang_step = (fov_rad / n_bins) if is_full_360 else (fov_rad / max(n_bins - 1, 1))
    is_deep = (unblocked >= 1.40) & (verified_clear >= 1.00)
    gaps: list[PassableGap] = []
    i = 0
    while i < n_bins:
        if not is_deep[i]:
            i += 1
            continue
        j = i
        while j < n_bins and is_deep[j]:
            j += 1
        # Check flanking bearings (within 1-2 bins so 1-bin grazing transitions still detect the near flank)
        flank_dists: list[float] = []
        for off in (1, 2):
            li = (i - off) % n_bins if is_full_360 else (i - off)
            if 0 <= li < n_bins and blocker_cls[li] == "near":
                flank_dists.append(float(unblocked[li]))
                break
        for off in (0, 1):
            ri = ((j + off) % n_bins) if is_full_360 else (j + off)
            if 0 <= ri < n_bins and blocker_cls[ri] == "near":
                flank_dists.append(float(unblocked[ri]))
                break
        if flank_dists:
            flank_d = float(np.mean(flank_dists))
            span = max(ang_step, (j - i) * ang_step)
            mid_idx = i + (j - i) // 2
            est_w = 2.0 * flank_d * math.sin(min(0.5 * span, 0.45 * math.pi)) + 2.0 * robot_radius_m
            gaps.append(
                PassableGap(
                    center_yaw_rad=float(bearings[mid_idx]),
                    angular_span_rad=round(span, 4),
                    flank_dist_m=round(flank_d, 3),
                    estimated_width_m=round(est_w, 3),
                    verified_clear_m=round(float(verified_clear[i:j].max()), 3),
                    unblocked_m=round(float(unblocked[i:j].max()), 3),
                )
            )
        i = j

    # Pick optimal clear-path heading (longest verified corridor + angular safety margin + optional goal bias)
    # 3-bin smoothed clearance avoids picking a razor-thin 1-bin crack right next to a near corner
    if abs(fov_rad - math.tau) < 1e-6:
        vc_smooth = 0.5 * verified_clear + 0.25 * np.roll(verified_clear, 1) + 0.25 * np.roll(verified_clear, -1)
    else:
        vc_pad = np.pad(verified_clear, 1, mode="edge")
        vc_smooth = 0.5 * verified_clear + 0.25 * vc_pad[:-2] + 0.25 * vc_pad[2:]
    scores = vc_smooth + 0.30 * unblocked
    if goal_xy is not None:
        g_yaw = math.atan2(float(goal_xy[1]) - ry, float(goal_xy[0]) - rx)
        align = np.cos(np.asarray([wrap(float(b) - g_yaw) for b in bearings], dtype=np.float64))
        scores = scores + 0.55 * align
    best_i = int(np.argmax(scores))

    return PolarClearPathView(
        bearings_rad=tuple(round(float(b), 4) for b in bearings),
        verified_clear_m=tuple(round(float(v), 3) for v in verified_clear),
        unblocked_m=tuple(round(float(v), 3) for v in unblocked),
        blocker_class=tuple(blocker_cls),
        best_clear_heading_rad=float(bearings[best_i]),
        max_verified_clear_m=round(float(verified_clear.max()), 3),
        max_unblocked_m=round(float(unblocked.max()), 3),
        near_blocked_fraction=round(near_cnt / max(n_bins, 1), 4),
        far_visible_fraction=round(far_vis_cnt / max(n_bins, 1), 4),
        passable_gaps=tuple(gaps),
    )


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


# ------------------------------------------------------------------ Near-vs-Far & Farthest Clear-Path Benchmark


@dataclass(frozen=True)
class NearFarScenario:
    """Scenario testing near-vs-far object separation, doorway passability, specular protection, and clear-path reach."""

    name: str
    room: ProbMapRoom
    sweep_poses: tuple[tuple[float, float], ...]
    eval_pose_xyyaw: tuple[float, float, float]
    fov_rad: float
    n_bins: int
    outlier_prob: float
    specular_dropout_prob: float = 0.0
    expect_far_wall: bool = True
    expect_min_gaps: int = 1


def default_near_far_scenarios() -> tuple[NearFarScenario, ...]:
    """Four tough near-vs-far and farthest clear-path view geometries."""
    return (
        NearFarScenario(
            name="doorway_to_far_hall",
            room=ProbMapRoom(
                name="doorway_to_far_hall",
                bounds=(-0.50, 2.90, -1.20, 1.20),
                tall_boxes=((0.58, 0.56, 0.05, 0.32), (0.58, -0.56, 0.05, 0.32)),  # 0.48 m doorway at x=0.58
                low_curbs=(),
                seed=701,
            ),
            sweep_poses=((0.0, 0.0), (0.0, 0.14), (0.0, -0.14)),
            eval_pose_xyyaw=(0.0, 0.0, 0.0),
            fov_rad=math.radians(130.0),
            n_bins=27,
            outlier_prob=0.08,
            expect_far_wall=True,
            expect_min_gaps=1,
        ),
        NearFarScenario(
            name="open_corridor_gt3m",
            room=ProbMapRoom(
                name="open_corridor_gt3m",
                bounds=(-0.40, 3.60, -1.20, 1.20),
                tall_boxes=((0.55, 0.65, 0.10, 0.35), (0.55, -0.65, 0.10, 0.35)),  # 0.60 m doorway -> >3 m open hall
                low_curbs=(),
                seed=702,
            ),
            sweep_poses=((0.0, 0.0),),
            eval_pose_xyyaw=(0.0, 0.0, 0.0),
            fov_rad=math.radians(130.0),
            n_bins=27,
            outlier_prob=0.05,
            expect_far_wall=False,
            expect_min_gaps=1,
        ),
        NearFarScenario(
            name="near_pillar_far_wall",
            room=ProbMapRoom(
                name="near_pillar_far_wall",
                bounds=(-0.40, 2.55, -1.20, 1.20),
                tall_boxes=((0.55, 0.0, 0.04, 0.04),),  # thin 8 cm near pillar at 0.55 m in front of 2.55 m wall
                low_curbs=(),
                seed=704,
            ),
            sweep_poses=((0.0, 0.0), (0.0, 0.20), (0.0, -0.20)),
            eval_pose_xyyaw=(0.0, 0.0, 0.0),
            fov_rad=math.radians(130.0),
            n_bins=27,
            outlier_prob=0.05,
            expect_far_wall=True,
            expect_min_gaps=2,
        ),
        NearFarScenario(
            name="specular_walls_open_hall",
            room=ProbMapRoom(
                name="specular_walls_open_hall",
                bounds=(-0.40, 3.55, -1.10, 1.10),
                # Near angled-incidence flanking walls (y=+-0.55) with 0.70 m open corridor > 3.0 m
                tall_boxes=((0.75, 0.65, 0.35, 0.12), (0.75, -0.65, 0.35, 0.12)),
                low_curbs=(),
                seed=705,
            ),
            sweep_poses=((0.0, 0.0), (0.12, 0.0)),
            eval_pose_xyyaw=(0.0, 0.0, 0.0),
            fov_rad=math.radians(130.0),
            n_bins=27,
            outlier_prob=0.05,
            specular_dropout_prob=0.28,  # 28% grazing specular no-echo dropouts on side walls (|yaw|>28 deg)
            expect_far_wall=False,
            expect_min_gaps=1,
        ),
    )


def _gt_polar_clear_reach(
    room: ProbMapRoom,
    pose_xyyaw: tuple[float, float, float],
    bearings_rad: Sequence[float],
    *,
    robot_radius_m: float = 0.145,
    max_range_m: float = MAX_RANGE_M,
    step_m: float = 0.04,
) -> np.ndarray:
    """Ground-truth swept robot-width clear-path distance along each bearing."""
    rx, ry, _ = pose_xyyaw
    dists = np.arange(0.08, max_range_m + 1e-9, step_m)
    out = np.full(len(bearings_rad), max_range_m, dtype=np.float64)
    for i, b in enumerate(bearings_rad):
        cb, sb = math.cos(b), math.sin(b)
        for d in dists:
            wx = rx + float(d) * cb
            wy = ry + float(d) * sb
            if _surface_distance(wx, wy, room, include_low_curbs=False) <= robot_radius_m:
                out[i] = float(d)
                break
    return out


def run_near_far_clear_path_benchmark(
    *,
    scenarios: Sequence[NearFarScenario] | None = None,
    res: float = 0.04,
) -> dict[str, object]:
    """Compare M0..M3_v2 on near/far separation, doorway passability, specular protection, and farthest clear-path view."""
    scenarios = tuple(default_near_far_scenarios() if scenarios is None else scenarios)
    methods = ("M0_sparse_default", "M1_sparse_tuned", "M2_evidential_ds", "M3_forward_em_v1", "M3_forward_em_near_far")
    per_method: dict[str, list[dict[str, float]]] = {m: [] for m in methods}
    per_scenario: dict[str, dict[str, dict[str, float]]] = {}

    for sc in scenarios:
        rng = np.random.default_rng(sc.room.seed)
        samples: list[tuple[float, float, float, float, float | None, tuple[float, float]]] = []
        t = 0.0
        for px, py in sc.sweep_poses:
            for ang in np.linspace(-0.5 * sc.fov_rad, 0.5 * sc.fov_rad, 45):
                r = _ray_cone_echo(px, py, float(ang), sc.room, rng, outlier_prob=sc.outlier_prob)
                # Inject realistic grazing specular no-echo dropouts on steep side walls
                if sc.specular_dropout_prob > 0.0 and r is not None and r < 1.15 and abs(ang) > math.radians(28.0):
                    if rng.random() < sc.specular_dropout_prob:
                        r = None
                samples.append((t, px, py, float(ang), r, (px, py)))
                t += 0.05

        per_scenario[sc.name] = {}
        for mid in methods:
            t0 = time.perf_counter()
            if mid == "M0_sparse_default":
                mp = SparseMap(resolution_m=res)
            elif mid == "M1_sparse_tuned":
                mp = SparseMap.tuned(resolution_m=res) if hasattr(SparseMap, "tuned") else SparseMap(resolution_m=res, sigma_div=5.5, l_free=1.05)
            elif mid == "M2_evidential_ds":
                mp = EvidentialSonarMap(sc.room.bounds, res=res)
            elif mid == "M3_forward_em_v1":
                mp = ForwardModelEMMap(sc.room.bounds, res=res, near_far_stratified=False)
            else:
                mp = ForwardModelEMMap(sc.room.bounds, res=res, near_far_stratified=True)

            for ts, sx, sy, yaw, r, pv in samples:
                mp.add_sample(ts, sx, sy, yaw, r, pivot=pv)
            if isinstance(mp, ForwardModelEMMap):
                mp.solve_em(n_iters=5)
            view = extract_clear_path_view(
                mp,
                sc.eval_pose_xyyaw,
                bounds=sc.room.bounds,
                res=res,
                fov_rad=sc.fov_rad,
                n_bins=sc.n_bins,
            )
            dt_ms = (time.perf_counter() - t0) * 1e3

            gt_reach = _gt_polar_clear_reach(sc.room, sc.eval_pose_xyyaw, view.bearings_rad)
            gt_max = float(gt_reach.max())
            vc_arr = np.asarray(view.verified_clear_m, dtype=np.float64)
            ub_arr = np.asarray(view.unblocked_m, dtype=np.float64)
            # Safe over-estimation check: did verified_clear_m overshoot ground-truth obstacles by > 12 cm?
            unsafe_overshoot = int(np.sum((vc_arr - gt_reach) > 0.12))
            # Near wall preservation on near-blocked ground-truth bearings (gt <= 0.85 m)
            near_gt = gt_reach <= 0.85
            near_preserved = float(np.mean(ub_arr[near_gt] <= 1.05)) if near_gt.any() else 1.0
            # Far wall cell detection when scenario has a far wall inside [1.8, 3.0] m
            far_cells = 0
            near_cells = 0
            if isinstance(mp, ForwardModelEMMap):
                layers = mp.range_stratified_masks()
                near_cells = int(layers["near_objects"].sum())
                far_cells = int(layers["far_objects"].sum())
            else:
                occ_g, _, _ = _mapper_to_occ_and_free_grids(mp, sc.room.bounds, res)
                iy_o, ix_o = np.nonzero(occ_g)
                if ix_o.size:
                    ox_w = sc.room.bounds[0] + (ix_o + 0.5) * res
                    oy_w = sc.room.bounds[2] + (iy_o + 0.5) * res
                    od = np.hypot(ox_w - sc.eval_pose_xyyaw[0], oy_w - sc.eval_pose_xyyaw[1])
                    near_cells = int(np.sum(od <= 0.85))
                    far_cells = int(np.sum(od > 1.80))

            row = {
                "gt_max_clear_m": round(gt_max, 3),
                "max_verified_clear_m": view.max_verified_clear_m,
                "clear_horizon_ratio": round(min(1.0, view.max_verified_clear_m / max(gt_max, 1e-6)), 4),
                "max_unblocked_m": view.max_unblocked_m,
                "polar_vclear_mae_cm": round(float(np.mean(np.abs(vc_arr - gt_reach))) * 100.0, 2),
                "polar_unblk_mae_cm": round(float(np.mean(np.abs(ub_arr - gt_reach))) * 100.0, 2),
                "unsafe_overshoot_bins": unsafe_overshoot,
                "near_wall_preservation": round(near_preserved, 4),
                "near_cells": near_cells,
                "far_cells": far_cells,
                "far_wall_detected": float(1.0 if (not sc.expect_far_wall or far_cells >= 4) else 0.0),
                "gaps_detected": len(view.passable_gaps),
                "gap_hit": float(1.0 if len(view.passable_gaps) >= sc.expect_min_gaps else 0.0),
                "runtime_ms": round(dt_ms, 2),
            }
            per_scenario[sc.name][mid] = row
            per_method[mid].append(row)

    summary = {}
    for mid, rows in per_method.items():
        summary[mid] = {
            "mean_max_verified_clear_m": round(float(np.mean([r["max_verified_clear_m"] for r in rows])), 3),
            "mean_clear_horizon_ratio": round(float(np.mean([r["clear_horizon_ratio"] for r in rows])), 4),
            "mean_polar_vclear_mae_cm": round(float(np.mean([r["polar_vclear_mae_cm"] for r in rows])), 2),
            "mean_polar_unblk_mae_cm": round(float(np.mean([r["polar_unblk_mae_cm"] for r in rows])), 2),
            "total_unsafe_overshoot_bins": int(sum(r["unsafe_overshoot_bins"] for r in rows)),
            "mean_near_wall_preservation": round(float(np.mean([r["near_wall_preservation"] for r in rows])), 4),
            "far_wall_detection_rate": round(float(np.mean([r["far_wall_detected"] for r in rows])), 4),
            "passable_gap_recall": round(float(np.mean([r["gap_hit"] for r in rows])), 4),
            "mean_runtime_ms": round(float(np.mean([r["runtime_ms"] for r in rows])), 2),
        }

    return {
        "schema_version": "openmbot.near_far_clear_path.benchmark.v1",
        "simulation_only": True,
        "resolution_m": res,
        "summary_by_method": summary,
        "per_scenario": per_scenario,
    }
