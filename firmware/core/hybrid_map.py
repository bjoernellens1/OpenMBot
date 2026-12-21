# OpenMBot 4-layer adaptive hybrid map (MicroPython + CPython compatible, zero NumPy).
# Install as /hybrid_map.py next to /explore.py.
#
# Combines four complementary spatial representations matched to actual mBot2 sensor precision:
#   Layer 1 - Vector Wall Lines:       straight walls extracted & merged (~24 B/wall, zero stair-stepping).
#   Layer 2 - Coarse Sparse 16x16:     6 cm/cell hashed tiles allocated on demand (free/unknown/frontiers).
#   Layer 3 - Fine 2 cm Detail Patches: packed 1 B/cell (12x12 = 144 B per 0.24 m x 0.24 m patch),
#                                      allocated ONLY when (a) geometry is non-wall / complex,
#                                      (b) measurement is high-precision (close sonar, tactile, or cliff),
#                                      and (c) pose uncertainty is small enough to support 2 cm detail.
#                                      Auto-pruned back to Layer 1 if later explained by a straight wall!
#   Layer 4 - Exact Vector Primitives: deduplicated virtual-bumper tactile contacts (x, y, nx, ny, height)
#                                      and exact overhang/cliff edge segments (never erased by sonar).

import math

CELL_UNKNOWN = 0
CELL_FREE = 1
CELL_OCC = 2
CELL_HAZARD = 3

COARSE_TILE = 16       # 16 x 16 coarse cells per sparse tile (0.96 m x 0.96 m at 6 cm)
PATCH_COARSE = 4       # 4 x 4 coarse cells per fine patch (0.24 m x 0.24 m at 6 cm)

_PACK_STATE_MASK = 0x03
_PACK_CONF_SHIFT = 2
_PACK_CONF_MAX = 63


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _point_to_segment_dist(px, py, x0, y0, x1, y1):
    dx = x1 - x0
    dy = y1 - y0
    l2 = dx * dx + dy * dy
    if l2 <= 1e-9:
        return math.hypot(px - x0, py - y0)
    t = _clamp(((px - x0) * dx + (py - y0) * dy) / l2, 0.0, 1.0)
    return math.hypot(px - (x0 + t * dx), py - (y0 + t * dy))


class HybridMapConfig:
    """Tunable parameters for the 4-layer adaptive hybrid map."""

    def __init__(self, **kw):
        # Mode: "hybrid" | "coarse_only" | "fine_uniform" | "naive_quadtree"
        self.mode = kw.get("mode", "hybrid")

        # Resolution geometry
        self.coarse_cell_m = float(kw.get("coarse_cell_m", 0.06))
        self.fine_sub = int(kw.get("fine_sub", 3))  # 0.06 / 3 = 0.02 m/cell fine resolution
        self.sonar_offset_x = float(kw.get("sonar_offset_x", 0.070))
        self.sonar_max_m = float(kw.get("sonar_max_m", 2.60))
        self.sonar_max_free_m = float(kw.get("sonar_max_free_m", 2.10))

        # 3-gate adaptive detail split criteria (MuJoCo Round 3/4 tuned winner H5_tight_wall_040)
        self.fine_max_range_m = float(kw.get("fine_max_range_m", 0.65))       # close sonar beam <= ~15 cm wide
        self.fine_max_pose_std_m = float(kw.get("fine_max_pose_std_m", 0.035)) # refuse fake 2 cm detail when drifting
        self.fine_min_views = int(kw.get("fine_min_views", 2))                 # require >= 2 bearing octants or tactile/cliff
        self.wall_explain_tol_m = float(kw.get("wall_explain_tol_m", 0.040))   # hits within 4 cm of wall line stay vector
        self.max_fine_patches = int(kw.get("max_fine_patches", 256))           # hard RAM cap (~37 KiB at 144 B/patch)

        # Layer 1 wall-line extraction & promotion
        self.enable_walls = bool(kw.get("enable_walls", self.mode == "hybrid"))
        self.line_fit_tol_m = float(kw.get("line_fit_tol_m", 0.032))
        self.line_min_len_m = float(kw.get("line_min_len_m", 0.45))
        self.line_min_pts = int(kw.get("line_min_pts", 7))
        self.line_merge_angle_deg = float(kw.get("line_merge_angle_deg", 10.0))
        self.line_merge_dist_m = float(kw.get("line_merge_dist_m", 0.055))
        self.line_merge_gap_m = float(kw.get("line_merge_gap_m", 0.12))
        self.wall_end_keep_m = float(kw.get("wall_end_keep_m", 0.16))          # keep 2 cm detail at corners/doorway jambs!
        self.promote_wall_frac = float(kw.get("promote_wall_frac", 0.80))      # prune flat mid-wall fine patches
        self.max_walls = int(kw.get("max_walls", 96))

        # Layer 4 exact tactile & cliff vectors
        self.tactile_merge_m = float(kw.get("tactile_merge_m", 0.05))
        self.max_tactile = int(kw.get("max_tactile", 64))
        self.max_hazards = int(kw.get("max_hazards", 64))

        # Distilled FP32 sonar outlier / floor-echo / multipath filter (mirrors sonar_filter_fp32.h)
        self.enable_sonar_fp32 = bool(kw.get("enable_sonar_fp32", True))
        self.sonar_fp32_thresh = float(kw.get("sonar_fp32_thresh", 0.45))


class SonarFilterFP32:
    """Bit-accurate MicroPython-safe mirror of firmware/core/sonar_filter_fp32.h (97p / 388 B)."""

    W1 = (
        2.025316, -0.631449, 0.359322, 0.051243, 0.850069, 0.866401, 0.140833, -1.341919,
        -6.023519, -1.624160, -0.880217, 1.219102, 0.576426, 0.213594, -1.135057, -0.857496,
        0.715880, -1.153805, -0.273567, 1.040879, -0.227237, 1.526793, 3.257415, 3.511053,
        1.708713, -2.359423, -0.638783, -0.459676, 1.586222, -0.114735, -1.197303, 2.380207,
        1.666667, 0.317385, 0.534109, 0.605143, 0.097258, 1.085209, -1.434144, -2.862341,
        -0.842291, 0.045474, -4.060485, 0.387597, -0.097489, -0.274266, 0.822470, -0.343906,
        -1.465687, -0.115260, -0.533352, -3.471587, -0.307719, 0.096378, -3.820275, 0.717091,
        0.747120, -0.419608, 0.867076, -0.256773, -0.171824, 0.662828, 0.754255, 0.503407,
        0.834285, -2.075078, 1.266521, 1.876788, -0.692592, 0.878123, -1.613028, 1.732839,
        1.137879, 2.120547, -0.707364, 0.640714, 0.503538, -1.318351, -0.497993, 1.075638,
    )
    B1 = (-1.272593, 0.463921, -0.847701, -1.660044, -1.427236, -1.154038, -0.364053, -1.718117)
    W2 = (-3.663882, -3.327933, -3.471016, -1.228539, -3.148548, -3.599599, -2.785556, 3.173359)
    B2 = -1.998763

    @classmethod
    def valid_prob(cls, r_m, r_prev_m, r_prev2_m, v_fwd_mps=0.0, dt_s=0.05,
                   pitch_rad=0.0, roll_rad=0.0, dpitch_rps=0.0, dyaw_rps=0.0):
        if not (math.isfinite(r_m) and math.isfinite(r_prev_m) and math.isfinite(r_prev2_m)
                and math.isfinite(v_fwd_mps) and math.isfinite(dt_s) and dt_s > 0.0
                and math.isfinite(pitch_rad) and math.isfinite(roll_rad)
                and math.isfinite(dpitch_rps) and math.isfinite(dyaw_rps)):
            return 0.0
        dr1 = r_m - r_prev_m
        dr2 = r_m - r_prev2_m
        prev_ag = abs(r_prev_m - r_prev2_m)
        kin_res = dr1 + v_fwd_mps * dt_s
        down_ang = (-pitch_rad + 0.015) if (-pitch_rad + 0.015) > 0.0 else 0.0
        floor_prox = (r_m * down_ang) / 0.044
        x = (
            _clamp(r_m / 3.0, 0.0, 1.5),
            _clamp(dr1 / 0.5, -2.0, 2.0),
            _clamp(dr2 / 0.5, -2.0, 2.0),
            _clamp(prev_ag / 0.5, 0.0, 2.0),
            _clamp(kin_res / 0.35, -2.0, 2.0),
            _clamp(pitch_rad / 0.10, -2.0, 2.0),
            _clamp(abs(roll_rad) / 0.10, 0.0, 2.0),
            _clamp(dpitch_rps / 1.0, -2.0, 2.0),
            _clamp(abs(dyaw_rps) / 2.0, 0.0, 2.0),
            _clamp(floor_prox, 0.0, 2.0),
        )
        logit = cls.B2
        for h in range(8):
            acc = cls.B1[h]
            base = h * 10
            for i in range(10):
                acc += cls.W1[base + i] * x[i]
            logit += cls.W2[h] * math.tanh(acc)
        logit = _clamp(logit, -14.0, 14.0)
        return 1.0 / (1.0 + math.exp(-logit))


class WallLine:
    """Layer 1 compact vector wall segment (~24 B conceptual C struct)."""

    __slots__ = ("x0", "y0", "x1", "y1", "nx", "ny", "obs", "rmse")

    def __init__(self, x0, y0, x1, y1, nx, ny, obs=1, rmse=0.0):
        self.x0 = x0
        self.y0 = y0
        self.x1 = x1
        self.y1 = y1
        self.nx = nx
        self.ny = ny
        self.obs = int(obs)
        self.rmse = float(rmse)

    def length(self):
        return math.hypot(self.x1 - self.x0, self.y1 - self.y0)

    def dist_to_point(self, px, py):
        return _point_to_segment_dist(px, py, self.x0, self.y0, self.x1, self.y1)


class TactileContact:
    """Layer 4 exact virtual-bumper contact primitive."""

    __slots__ = ("x", "y", "nx", "ny", "height_band", "hits", "confidence")

    def __init__(self, x, y, nx, ny, height_band=0, hits=1, confidence=0.8):
        self.x = x
        self.y = y
        self.nx = nx
        self.ny = ny
        self.height_band = int(height_band)
        self.hits = int(hits)
        self.confidence = float(confidence)


class HazardSegment:
    """Layer 4 exact overhang / cliff ledge segment (never erased by sonar)."""

    __slots__ = ("x0", "y0", "x1", "y1", "nx", "ny", "obs")

    def __init__(self, x0, y0, x1, y1, nx, ny, obs=1):
        self.x0 = x0
        self.y0 = y0
        self.x1 = x1
        self.y1 = y1
        self.nx = nx
        self.ny = ny
        self.obs = int(obs)

    def dist_to_point(self, px, py):
        return _point_to_segment_dist(px, py, self.x0, self.y0, self.x1, self.y1)


class CoarseTile:
    """Layer 2 sparse 16x16 coarse tile (~768 B bytearray payload for 0.96 m x 0.96 m)."""

    __slots__ = ("cells", "hits", "visited")

    def __init__(self):
        sz = COARSE_TILE * COARSE_TILE
        self.cells = bytearray(sz)
        self.hits = bytearray(sz)
        self.visited = bytearray(sz)


class FinePatch:
    """Layer 3 packed 1 B/cell fine detail patch (12x12 = 144 B for 0.24 m x 0.24 m at 2 cm)."""

    __slots__ = ("n", "data", "has_tactile", "has_hazard", "updates")

    def __init__(self, n):
        self.n = int(n)
        self.data = bytearray(self.n * self.n)  # bits 0..1: state, bits 2..7: confidence (0..63)
        self.has_tactile = False
        self.has_hazard = False
        self.updates = 0

    def get_state(self, fx, fy):
        return self.data[fy * self.n + fx] & _PACK_STATE_MASK

    def get_conf(self, fx, fy):
        return self.data[fy * self.n + fx] >> _PACK_CONF_SHIFT

    def set_cell(self, fx, fy, state, conf):
        i = fy * self.n + fx
        old_state = self.data[i] & _PACK_STATE_MASK
        if old_state == CELL_HAZARD:
            return  # permanent hazard cells are NEVER downgraded
        c = 0 if conf < 0 else (_PACK_CONF_MAX if conf > _PACK_CONF_MAX else int(conf))
        self.data[i] = (c << _PACK_CONF_SHIFT) | (state & _PACK_STATE_MASK)


class AdaptiveHybridMap:
    """4-layer adaptive hybrid map: vector walls + coarse sparse tiles + gated 2 cm patches + vector contacts/cliffs."""

    def __init__(self, cfg=None):
        self.cfg = cfg if cfg is not None else HybridMapConfig()
        self.coarse_cell_m = self.cfg.coarse_cell_m
        self.fine_sub = self.cfg.fine_sub
        self.fine_cell_m = self.coarse_cell_m / float(self.fine_sub)
        self.patch_n = PATCH_COARSE * self.fine_sub       # 12 at fine_sub=3 (144 B/patch)
        self.patch_m = PATCH_COARSE * self.coarse_cell_m  # 0.24 m at 6 cm coarse

        # Layer 1: Vector wall lines
        self.walls = []
        self._wall_pts = []  # rolling buffer of recent occupied endpoints for incremental wall extraction

        # Layer 2: Coarse sparse 16x16 tiles
        self.coarse_tiles = {}  # (tx, ty) -> CoarseTile
        self.free_count = 0
        self.occ_count = 0
        self.hazard_count = 0

        # Layer 3: Gated fine 2 cm patches + lightweight split-evidence tracker per (px, py)
        self.fine_patches = {}       # (px, py) -> FinePatch
        self._patch_views = {}       # (px, py) -> 8-bit octant view mask
        self._patch_res_hits = {}    # (px, py) -> int count of close non-wall hits
        self.patches_created = 0
        self.patches_pruned = 0
        self.fake_detail_blocked = 0

        # Layer 4: Exact vector tactile contacts & overhang cliff segments
        self.tactile = []
        self.hazards = []

        self._step_count = 0
        self._sonar_hist = []
        self._last_pose = None
        self.sonar_outliers_rejected = 0

    # ------------------------------------------------------------------ Coordinates & Storage

    def world_to_coarse(self, x, y):
        return (int(math.floor(x / self.coarse_cell_m)), int(math.floor(y / self.coarse_cell_m)))

    def coarse_to_world(self, gx, gy):
        return ((gx + 0.5) * self.coarse_cell_m, (gy + 0.5) * self.coarse_cell_m)

    def world_to_patch(self, x, y):
        gx, gy = self.world_to_coarse(x, y)
        return (gx // PATCH_COARSE, gy // PATCH_COARSE)

    def world_to_fine_local(self, x, y):
        px = int(math.floor(x / self.patch_m))
        py = int(math.floor(y / self.patch_m))
        fx = int(math.floor((x - px * self.patch_m) / self.fine_cell_m))
        fy = int(math.floor((y - py * self.patch_m) / self.fine_cell_m))
        fx = 0 if fx < 0 else (self.patch_n - 1 if fx >= self.patch_n else fx)
        fy = 0 if fy < 0 else (self.patch_n - 1 if fy >= self.patch_n else fy)
        return px, py, fx, fy

    def _get_or_create_tile(self, gx, gy):
        tx = gx // COARSE_TILE
        ty = gy // COARSE_TILE
        tile = self.coarse_tiles.get((tx, ty))
        if tile is None:
            tile = CoarseTile()
            self.coarse_tiles[(tx, ty)] = tile
        return tile, (gy - ty * COARSE_TILE) * COARSE_TILE + (gx - tx * COARSE_TILE)

    def get_coarse(self, gx, gy):
        tx = gx // COARSE_TILE
        ty = gy // COARSE_TILE
        tile = self.coarse_tiles.get((tx, ty))
        if tile is None:
            return CELL_UNKNOWN
        return tile.cells[(gy - ty * COARSE_TILE) * COARSE_TILE + (gx - tx * COARSE_TILE)]

    def _set_coarse(self, gx, gy, val):
        tile, idx = self._get_or_create_tile(gx, gy)
        old = tile.cells[idx]
        if old == val or old == CELL_HAZARD:
            return
        if old == CELL_FREE:
            self.free_count -= 1
        elif old == CELL_OCC:
            self.occ_count -= 1
        tile.cells[idx] = val
        if val == CELL_FREE:
            self.free_count += 1
        elif val == CELL_OCC:
            self.occ_count += 1
        elif val == CELL_HAZARD:
            self.hazard_count += 1

    def _get_or_create_patch(self, px, py):
        patch = self.fine_patches.get((px, py))
        if patch is not None:
            return patch
        if len(self.fine_patches) >= self.cfg.max_fine_patches:
            return None
        patch = FinePatch(self.patch_n)
        # Seed fine patch conservatively from existing coarse state (never inventing extra precision!)
        gx0 = px * PATCH_COARSE
        gy0 = py * PATCH_COARSE
        sub = self.fine_sub
        for cy in range(PATCH_COARSE):
            for cx in range(PATCH_COARSE):
                cs = self.get_coarse(gx0 + cx, gy0 + cy)
                if cs == CELL_FREE or cs == CELL_HAZARD:
                    init_c = 6 if cs == CELL_FREE else _PACK_CONF_MAX
                    for dy in range(sub):
                        for dx in range(sub):
                            patch.set_cell(cx * sub + dx, cy * sub + dy, cs, init_c)
        self.fine_patches[(px, py)] = patch
        self.patches_created += 1
        return patch

    def memory_bytes(self):
        """Exact compact C/MicroPython-equivalent payload memory breakdown in bytes."""
        coarse_b = len(self.coarse_tiles) * (COARSE_TILE * COARSE_TILE * 3)
        fine_b = len(self.fine_patches) * (self.patch_n * self.patch_n)
        walls_b = len(self.walls) * 28
        tactile_b = len(self.tactile) * 28
        hazards_b = len(self.hazards) * 28
        return {
            "coarse_bytes": coarse_b,
            "fine_bytes": fine_b,
            "walls_bytes": walls_b,
            "tactile_bytes": tactile_b,
            "hazards_bytes": hazards_b,
            "total_bytes": coarse_b + fine_b + walls_b + tactile_b + hazards_b,
            "coarse_tiles": len(self.coarse_tiles),
            "fine_patches": len(self.fine_patches),
            "wall_count": len(self.walls),
            "tactile_count": len(self.tactile),
            "hazard_count": len(self.hazards),
        }

    # ------------------------------------------------------------------ Layer 1: Wall Lines

    def wall_residual_m(self, x, y):
        """Shortest distance from (x, y) to any confirmed Layer 1 vector wall line (inf if none)."""
        best = 1e9
        for w in self.walls:
            d = w.dist_to_point(x, y)
            if d < best:
                best = d
        return best

    def _fit_line_tls(self, pts):
        """Total-least-squares 2D line fit on list of (x, y); returns (x0, y0, x1, y1, nx, ny, rmse)."""
        n = len(pts)
        if n < 2:
            return None
        mx = 0.0
        my = 0.0
        for px, py in pts:
            mx += px
            my += py
        mx /= n
        my /= n
        sxx = 0.0
        syy = 0.0
        sxy = 0.0
        for px, py in pts:
            dx = px - mx
            dy = py - my
            sxx += dx * dx
            syy += dy * dy
            sxy += dx * dy
        # Principal direction angle via 2x2 symmetric eigendecomposition
        ang = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
        ux = math.cos(ang)
        uy = math.sin(ang)
        nx = -uy
        ny = ux
        tmin = 1e9
        tmax = -1e9
        err2 = 0.0
        for px, py in pts:
            dx = px - mx
            dy = py - my
            t = dx * ux + dy * uy
            if t < tmin:
                tmin = t
            if t > tmax:
                tmax = t
            e = dx * nx + dy * ny
            err2 += e * e
        rmse = math.sqrt(err2 / n)
        return (mx + tmin * ux, my + tmin * uy, mx + tmax * ux, my + tmax * uy, nx, ny, rmse)

    def _wall_cuts_free_space(self, x0, y0, x1, y1):
        """Reject spurious wall hypotheses that cut across robot-visited or confirmed-free floor (e.g. doorways!)."""
        seg = math.hypot(x1 - x0, y1 - y0)
        steps = max(4, int(round(seg / self.coarse_cell_m)))
        free_hits = 0
        for k in range(1, steps):
            t = k / float(steps)
            wx = x0 + t * (x1 - x0)
            wy = y0 + t * (y1 - y0)
            gx, gy = self.world_to_coarse(wx, wy)
            tx, ty = gx // COARSE_TILE, gy // COARSE_TILE
            tile = self.coarse_tiles.get((tx, ty))
            if tile is not None:
                idx = (gy - ty * COARSE_TILE) * COARSE_TILE + (gx - tx * COARSE_TILE)
                if tile.visited[idx] == 1:
                    return True  # A wall can NEVER cut through floor the robot physically drove over!
                if tile.cells[idx] == CELL_FREE:
                    free_hits += 1
        return free_hits > max(1, int(0.30 * (steps - 1)))

    def _near_wall_endpoint(self, x, y, r_m):
        """Return True if (x, y) is near any confirmed wall endpoint (corner / doorway jamb)."""
        for w in self.walls:
            if math.hypot(x - w.x0, y - w.y0) <= r_m or math.hypot(x - w.x1, y - w.y1) <= r_m:
                return True
        return False

    def _merge_or_add_wall(self, cand):
        """Merge candidate WallLine into an existing collinear overlapping wall, else append."""
        if self._wall_cuts_free_space(cand.x0, cand.y0, cand.x1, cand.y1):
            return False
        cos_lim = math.cos(math.radians(self.cfg.line_merge_angle_deg))
        for w in self.walls:
            # Check normal alignment (parallel up to sign flip)
            dot = abs(w.nx * cand.nx + w.ny * cand.ny)
            if dot < cos_lim:
                continue
            # Check perpendicular offset between midpoints
            mx_c = 0.5 * (cand.x0 + cand.x1)
            my_c = 0.5 * (cand.y0 + cand.y1)
            perp = abs((mx_c - w.x0) * w.nx + (my_c - w.y0) * w.ny)
            if perp > self.cfg.line_merge_dist_m:
                continue
            # Check longitudinal overlap or small gap along w's tangent
            tx, ty = -w.ny, w.nx
            w_t0 = 0.0
            w_t1 = (w.x1 - w.x0) * tx + (w.y1 - w.y0) * ty
            if w_t1 < w_t0:
                w_t0, w_t1 = w_t1, w_t0
            c_t0 = (cand.x0 - w.x0) * tx + (cand.y0 - w.y0) * ty
            c_t1 = (cand.x1 - w.x0) * tx + (cand.y1 - w.y0) * ty
            if c_t1 < c_t0:
                c_t0, c_t1 = c_t1, c_t0
            if c_t1 < w_t0 - self.cfg.line_merge_gap_m or c_t0 > w_t1 + self.cfg.line_merge_gap_m:
                continue
            # Merge! Weighted average of normal + union of endpoints projected onto blended line
            tot = float(w.obs + cand.obs)
            sgn = 1.0 if (w.nx * cand.nx + w.ny * cand.ny) >= 0.0 else -1.0
            nx = (w.obs * w.nx + cand.obs * sgn * cand.nx) / tot
            ny = (w.obs * w.ny + cand.obs * sgn * cand.ny) / tot
            nl = math.hypot(nx, ny)
            if nl > 1e-6:
                nx /= nl
                ny /= nl
            tx, ty = -ny, nx
            ox = (w.obs * 0.5 * (w.x0 + w.x1) + cand.obs * mx_c) / tot
            oy = (w.obs * 0.5 * (w.y0 + w.y1) + cand.obs * my_c) / tot
            ts = [
                (w.x0 - ox) * tx + (w.y0 - oy) * ty,
                (w.x1 - ox) * tx + (w.y1 - oy) * ty,
                (cand.x0 - ox) * tx + (cand.y0 - oy) * ty,
                (cand.x1 - ox) * tx + (cand.y1 - oy) * ty,
            ]
            tlo = min(ts)
            thi = max(ts)
            # Verify merged span does not bridge across an open doorway!
            nx0 = ox + tlo * tx
            ny0 = oy + tlo * ty
            nx1 = ox + thi * tx
            ny1 = oy + thi * ty
            if self._wall_cuts_free_space(nx0, ny0, nx1, ny1):
                continue
            w.x0 = nx0
            w.y0 = ny0
            w.x1 = nx1
            w.y1 = ny1
            w.nx = nx
            w.ny = ny
            w.rmse = (w.obs * w.rmse + cand.obs * cand.rmse) / tot
            w.obs += cand.obs
            return True
        if len(self.walls) < self.cfg.max_walls:
            self.walls.append(cand)
            return True
        return False

    def extract_walls_and_prune(self):
        """Incrementally fit straight wall lines from buffered hits and prune wall-explained fine patches."""
        if not self.cfg.enable_walls:
            return 0
        pts = self._wall_pts
        # Also include confirmed coarse occupied cells not yet explained by walls so long walls extract early
        if len(pts) < 48:
            for (tx, ty), tile in self.coarse_tiles.items():
                gx0 = tx * COARSE_TILE
                gy0 = ty * COARSE_TILE
                cells = tile.cells
                for ly in range(COARSE_TILE):
                    row = ly * COARSE_TILE
                    for lx in range(COARSE_TILE):
                        if cells[row + lx] == CELL_OCC:
                            wx, wy = self.coarse_to_world(gx0 + lx, gy0 + ly)
                            if self.wall_residual_m(wx, wy) > self.cfg.wall_explain_tol_m:
                                pts.append((wx, wy))
                                if len(pts) >= 120:
                                    break
                    if len(pts) >= 120:
                        break
                if len(pts) >= 120:
                    break
        if len(pts) < self.cfg.line_min_pts:
            return 0
        # Deterministic lightweight RANSAC-style extraction (zero random calls, reproducible!)
        used = [False] * len(pts)
        added = 0
        n = len(pts)
        tol = self.cfg.line_fit_tol_m
        min_pts = self.cfg.line_min_pts
        min_len = self.cfg.line_min_len_m

        for i in range(0, n, max(1, n // 18)):
            if used[i]:
                continue
            x1, y1 = pts[i]
            # Pick a partner point 0.25..1.40 m away to form a candidate line hypothesis
            best_inliers = None
            for j in range(i + 1, n, max(1, n // 24)):
                if used[j]:
                    continue
                x2, y2 = pts[j]
                seg = math.hypot(x2 - x1, y2 - y1)
                if seg < 0.22 or seg > 1.80:
                    continue
                ux = (x2 - x1) / seg
                uy = (y2 - y1) / seg
                nx = -uy
                ny = ux
                inliers = []
                for k in range(n):
                    if used[k]:
                        continue
                    px, py = pts[k]
                    perp = abs((px - x1) * nx + (py - y1) * ny)
                    if perp <= tol:
                        inliers.append(k)
                if len(inliers) >= min_pts and (best_inliers is None or len(inliers) > len(best_inliers)):
                    best_inliers = inliers
            if best_inliers is None:
                continue
            # Split into contiguous longitudinal runs (prevents bridging across doorways!)
            sub_pts = [pts[k] for k in best_inliers]
            fit0 = self._fit_line_tls(sub_pts)
            if fit0 is None:
                continue
            fx0, fy0, _, _, nx, ny, _ = fit0
            tx, ty = -ny, nx
            proj = sorted(((pts[k][0] - fx0) * tx + (pts[k][1] - fy0) * ty, k) for k in best_inliers)
            run = [proj[0]]
            runs = []
            for item in proj[1:]:
                if item[0] - run[-1][0] <= 0.22:
                    run.append(item)
                else:
                    runs.append(run)
                    run = [item]
            runs.append(run)
            for r in runs:
                if len(r) < min_pts:
                    continue
                r_pts = [pts[k] for _, k in r]
                fit = self._fit_line_tls(r_pts)
                if fit is None:
                    continue
                wx0, wy0, wx1, wy1, wnx, wny, rmse = fit
                if math.hypot(wx1 - wx0, wy1 - wy0) >= min_len and rmse <= tol:
                    cand = WallLine(wx0, wy0, wx1, wy1, wnx, wny, obs=len(r), rmse=rmse)
                    if self._merge_or_add_wall(cand):
                        added += 1
                        for _, k in r:
                            used[k] = True

        # Keep only unexplained points (bounded buffer)
        self._wall_pts = [pts[k] for k in range(n) if not used[k]][-96:]

        # Promotion / Pruning: free fine patches on FLAT mid-wall spans (keep corners/doorway jambs/clutter/tactile/cliffs!)
        if self.cfg.mode == "hybrid" and self.walls:
            to_prune = []
            explain_tol = self.cfg.wall_explain_tol_m
            end_keep = self.cfg.wall_end_keep_m
            for key, patch in self.fine_patches.items():
                if patch.has_tactile or patch.has_hazard:
                    continue
                if patch.updates < 3:
                    continue
                px, py = key
                pcx = (px + 0.5) * self.patch_m
                pcy = (py + 0.5) * self.patch_m
                if end_keep > 0.0 and self._near_wall_endpoint(pcx, pcy, end_keep + 0.5 * self.patch_m):
                    continue  # Preserve 2 cm detail at wall corners & doorway jambs!
                occ_total = 0
                occ_wall = 0
                pn = patch.n
                for fy in range(pn):
                    for fx in range(pn):
                        if patch.get_state(fx, fy) == CELL_OCC:
                            occ_total += 1
                            wx = px * self.patch_m + (fx + 0.5) * self.fine_cell_m
                            wy = py * self.patch_m + (fy + 0.5) * self.fine_cell_m
                            if self.wall_residual_m(wx, wy) <= explain_tol:
                                occ_wall += 1
                if occ_total >= 2 and (occ_wall / float(occ_total)) >= self.cfg.promote_wall_frac:
                    to_prune.append(key)
            for key in to_prune:
                del self.fine_patches[key]
                self.patches_pruned += 1
        return added

    # ------------------------------------------------------------------ Observations (All 4 Layers)

    def mark_robot_safe(self, x, y, radius_m=0.09):
        """Mark floor currently supporting the robot's drive wheels as verified free."""
        r = max(1, int(round(radius_m / self.coarse_cell_m)))
        cx, cy = self.world_to_coarse(x, y)
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    gx, gy = cx + dx, cy + dy
                    tile, idx = self._get_or_create_tile(gx, gy)
                    if tile.cells[idx] != CELL_HAZARD:
                        self._set_coarse(gx, gy, CELL_FREE)
                        tile.visited[idx] = 1

    def observe_tactile(self, x, y, nx, ny, height_band=0, confidence=0.85, pose_std_m=0.02):
        """Record an exact Layer 4 virtual-bumper contact and trigger Layer 3 fine detail."""
        # Deduplicate into Layer 4 vector contacts
        merged = False
        for c in self.tactile:
            if math.hypot(x - c.x, y - c.y) <= self.cfg.tactile_merge_m and c.height_band == height_band:
                w0 = float(c.hits)
                c.x = (c.x * w0 + x) / (w0 + 1.0)
                c.y = (c.y * w0 + y) / (w0 + 1.0)
                c.hits += 1
                c.confidence = max(c.confidence, confidence)
                merged = True
                break
        if not merged and len(self.tactile) < self.cfg.max_tactile:
            self.tactile.append(TactileContact(x, y, nx, ny, height_band, 1, confidence))

        # Stamp coarse cell
        gx, gy = self.world_to_coarse(x, y)
        tile, idx = self._get_or_create_tile(gx, gy)
        if tile.cells[idx] != CELL_HAZARD:
            tile.hits[idx] = min(255, tile.hits[idx] + 3)
            self._set_coarse(gx, gy, CELL_OCC)

        # Tactile hits are ~2 cm accurate: stamp into fine detail patch (unless coarse_only or severe drift)
        if self.cfg.mode != "coarse_only" and pose_std_m <= self.cfg.fine_max_pose_std_m * 1.5:
            px, py, fx, fy = self.world_to_fine_local(x, y)
            patch = self._get_or_create_patch(px, py)
            if patch is not None:
                patch.has_tactile = True
                patch.updates += 2
                # Stamp 3x3 fine neighborhood (6 cm tactile footprint)
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        nfx, nfy = fx + dx, fy + dy
                        if 0 <= nfx < patch.n and 0 <= nfy < patch.n:
                            conf = 24 if (dx == 0 and dy == 0) else 12
                            patch.set_cell(nfx, nfy, CELL_OCC, max(patch.get_conf(nfx, nfy), conf))

    def observe_hazard_edge(self, rx, ry, yaw, depth_m=0.14, half_w_m=0.16, pose_std_m=0.02):
        """Record an exact Layer 4 overhang/cliff ledge segment + permanent CELL_HAZARD on coarse & fine."""
        ca, sa = math.cos(yaw), math.sin(yaw)
        cx = rx + 0.08 * ca
        cy = ry + 0.08 * sa
        # Edge segment runs perpendicular to heading (left/right along ledge)
        x0 = cx - half_w_m * sa
        y0 = cy + half_w_m * ca
        x1 = cx + half_w_m * sa
        y1 = cy - half_w_m * ca
        # Merge with nearby collinear hazard segment if close
        merged = False
        for h in self.hazards:
            if h.dist_to_point(cx, cy) <= 0.14:
                h.obs += 1
                merged = True
                break
        if not merged and len(self.hazards) < self.cfg.max_hazards:
            self.hazards.append(HazardSegment(x0, y0, x1, y1, -ca, -sa, 1))

        # Stamp coarse permanent CELL_HAZARD arc
        step = 0.5 * self.coarse_cell_m
        d = 0.05
        while d <= depth_m + 1e-6:
            lat = -half_w_m
            while lat <= half_w_m + 1e-6:
                wx = rx + d * ca - lat * sa
                wy = ry + d * sa + lat * ca
                gx, gy = self.world_to_coarse(wx, wy)
                self._set_coarse(gx, gy, CELL_HAZARD)
                lat += step
            d += step

        # Stamp exact 2 cm cliff boundary into fine detail patch
        if self.cfg.mode != "coarse_only":
            fstep = 0.7 * self.fine_cell_m
            lat = -half_w_m
            while lat <= half_w_m + 1e-6:
                for fd in (0.06, 0.08, 0.10):
                    wx = rx + fd * ca - lat * sa
                    wy = ry + fd * sa + lat * ca
                    px, py, fx, fy = self.world_to_fine_local(wx, wy)
                    patch = self._get_or_create_patch(px, py)
                    if patch is not None:
                        patch.has_hazard = True
                        patch.updates += 1
                        patch.set_cell(fx, fy, CELL_HAZARD, _PACK_CONF_MAX)
                lat += fstep

    def _carve_fine_ray(self, sx, sy, ca, sa, free_len, allocate_all=False):
        """Carve fine free space through fine patches (allocates everywhere ONLY in fine_uniform baseline)."""
        if (not allocate_all and not self.fine_patches) or free_len <= 0.04:
            return
        step = 0.8 * self.fine_cell_m
        d = 0.03
        while d < free_len:
            wx = sx + d * ca
            wy = sy + d * sa
            px = int(math.floor(wx / self.patch_m))
            py = int(math.floor(wy / self.patch_m))
            patch = self._get_or_create_patch(px, py) if allocate_all else self.fine_patches.get((px, py))
            if patch is not None:
                fx = int(math.floor((wx - px * self.patch_m) / self.fine_cell_m))
                fy = int(math.floor((wy - py * self.patch_m) / self.fine_cell_m))
                if 0 <= fx < patch.n and 0 <= fy < patch.n:
                    st = patch.get_state(fx, fy)
                    if st == CELL_HAZARD:
                        break
                    if st == CELL_OCC:
                        if d < free_len - 0.07:
                            nc = patch.get_conf(fx, fy) - 6
                            if nc <= 0:
                                patch.set_cell(fx, fy, CELL_FREE, 8)
                            else:
                                patch.set_cell(fx, fy, CELL_OCC, nc)
                        else:
                            break
                    else:
                        patch.set_cell(fx, fy, CELL_FREE, min(_PACK_CONF_MAX, patch.get_conf(fx, fy) + 3))
            d += step

    def observe_sonar(self, rx, ry, yaw, range_m, pose_std_m=0.015,
                      pitch_rad=0.0, roll_rad=0.0, pitch_rate=0.0, yaw_rate=None, v_fwd=None, dt_s=0.05):
        """Ingest one sonar measurement across all active layers with FP32 outlier & uncertainty gating."""
        self._step_count += 1
        ca, sa = math.cos(yaw), math.sin(yaw)
        sx = rx + self.cfg.sonar_offset_x * ca
        sy = ry + self.cfg.sonar_offset_x * sa
        has_hit = range_m is not None and 0.03 <= range_m <= self.cfg.sonar_max_m

        # Causal FP32 floor-echo / multipath / glitch filter (before ray carving or occupancy writes)
        if self.cfg.enable_sonar_fp32 and has_hit:
            dt_use = dt_s if dt_s > 0.005 else 0.05
            dy_step = 0.0
            if self._last_pose is not None:
                prx, pry, pyaw = self._last_pose
                dy_step = math.atan2(math.sin(yaw - pyaw), math.cos(yaw - pyaw))
                if v_fwd is None:
                    v_fwd = ((rx - prx) * ca + (ry - pry) * sa) / dt_use
                if yaw_rate is None:
                    yaw_rate = dy_step / dt_use
            # If beam jumped >22 deg with level pitch, prior echoes observed a non-overlapping direction
            if abs(dy_step) > 0.38 and abs(pitch_rad) < 0.01 and abs(pitch_rate) < 0.1:
                self._sonar_hist.clear()
            v_use = 0.0 if v_fwd is None else float(v_fwd)
            w_use = 0.0 if yaw_rate is None else float(yaw_rate)
            is_outlier = False
            if len(self._sonar_hist) >= 2:
                p_valid = SonarFilterFP32.valid_prob(
                    range_m, self._sonar_hist[-1], self._sonar_hist[-2],
                    v_use, dt_use, pitch_rad, roll_rad, pitch_rate, w_use,
                )
                if p_valid < self.cfg.sonar_fp32_thresh:
                    is_outlier = True
            self._sonar_hist.append(range_m)
            if len(self._sonar_hist) > 2:
                self._sonar_hist.pop(0)
            self._last_pose = (rx, ry, yaw)
            if is_outlier:
                self.sonar_outliers_rejected += 1
                return
        else:
            self._last_pose = (rx, ry, yaw)

        free_len = min(range_m - 0.05, self.cfg.sonar_max_free_m) if has_hit else self.cfg.sonar_max_free_m

        # Layer 2: Coarse ray carving (with wide-cone doorway un-smearing, hazard-safe)
        if free_len > 0.04:
            step = 0.65 * self.coarse_cell_m
            d = 0.02
            while d < free_len:
                wx = sx + d * ca
                wy = sy + d * sa
                gx, gy = self.world_to_coarse(wx, wy)
                tile, idx = self._get_or_create_tile(gx, gy)
                c = tile.cells[idx]
                if c == CELL_HAZARD:
                    break
                if c == CELL_OCC:
                    if d < free_len - 0.14:
                        nh = max(0, tile.hits[idx] - 2)
                        tile.hits[idx] = nh
                        if nh == 0:
                            self._set_coarse(gx, gy, CELL_FREE)
                        else:
                            break
                    else:
                        break
                elif c == CELL_UNKNOWN:
                    self._set_coarse(gx, gy, CELL_FREE)
                d += step

        # Layer 3: Carve free ray through fine patches (only fine_uniform allocates across open free space)
        if self.cfg.mode != "coarse_only":
            self._carve_fine_ray(sx, sy, ca, sa, free_len, allocate_all=(self.cfg.mode == "fine_uniform"))

        if not has_hit:
            return

        hx = sx + range_m * ca
        hy = sy + range_m * sa
        gx, gy = self.world_to_coarse(hx, hy)
        tile, idx = self._get_or_create_tile(gx, gy)
        if tile.cells[idx] != CELL_HAZARD:
            inc = 2 if range_m <= self.cfg.fine_max_range_m else 1
            tile.hits[idx] = min(6, tile.hits[idx] + inc)
            if tile.hits[idx] >= 2:
                self._set_coarse(gx, gy, CELL_OCC)

        # Feed Layer 1 wall-line extractor (only when pose uncertainty is reasonable)
        if self.cfg.enable_walls and pose_std_m <= 0.05:
            # Skip buffering if already cleanly explained by an existing wall (just increment obs!)
            explained = False
            for w in self.walls:
                if w.dist_to_point(hx, hy) <= self.cfg.wall_explain_tol_m:
                    w.obs += 1
                    explained = True
                    break
            if not explained:
                self._wall_pts.append((hx, hy))
                if len(self._wall_pts) > 120:
                    self._wall_pts = self._wall_pts[-96:]
            if self._step_count % 20 == 0:
                self.extract_walls_and_prune()

        # Layer 3: Fine 2 cm detail allocation/update policy (mode-dependent for controlled benchmarks!)
        mode = self.cfg.mode
        if mode == "coarse_only":
            return

        px, py, fx, fy = self.world_to_fine_local(hx, hy)
        key = (px, py)

        if mode in ("fine_uniform", "naive_quadtree"):
            # Baselines: subdivide without wall/range/uncertainty gating
            patch = self._get_or_create_patch(px, py)
            if patch is not None:
                patch.updates += 1
                nc = min(_PACK_CONF_MAX, patch.get_conf(fx, fy) + 8)
                patch.set_cell(fx, fy, CELL_OCC if nc >= 8 else CELL_UNKNOWN, nc)
            return

        # ---- Adaptive Hybrid 3-Gate Split Criterion ----
        # Gate 1: Measurement precision (sonar beam width scales with range: refuse far blurred echoes!)
        if range_m > self.cfg.fine_max_range_m:
            self.fake_detail_blocked += 1
            return
        # Gate 2: Pose certainty (refuse 2 cm writes when odometry drift would smear fine detail!)
        if pose_std_m > self.cfg.fine_max_pose_std_m:
            self.fake_detail_blocked += 1
            return

        # If patch already exists, update with range-weighted sharpness
        patch = self.fine_patches.get(key)
        if patch is not None:
            patch.updates += 1
            inc_c = 12 if range_m < 0.40 else 8
            nc = min(_PACK_CONF_MAX, patch.get_conf(fx, fy) + inc_c)
            patch.set_cell(fx, fy, CELL_OCC if nc >= 8 else patch.get_state(fx, fy), nc)
            return

        # Gate 3: Non-wall geometric complexity OR doorway-jamb/wall-endpoint detail + multi-view confirmation
        near_end = self.cfg.enable_walls and self.cfg.wall_end_keep_m > 0.0 and self._near_wall_endpoint(hx, hy, self.cfg.wall_end_keep_m)
        if self.cfg.enable_walls and not near_end and self.wall_residual_m(hx, hy) <= self.cfg.wall_explain_tol_m:
            return  # Flat mid-wall already cleanly represented by a 28-byte vector WallLine!

        octant = int(((yaw + math.pi) / (2.0 * math.pi)) * 8.0) & 7
        vmask = self._patch_views.get(key, 0) | (1 << octant)
        self._patch_views[key] = vmask
        rhits = self._patch_res_hits.get(key, 0) + 1
        self._patch_res_hits[key] = rhits

        n_views = 0
        m = vmask
        while m:
            n_views += m & 1
            m >>= 1

        if n_views >= self.cfg.fine_min_views or rhits >= 3:
            patch = self._get_or_create_patch(px, py)
            if patch is not None:
                patch.updates += 1
                patch.set_cell(fx, fy, CELL_OCC, 12)

    # ------------------------------------------------------------------ Unified Hybrid Queries

    def query_point(self, x, y):
        """Return (state, source) at exact world (x, y) using finest available layer."""
        # 1. Exact vector cliff/overhang segments (highest safety priority!)
        for h in self.hazards:
            if h.dist_to_point(x, y) <= 0.04:
                return CELL_HAZARD, "hazard_vec"
        # 2. Exact vector tactile contacts
        for c in self.tactile:
            if math.hypot(x - c.x, y - c.y) <= 0.03:
                return CELL_OCC, "tactile_vec"
        # 3. Fine 2 cm detail patch (if present & decided)
        px = int(math.floor(x / self.patch_m))
        py = int(math.floor(y / self.patch_m))
        patch = self.fine_patches.get((px, py))
        if patch is not None:
            fx = int(math.floor((x - px * self.patch_m) / self.fine_cell_m))
            fy = int(math.floor((y - py * self.patch_m) / self.fine_cell_m))
            if 0 <= fx < patch.n and 0 <= fy < patch.n:
                st = patch.get_state(fx, fy)
                if st != CELL_UNKNOWN:
                    return st, "fine"
        # 4. Vector wall lines (Layer 1) — clean thin boundary without 6 cm coarse stair-step overhang!
        if self.cfg.enable_walls and self.walls:
            wdist = self.wall_residual_m(x, y)
            if wdist <= 0.025:
                return CELL_OCC, "wall_vec"
            # If inside the coarse wide-cone smear band (2.5..8.5 cm) of a well-confirmed wall with no fine patch,
            # defer to the vector wall line's exact boundary (reduces false wall-smear occupancy!).
            if wdist <= 0.085:
                gx, gy = self.world_to_coarse(x, y)
                cs = self.get_coarse(gx, gy)
                if cs == CELL_OCC:
                    return CELL_FREE, "wall_clean"
                return cs, "coarse"
        # 5. Coarse sparse 16x16 tile (Layer 2)
        gx, gy = self.world_to_coarse(x, y)
        return self.get_coarse(gx, gy), "coarse"

    def local_clearance_m(self, x, y, max_r=0.40):
        """Shortest distance from (x, y) to any obstacle or hazard across all 4 layers (capped at max_r)."""
        best = max_r
        # Exact hazards & tactile contacts
        for h in self.hazards:
            d = h.dist_to_point(x, y)
            if d < best:
                best = d
        for c in self.tactile:
            d = math.hypot(x - c.x, y - c.y)
            if d < best:
                best = d
        # Vector walls
        if self.cfg.enable_walls:
            for w in self.walls:
                d = w.dist_to_point(x, y)
                if d < best:
                    best = d
        # Local fine patches overlapping [x - best, x + best]
        px0 = int(math.floor((x - best) / self.patch_m))
        px1 = int(math.floor((x + best) / self.patch_m))
        py0 = int(math.floor((y - best) / self.patch_m))
        py1 = int(math.floor((y + best) / self.patch_m))
        covered_patches = set()
        for py in range(py0, py1 + 1):
            for px in range(px0, px1 + 1):
                patch = self.fine_patches.get((px, py))
                if patch is None:
                    continue
                covered_patches.add((px, py))
                pn = patch.n
                ox = px * self.patch_m
                oy = py * self.patch_m
                fc = self.fine_cell_m
                for fy in range(pn):
                    wy = oy + (fy + 0.5) * fc
                    if abs(wy - y) >= best:
                        continue
                    for fx in range(pn):
                        st = patch.get_state(fx, fy)
                        if st == CELL_OCC or st == CELL_HAZARD:
                            wx = ox + (fx + 0.5) * fc
                            d = math.hypot(wx - x, wy - y)
                            if d < best:
                                best = d
        # Coarse cells (skip ONLY if the overlapping fine patch has explicitly decided this coarse cell is all FREE!)
        r_c = int(math.ceil(best / self.coarse_cell_m))
        cgx, cgy = self.world_to_coarse(x, y)
        sub = self.fine_sub
        for dy in range(-r_c, r_c + 1):
            gy = cgy + dy
            for dx in range(-r_c, r_c + 1):
                gx = cgx + dx
                c = self.get_coarse(gx, gy)
                if c != CELL_OCC and c != CELL_HAZARD:
                    continue
                pkey = (gx // PATCH_COARSE, gy // PATCH_COARSE)
                if pkey in covered_patches:
                    # Only suppress coarse obstacle if the fine patch explicitly observed & cleared this cell
                    patch = self.fine_patches[pkey]
                    lx0 = (gx - pkey[0] * PATCH_COARSE) * sub
                    ly0 = (gy - pkey[1] * PATCH_COARSE) * sub
                    decided_free = True
                    for sdy in range(sub):
                        for sdx in range(sub):
                            if patch.get_state(lx0 + sdx, ly0 + sdy) != CELL_FREE:
                                decided_free = False
                                break
                        if not decided_free:
                            break
                    if decided_free:
                        continue
                wx, wy = self.coarse_to_world(gx, gy)
                d = math.hypot(wx - x, wy - y)
                if d < best:
                    best = d
        return best

    def summary(self):
        mem = self.memory_bytes()
        mem["patches_created"] = self.patches_created
        mem["patches_pruned"] = self.patches_pruned
        mem["fake_detail_blocked"] = self.fake_detail_blocked
        mem["free_cells"] = self.free_count
        mem["occ_cells"] = self.occ_count
        mem["hazard_cells"] = self.hazard_count
        return mem
