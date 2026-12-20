"""Inflated occupancy grid derived only from sensor evidence (SparseMap sonar log-odds plus optional SLAM wall segments)."""

import math

import numpy as np

from ..sparse_map import BLOCK, SparseMap


class InflatedGrid:
    """Dense window over a SparseMap. Cells are occupied when their sonar log-odds and independent-hit count say so.

    Unknown space is treated as free (optimistic planning): the replan trigger and the sonar watchdogs make that safe.
    `inflate_m` grows every occupied cell by robot radius plus margin.
    """

    def __init__(self, bounds, res=0.04, inflate_m=0.17, occ_logodds=1.5, min_hits=2):
        self.x0, self.x1, self.y0, self.y1 = bounds
        self.res, self.inflate_m = res, inflate_m
        self.occ_logodds, self.min_hits = occ_logodds, min_hits
        self.nx = int(math.ceil((self.x1 - self.x0) / res))
        self.ny = int(math.ceil((self.y1 - self.y0) / res))
        self.core = np.zeros((self.ny, self.nx), bool)
        self.extra = np.zeros((self.ny, self.nx), bool)      # SLAM wall cells
        self.inflated = np.zeros((self.ny, self.nx), bool)
        self.near = np.zeros((self.ny, self.nx), bool)       # soft band just outside the inflation
        self.version = 0

    # -- coordinates ---------------------------------------------------------------------------------
    def cell(self, x, y):
        return int(math.floor((y - self.y0) / self.res)), int(math.floor((x - self.x0) / self.res))

    def centre(self, iy, ix):
        return self.x0 + (ix + 0.5) * self.res, self.y0 + (iy + 0.5) * self.res

    def inside(self, iy, ix):
        return 0 <= iy < self.ny and 0 <= ix < self.nx

    def blocked_at(self, x, y):
        iy, ix = self.cell(x, y)
        return (not self.inside(iy, ix)) or bool(self.inflated[iy, ix])

    # -- build ---------------------------------------------------------------------------------------
    def update_from_map(self, smap: SparseMap):
        """Re-read the sonar map (cells in the map frame, resolution must match) and re-inflate."""
        if abs(smap.res - self.res) > 1e-9:
            raise ValueError("grid and SparseMap resolution differ")
        core = np.zeros_like(self.core)
        for (bx, by), block in smap.blocks.items():
            lg = block[4].reshape(BLOCK, BLOCK)
            hits = block[5].reshape(BLOCK, BLOCK)
            occ = (lg >= self.occ_logodds) & (hits >= self.min_hits)
            if not occ.any():
                continue
            jy, jx = np.nonzero(occ)
            gx = bx * BLOCK + jx
            gy = by * BLOCK + jy
            ix = gx - int(math.floor(self.x0 / self.res))
            iy = gy - int(math.floor(self.y0 / self.res))
            ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
            core[iy[ok], ix[ok]] = True
        self.core = core
        self._inflate()

    def set_segments(self, segments):
        """SLAM walls [(x0, y0, x1, y1, ...)] as occupied lines."""
        extra = np.zeros_like(self.extra)
        for s in segments:
            x0, y0, x1, y1 = s[:4]
            m = max(2, int(math.hypot(x1 - x0, y1 - y0) / (0.5 * self.res)))
            for f in np.linspace(0.0, 1.0, m):
                iy, ix = self.cell(x0 + f * (x1 - x0), y0 + f * (y1 - y0))
                if self.inside(iy, ix):
                    extra[iy, ix] = True
        self.extra = extra
        self._inflate()

    def _dilate(self, mask, radius_m):
        r = int(math.ceil(radius_m / self.res))
        out = mask.copy()
        if not mask.any():
            return out
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if (dy or dx) and math.hypot(dy, dx) * self.res <= radius_m + 1e-9:
                    ys = slice(max(dy, 0), self.ny + min(dy, 0))
                    xs = slice(max(dx, 0), self.nx + min(dx, 0))
                    ys0 = slice(max(-dy, 0), self.ny + min(-dy, 0))
                    xs0 = slice(max(-dx, 0), self.nx + min(-dx, 0))
                    out[ys, xs] |= mask[ys0, xs0]
        return out

    def _inflate(self):
        occupied = self.core | self.extra
        self.inflated = self._dilate(occupied, self.inflate_m)
        self.near = self._dilate(occupied, self.inflate_m + 0.12) & ~self.inflated
        self.version += 1

    def occupied_cells(self):
        return int((self.core | self.extra).sum())
