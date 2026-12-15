"""Sparse planar map: occupancy log-odds plus a planar TSDF in 16x16-cell blocks allocated on demand.

Cells live in the odom frame (x forward, y left, metres). A block is created the first time a ray
touches it, so the map has no fixed bounds (VDB-like). Each cell stores
  occ  int8   log-odds evidence, -16..16 (0 = unknown),
  sdf  int8   signed distance to the nearest echo surface / truncation * 127 (+ = free side),
  w    uint8  TSDF weight in quarter units (running-average confidence, capped at W_MAX).
Only changed blocks are sent: encode_block() packs sdf, w, occ (256 bytes each) as base64.
"""

import base64
import math
from array import array

BLOCK = 16
CELLS = BLOCK * BLOCK
W_MAX = 60
OCC_LIMIT = 16


class SparseMap:
    def __init__(self, resolution_m=0.04, truncation_m=0.08, beam_half_rad=math.radians(12.0),
                 rays=7, carve_max_m=2.0):
        self.res, self.trunc = resolution_m, truncation_m
        self.beam_half, self.rays, self.carve_max = beam_half_rad, rays, carve_max_m
        self.blocks = {}      # (bx, by) -> [occ, sdf, w, rev]
        self.rev = 0
        self.epoch = 0
        self.dirty = set()
        self.updates = 0

    def clear(self):
        self.blocks.clear()
        self.dirty.clear()
        self.rev = 0
        self.epoch += 1
        self.updates = 0

    # -- cell access ---------------------------------------------------------------------------
    def _cell(self, cx, cy):
        key = (cx // BLOCK, cy // BLOCK)
        block = self.blocks.get(key)
        if block is None:
            block = self.blocks[key] = [array("b", bytes(CELLS)), array("b", bytes(CELLS)),
                                        array("B", bytes(CELLS)), 0]
        return key, block, (cy % BLOCK) * BLOCK + (cx % BLOCK)

    def cell_of(self, x, y):
        return math.floor(x / self.res), math.floor(y / self.res)

    def sample(self, x, y):
        """(occ, sdf_m, weight) at a world point; unknown cells give (0, None, 0)."""
        cx, cy = self.cell_of(x, y)
        block = self.blocks.get((cx // BLOCK, cy // BLOCK))
        if block is None:
            return 0, None, 0
        i = (cy % BLOCK) * BLOCK + (cx % BLOCK)
        w = block[2][i]
        return block[0][i], (block[1][i] / 127.0 * self.trunc if w else None), w / 4.0

    # -- integration -----------------------------------------------------------------------------
    def integrate(self, sx, sy, yaw, range_m):
        """One sonar sample from (sx, sy) heading yaw. range_m None = no echo (free-space carving
        only, low weight, never creates occupied cells)."""
        hit = range_m is not None
        reach = (range_m + self.trunc) if hit else self.carve_max
        reach = min(reach, self.carve_max + self.trunc)
        updates = {}
        step = self.res * 0.5
        n = max(1, int(reach / step))
        for k in range(self.rays):
            frac = 0.0 if self.rays == 1 else (k / (self.rays - 1) * 2 - 1)
            angle = yaw + frac * self.beam_half
            dx, dy = math.cos(angle), math.sin(angle)
            for i in range(n + 1):
                t = i * step
                cell = self.cell_of(sx + dx * t, sy + dy * t)
                if hit:
                    s = range_m - t  # + in front of the surface
                    if s > self.trunc:
                        upd = (-2, 1.0, 1.0)   # free space: occ delta, sdf (in trunc units), weight
                    elif s >= -self.trunc:
                        upd = ((3 if abs(s) <= self.res else 0), max(-1.0, min(1.0, s / self.trunc)), 1.0)
                    else:
                        break
                else:
                    upd = (-1, 1.0, 0.25)
                old = updates.get(cell)
                if old is None or abs(upd[1]) < abs(old[1]) or (upd[0] > old[0]):
                    updates[cell] = upd
        for (cx, cy), (docc, sdf, weight) in updates.items():
            key, block, i = self._cell(cx, cy)
            occ, sdfs, ws = block[0], block[1], block[2]
            occ[i] = max(-OCC_LIMIT, min(OCC_LIMIT, occ[i] + docc))
            w0 = ws[i] / 4.0  # stored in quarter units
            w1 = min(float(W_MAX), w0 + weight)
            sdfs[i] = max(-127, min(127, round(((sdfs[i] / 127.0) * w0 + sdf * weight) / (w0 + weight) * 127)))
            ws[i] = round(w1 * 4)
            block[3] = self.rev + 1
            self.dirty.add(key)
        self.rev += 1
        self.updates += 1
        return len(updates)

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
                "block": BLOCK, "blocks": [self.encode_block(k) for k in sorted(self.blocks)]}

    def stats(self):
        known = sum(1 for b in self.blocks.values() for w in b[2] if w)
        return {"blocks": len(self.blocks), "cells": known, "updates": self.updates, "rev": self.rev}


def decode_block(encoded):
    """Inverse of encode_block: ((bx, by), sdf int8 list, w uint8 list, occ int8 list)."""
    raw = base64.b64decode(encoded["d"])
    if len(raw) != 3 * CELLS:
        raise ValueError("bad block length")
    sdf = array("b", raw[:CELLS])
    w = array("B", raw[CELLS:2 * CELLS])
    occ = array("b", raw[2 * CELLS:])
    return tuple(encoded["b"]), list(sdf), list(w), list(occ)
