"""2.5D terrain map (height, slope, roughness, floor type, traversability) from the fused 6D pose, IMU
vibration and the quad colour sensor. Method and adapter: docs/TERRAIN.md.

Cells live in the odom frame (x forward, y left, z up, metres) in the same 16x16-cell blocks as
openmbot/sparse_map.py, so the existing diff/snapshot transport can carry them. Nothing here talks to
the robot: feed it streams (add_imu, add_state, add_pose) on one time base (seconds).

The robot only writes while it is on the ground and rolling normally: not stuck/lifted/carried, speed
above MIN_SPEED_M_S, tilt below MAX_TILT_RAD and not inside a pitch jolt. Per cell it keeps
  z        robust running ground height from the three contact points (two wheels, caster) and the axle
           midpoint, taken through the 6D pose and the wheel/caster geometry of model/mbot2_spec.py,
  tilt     mean body tilt while traversing (slope magnitude), gradient of z as the fallback,
  vibration  IMU band power normalised by speed, its spread, and colour reflectance statistics,
  step/edge  bump events (z step beyond what the pitch explains, pitch jolt) and edge-guard marks.
Derived planes (slope, roughness, floor class + confidence, traversability) are recomputed lazily for
dirty blocks only.
"""

import base64
import math
from collections import deque

import numpy as np

from .model import mbot2_spec

BLOCK = 16
CELLS = BLOCK * BLOCK
UNKNOWN_H = -32768              # int16 mm
MIN_SPEED_M_S = 0.04
MAX_TILT_RAD = math.radians(35.0)
FLAG_STUCK = 1 << 5             # OPENMBOT_STATE bits (feat/stuck-detect)
FLAG_LIFTED = 1 << 6
SLOPE_SCALE = 4.0               # exported uint8 = degrees * 4 (max 63.75 deg)
ROUGH_SCALE = 500.0             # exported uint8 = roughness [g per m/s] * 500 (max 0.51)
FLOOR_UNKNOWN, FLOOR_SMOOTH, FLOOR_TILE, FLOOR_CARPET = 0, 1, 2, 3
FLOOR_NAMES = ("unknown", "smooth", "tile", "carpet")
FLOOR_COLORS = {"unknown": "#7a7f87", "smooth": "#d8d2c4", "tile": "#9fb7c9", "carpet": "#a8553f"}
CELL_STEP, CELL_EDGE = 1, 2     # bits of the flags plane
PLANES = ("height", "slope", "rough", "floor", "conf", "trav", "flags")
TRAV_UNKNOWN, TRAV_BLOCKED = 0, 1

WHEEL_R = mbot2_spec.WHEEL_RADIUS_M
HALF_TRACK = mbot2_spec.HALF_TRACK_M
CASTER_X = mbot2_spec.CASTER_X_M
# Contact points in base_link (axle height WHEEL_R above flat ground): left wheel, right wheel,
# axle midpoint (between the wheels), caster ball bottom (CASTER_RADIUS_M - ... = ground).
CONTACTS = ((0.0, HALF_TRACK, -WHEEL_R), (0.0, -HALF_TRACK, -WHEEL_R), (0.0, 0.0, -WHEEL_R),
            (CASTER_X, 0.0, -WHEEL_R))

# Gaussian naive Bayes prototypes (mean, sigma) of [log10(roughness g per m/s), roughness spread (CV),
# reflectance 0..255]. Defaults are tuned on openmbot/sim_terrain.py: calibrate on the real floors.
FLOOR_PROTOTYPES = {
    FLOOR_SMOOTH: ((-1.55, 0.20), (0.20, 0.15), (205.0, 45.0)),
    FLOOR_TILE: ((-1.25, 0.20), (0.30, 0.15), (195.0, 45.0)),
    FLOOR_CARPET: ((-0.66, 0.20), (0.10, 0.15), (85.0, 45.0)),
}


def quat_to_rot(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def frd_to_flu(x, y, z, q):
    """MAVLink ODOMETRY (local FRD, q = body FRD -> world) -> map frame (FLU): y and z flip, (w,x,y,z) -> (w,x,-y,-z)."""
    return x, -y, -z, (q[0], q[1], -q[2], -q[3])


class _Block:
    __slots__ = ("z", "n", "tilt", "nt", "rs", "qs", "nv", "fs", "nf", "step", "flags", "out")

    def __init__(self):
        f = np.float32
        self.z = np.full(CELLS, np.nan, f)
        self.n = np.zeros(CELLS, np.uint16)
        self.tilt = np.zeros(CELLS, f)       # sum of tilt degrees
        self.nt = np.zeros(CELLS, np.uint16)
        self.rs = np.zeros(CELLS, f)         # sum roughness
        self.qs = np.zeros(CELLS, f)         # sum roughness squared (spread feature)
        self.nv = np.zeros(CELLS, np.uint16)
        self.fs = np.zeros(CELLS, f)         # sum reflectance
        self.nf = np.zeros(CELLS, np.uint16)
        self.step = np.zeros(CELLS, f)       # largest step height seen (m)
        self.flags = np.zeros(CELLS, np.uint8)
        self.out = {}                        # derived planes, filled by refresh


class TerrainMap:
    def __init__(self, resolution_m=0.05, slope_limit_deg=15.0, step_limit_m=0.02, step_threshold_m=0.004,
                 jolt_rate_rad_s=0.5, vib_window_s=0.2, imu_noise_g=0.003, class_radius=1, min_vib=3,
                 min_confidence=0.5, reject_m=0.03, prototypes=None, max_events=256):
        self.res = resolution_m
        self.slope_limit, self.step_limit, self.step_thr = slope_limit_deg, step_limit_m, step_threshold_m
        self.jolt_rate, self.vib_window = jolt_rate_rad_s, vib_window_s
        self.imu_noise, self.class_radius, self.min_vib = imu_noise_g, class_radius, min_vib
        self.min_conf, self.reject_m = min_confidence, reject_m
        self.prototypes = prototypes or FLOOR_PROTOTYPES
        self.max_events = max_events
        self.blocks = {}
        self.rev = 0
        self.epoch = 0
        self.dirty = set()          # blocks changed since the last take_diff
        self._stale = set()         # blocks whose derived planes need a refresh
        self.events = []            # point features, oldest first
        self._new_events = []
        self._event_id = 0
        self.stats_counts = {"integrated": 0, "skipped": 0, "rejected": 0}
        self._reset_streams()

    def _reset_streams(self):
        self._imu = deque(maxlen=64)       # (t, ax, ay, az) in g
        self._gy_max = 0.0
        self._state = None                 # (t, v_left, v_right, flags, colour)
        self._z0 = None
        self._last = None                  # (t, x, y)
        self._jolt_until = -1.0
        self._win = deque()                # (s, z, pitch_up, x, y) for the z-step detector
        self._s = 0.0
        self._open = None

    def clear(self):
        self.blocks.clear()
        self.dirty.clear()
        self._stale.clear()
        self.events.clear()
        self._new_events.clear()
        self.rev = 0
        self.epoch += 1
        self._reset_streams()

    # -- streams -----------------------------------------------------------------------------------
    def add_imu(self, t, acc_g, gyro_rad_s):
        """SCALED_IMU sample: accel in g (body axes), gyro in rad/s (y = pitch rate)."""
        self._imu.append((t, acc_g[0], acc_g[1], acc_g[2]))
        self._gy_max = max(self._gy_max, abs(gyro_rad_s[1]))

    def add_state(self, t, colour=None, wheel_left_m_s=0.0, wheel_right_m_s=0.0, flags=0, carried=False):
        """OPENMBOT_STATE: quad colour bytes (4 values 0..255, or None), wheel speeds, flag bits 5/6."""
        refl = None if colour is None else float(np.mean(colour))
        bad = bool(flags & (FLAG_STUCK | FLAG_LIFTED)) or carried
        self._state = (t, wheel_left_m_s, wheel_right_m_s, bad, refl)

    def add_odometry(self, t, x, y, z_down, q_frd):
        """Convenience for MAVLink ODOMETRY (FRD): converts to the map frame and calls add_pose."""
        x, y, z, q = frd_to_flu(x, y, z_down, q_frd)
        return self.add_pose(t, x, y, z, q)

    def mark_edge(self, x, y, radius_m=0.0):
        """Edge-guard mark: the cell(s) become non-traversable."""
        r = int(math.ceil(radius_m / self.res))
        cx, cy = self.cell_of(x, y)
        for j in range(-r, r + 1):
            for i in range(-r, r + 1):
                block, k, key = self._cell(cx + i, cy + j)
                block.flags[k] |= CELL_EDGE
                self._touch(key)

    # -- cells -------------------------------------------------------------------------------------
    def cell_of(self, x, y):
        return math.floor(x / self.res), math.floor(y / self.res)

    def _cell(self, cx, cy):
        key = (cx // BLOCK, cy // BLOCK)
        block = self.blocks.get(key)
        if block is None:
            block = self.blocks[key] = _Block()
        return block, (cy % BLOCK) * BLOCK + (cx % BLOCK), key

    def _touch(self, key):
        self.dirty.add(key)
        self._stale.add(key)

    # -- integration -------------------------------------------------------------------------------
    def add_pose(self, t, x, y, z, q):
        """Fused 6D pose in the map frame (z up, q = body -> world, w x y z). Integrates one step when
        the robot is on the ground and rolling; returns True if the cells were updated."""
        R = quat_to_rot(*q)
        last, self._last = self._last, (t, x, y)
        dt = None if last is None else t - last[0]
        state = self._state if self._state is not None and t - self._state[0] < 0.5 else None
        if state is not None:
            v = 0.5 * (state[1] + state[2])
        elif dt and dt > 0:
            v = math.hypot(x - last[1], y - last[2]) / dt
        else:
            v = 0.0
        gy, self._gy_max = self._gy_max, 0.0
        bad = state is not None and state[3]
        tilt = math.acos(max(-1.0, min(1.0, R[2, 2])))
        jolt = gy > self.jolt_rate
        if jolt:
            self._jolt_until = t + 0.2
        if bad or tilt > MAX_TILT_RAD or abs(v) < MIN_SPEED_M_S or dt is None or dt <= 0:
            self._win.clear()
            self._open = None
            self.stats_counts["skipped"] += 1
            return False
        pitch_up = math.asin(max(-1.0, min(1.0, R[2, 0])))
        self._detect_step(t, x, y, z, pitch_up, v * dt, R)
        if jolt:
            c = R @ np.array(CONTACTS[3])
            self._event(t, x + c[0], y + c[1], "jolt", 0.0)
        if t < self._jolt_until:
            self.stats_counts["skipped"] += 1
            return False
        if self._z0 is None:
            self._z0 = z - WHEEL_R
        pos = np.array((x, y, z))
        pts = [pos + R @ np.array(c) for c in CONTACTS]
        rough = self._vibration(t, abs(v))
        refl = None if state is None else state[4]
        tilt_deg = math.degrees(tilt)
        for p in pts:
            self._add_height(p)
        for p in (pts[2], pts[3], pos):
            block, k, key = self._cell(*self.cell_of(p[0], p[1]))
            block.tilt[k] += tilt_deg
            block.nt[k] = min(block.nt[k] + 1, 65535)
            if rough is not None:
                block.rs[k] += rough
                block.qs[k] += rough * rough
                block.nv[k] = min(block.nv[k] + 1, 65535)
            if refl is not None:
                block.fs[k] += refl
                block.nf[k] = min(block.nf[k] + 1, 65535)
            self._touch(key)
        self.rev += 1
        self.stats_counts["integrated"] += 1
        return True

    def _add_height(self, p):
        block, k, key = self._cell(*self.cell_of(p[0], p[1]))
        zc = float(p[2]) - self._z0
        n = int(block.n[k])
        if n == 0:
            block.z[k] = zc
        else:
            innov = zc - float(block.z[k])
            if n >= 3 and abs(innov) > self.reject_m:
                self.stats_counts["rejected"] += 1
                return
            block.z[k] += max(1.0 / (n + 1), 0.1) * max(-0.01, min(0.01, innov))
        block.n[k] = min(n + 1, 65535)
        self._touch(key)

    def _vibration(self, t, speed):
        """Roughness (g per m/s) from the high-passed IMU samples of the last window, or None."""
        s = [row for row in self._imu if t - self.vib_window < row[0] <= t]
        if len(s) < 6:
            return None
        a = np.array(s)[:, 1:]
        d = np.diff(a, axis=0) / math.sqrt(2.0)         # first difference: removes gravity and ramps
        rms2 = float((d * d).sum(axis=1).mean())
        return math.sqrt(max(rms2 - self.imu_noise ** 2, 0.0)) / max(speed, MIN_SPEED_M_S)

    # -- bump / threshold events ----------------------------------------------------------------------
    def _detect_step(self, t, x, y, z, pitch_up, ds, R):
        """z step beyond what the pitch explains over a short travelled distance."""
        self._s += ds
        self._win.append((self._s, z, pitch_up, x, y))
        while len(self._win) > 2 and abs(self._s - self._win[1][0]) >= 0.03:
            self._win.popleft()
        s0, z0, p0 = self._win[0][:3]
        span = self._s - s0
        if abs(span) < 0.02:
            return
        mx, my = 0.5 * (self._win[0][3] + x), 0.5 * (self._win[0][4] + y)    # the step lies mid-window
        dz = z - z0
        # The pitch leads the axle slope by the caster offset: take the endpoint pitch that explains most.
        res = min((dz - span * math.sin(p) for p in (p0, pitch_up, 0.5 * (p0 + pitch_up))), key=abs)
        if abs(res) >= self.step_thr:
            if self._open is not None and (res > 0) == (self._open["h"] > 0):
                self._open["h"] = max(self._open["h"], res) if res > 0 else min(self._open["h"], res)
                self._open["ev"]["mag"] = abs(self._open["h"])
                self._mark_step(self._open["ev"])
            else:
                ev = self._event(t, mx, my, "step", abs(res))
                self._open = {"h": res, "ev": ev}
                self._mark_step(ev)
        elif abs(res) < 0.5 * self.step_thr:
            self._open = None

    def _mark_step(self, ev):
        block, k, key = self._cell(*self.cell_of(ev["x"], ev["y"]))
        block.flags[k] |= CELL_STEP
        block.step[k] = max(block.step[k], ev["mag"])
        self._touch(key)

    def _event(self, t, x, y, kind, mag):
        """Add a point feature; a jolt and the step it belongs to (within 4 cm and 1 s) merge into one."""
        for ev in reversed(self.events):
            if t - ev["t"] > 1.0:
                break
            if ev["kind"] == "jolt" and math.hypot(ev["x"] - x, ev["y"] - y) < 0.06:
                if kind == "step":
                    ev["kind"] = "step"
                ev["mag"] = max(ev["mag"], mag)
                ev["t"] = t if kind == "step" else ev["t"]
                self._new_events.append(dict(ev))
                return ev
        self._event_id += 1
        ev = {"id": self._event_id, "t": t, "x": x, "y": y, "kind": kind, "mag": mag}
        self.events.append(ev)
        del self.events[:-self.max_events]
        self._new_events.append(dict(ev))
        return ev

    # -- derived planes ----------------------------------------------------------------------------
    def _patch(self, key, name, border, fill):
        n = BLOCK + 2 * border
        p = np.full((n, n), fill, np.float32)
        for dby in (-1, 0, 1):
            for dbx in (-1, 0, 1):
                nb = self.blocks.get((key[0] + dbx, key[1] + dby))
                if nb is None:
                    continue
                g = getattr(nb, name).reshape(BLOCK, BLOCK)
                x0, y0 = border + dbx * BLOCK, border + dby * BLOCK
                sx0, sx1, sy0, sy1 = max(x0, 0), min(x0 + BLOCK, n), max(y0, 0), min(y0 + BLOCK, n)
                if sx0 < sx1 and sy0 < sy1:
                    p[sy0:sy1, sx0:sx1] = g[sy0 - y0:sy1 - y0, sx0 - x0:sx1 - x0]
        return p

    def _boxsum(self, key, name, r):
        p = self._patch(key, name, r, 0.0)
        out = np.zeros((BLOCK, BLOCK), np.float32)
        for dy in range(2 * r + 1):
            for dx in range(2 * r + 1):
                out += p[dy:dy + BLOCK, dx:dx + BLOCK]
        return out

    def _gradient_deg(self, key):
        zp = self._patch(key, "z", 1, np.nan)
        c = zp[1:-1, 1:-1]
        ok = ~np.isnan(c)

        def axis(lo, hi):
            both = ~np.isnan(lo) & ~np.isnan(hi)
            return np.where(both, (hi - lo) / (2 * self.res),
                            np.where(~np.isnan(hi), (hi - c) / self.res, np.where(~np.isnan(lo), (c - lo) / self.res, 0.0)))

        gx, gy = axis(zp[1:-1, :-2], zp[1:-1, 2:]), axis(zp[:-2, 1:-1], zp[2:, 1:-1])
        return np.where(ok, np.degrees(np.arctan(np.hypot(gx, gy))), 0.0).reshape(-1)

    def _classify(self, rough, cv, refl, has_refl):
        """Naive Bayes over (log roughness, spread, reflectance): (class ids, confidence), arrays."""
        names = sorted(self.prototypes)
        ll = np.zeros((len(names),) + rough.shape)
        feats = (np.log10(np.maximum(rough, 1e-4)), cv, refl)
        for ci, c in enumerate(names):
            for fi, (f, (mu, sd)) in enumerate(zip(feats, self.prototypes[c])):
                term = -0.5 * ((f - mu) / sd) ** 2 - math.log(sd)
                ll[ci] += np.where(has_refl, term, 0.0) if fi == 2 else term
        ll -= ll.max(axis=0)
        post = np.exp(ll)
        post /= post.sum(axis=0)
        best = post.argmax(axis=0)
        return np.array(names)[best], post.max(axis=0)

    def refresh(self):
        """Recompute the derived planes of changed blocks and their neighbours."""
        todo = set(self._stale)
        for (bx, by) in self._stale:
            todo.update((bx + i, by + j) for i in (-1, 0, 1) for j in (-1, 0, 1))
        self._stale.clear()
        r = self.class_radius
        for key in todo:
            b = self.blocks.get(key)
            if b is None:
                continue
            known = ~np.isnan(b.z)
            grad = self._gradient_deg(key)
            tilt = np.where(b.nt >= 2, b.tilt / np.maximum(b.nt, 1), np.nan)
            slope = np.where(np.isnan(tilt), grad, tilt)
            nv = self._boxsum(key, "nv", r).reshape(-1)
            nf = self._boxsum(key, "nf", r).reshape(-1)
            rough = self._boxsum(key, "rs", r).reshape(-1) / np.maximum(nv, 1)
            q = self._boxsum(key, "qs", r).reshape(-1) / np.maximum(nv, 1)
            cv = np.sqrt(np.maximum(q - rough * rough, 0.0)) / np.maximum(rough, 1e-4)
            refl = self._boxsum(key, "fs", r).reshape(-1) / np.maximum(nf, 1)
            cls, conf = self._classify(rough, cv, refl, nf > 0)
            cls = np.where((nv >= self.min_vib) & (conf >= self.min_conf), cls, FLOOR_UNKNOWN)
            conf = np.where(nv >= self.min_vib, conf, 0.0)
            blocked = ((b.flags & CELL_EDGE) > 0) | (slope >= self.slope_limit) | (b.step >= self.step_limit)
            score = 255.0 * (1 - 0.6 * np.minimum(slope / self.slope_limit, 1) - 0.3 * np.minimum(b.step / self.step_limit, 1)
                             - 0.1 * np.minimum(rough / 0.3, 1))
            trav = np.where(known, np.where(blocked, TRAV_BLOCKED, np.clip(score, 2, 255)), TRAV_UNKNOWN)
            h = np.where(known, np.clip(np.round(np.nan_to_num(b.z) * 1000), -32767, 32767), UNKNOWN_H)
            out = {"height": h.astype(np.int16),
                   "slope": np.where(known, np.clip(np.round(slope * SLOPE_SCALE), 0, 255), 0).astype(np.uint8),
                   "rough": np.clip(np.round(rough * ROUGH_SCALE), 0, 255).astype(np.uint8),
                   "floor": cls.astype(np.uint8), "conf": np.round(conf * 255).astype(np.uint8),
                   "trav": trav.astype(np.uint8), "flags": b.flags.copy()}
            if not b.out or any(not np.array_equal(out[p], b.out[p]) for p in PLANES):
                self.dirty.add(key)
            b.out = out

    # -- transport (same shape as sparse_map: {"b": [bx, by], "d": base64}) -------------------------------
    def encode_block(self, key):
        self.refresh()
        o = self.blocks[key].out
        raw = o["height"].astype("<i2").tobytes() + b"".join(o[p].tobytes() for p in PLANES[1:])
        return {"b": [key[0], key[1]], "d": base64.b64encode(raw).decode("ascii")}

    def take_diff(self):
        """Blocks changed since the last call (clears the dirty set)."""
        self.refresh()
        keys, self.dirty = sorted(self.dirty), set()
        return [self.encode_block(k) for k in keys if k in self.blocks]

    def take_events(self):
        """Bump/threshold events created or updated since the last call."""
        ev, self._new_events = self._new_events, []
        return ev

    def snapshot(self):
        self.refresh()
        return {"epoch": self.epoch, "rev": self.rev, "res": self.res, "block": BLOCK, "kind": "terrain",
                "blocks": [self.encode_block(k) for k in sorted(self.blocks)], "events": [dict(e) for e in self.events]}

    def layer_description(self):
        """Static JSON for the 3D view: plane layout, scales and how to render them."""
        return {
            "kind": "terrain", "res": self.res, "block": BLOCK, "frame": "odom, x forward, y left, z up (m)",
            "plane_order": list(PLANES),
            "planes": {
                "height": {"dtype": "int16le", "unit_m": 0.001, "unknown": UNKNOWN_H, "bytes": 2 * CELLS},
                "slope": {"dtype": "uint8", "unit_deg": 1 / SLOPE_SCALE},
                "rough": {"dtype": "uint8", "unit_g_per_m_s": 1 / ROUGH_SCALE},
                "floor": {"dtype": "uint8", "classes": list(FLOOR_NAMES)},
                "conf": {"dtype": "uint8", "unit": 1 / 255},
                "trav": {"dtype": "uint8", "0": "unknown", "1": "blocked", "2-255": "traversable, higher is better"},
                "flags": {"dtype": "uint8", "bit0": "bump/step event in cell", "bit1": "edge mark"},
            },
            "render": {
                "height_mesh": {"plane": "height", "skip_unknown": True, "vertical_exaggeration": 3.0,
                                "colour_by": "floor", "tint_by": "trav"},
                "floor_colors": dict(FLOOR_COLORS),
                "bump_markers": {"source": "events", "kinds": {"step": "#ff9f1c", "jolt": "#ffd166"},
                                 "size_by": "mag", "unit": "m"},
                "blocked_color": "#e63946",
            },
            "limits": {"slope_deg": self.slope_limit, "step_m": self.step_limit},
        }

    def sample(self, x, y):
        """Derived values at a world point, or None if the cell was never visited."""
        self.refresh()
        cx, cy = self.cell_of(x, y)
        b = self.blocks.get((cx // BLOCK, cy // BLOCK))
        if b is None or not b.out:
            return None
        k = (cy % BLOCK) * BLOCK + (cx % BLOCK)
        o = b.out
        if o["height"][k] == UNKNOWN_H:
            return None
        return {"height_m": float(o["height"][k]) / 1000.0, "slope_deg": float(o["slope"][k]) / SLOPE_SCALE,
                "rough": float(o["rough"][k]) / ROUGH_SCALE, "floor": FLOOR_NAMES[int(o["floor"][k])],
                "conf": float(o["conf"][k]) / 255.0, "trav": int(o["trav"][k]), "flags": int(o["flags"][k])}

    def cells(self):
        """Iterate (cx, cy, sample dict) over all known cells (for tests and tools)."""
        self.refresh()
        for (bx, by), b in self.blocks.items():
            for k in np.nonzero(~np.isnan(b.z))[0]:
                cx, cy = bx * BLOCK + int(k) % BLOCK, by * BLOCK + int(k) // BLOCK
                yield cx, cy, self.sample((cx + 0.5) * self.res, (cy + 0.5) * self.res)

    def stats(self):
        return {"blocks": len(self.blocks), "cells": sum(int(np.count_nonzero(~np.isnan(b.z))) for b in self.blocks.values()),
                "events": len(self.events), "rev": self.rev, **self.stats_counts}


def decode_block(encoded):
    """Inverse of encode_block: ((bx, by), {plane: numpy array of 256})."""
    raw = base64.b64decode(encoded["d"])
    if len(raw) != 2 * CELLS + (len(PLANES) - 1) * CELLS:
        raise ValueError("bad block length")
    out = {"height": np.frombuffer(raw[:2 * CELLS], "<i2")}
    for i, p in enumerate(PLANES[1:]):
        out[p] = np.frombuffer(raw[2 * CELLS + i * CELLS:2 * CELLS + (i + 1) * CELLS], np.uint8)
    return tuple(encoded["b"]), out
