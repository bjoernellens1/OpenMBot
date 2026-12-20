"""Deterministic terrain simulator for openmbot/terrain_map.py (does not touch sim_arena.py).

A world is a height field h(x) along the drive axis plus floor patches (vibration, reflectance). A
scripted straight drive produces what the host sees: fused 6D pose (50 Hz, with millimetre noise),
SCALED_IMU (50 Hz) and the OPENMBOT_STATE colour/wheel/flag stream (10 Hz). Pitch comes from the
wheel/caster geometry of model/mbot2_spec.py: the axle height follows the ground under the wheels, the
caster ball 6.3 cm ahead sets the pitch. Heights are smoothed over the tyre footprint (1.2 cm).
"""

import math
from dataclasses import dataclass

import numpy as np

from .model import mbot2_spec

STEP_S = 0.02
G_SMOOTH = 0.012            # footprint half length (m)
NOISE_Z_M = 0.0007


@dataclass(frozen=True)
class Patch:
    x0: float
    x1: float
    name: str
    vib_g: float             # white vibration at 0.2 m/s (scales with speed)
    reflect: float           # mean colour byte
    pulse_g: float = 0.0     # tile grout pulse
    pitch_m: float = 0.15


class TerrainWorld:
    def __init__(self, ramps=(), bumps=(), patches=(), flat_vib_g=0.004, flat_reflect=205.0):
        self.ramps = tuple(ramps)       # (x0, x1, rise_m): linear height change, stays raised
        self.bumps = tuple(bumps)       # (x_centre, half_width_m, height_m): cosine bump
        self.patches = tuple(patches)
        self.flat_vib_g, self.flat_reflect = flat_vib_g, flat_reflect

    def height(self, x):
        h = 0.0
        for x0, x1, rise in self.ramps:
            h += rise * min(max((x - x0) / (x1 - x0), 0.0), 1.0)
        for xc, hw, hb in self.bumps:
            if abs(x - xc) < hw:
                h += hb * 0.5 * (1 + math.cos(math.pi * (x - xc) / hw))
        return h

    def ground(self, x):
        """Height seen by a tyre: the profile averaged over the footprint."""
        return sum(self.height(x + d) for d in np.linspace(-G_SMOOTH, G_SMOOTH, 7)) / 7.0

    def patch(self, x):
        return next((p for p in self.patches if p.x0 <= x < p.x1), None)

    def floor_name(self, x):
        p = self.patch(x)
        return p.name if p else "smooth"


def reference_world():
    """Flat 1 m, 5 deg ramp up (1.0-1.6 m) / plateau / ramp down, 8 mm threshold at 3.0 m, tiles, carpet."""
    rise = 0.6 * math.tan(math.radians(5.0))
    return TerrainWorld(
        ramps=((1.0, 1.6, rise), (2.0, 2.6, -rise)),
        bumps=((3.0, 0.02, 0.008),),
        patches=(Patch(3.4, 4.6, "tile", 0.006, 195.0, pulse_g=0.05, pitch_m=0.15),
                 Patch(4.9, 6.1, "carpet", 0.030, 85.0)))


def flat_world():
    return TerrainWorld()


class Drive:
    """Scripted straight drive along +x at constant speed (0.5 s ramp up), feeding a TerrainMap."""

    def __init__(self, world, tmap, speed=0.2, length=6.5, seed=3, flags_fn=None):
        self.world, self.tmap, self.speed, self.length = world, tmap, speed, length
        self.rng = np.random.default_rng(seed)
        self.flags_fn = flags_fn
        self.t, self.x = 0.0, 0.0
        self.prev_pitch = 0.0
        self.prev_cell = None

    def pose_at(self, x):
        w = self.world
        ha, hc = w.ground(x), w.ground(x + mbot2_spec.CASTER_X_M)
        pitch_up = math.atan2(hc - ha, mbot2_spec.CASTER_X_M)
        z = ha + mbot2_spec.WHEEL_RADIUS_M * math.cos(pitch_up)
        a = -pitch_up / 2
        return z, pitch_up, (math.cos(a), 0.0, math.sin(a), 0.0)

    def step(self):
        w, rng = self.world, self.rng
        v = self.speed * min(1.0, self.t / 0.5)
        self.x += v * STEP_S
        self.t += STEP_S
        z, pitch_up, q = self.pose_at(self.x)
        rate = (pitch_up - self.prev_pitch) / STEP_S
        self.prev_pitch = pitch_up
        p = w.patch(self.x)
        vib = (p.vib_g if p else w.flat_vib_g) * (v / 0.2)
        acc = np.array([-math.sin(pitch_up), 0.0, math.cos(pitch_up)]) + rng.normal(0, vib, 3) * (1, 0.5, 1)
        acc[2] += rng.normal(0, 0.003)
        if p and p.pulse_g and (self.x % p.pitch_m) < v * STEP_S:      # a wheel crosses a grout line
            acc[2] += p.pulse_g * (1 if rng.random() < 0.5 else -1)
        t = self.t
        self.tmap.add_imu(t, acc, (0.0, -rate, 0.0))
        if round(t / STEP_S) % 5 == 0:
            refl = (p.reflect if p else w.flat_reflect) + rng.normal(0, 8.0, 4)
            flags = self.flags_fn(t) if self.flags_fn else 0
            self.tmap.add_state(t, np.clip(refl, 0, 255), v, v, flags)
        self.tmap.add_pose(t, self.x, rng.normal(0, 0.001), z + rng.normal(0, NOISE_Z_M), q)

    def run(self):
        while self.x < self.length:
            self.step()
        return self.tmap
