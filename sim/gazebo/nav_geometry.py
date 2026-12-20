"""Obstacle geometry shared by the navigation scorer and the kinematic test plant. Ground truth lives here; the planner never imports it."""

import math

import numpy as np

from openmbot.model import mbot2_spec as spec

# The planar scoring envelope is the same CAD-derived box as the body model.
FOOT_X = (spec.BODY_BOX_CENTER_M[0] - spec.BODY_BOX_M[0] / 2,
          spec.BODY_BOX_CENTER_M[0] + spec.BODY_BOX_M[0] / 2)
FOOT_Y = spec.BODY_BOX_M[1] / 2


def footprint_points(step=0.01):
    xs = np.arange(FOOT_X[0], FOOT_X[1] + 1e-9, step)
    ys = np.arange(-FOOT_Y, FOOT_Y + 1e-9, step)
    pts = [(x, y) for x in xs for y in (-FOOT_Y, FOOT_Y)] + [(x, y) for y in ys for x in FOOT_X]
    return np.array(pts)


_FOOT = footprint_points()


class Box:
    def __init__(self, x, y, w, d, yaw=0.0, name="box"):
        self.x, self.y, self.w, self.d, self.yaw, self.name = x, y, w, d, yaw, name

    def local(self, px, py):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = px - self.x, py - self.y
        return c * dx + s * dy, -s * dx + c * dy

    def distance(self, points):
        """Distance from each (N,2) point to the box (0 inside)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = points[:, 0] - self.x, points[:, 1] - self.y
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        ox = np.maximum(np.abs(lx) - self.w / 2, 0.0)
        oy = np.maximum(np.abs(ly) - self.d / 2, 0.0)
        return np.hypot(ox, oy)

    def ray(self, ox, oy, angle, max_range):
        """Distance along a ray to this box, or inf."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = ox - self.x, oy - self.y
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        ca, sa = math.cos(angle - self.yaw), math.sin(angle - self.yaw)
        tmin, tmax = 0.0, max_range
        for p, d, h in ((lx, ca, self.w / 2), (ly, sa, self.d / 2)):
            if abs(d) < 1e-12:
                if abs(p) > h:
                    return math.inf
                continue
            t0, t1 = (-h - p) / d, (h - p) / d
            if t0 > t1:
                t0, t1 = t1, t0
            tmin, tmax = max(tmin, t0), min(tmax, t1)
            if tmin > tmax:
                return math.inf
        return tmin if tmin <= max_range else math.inf


def footprint_clearance(boxes, x, y, yaw):
    """Minimum distance in metres from the robot footprint to any obstacle (<= 0 means contact)."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = np.stack((x + c * _FOOT[:, 0] - s * _FOOT[:, 1], y + s * _FOOT[:, 0] + c * _FOOT[:, 1]), axis=1)
    return min((float(b.distance(pts).min()) for b in boxes), default=math.inf)


def sonar_echo(boxes, x, y, yaw, half=math.radians(15), max_range=3.0, rays=15, sensor_forward=spec.SONAR_TUBE_FRONT_X):
    ox, oy = x + sensor_forward * math.cos(yaw), y + sensor_forward * math.sin(yaw)
    best = math.inf
    for k in range(rays):
        a = yaw - half + 2 * half * k / (rays - 1)
        for b in boxes:
            best = min(best, b.ray(ox, oy, a, max_range))
    return None if best > max_range else round(best, 2)


class KinematicPlant:
    """Unicycle plant with first-order command lag and a sonar raycaster, for deterministic unit tests."""

    def __init__(self, boxes, x=0.0, y=0.0, yaw=0.0, lag=0.06):
        self.boxes, self.x, self.y, self.yaw, self.lag = boxes, x, y, yaw, lag
        self.v = self.w = 0.0
        self.t = 0.0
        self.min_clearance = math.inf
        self.path_m = 0.0

    def step(self, dt, cmd):
        a = min(1.0, dt / self.lag)
        self.v += a * (cmd[0] - self.v)
        self.w += a * (cmd[1] - self.w)
        self.x += self.v * math.cos(self.yaw + 0.5 * self.w * dt) * dt
        self.y += self.v * math.sin(self.yaw + 0.5 * self.w * dt) * dt
        self.yaw = math.remainder(self.yaw + self.w * dt, math.tau)
        self.t += dt
        self.path_m += abs(self.v) * dt
        self.min_clearance = min(self.min_clearance, footprint_clearance(self.boxes, self.x, self.y, self.yaw))

    def sonar(self):
        return sonar_echo(self.boxes, self.x, self.y, self.yaw)
