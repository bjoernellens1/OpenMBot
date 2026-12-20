"""Waypoint following on continuous odometry, and the stale-data watchdog."""

import math
from dataclasses import dataclass, field


def wrap(a):
    return math.remainder(a, math.tau)


def clamp(v, lo, hi):
    return min(max(v, lo), hi)


@dataclass
class ControlLimits:
    v_max: float = 0.30            # m/s
    w_max: float = 1.2             # rad/s
    accel: float = 1.0             # m/s^2 forward ramp
    brake: float = 2.0             # m/s^2 used to size the stopping distance
    lookahead: float = 0.30
    goal_tolerance: float = 0.12
    turn_in_place_rad: float = 0.55
    stop_margin: float = 0.10      # m kept between the sonar and the obstacle at rest
    command_latency_s: float = 0.30


class WaypointController:
    """Pure pursuit with turn-in-place and bounded, slew-limited outputs. Path and pose share one (odometry) frame."""

    def __init__(self, limits=None):
        self.lim = limits or ControlLimits()
        self.v = 0.0
        self.w = 0.0
        self.last_t = None
        self.index = 0

    def reset(self):
        self.v = self.w = 0.0
        self.last_t = None
        self.index = 0

    def stop_distance(self, v):
        return v * self.lim.command_latency_s + v * v / (2.0 * self.lim.brake) + self.lim.stop_margin

    def _lookahead(self, x, y, path):
        """Point `lookahead` metres ahead along the path from the robot's projection onto the current segment."""
        if len(path) < 2:
            return path[-1]
        while self.index < len(path) - 2:
            a, b = path[self.index], path[self.index + 1]
            seg2 = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2
            passed = (x - a[0]) * (b[0] - a[0]) + (y - a[1]) * (b[1] - a[1]) >= seg2
            if passed or math.hypot(b[0] - x, b[1] - y) < 0.5 * self.lim.lookahead:
                self.index += 1
            else:
                break
        a, b = path[self.index], path[self.index + 1]
        seg2 = max((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2, 1e-12)
        f = clamp(((x - a[0]) * (b[0] - a[0]) + (y - a[1]) * (b[1] - a[1])) / seg2, 0.0, 1.0)
        pos = (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
        remaining, i = self.lim.lookahead, self.index
        while True:
            end = path[i + 1]
            d = math.hypot(end[0] - pos[0], end[1] - pos[1])
            if d >= remaining and d > 0.0:
                k = remaining / d
                return (pos[0] + k * (end[0] - pos[0]), pos[1] + k * (end[1] - pos[1]))
            remaining -= d
            pos = end
            i += 1
            if i >= len(path) - 1:
                return path[-1]

    def command(self, t, pose, path, front_range=None):
        """Return (v, w, done). `front_range` is the latest forward sonar range (None: no echo in range)."""
        lim = self.lim
        dt = 0.02 if self.last_t is None else clamp(t - self.last_t, 1e-3, 0.1)
        self.last_t = t
        x, y, yaw = pose
        gx, gy = path[-1]
        dist = math.hypot(gx - x, gy - y)
        if dist <= lim.goal_tolerance:
            self.v = self.w = 0.0
            return 0.0, 0.0, True
        target = self._lookahead(x, y, path)
        err = wrap(math.atan2(target[1] - y, target[0] - x) - yaw)
        w = clamp(2.0 * err, -lim.w_max, lim.w_max)
        if abs(err) > lim.turn_in_place_rad:
            v_cmd = 0.0
        else:
            v_cmd = min(lim.v_max, 0.9 * dist) * max(0.0, math.cos(err))
        if front_range is not None:
            room = front_range - lim.stop_margin
            # largest v with v * latency + v^2 / (2 brake) <= room
            lat = lim.command_latency_s
            v_cmd = min(v_cmd, lim.brake * (math.sqrt(lat * lat + 2.0 * max(0.0, room) / lim.brake) - lat))
        # slew limits (a zero request still ramps down quickly through `brake`)
        step = (lim.accel if v_cmd > self.v else lim.brake) * dt
        self.v += clamp(v_cmd - self.v, -step, step)
        self.w += clamp(w - self.w, -6.0 * dt, 6.0 * dt)
        return self.v, self.w, False


@dataclass
class StopEvent:
    reason: str
    expiry_t: float | None      # when the data went stale (sim s); None for non-timeout reasons
    command_t: float            # when the zero command was published (sim s)

    @property
    def latency(self):
        return None if self.expiry_t is None else self.command_t - self.expiry_t


@dataclass
class Watchdog:
    """Zero-command rule. `check` is called every control tick before any motion command is released."""

    pose_bound_s: float = 0.2
    sonar_bound_s: float = 0.25
    events: list = field(default_factory=list)
    latched: str | None = None

    def check(self, now, last_pose_t, last_sonar_t, moving_forward):
        """Return a stop reason or None. The expiry time is the last good sample plus its bound."""
        if last_pose_t is None or now - last_pose_t > self.pose_bound_s:
            return "stale pose", (None if last_pose_t is None else last_pose_t + self.pose_bound_s)
        if moving_forward and (last_sonar_t is None or now - last_sonar_t > self.sonar_bound_s):
            return "stale sonar", (None if last_sonar_t is None else last_sonar_t + self.sonar_bound_s)
        return None

    def fresh(self, now, last_pose_t, last_sonar_t):
        """Both streams inside their bounds (independent of whether the robot is moving)."""
        return (last_pose_t is not None and now - last_pose_t <= self.pose_bound_s
                and last_sonar_t is not None and now - last_sonar_t <= self.sonar_bound_s)

    def record(self, reason, expiry_t, command_t):
        event = StopEvent(reason, expiry_t, command_t)
        self.events.append(event)
        return event
