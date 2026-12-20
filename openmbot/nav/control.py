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


class LagAwareTrackFP32:
    """Bit-accurate Python mirror of firmware/core/track_fp32.h (S2_small_8h, 106 params / 424 B)."""

    W1 = (
        0.288972, -0.220774, -0.139804, -0.058225, -0.101396, 0.044471, -0.081609, -0.212172,
        -0.400633, -0.144106, 0.238481, -0.301402, -0.281533, -0.082047, -0.134274, -0.149198,
        -0.278460, -0.078443, -0.176019, -0.155655, -0.099154, 0.357269, 0.240936, 0.147962,
        0.033566, -0.109524, 0.175368, 0.070754, 0.415709, 0.005947, -0.021434, 0.294831,
        0.140488, -0.007637, -0.050673, -0.025205, 0.189154, -0.032313, 0.058363, 0.064680,
        0.007410, -0.159929, -0.102406, 0.075794, 0.152859, -0.142521, 0.230716, 0.137669,
        0.055499, -0.121931, -0.003352, 0.355064, 0.045935, 0.058777, -0.199103, 0.070799,
        0.264049, 0.045170, -0.056390, -0.094967, -0.203904, -0.366259, 0.044737, -0.111857,
        0.186391, 0.093745, -0.345102, 0.111132, -0.203599, 0.127850, 0.171302, 0.225180,
        -0.013104, -0.046835, -0.188515, -0.042487, 0.214609, -0.205370, -0.198000, 0.098873,
    )
    B1 = (-0.237583, 0.000514, 0.204686, -0.022664, -0.409125, -0.028076, 0.111004, 0.124105)
    W2 = (
        0.038630, 0.233591, 0.021285, -0.178473, -0.350640, 0.151267, -0.068403, 0.450506,
        -0.299008, -0.130003, 0.284068, 0.137283, 0.190562, 0.135035, -0.447010, 0.109462,
    )
    B2 = (0.318645, -0.060938)

    @classmethod
    def residual(cls, feats, v_base, w_base, v_max, w_max):
        hid = [0.0] * 8
        for h in range(8):
            acc = cls.B1[h]
            base = h * 10
            for i in range(10):
                acc += cls.W1[base + i] * feats[i]
            hid[h] = math.tanh(acc)
        out = [0.0, 0.0]
        for o in range(2):
            acc = cls.B2[o]
            base = o * 8
            for h in range(8):
                acc += cls.W2[base + h] * hid[h]
            out[o] = acc
        dv = clamp(out[0], -12.0, 12.0)
        dw = clamp(out[1], -12.0, 12.0)
        v_scale = 0.35 + 1.30 / (1.0 + math.exp(-dv))
        return clamp(v_base * v_scale, 0.0, v_max), clamp(w_base + 0.75 * w_max * math.tanh(dw), -w_max, w_max)


class WaypointController:
    """Pure pursuit with turn-in-place, optional lag-aware FP32 residual / traction control, and slew-limited outputs."""

    def __init__(self, limits=None, use_fp32_residual=False, traction_fp32=None):
        self.lim = limits or ControlLimits()
        self.use_fp32_residual = bool(use_fp32_residual)
        if traction_fp32 is True:
            from firmware.core.traction_fp32 import TractionControlFP32
            self.traction_fp32 = TractionControlFP32
        else:
            self.traction_fp32 = traction_fp32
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

    def command(self, t, pose, path, front_range=None, measured_twist=None, traction_feats=None):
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
        if self.use_fp32_residual:
            # Cross-track error to active segment and lookahead curvature
            if len(path) >= 2:
                a, b = path[min(self.index, len(path) - 2)], path[min(self.index + 1, len(path) - 1)]
                sdx, sdy = b[0] - a[0], b[1] - a[1]
                slen = max(1e-4, math.hypot(sdx, sdy))
                cte = ((x - a[0]) * (-sdy) + (y - a[1]) * sdx) / slen
                if self.index + 2 < len(path):
                    c = path[self.index + 2]
                    nherr = wrap(math.atan2(c[1] - b[1], c[0] - b[0]) - yaw)
                else:
                    nherr = err
            else:
                cte, nherr = 0.0, err
            v_m, w_m = measured_twist if measured_twist is not None else (self.v, self.w)
            son_m = 2.0 if front_range is None else float(front_range)
            feats = (
                min(1.0, dist / 1.5),
                math.sin(err),
                math.cos(err),
                math.sin(nherr),
                clamp(cte / 0.25, -1.0, 1.0),
                clamp(v_m / 0.35, -1.0, 1.0),
                clamp(w_m / 1.8, -1.0, 1.0),
                clamp((self.v - v_m) / 0.35, -1.0, 1.0),
                clamp((self.w - w_m) / 1.8, -1.0, 1.0),
                min(1.0, son_m / 1.2),
            )
            v_cmd, w = LagAwareTrackFP32.residual(feats, v_cmd, w, lim.v_max, lim.w_max)
        if front_range is not None:
            room = front_range - lim.stop_margin
            # largest v with v * latency + v^2 / (2 brake) <= room (non-bypassable deterministic braking guard)
            lat = lim.command_latency_s
            v_cmd = min(v_cmd, lim.brake * (math.sqrt(lat * lat + 2.0 * max(0.0, room) / lim.brake) - lat))
        if self.traction_fp32 is not None and traction_feats is not None:
            # Non-bypassable traction attenuation strictly inside deterministic speed & braking bounds
            v_mod, w_mod = self.traction_fp32.modulate(traction_feats, v_cmd, w)
            v_cmd = clamp(v_mod, 0.0, max(0.0, v_cmd)) if v_cmd >= 0.0 else clamp(v_mod, v_cmd, 0.0)
            w = clamp(w_mod, -abs(w), abs(w))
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
