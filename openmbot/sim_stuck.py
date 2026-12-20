"""Stuck / lifted scenarios for the on-device detector (firmware/core/stuck_logic.c, docs/STUCK.md).

The arena robot of openmbot.sim_arena stops its wheels at a contact. Here the wheels keep turning while the
body is blocked, slides on a low-friction patch or hangs in the air, and the sensor streams the estimator
sees are generated with realistic noise: 50 Hz encoder pairs (integer degrees), 200 Hz accelerometer and gyro
averaged over each pair window, ~32 Hz sonar from ArenaRobot.sonar_range(). The IMU carries driving vibration
(8, 14.5 and 23 Hz components whose level grows with ground speed), impacts and bumps. Vibration levels are
an assumption of the model, not a measurement of the robot (docs/STUCK.md "Hardware verification").

    sim = StuckSim(seed=3)
    trace = sim.run(wall_push(0.25))
    result = evaluate(load_detector(), trace)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import ctypes
import math
import pathlib
import random
import shutil
import subprocess
import tempfile

from .model import mbot2_spec
from .sim import Room, _BODY_RADIUS_M
from .sim_arena import ArenaRobot, Box, DEFAULT_BOXES

G = 9.80665
R_M = 0.0325            # firmware wheel radius (estimation.c)
TRACK_M = 0.112         # firmware wheel track
PHYS_DT = 0.005         # 200 Hz physics and IMU sample period
PAIR_S = 0.02           # encoder pair spacing
SONAR_S = 0.031
WHEEL_ACC = 2.5         # m/s^2 wheel speed slew of the shield velocity loop
BODY_TAU = 0.06         # body follows the wheel-implied speed with this lag (traction permitting)
SENSOR_FWD_M = mbot2_spec.FRAME["sonar_link"].xyz[0]
DEG = math.pi / 180.0
VIB_FREQS = (8.0, 14.5, 23.0)


@dataclass
class Seg:
    """One scripted segment: command (v m/s, w rad/s), traction mode and optional events."""

    duration: float
    v: float = 0.0
    w: float = 0.0
    mode: str = "ground"        # ground | low | lifted
    tilt_deg: float = 0.0       # lifted: pitch of the body while held
    transient_g: float = 0.0    # lifted: upward acceleration pulse at the start (picking the robot up)
    fall_s: float = 0.0         # lifted: free fall for this long at the start
    hand: float = 0.0           # lifted: hand tremor vibration (g RMS)
    label: str = ""             # truth annotation of the scenario (onset marker)


@dataclass
class Trace:
    rows: list = field(default_factory=list)   # one dict per encoder pair
    truth_onset_s: float | None = None          # when the fault started (None: a normal drive)
    truth_kind: str = "ok"                      # expected detection: ok | stuck | lifted
    duration_s: float = 0.0
    name: str = ""


class StuckSim:
    def __init__(self, *, seed=1, boxes=DEFAULT_BOXES, room=None, start=(0.0, 0.0, 0.0), vib_scale=1.0):
        self.rng = random.Random(seed)
        self.arena = ArenaRobot(room=room or Room(), boxes=boxes, clock=lambda: 0.0)
        self.arena._x, self.arena._y, self.arena._yaw = start
        self.vib_scale = vib_scale
        self.phase = [[self.rng.uniform(0, 2 * math.pi) for _ in VIB_FREQS] for _ in range(3)]
        self.vl = self.vr = 0.0
        self.ang = [0.0, 0.0]        # true wheel angles, degrees
        self.vb = self.wb = 0.0      # body speed and yaw rate
        self.vib_level = 0.0
        self.impact = 0.0            # remaining impact acceleration (g), decays over ~40 ms
        self.t = 0.0
        self.bumps = []              # times of floor bumps
        self.contact_t = None        # first time the body was blocked while the wheels kept turning

    # --- physics -----------------------------------------------------------------------------------
    def _free(self, x, y):
        return self.arena._room._fits(x, y) and not self.arena._blocked(x, y)

    def _vibration_target(self, seg, blocked):
        wheel = abs(self.vl + self.vr) / 2 + abs(self.vr - self.vl) * 0.5
        if seg.mode == "lifted":
            return (0.0015 + 0.001 * wheel + seg.hand) if wheel > 0.01 or seg.hand else seg.hand
        if seg.mode == "low":
            return (0.005 + 0.002 * wheel) if wheel > 0.01 else 0.0
        if blocked and wheel > 0.01:
            return 0.006
        if abs(self.vb) < 0.01 and abs(self.wb) < 0.05:
            return 0.0
        return 0.012 + 0.04 * abs(self.vb) + 0.006 * abs(self.wb)

    def _step(self, seg, bump_az):
        a = self.arena
        dv = max(-WHEEL_ACC * PHYS_DT, min(WHEEL_ACC * PHYS_DT, (seg.v - seg.w * TRACK_M / 2) - self.vl))
        dr = max(-WHEEL_ACC * PHYS_DT, min(WHEEL_ACC * PHYS_DT, (seg.v + seg.w * TRACK_M / 2) - self.vr))
        self.vl += dv
        self.vr += dr
        self.ang[0] += self.vl / R_M / DEG * PHYS_DT
        self.ang[1] += self.vr / R_M / DEG * PHYS_DT
        mu = {"ground": 1.0, "low": 0.04, "lifted": 0.0}[seg.mode]
        vt = mu * (self.vl + self.vr) / 2
        wt = mu * (self.vr - self.vl) / TRACK_M
        prev_v = self.vb
        self.vb += (vt - self.vb) * min(1.0, PHYS_DT / BODY_TAU)
        self.wb += (wt - self.wb) * min(1.0, PHYS_DT / BODY_TAU)
        yaw = a._yaw + self.wb * PHYS_DT
        x = a._x + self.vb * math.cos(yaw) * PHYS_DT
        y = a._y + self.vb * math.sin(yaw) * PHYS_DT
        blocked = False
        if self._free(x, y):
            a._x, a._y, a._yaw = x, y, yaw
        else:
            blocked = True
            if self.contact_t is None and abs(self.vl + self.vr) / 2 > 0.05:
                self.contact_t = self.t
            if abs(self.vb) > 0.03:
                self.impact = max(self.impact, min(1.2, abs(self.vb) / 0.04 / G)) * (-1 if self.vb > 0 else 1)
            self.vb = 0.0
            a._yaw = yaw
        body_a = (self.vb - prev_v) / PHYS_DT / G
        # Vibration.
        target = self._vibration_target(seg, blocked) * self.vib_scale
        self.vib_level += (target - self.vib_level) * min(1.0, PHYS_DT / 0.08)
        tilt = math.radians(seg.tilt_deg) if seg.mode == "lifted" else 0.0
        out = []
        for axis in range(3):
            amp = self.vib_level / math.sqrt(3) * math.sqrt(2.0 / 3.0)
            v = sum(amp * math.sin(2 * math.pi * f * self.t + self.phase[axis][i]) for i, f in enumerate(VIB_FREQS))
            out.append(v + self.rng.gauss(0, 0.004))
        ax = body_a + out[0] + math.sin(tilt) + self.impact
        ay = self.vb * self.wb / G + out[1]
        az = math.cos(tilt) + out[2] + bump_az
        self.impact *= 0.8 if abs(self.impact) > 1e-3 else 0.0
        gz = self.wb + self.rng.gauss(0, 0.002) + 0.001
        return (ax, ay, az, gz), blocked

    def _bump_az(self):
        for b in self.bumps:
            dt = self.t - b
            if 0.0 <= dt < 0.02:
                return 0.5
            if 0.02 <= dt < 0.04:
                return -0.3
        return 0.0

    # --- scenario runner -----------------------------------------------------------------------------
    def run(self, segments, *, name="", bumps=()):
        self.bumps = list(bumps)
        trace = Trace(name=name)
        next_pair = PAIR_S
        next_sonar = 0.0
        acc = [0.0, 0.0, 0.0, 0.0]
        n = 0
        prev_q = [0, 0]
        slip_pairs = 0
        slip = False
        stuck_s = 0.0
        pending_sonar = None   # the newest sonar sample rides on the next pair, as the estimator reads it
        seg_start = 0.0
        for seg in segments:
            seg_start = self.t
            end = self.t + seg.duration
            while self.t < end - 1e-9:
                # Seg-start events of a lifted robot.
                if seg.mode == "lifted" and seg.fall_s and self.t < seg_start + seg.fall_s:
                    sample, blocked = self._step(seg, 0.0)
                    sample = (self.rng.gauss(0, 0.01), self.rng.gauss(0, 0.01), self.rng.gauss(0.05, 0.02), sample[3])
                else:
                    pulse = seg.transient_g if (seg.mode == "lifted" and seg.transient_g and
                                                self.t < seg_start + 0.3) else 0.0
                    sample, blocked = self._step(seg, self._bump_az() + pulse)
                self.t += PHYS_DT
                for i in range(4):
                    acc[i] += sample[i]
                n += 1
                if self.t >= next_sonar:
                    next_sonar += SONAR_S
                    r = self.arena.sonar_range()
                    pending_sonar = -1.0 if r is None else r
                if self.t >= next_pair:
                    next_pair += PAIR_S + self.rng.uniform(-0.0015, 0.0015)
                    q = [int(math.floor(self.ang[0])), int(math.floor(self.ang[1]))]
                    dl = (q[0] - prev_q[0]) * DEG * R_M
                    dr = (q[1] - prev_q[1]) * DEG * R_M
                    prev_q = q
                    ax, ay, az, gz = (v / n for v in acc)
                    acc = [0.0, 0.0, 0.0, 0.0]
                    n = 0
                    dt = PAIR_S
                    wheel_rate = (dr - dl) / TRACK_M / dt
                    if abs(wheel_rate - gz) > 0.3 + 0.25 * abs(gz):
                        slip_pairs = min(255, slip_pairs + 1)
                    elif slip_pairs:
                        slip_pairs -= 1
                    slip = slip_pairs >= 3 or (slip and slip_pairs > 0)
                    wheel_v = (self.vl + self.vr) / 2
                    true_stuck = abs(wheel_v) >= 0.08 and abs(self.vb) < 0.2 * abs(wheel_v)
                    stuck_s = stuck_s + dt if true_stuck else 0.0
                    trace.rows.append({
                        "t": self.t, "dt": dt, "dl": dl, "dr": dr, "gyro": gz, "slip": slip,
                        "ax": ax, "ay": ay, "az": az,
                        "sonar": pending_sonar, "wheel_v": wheel_v, "body_v": self.vb, "stuck_s": stuck_s,
                        "mode": seg.mode,
                    })
                    pending_sonar = None
        trace.duration_s = self.t
        return trace


# --- scenario builders ---------------------------------------------------------------------------------

def make_stuck_scenario(kind, *, speed=0.25, seed=1):
    """Return (StuckSim, segments, onset_s, truth) for a fault scenario. onset_s = when the fault starts;
    None for the pushes: the onset is the contact, read from sim.contact_t after the run."""
    if kind in ("box_push", "wall_push"):
        boxes = DEFAULT_BOXES if kind == "box_push" else ()
        face = (1.0 - 0.12) if kind == "box_push" else 2.0
        contact_x = face - _BODY_RADIUS_M
        lead = 1.2
        x0 = contact_x - speed * lead - 0.5 * speed * speed / WHEEL_ACC
        sim = StuckSim(seed=seed, boxes=boxes, start=(x0, 0.0, 0.0))
        return sim, [Seg(lead + 4.0, v=speed)], None, "stuck"
    if kind == "low_friction":
        sim = StuckSim(seed=seed, boxes=(), start=(-3.0, 0.0, 0.0))
        return sim, [Seg(1.5, v=speed), Seg(4.0, v=speed, mode="low")], 1.5, "stuck"
    if kind == "low_friction_start":
        sim = StuckSim(seed=seed, boxes=(), start=(-3.0, 0.0, 0.0))
        return sim, [Seg(1.0), Seg(4.0, v=speed, mode="low")], 1.0, "stuck"
    if kind == "stand":
        sim = StuckSim(seed=seed, boxes=(), start=(-3.0, 0.0, 0.0))
        return sim, [Seg(1.0), Seg(4.0, v=speed, mode="lifted")], 1.0, "lifted"
    if kind == "pickup":
        sim = StuckSim(seed=seed, boxes=(), start=(-3.0, 0.0, 0.0))
        return sim, [Seg(1.5, v=speed), Seg(4.0, v=speed, mode="lifted", tilt_deg=30.0, transient_g=0.2, hand=0.006)], \
            1.5, "lifted"
    if kind == "drop":
        sim = StuckSim(seed=seed, boxes=(), start=(-3.0, 0.0, 0.0))
        return sim, [Seg(1.5, v=speed), Seg(3.0, v=speed, mode="lifted", fall_s=0.15)], 1.5, "lifted"
    if kind == "turn_stuck":
        sim = StuckSim(seed=seed, boxes=(), start=(-3.0, 0.0, 0.0))
        return sim, [Seg(1.0), Seg(4.0, w=1.2, mode="lifted")], 1.0, "lifted"
    raise ValueError(kind)


def normal_scenarios(seed=1):
    """Normal drives that must raise no alarm: (name, StuckSim, segments, bumps)."""
    out = []
    free = dict(boxes=(), room=Room(-6.0, 6.0, -6.0, 6.0))
    for speed in (0.1, 0.2, 0.3):
        out.append((f"straight {speed}", StuckSim(seed=seed, start=(-3.0, 0.0, 0.0), **free),
                    [Seg(1.0), Seg(8.0, v=speed), Seg(1.0)], ()))
    out.append(("reverse 0.15", StuckSim(seed=seed + 1, start=(3.0, 0.0, 0.0), **free),
                [Seg(1.0), Seg(8.0, v=-0.15), Seg(1.0)], ()))
    out.append(("turn in place", StuckSim(seed=seed + 2, **free),
                [Seg(1.0), Seg(5.0, w=1.0), Seg(1.0), Seg(5.0, w=-1.5), Seg(1.0)], ()))
    square = []
    for _ in range(4):
        square += [Seg(2.5, v=0.25), Seg(0.4), Seg(1.57 / 1.0, w=1.0), Seg(0.4)]
    out.append(("square", StuckSim(seed=seed + 3, start=(-1.0, -1.0, 0.0), **free), square, ()))
    pulses = []
    for _ in range(12):
        pulses += [Seg(0.6, v=0.25), Seg(0.4)]
    out.append(("start stop pulses", StuckSim(seed=seed + 4, start=(-3.0, 0.0, 0.0), **free), pulses, ()))
    out.append(("arc", StuckSim(seed=seed + 5, start=(-2.0, 0.0, 0.0), **free),
                [Seg(1.0), Seg(12.0, v=0.2, w=0.5), Seg(1.0)], ()))
    out.append(("bumps", StuckSim(seed=seed + 6, start=(-3.0, 0.0, 0.0), **free),
                [Seg(1.0), Seg(10.0, v=0.2), Seg(1.0)], tuple(2.0 + 1.2 * i for i in range(8))))
    # Approach a box and stop in front of it by command.
    sim = StuckSim(seed=seed + 7, start=(0.0, 0.0, 0.0))
    out.append(("approach and stop", sim, [Seg(1.0), Seg(2.3, v=0.2), Seg(1.0)], ()))
    # Long exploration-like drive: forward, turn away from near obstacles.
    sim = StuckSim(seed=seed + 8, start=(0.0, 0.0, 0.0))
    out.append(("explore", sim, explore_segments(sim, 120.0, seed), ()))
    return out


def explore_segments(sim, duration_s, seed=1):
    """Generator of a reactive normal drive (an oracle that never drives into an obstacle): forward with gentle
    steering at 0.15-0.3 m/s; turns in place when the next 0.6 s of travel plus a margin would touch something.
    Feed it to StuckSim.run."""
    rng = random.Random(seed)
    t = 0.0
    arena = sim.arena
    while t < duration_s:
        ahead = 0.6 * 0.3 + 0.25
        x = arena._x + ahead * math.cos(arena._yaw)
        y = arena._y + ahead * math.sin(arena._yaw)
        if not (arena._room._fits(x, y) and not arena._blocked(x, y)
                and arena._room._fits(x + 0.1, y) and arena._room._fits(x - 0.1, y)
                and arena._room._fits(x, y + 0.1) and arena._room._fits(x, y - 0.1)):
            seg = Seg(0.8, w=rng.choice((-1.0, 1.0)) * 1.2)
        else:
            seg = Seg(0.6, v=rng.choice((0.15, 0.2, 0.25, 0.3)), w=rng.uniform(-0.3, 0.3))
        t += seg.duration
        yield seg


# --- detector binding ----------------------------------------------------------------------------------

STATE_NAMES = ("ok", "slipping", "stuck", "lifted")


class Detector:
    def __init__(self, lib):
        self.lib = lib

    def reset(self):
        self.lib.st_reset()

    def step(self, row):
        sonar = row.get("sonar")
        state = self.lib.st_step(
            row["dt"], row["dl"], row["dr"], 1, row["gyro"], int(row["slip"]), 1, row["ax"], row["ay"], row["az"],
            0 if sonar is None else 1, 0.0 if sonar is None else (sonar if sonar > 0 else -1.0))
        return state

    def out(self):
        buf = (ctypes.c_float * 8)()
        self.lib.st_out(buf)
        return dict(zip(("conf", "lift_conf", "evidence", "vib_g", "floor_g", "ref_g", "state_s", "transitions"), buf))


def load_detector(root=None):
    root = pathlib.Path(root) if root else pathlib.Path(__file__).resolve().parents[1]
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        raise RuntimeError("no host C compiler")
    build = pathlib.Path(tempfile.mkdtemp(prefix="stuck-"))
    lib_path = build / "stuck_host.so"
    core = root / "firmware/core"
    subprocess.run([cc, "-O2", "-Wall", "-Werror", "-shared", "-fPIC", f"-I{core}", "-o", str(lib_path),
                    str(root / "tests/stuck_host.c"), str(core / "stuck_logic.c"), "-lm"], check=True)
    lib = ctypes.CDLL(str(lib_path))
    lib.st_step.argtypes = [ctypes.c_float] * 3 + [ctypes.c_int, ctypes.c_float, ctypes.c_int, ctypes.c_int] \
        + [ctypes.c_float] * 3 + [ctypes.c_int, ctypes.c_float]
    lib.st_step.restype = ctypes.c_int
    lib.st_out.argtypes = [ctypes.POINTER(ctypes.c_float)]
    lib.st_reaction.argtypes = [ctypes.c_int, ctypes.c_longlong, ctypes.c_int, ctypes.c_uint, ctypes.c_int]
    lib.st_reaction.restype = ctypes.c_int
    lib.st_bench.argtypes = [ctypes.c_int]
    lib.st_bench.restype = ctypes.c_double
    return Detector(lib)


def evaluate(detector, trace, *, onset_s=None, truth="ok"):
    """Run the detector over a trace. Returns a dict: states per pair, first alarm time/latency, false alarms."""
    detector.reset()
    first = {}
    states = []
    alarms = 0
    slipping_s = alarm_s = 0.0
    prev = 0
    for row in trace.rows:
        state = detector.step(row)
        states.append(state)
        t = row["t"]
        if state in (2, 3):
            alarm_s += row["dt"]
            first.setdefault(STATE_NAMES[state], t)
            if prev not in (2, 3):
                alarms += 1
        elif state == 1:
            slipping_s += row["dt"]
        prev = state
    result = {"states": states, "first": first, "alarms": alarms, "alarm_s": alarm_s, "slipping_s": slipping_s,
              "duration_s": trace.duration_s}
    if onset_s is not None:
        times = [t for k, t in first.items() if t >= onset_s]
        result["latency_s"] = (min(times) - onset_s) if times else None
        result["kind"] = min(first, key=first.get) if first else None
    return result


def report(seeds=range(1, 7), speeds=(0.1, 0.15, 0.25, 0.35)):
    """Detection latency per fault scenario and false alarms over the normal drives. Returns (text, data)."""
    det = load_detector()
    lines = ["scenario, speed m/s: detected / runs, latency from onset (min..max s)"]
    data = {"latency": {}, "false_alarms": 0, "normal_s": 0.0}
    for kind in ("box_push", "wall_push", "low_friction", "low_friction_start", "stand", "pickup", "drop", "turn_stuck"):
        for speed in speeds:
            lat = []
            for seed in seeds:
                sim, segs, onset, _ = make_stuck_scenario(kind, speed=speed, seed=seed)
                trace = sim.run(segs)
                r = evaluate(det, trace, onset_s=onset if onset is not None else sim.contact_t)
                lat.append(r["latency_s"])
            found = [x for x in lat if x is not None]
            data["latency"][(kind, speed)] = lat
            span = f"{min(found):.2f}..{max(found):.2f}" if found else "-"
            lines.append(f"{kind:20s} {speed:4.2f}: {len(found)}/{len(lat)}  {span}")
    for seed in seeds:
        for name, sim, segs, bumps in normal_scenarios(seed):
            trace = sim.run(segs, bumps=bumps)
            r = evaluate(det, trace)
            data["false_alarms"] += r["alarms"]
            data["normal_s"] += trace.duration_s
    lines.append(f"false alarms: {data['false_alarms']} in {data['normal_s']:.0f} s of normal driving")
    return "\n".join(lines), data


if __name__ == "__main__":
    print(report()[0])
