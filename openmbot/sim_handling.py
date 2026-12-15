"""Simulated 6D pose / IMU traces of a robot being handled, for firmware/core/handling_logic.c (docs/HANDLING.md).

Pure Python, deterministic per seed. A scenario is a set of per-sample arrays (height z, tilt, yaw rate, body-frame
horizontal acceleration, hand tremor, drive vibration, impulses, wheel state) sampled at 200 Hz; `Trace.windows()`
turns them into what the estimator task feeds the detector: windows of 4-5 IMU samples with the window-mean specific
force (g, x forward, y left, z up), the bias-corrected gyro, the fused up vector (true up plus a small attitude
error), the wheel speeds and the motion flags. Rest noise is the MPU-6886 level (3 mg and 0.1 dps per sample);
the hand and drive levels are ASSUMPTIONS until measured on the robot (docs/HANDLING.md "Hardware verification").
"""

import math
import random
from dataclasses import dataclass, field

G = 9.80665
RATE_HZ = 200.0
DEG = math.pi / 180.0

# Row flags of the host harness (tests/handling_host.c).
F_UP_OK, F_WHEEL_OK, F_DRIVING, F_ARMED, F_FREE, F_GESTURES, F_ACCEL_OK, F_GYRO_OK = (1 << i for i in range(8))

# Nominal hand / drive levels.
HAND_ACCEL_RMS_G = 0.020     # tremor + sway of a held robot, per axis
HAND_GYRO_RMS_RPS = 1.2 * DEG  # per axis
DRIVE_ACCEL_RMS_G = 0.025    # floor vibration of the driving robot, per axis
DRIVE_GYRO_RMS_RPS = 0.6 * DEG
REST_ACCEL_NOISE_G = 0.003   # per sample per axis
REST_GYRO_NOISE_RPS = 0.1 * DEG


def _minjerk(s):
    s = min(1.0, max(0.0, s))
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _up(r, p):
    return (-math.sin(p), math.cos(p) * math.sin(r), math.cos(p) * math.cos(r))


@dataclass
class Trace:
    """Per-sample arrays of one scenario plus the ground truth the tests score against."""

    seed: int
    seconds: float
    rate: float = RATE_HZ
    truth: dict = field(default_factory=dict)  # name -> time (s) or list of times
    hand_scale: float = 0.0  # > 0: fixed hand tremor level (x nominal) instead of a random 0.6-1.5

    def __post_init__(self):
        n = int(self.seconds * self.rate)
        self.n = n
        self.rng = random.Random(self.seed)
        z = [0.0] * n
        self.z, self.roll, self.pitch, self.yaw_rate = list(z), list(z), list(z), list(z)
        self.hx, self.hy = list(z), list(z)        # horizontal body acceleration, g
        self.tremor, self.vib = list(z), list(z)   # amplitude scales 0..1+
        self.wheel_v, self.wheel_w = list(z), list(z)
        self.flags = [F_UP_OK | F_WHEEL_OK | F_ACCEL_OK | F_GYRO_OK] * n
        self.impulses = []  # (t0, dur, (gx, gy, gz) peak, g body frame)
        self.sines = {}

    # -- builders ---------------------------------------------------------------------------------------------
    def t(self, k):
        return k / self.rate

    def lift(self, t0, dur, height):
        """Smooth vertical move of `height` metres (minimum jerk) starting at t0."""
        for k in range(self.n):
            self.z[k] += height * _minjerk((self.t(k) - t0) / dur)

    def tilt_to(self, t0, dur, roll, pitch, hold_until=None):
        """Tilt to (roll, pitch) rad, hold, optionally return at hold_until over `dur`."""
        r0, p0 = self.roll[min(self.n - 1, int(t0 * self.rate))], self.pitch[min(self.n - 1, int(t0 * self.rate))]
        for k in range(self.n):
            t = self.t(k)
            if t < t0:
                continue
            s = _minjerk((t - t0) / dur)
            back = 0.0 if hold_until is None else _minjerk((t - hold_until) / dur)
            w = s * (1.0 - back)
            self.roll[k] = r0 + (roll - r0) * w
            self.pitch[k] = p0 + (pitch - p0) * w

    def wander(self, t0, t1, amp_rad, yaw_rps=0.0):
        """Smooth random orientation changes (a carried robot): sums of 0.2-1.2 Hz sinusoids, std about amp_rad."""
        rng = self.rng
        comps = [(rng.uniform(0.2, 1.2) * 2 * math.pi, rng.random() * 6.28, rng.random() * 6.28) for _ in range(5)]
        norm = amp_rad * math.sqrt(2.0 / len(comps))
        for k in range(int(t0 * self.rate), min(self.n, int(t1 * self.rate))):
            t = self.t(k)
            edge = min(1.0, (t - t0) / 0.5, (t1 - t) / 0.5)
            self.roll[k] += norm * edge * sum(math.sin(w * t + a) for w, a, _ in comps)
            self.pitch[k] += norm * edge * sum(math.sin(w * t + b) for w, _, b in comps)
            self.yaw_rate[k] += yaw_rps

    def sway(self, t0, t1, hz, amp_z_m, amp_h_g):
        """Walking sway: vertical oscillation and horizontal accelerations at `hz`."""
        ph = self.rng.random() * 6.28
        for k in range(int(t0 * self.rate), min(self.n, int(t1 * self.rate))):
            w = 2.0 * math.pi * hz
            t = self.t(k)
            self.z[k] += amp_z_m * math.sin(w * t + ph)
            self.hx[k] += amp_h_g * math.sin(w * t + ph + 1.0)
            self.hy[k] += amp_h_g * 0.6 * math.sin(w * t / 2.0 + ph)

    def span(self, arr, t0, t1, value, ramp=0.15):
        """Set arr to `value` on [t0, t1] with `ramp` seconds edges (max with what is there)."""
        for k in range(max(0, int((t0 - ramp) * self.rate)), min(self.n, int((t1 + ramp) * self.rate))):
            t = self.t(k)
            w = min(1.0, max(0.0, (t - (t0 - ramp)) / ramp), max(0.0, ((t1 + ramp) - t) / ramp))
            arr[k] = max(arr[k], value * w)

    def impulse(self, t0, dur, gx, gy, gz):
        self.impulses.append((t0, dur, (gx, gy, gz)))

    def rock(self, t0, amp_rad, hz=5.0, tau=0.15, axis="pitch"):
        """Damped rocking (after a bump or landing)."""
        arr = self.pitch if axis == "pitch" else self.roll
        for k in range(int(t0 * self.rate), self.n):
            t = self.t(k) - t0
            if t > 8 * tau:
                break
            arr[k] += amp_rad * math.exp(-t / tau) * math.sin(2 * math.pi * hz * t)

    def drive(self, t0, t1, v, w=0.0, free=False, vib=1.0, armed=True):
        for k in range(int(t0 * self.rate), min(self.n, int(t1 * self.rate))):
            ramp = max(0.0, min(1.0, (self.t(k) - t0) / 0.3, (t1 - self.t(k)) / 0.3))
            self.wheel_v[k], self.wheel_w[k] = v * ramp, w * ramp
            self.flags[k] |= F_DRIVING | (F_ARMED if armed else 0) | (F_FREE if free else 0)
            self.vib[k] = max(self.vib[k], vib)

    def gestures(self, t0=0.0, t1=None):
        for k in range(int(t0 * self.rate), self.n if t1 is None else min(self.n, int(t1 * self.rate))):
            self.flags[k] |= F_GESTURES

    # -- sampling ---------------------------------------------------------------------------------------------
    def _sines(self, name, count, lo, hz_hi):
        s = self.sines.get(name)
        if s is None:
            s = [(self.rng.uniform(lo, hz_hi) * 2 * math.pi, self.rng.random() * 6.28) for _ in range(count)]
            self.sines[name] = s
        return s

    def samples(self):
        """Yield (accel_g, gyro_rps, up, wheel_v, wheel_w, flags) per sample."""
        rng = self.rng
        dt = 1.0 / self.rate
        hand_a = self.hand_scale or self.rng.uniform(0.6, 1.5)
        hand_g = self.hand_scale or self.rng.uniform(0.6, 1.5)
        tre = {name: self._sines(name, 4, 7.0, 13.0) for name in ("ax", "ay", "az", "gx", "gy", "gz")}
        vibs = {name: self._sines("v" + name, 5, 5.0, 25.0) for name in ("ax", "ay", "az", "gx", "gy", "gz")}
        bias = tuple(rng.gauss(0.0, 0.05 * DEG) for _ in range(3))
        att_err = [0.0, 0.0]
        prev_u = _up(self.roll[0], self.pitch[0])
        prev_z = self.z[0]
        prev_vz = 0.0
        for k in range(self.n):
            t = self.t(k)
            u = _up(self.roll[k], self.pitch[k])
            ud = tuple((u[i] - prev_u[i]) / dt for i in range(3))
            prev_u = u
            wp = _cross(u, ud)
            omega = [-wp[0], -wp[1], -wp[2]]
            for i in range(3):
                omega[i] += u[i] * self.yaw_rate[k]
            vz = (self.z[k] - prev_z) / dt
            az = (vz - prev_vz) / dt / G
            prev_z, prev_vz = self.z[k], vz
            f = [u[0] * (1.0 + az) + self.hx[k], u[1] * (1.0 + az) + self.hy[k], u[2] * (1.0 + az)]
            ta, tg, vv = self.tremor[k], self.tremor[k], self.vib[k]
            if ta > 0.0 or vv > 0.0:
                for i, name in enumerate(("ax", "ay", "az")):
                    f[i] += HAND_ACCEL_RMS_G * hand_a * ta * math.sqrt(2.0 / 4.0) * sum(
                        math.sin(w * t + p) for w, p in tre[name])
                    f[i] += DRIVE_ACCEL_RMS_G * vv * math.sqrt(2.0 / 5.0) * sum(
                        math.sin(w * t + p) for w, p in vibs[name])
                for i, name in enumerate(("gx", "gy", "gz")):
                    omega[i] += HAND_GYRO_RMS_RPS * hand_g * tg * math.sqrt(2.0 / 4.0) * sum(
                        math.sin(w * t + p) for w, p in tre[name])
                    omega[i] += DRIVE_GYRO_RMS_RPS * vv * math.sqrt(2.0 / 5.0) * sum(
                        math.sin(w * t + p) for w, p in vibs[name])
            for t0, dur, peak in self.impulses:
                if t0 <= t < t0 + dur:
                    s = math.sin(math.pi * (t - t0) / dur)
                    f = [f[i] + peak[i] * s for i in range(3)]
            accel = tuple(f[i] + rng.gauss(0.0, REST_ACCEL_NOISE_G) for i in range(3))
            gyro = tuple(omega[i] + rng.gauss(0.0, REST_GYRO_NOISE_RPS) + bias[i] for i in range(3))
            # Fused up: true up plus a slowly wandering attitude error (about 0.5 degree, more after jolts).
            for i in range(2):
                att_err[i] += rng.gauss(0.0, 0.0003) - 0.01 * att_err[i]
            ue = (u[0] + att_err[0], u[1] + att_err[1], u[2])
            norm = math.sqrt(sum(c * c for c in ue))
            yield accel, gyro, tuple(c / norm for c in ue), self.wheel_v[k], self.wheel_w[k], self.flags[k]

    def windows(self):
        """Estimator windows: rows (14 floats) for the host harness and their end times."""
        rows, times = [], []
        acc = [0.0] * 6
        up = (0, 0, 1)
        n = 0
        target = 4 + self.rng.random() * 1.5
        for k, (a, g, u, wv, ww, fl) in enumerate(self.samples()):
            for i in range(3):
                acc[i] += a[i]
                acc[3 + i] += g[i]
            n += 1
            up = u
            if n >= int(target):
                inv = 1.0 / n
                rows.append([n / self.rate] + [x * inv for x in acc] + list(up) + [wv, ww, float(fl)])
                times.append((k + 1) / self.rate)
                acc = [0.0] * 6
                n = 0
                target = 4 + self.rng.random() * 1.9
        return rows, times


# -- scenarios ------------------------------------------------------------------------------------------------

def pickup_carry_putdown(seed, carry_s=8.0, t_lift=3.0, lift_s=None, height=0.20, gentle=None, tilt_deg=None,
                         rest_after_s=6.0, hand_scale=0.0):
    """Rest, hand lift-off, carry (walking sway, free orientation, tremor), lower and put down, rest.

    truth: lift (start of the lift), landing (touch-down), release (end of the carry)."""
    rng = random.Random(seed * 7919 + 1)
    lift_s = lift_s or rng.uniform(0.35, 0.9)
    gentle = rng.random() < 0.3 if gentle is None else gentle
    tilt_deg = rng.uniform(10, 40) if tilt_deg is None else tilt_deg
    lower_s = rng.uniform(0.5, 1.2)
    t_land = t_lift + lift_s + carry_s + lower_s
    tr = Trace(seed, t_land + rest_after_s, hand_scale=hand_scale)
    tr.truth.update(lift=t_lift, landing=t_land, release=t_lift + lift_s + carry_s)
    tr.lift(t_lift, lift_s, height)
    tr.lift(t_lift + lift_s + carry_s, lower_s, -height)
    tr.span(tr.tremor, t_lift + 0.05, t_land - 0.02, 1.0, 0.2)
    tr.wander(t_lift + lift_s, t_lift + lift_s + carry_s, tilt_deg * DEG * 0.6, yaw_rps=rng.uniform(-0.6, 0.6))
    tr.tilt_to(t_lift, lift_s, rng.uniform(-8, 8) * DEG, rng.uniform(-8, 8) * DEG)
    tr.sway(t_lift + lift_s * 0.8, t_lift + lift_s + carry_s, rng.uniform(1.6, 2.2), 0.012, 0.06)
    v_land = rng.uniform(0.06, 0.15) if gentle else rng.uniform(0.2, 0.55)
    tr.impulse(t_land, 0.016, 0.0, 0.0, v_land / G / 0.0105)
    tr.impulse(t_land + 0.05, 0.016, 0.0, 0.0, -0.35 * v_land / G / 0.0105)
    tr.rock(t_land, rng.uniform(0.5, 2.0) * DEG * (0.4 if gentle else 1.0), hz=6.0, tau=0.08)
    # the tilt wander ends where the robot is put down level (the hand brings it back during the lowering)
    for k in range(int((t_lift + lift_s + carry_s) * tr.rate), tr.n):
        w = _minjerk((tr.t(k) - (t_lift + lift_s + carry_s)) / lower_s)
        tr.roll[k] *= (1.0 - w)
        tr.pitch[k] *= (1.0 - w)
        if tr.t(k) > t_land:
            tr.roll[k] = tr.pitch[k] = 0.0
    tr.truth["seconds"] = tr.seconds
    return tr


def lifted_while_driving(seed, stop_after_s=0.6, carry_s=6.0):
    """A driving robot is picked up: the wheels keep spinning in the air until the stuck-detector's LIFTED stops them
    `stop_after_s` after the lift (feat/stuck-detect); the hand tremor only counts once the wheels stand."""
    t_lift = 4.0
    tr = pickup_carry_putdown(seed, carry_s=carry_s, t_lift=t_lift)
    tr.truth["drive_until"] = t_lift + stop_after_s
    tr.drive(1.0, t_lift + stop_after_s, 0.3, vib=1.0)
    for k in range(int((t_lift + 0.4) * tr.rate), int((t_lift + stop_after_s) * tr.rate)):
        tr.flags[k] |= F_FREE  # stuck-detect has recognised the wheels spinning in the air
        tr.vib[k] = 0.0
    return tr


def bumped_parked(seed, bumps=4, seconds=40.0):
    """A parked robot hit by a shin / chair / cat: horizontal impacts of 0.5-2.5 g, rocking, ring-down."""
    tr = Trace(seed, seconds)
    rng = random.Random(seed * 31 + 7)
    times = []
    while len(times) < bumps:  # two hits within 0.4 s ARE a double tap; ordinary bumps are further apart
        t = rng.uniform(3.0, seconds - 5.0)
        if all(abs(t - u) > 1.0 for u in times):
            times.append(t)
    times.sort()
    for t0 in times:
        gx = rng.uniform(0.5, 2.5) * rng.choice((-1, 1))
        tr.impulse(t0, rng.uniform(0.01, 0.02), gx, rng.uniform(-0.5, 0.5), rng.uniform(-0.2, 0.2))
        tr.rock(t0, rng.uniform(1, 3) * DEG, hz=rng.uniform(4, 8), tau=0.08, axis=rng.choice(("pitch", "roll")))
        tr.impulse(t0 + 0.03, 0.01, -0.4 * gx, 0.0, 0.0)
    tr.truth["bumps"] = times
    return tr


def driving_bumps(seed, seconds=60.0, v=0.35, ramp_deg=0.0):
    """Driving with floor vibration, start/stop accelerations, thresholds (5-20 mm bumps) and turns."""
    tr = Trace(seed, seconds)
    rng = random.Random(seed * 17 + 3)
    t = 2.0
    bumps = []
    tr.drive(1.0, seconds - 1.0, v, vib=rng.uniform(0.8, 1.4))
    for k in range(tr.n):
        tr.flags[k] |= F_GESTURES
    while t < seconds - 3.0:
        t += rng.uniform(1.5, 6.0)
        h = rng.uniform(0.5, 3.0)
        tr.impulse(t, 0.025, 0.0, 0.0, h)               # front wheel up the threshold
        tr.impulse(t + 0.06, 0.03, 0.0, 0.0, -0.4 * h)  # drop
        tr.rock(t, rng.uniform(2, 6) * DEG, hz=rng.uniform(3, 6), tau=0.12)
        bumps.append(t)
        tr.lift(t, 0.12, rng.uniform(0.002, 0.012))
        tr.lift(t + 0.3, 0.12, -0.0)
    for k in range(tr.n):  # turns
        tr.wheel_w[k] = 0.6 * math.sin(2 * math.pi * tr.t(k) / 13.0) if tr.flags[k] & F_DRIVING else 0.0
        tr.yaw_rate[k] = tr.wheel_w[k]
    if ramp_deg:
        tr.tilt_to(10.0, 2.0, 0.0, ramp_deg * DEG, hold_until=seconds - 12.0)
    tr.truth["bumps"] = bumps
    return tr


def on_stand(seed, seconds=70.0, spin=True):
    """The robot is put on a stand (a normal hand put-down), then runs with the wheels spinning in the air (quiet
    IMU, motor vibration only) or stands still. Handling must see exactly the hand phase, nothing after."""
    t_lift = 2.0
    tr = pickup_carry_putdown(seed, carry_s=3.0, t_lift=t_lift, rest_after_s=seconds - 12.0, height=0.12)
    tr.truth["stand_from"] = tr.truth["landing"] + 3.0
    if spin:
        tr.drive(tr.truth["stand_from"], tr.seconds - 1.0, 0.25, free=True, vib=0.0)
        for k in range(int(tr.truth["stand_from"] * tr.rate), tr.n):
            tr.vib[k] = 0.0
            tr.hx[k] += 0.0
        tr.flags = [fl | F_GESTURES for fl in tr.flags]
    return tr


def tilt_wake_gesture(seed, seconds=12.0, amp_deg=None, back_s=None):
    """Tilt the parked robot by > 30 degrees and back within 1.5 s."""
    tr = Trace(seed, seconds)
    rng = random.Random(seed * 13 + 5)
    amp = (amp_deg if amp_deg is not None else rng.uniform(38, 55)) * DEG
    total = back_s if back_s is not None else rng.uniform(0.8, 1.3)
    t0 = rng.uniform(2.0, 4.0)
    ramp = total * 0.4
    axis_roll = rng.random() < 0.5
    tr.tilt_to(t0, ramp, amp if axis_roll else 0.0, 0.0 if axis_roll else amp, hold_until=t0 + total * 0.35 + ramp * 0.0)
    tr.span(tr.tremor, t0, t0 + total + ramp, 0.8, 0.1)
    tr.gestures()
    tr.truth["gesture"] = t0
    tr.truth["gesture_end"] = t0 + total + ramp
    return tr


def shake_gesture(seed, seconds=14.0, held=True, hz=None, amp_g=None):
    """3-8 strong alternating accelerations at 3-6 Hz (a shake) of a robot held in a hand."""
    tr = Trace(seed, seconds)
    rng = random.Random(seed * 29 + 11)
    hz = hz or rng.uniform(3.0, 6.0)
    amp = amp_g or rng.uniform(1.6, 3.5)
    t0 = rng.uniform(5.0, 6.0)
    count = rng.randint(4, 8)
    tr.lift(1.5, 0.6, 0.2)
    tr.span(tr.tremor, 1.6, t0 + count / hz / 2 + 0.6, 1.0, 0.2)
    axis = rng.choice(("x", "y", "z"))
    for k in range(int(t0 * tr.rate), int((t0 + count / (2.0 * hz)) * tr.rate)):
        w = math.sin(2 * math.pi * hz * (tr.t(k) - t0)) * amp
        if axis == "x":
            tr.hx[k] += w
        elif axis == "y":
            tr.hy[k] += w
        else:
            tr.z[k] -= w * G / (2 * math.pi * hz) ** 2  # z'' = w g
    tr.lift(t0 + count / (2 * hz) + 0.6, 0.8, -0.2)
    tr.impulse(t0 + count / (2 * hz) + 1.4, 0.016, 0.0, 0.0, 0.8)
    tr.gestures()
    tr.truth["gesture"] = t0
    tr.truth["gesture_end"] = t0 + count / (2.0 * hz)
    return tr


def double_tap(seed, seconds=12.0, gap_s=None, amp_g=None):
    """Two sharp taps on the shell of a parked robot, 0.12-0.35 s apart."""
    tr = Trace(seed, seconds)
    rng = random.Random(seed * 43 + 9)
    gap = gap_s or rng.uniform(0.12, 0.35)
    t0 = rng.uniform(3.0, 6.0)
    for t in (t0, t0 + gap):
        a = amp_g or rng.uniform(1.2, 3.0)
        tr.impulse(t, 0.008, rng.uniform(-0.3, 0.3) * a, rng.uniform(-0.3, 0.3) * a, a)
        tr.rock(t, rng.uniform(0.1, 0.4) * DEG, hz=8.0, tau=0.1)
    tr.gestures()
    tr.truth["gesture"] = t0
    tr.truth["gesture_end"] = t0 + gap
    return tr


def normal_handling(seed, minutes=10.0):
    """`minutes` of normal use with the gestures enabled and no gesture meant: pick-ups of all kinds, carries,
    put-downs, bumps while parked, drives over bumps. Built by chaining independent scenarios; truth has the
    per-scenario windows. Returns a list of (name, Trace)."""
    rng = random.Random(seed)
    out = []
    total = 0.0
    i = 0
    while total < minutes * 60.0:
        pick = rng.random()
        s = seed * 1000 + i
        if pick < 0.4:
            tr = pickup_carry_putdown(s, carry_s=rng.uniform(1.0, 20.0), tilt_deg=rng.uniform(5, 60),
                                      height=rng.uniform(0.08, 0.5))
            name = "handled"
        elif pick < 0.65:
            tr = bumped_parked(s, bumps=rng.randint(2, 6), seconds=rng.uniform(20, 40))
            name = "bumped"
        else:
            tr = driving_bumps(s, seconds=rng.uniform(25, 50), v=rng.uniform(0.15, 0.6),
                               ramp_deg=rng.choice((0.0, 0.0, 8.0, 14.0)))
            name = "driving"
        tr.gestures()
        out.append((name, tr))
        total += tr.seconds
        i += 1
    return out
