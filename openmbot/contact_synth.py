"""Labelled synthetic IMU contact scenarios at the real IMU rate (docs/CONTACT.md), for the replay qualification.

Each `Clip` is the stream the contact detector sees on the robot: 200 Hz accelerometer (specific force, FLU, gravity
included, after the chip's 42 Hz low-pass) and gyro, the command, wheel speed and sonar held at their last sample.
Truth is the physical contact time. The body model is a first-order speed follower of the command; a contact is a
half-sine impulse that takes (1 + e) * the normal velocity away, the wheels spin down over 60 ms while the command keeps
driving; a floor seam or cable is a vertical pulse with a small fore-aft part and a rebound; a pickup tilts and lifts the
body; braking and reversal follow the command. The numbers (stiffness, pulse lengths, vibration) are ASSUMPTIONS until a
physical impact session measures them: the point is that every rejection rule and every threshold is exercised against a
labelled input, not that the waveform is exact.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.signal import butter, lfilter

RATE_HZ = 200.0
ACCEL_FULL_SCALE = 2 * 9.80665   # the IMU driver never writes ACCEL_CONFIG: the chip stays at its power-on range, +/-2 g
DT = 1.0 / RATE_HZ
G = 9.80665
SONAR_NONE = 0.0


@dataclass
class Clip:
    name: str
    group: str                    # scenario family for the report
    label: str                    # "contact" or "negative"
    t: np.ndarray
    acc: np.ndarray               # (n, 3) m/s^2 incl. gravity, FLU
    gyro: np.ndarray              # (n, 3) rad/s
    cmd_v: np.ndarray
    cmd_w: np.ndarray
    wheel_v: np.ndarray
    wheel_w: np.ndarray
    sonar: np.ndarray             # held range, <= 0 none
    sonar_age: np.ndarray
    truth: list = field(default_factory=list)    # contact times, s
    meta: dict = field(default_factory=dict)


def _lag_follow(cmd, tau, a_max, dt=DT):
    v = np.zeros(len(cmd))
    for i in range(1, len(cmd)):
        a = (cmd[i] - v[i - 1]) / tau
        a = max(-a_max, min(a_max, a))
        v[i] = v[i - 1] + a * dt
    return v


def _half_sine(t, t0, width, amp):
    x = (t - t0) / width
    return np.where((x >= 0) & (x < 1), amp * np.sin(np.pi * np.clip(x, 0, 1)), 0.0)


def _hold(t, step_s, x):
    """Zero-order hold at `step_s` (encoder pairs, sonar frames)."""
    idx = np.floor(t / step_s).astype(int)
    first = np.searchsorted(idx, np.arange(idx.max() + 1))
    return x[first[idx]]


def _surface(rng, n, kind):
    if kind == "gravel":
        a = rng.standard_t(3, size=(n, 3)) * np.array([0.45, 0.45, 0.6])
        for i in rng.choice(n, size=max(1, int(n * DT * 1.2)), replace=False):  # stones: ~1 per 0.8 s, 1-2 samples
            a[i:i + 2, :] += rng.normal(0, 4.0, 3)
        return a
    return rng.standard_normal((n, 3)) * np.array([0.10, 0.10, 0.14])


_B, _A = butter(2, 42.0, fs=RATE_HZ)    # the chip's DLPF (about 42 Hz)


def _finish(name, group, label, t, a_body, up_pitch, gyro, cmd_v, cmd_w, wheel_v, wheel_w, sonar_m, rng, surface,
            truth, **meta):
    n = len(t)
    pitch = up_pitch
    up = np.stack([-np.sin(pitch), np.zeros(n), np.cos(pitch)], axis=1)
    acc = a_body + G * up + _surface(rng, n, surface)
    acc = np.clip(lfilter(_B, _A, acc, axis=0), -ACCEL_FULL_SCALE, ACCEL_FULL_SCALE)
    gyro = lfilter(_B, _A, gyro + rng.standard_normal((n, 3)) * 0.004, axis=0)
    wv = _hold(t, 0.02, wheel_v + rng.standard_normal(n) * 0.002)
    ww = _hold(t, 0.02, wheel_w)
    sonar_t = np.floor(t / 0.1) * 0.1
    age = t - sonar_t
    sonar_held = _hold(t, 0.1, sonar_m)
    return Clip(name, group, label, t, acc, gyro, cmd_v, cmd_w, wv, ww, sonar_held, age, list(truth), meta)


def _drive_profile(t, v_target, t_start, t_end):
    cmd = np.zeros(len(t))
    cmd[(t >= t_start) & (t < t_end)] = v_target
    return cmd


def contact_clip(speed, geometry="frontal", sonar="far", direction=1, surface="office", seed=0, soft=False, tc=2.5,
                 duration=5.0):
    """Drive at `speed` (m/s) into an obstacle at tc. geometry: frontal or oblique (30 degrees). sonar: near (tracks the
    obstacle), far (sees only a wall 1.5 m away: the obstacle was missed), absent (no echo)."""
    rng = np.random.default_rng(seed + int(speed * 1000) * 7 + (0 if geometry == "frontal" else 101))
    t = np.arange(0, duration, DT)
    n = len(t)
    cmd = _drive_profile(t, direction * speed, 0.5, duration)
    v = _lag_follow(cmd, 0.08, 3.0)
    ic = int(round(tc / DT))
    v0 = v[ic]
    theta = np.deg2rad(30.0) if geometry == "oblique" else 0.0
    e = 0.12
    width = 0.12 if soft else 0.014 + rng.uniform(-0.003, 0.003)
    sgn = 1.0 if v0 >= 0 else -1.0
    dv_pulse = (1 + e) * abs(v0) * np.cos(theta) ** 2
    amp = dv_pulse * np.pi / (2 * width)
    a_long = np.gradient(v, DT)
    a_long[ic:] = 0.0
    a_long = a_long - _half_sine(t, tc, width, sgn * amp)
    v_after = v0 - sgn * dv_pulse          # a rebound (frontal) or a little sliding speed (oblique)
    settle_w = 0.1                         # the wheels push the body against the wall: it comes to rest
    a_long += _half_sine(t, tc + width, settle_w, -v_after * np.pi / (2 * settle_w))
    body_v = np.empty(n)
    body_v[:ic] = v[:ic]
    body_v[ic:] = v0 + np.cumsum(a_long[ic:]) * DT
    a_body = np.zeros((n, 3))
    a_body[:, 0] = a_long
    gyro = np.zeros((n, 3))
    if geometry == "oblique":
        kick = -sgn * 0.4 * (1 + e) * abs(v0) * np.cos(theta) * 0.045 / 0.06 ** 2
        gyro[:, 2] = _half_sine(t, tc, 0.05, kick)
        a_body[:, 1] = _half_sine(t, tc, width, -sgn * 0.5 * amp * np.sin(theta))
    # vertical coupling of the impact (bumper below the centre of mass): 30 % of the fore-aft peak
    a_body[:, 2] = _half_sine(t, tc, width, 0.3 * amp)
    wheel_v = body_v.copy()
    stall = np.exp(-np.clip(t - tc, 0, None) / 0.06)
    wheel_v[ic:] = body_v[ic:] + (v0 - body_v[ic:]) * stall[ic:]
    wheel_w = np.zeros(n)
    trav = np.cumsum(np.abs(np.where(t < tc, body_v, 0.0))) * DT
    if sonar == "near":
        s = np.clip(trav[ic] - trav + 0.06, 0.06, 2.9)
    elif sonar == "far":
        s = np.full(n, 1.5)
    else:
        s = np.full(n, SONAR_NONE)
    side = geometry
    name = f"contact_{'rear' if direction < 0 else 'front'}_{geometry}_{speed:.1f}_{sonar}_{surface}{'_soft' if soft else ''}_{seed}"
    group = "contact_soft" if soft else f"contact_{'rear' if direction < 0 else 'front'}_{geometry}_{surface}"
    return _finish(name, group, "contact", t, a_body, np.zeros(n), gyro, cmd, np.zeros(n), wheel_v, wheel_w, s, rng,
                   surface, [tc], speed=speed, geometry=side, sonar=sonar, direction=direction, soft=soft)


def seam_clip(speed, kind="seam", seed=0, duration=20.0, surface="office"):
    """Floor seams (tile edges) or cables every ~0.7 s while driving straight."""
    rng = np.random.default_rng(seed + 31)
    t = np.arange(0, duration, DT)
    n = len(t)
    cmd = _drive_profile(t, speed, 0.5, duration)
    v = _lag_follow(cmd, 0.08, 3.0)
    a_body = np.zeros((n, 3))
    a_body[:, 0] = np.gradient(v, DT)
    pos = 1.0
    times = []
    while pos < duration - 1:
        times.append(pos)
        pos += rng.uniform(0.5, 0.9)
    for te in times:
        az = rng.uniform(3.0, 7.0) if kind == "seam" else rng.uniform(6.0, 10.0)
        ratio = rng.uniform(0.15, 0.5) if kind == "seam" else rng.uniform(0.3, 0.6)
        w = rng.uniform(0.010, 0.020)
        a_body[:, 2] += _half_sine(t, te, w, az)
        a_body[:, 0] += _half_sine(t, te, w, -ratio * az) + _half_sine(t, te + w, w, 0.8 * ratio * az)
    return _finish(f"{kind}_{speed:.1f}_{seed}", kind, "negative", t, a_body, np.zeros(n), np.zeros((n, 3)), cmd,
                   np.zeros(n), v, np.zeros(n), np.full(n, 1.4), rng, surface, [], speed=speed, count=len(times))


def pickup_clip(speed, moving=True, seed=0, duration=10.0):
    """The robot is lifted while the command keeps driving: vertical pulse, 35 degree tilt, a hand-grab deceleration."""
    rng = np.random.default_rng(seed + 47)
    t = np.arange(0, duration, DT)
    n = len(t)
    cmd = _drive_profile(t, speed if moving else 0.0, 0.5, duration)
    v = _lag_follow(cmd, 0.08, 3.0)
    a_body = np.zeros((n, 3))
    a_body[:, 0] = np.gradient(v, DT)
    tp = 5.0 + rng.uniform(-0.5, 0.5)
    pitch = np.clip((t - tp) / 0.4, 0, 1) * np.deg2rad(rng.uniform(25, 45)) * np.sign(rng.uniform(-1, 1) or 1)
    pitch = np.where(t > tp + 1.5, pitch * np.clip(1 - (t - tp - 1.5) / 0.4, 0, 1), pitch)
    a_body[:, 2] += _half_sine(t, tp, 0.2, 4.0) - _half_sine(t, tp + 0.2, 0.2, 3.0)
    a_body[:, 0] += _half_sine(t, tp - 0.05, 0.1, -2.5 * rng.uniform(0.5, 1.5)) if moving else 0
    a_body[:, 0] += rng.standard_normal(n) * np.where(t > tp, 0.8, 0.0)       # hand shake while held
    gyro = np.zeros((n, 3))
    gyro[:, 1] = np.gradient(pitch, DT)
    wheel_v = np.where(t > tp, cmd, v)                                          # wheels unloaded: they spin at the command
    return _finish(f"pickup_{'moving' if moving else 'still'}_{speed:.1f}_{seed}", "pickup", "negative", t, a_body, pitch,
                   gyro, cmd, np.zeros(n), wheel_v, np.zeros(n), np.full(n, 1.4), rng, "office", [], speed=speed)


def braking_clip(speed, kind="stop", seed=0, duration=14.0):
    """Normal driving with command-driven decelerations: hard stop, hard reversal, soft ramp, stop-and-go."""
    rng = np.random.default_rng(seed + 59)
    t = np.arange(0, duration, DT)
    n = len(t)
    cmd = np.zeros(n)
    for k, t0 in enumerate((1.0, 4.5, 8.0, 11.0)):
        sign = 1.0 if kind != "reversal" or k % 2 == 0 else -1.0
        if kind == "reversal":
            cmd[t >= t0] = (1.0 if k % 2 == 0 else -1.0) * speed
        elif kind == "stop":
            cmd[(t >= t0) & (t < t0 + 2.0)] = speed
        else:  # ramp stop: the command itself ramps down over 0.4 s
            on = (t >= t0) & (t < t0 + 2.0)
            cmd[on] = speed
            ramp = (t >= t0 + 2.0) & (t < t0 + 2.4)
            cmd[ramp] = speed * (1 - (t[ramp] - t0 - 2.0) / 0.4)
    v = _lag_follow(cmd, 0.08, 6.0)
    a_body = np.zeros((n, 3))
    a_body[:, 0] = np.gradient(v, DT)
    return _finish(f"brake_{kind}_{speed:.1f}_{seed}", f"braking_{kind}", "negative", t, a_body, np.zeros(n),
                   np.zeros((n, 3)), cmd, np.zeros(n), v, np.zeros(n), np.full(n, 1.4), rng, "office", [], speed=speed)


def turning_clip(seed=0, duration=20.0):
    """Turning in place and arcs, both directions."""
    rng = np.random.default_rng(seed + 71)
    t = np.arange(0, duration, DT)
    n = len(t)
    cmd_v = np.zeros(n)
    cmd_w = np.zeros(n)
    for t0, v, w in ((1, 0.0, 2.0), (4, 0.0, -2.5), (7, 0.2, 1.0), (11, 0.3, -1.2), (15, 0.0, 3.0)):
        sel = (t >= t0) & (t < t0 + 2.5)
        cmd_v[sel], cmd_w[sel] = v, w
    v = _lag_follow(cmd_v, 0.08, 3.0)
    w = _lag_follow(cmd_w, 0.08, 20.0)
    a_body = np.zeros((n, 3))
    a_body[:, 0] = np.gradient(v, DT)
    a_body[:, 1] = v * w
    gyro = np.zeros((n, 3))
    gyro[:, 2] = w
    return _finish(f"turn_{seed}", "turning", "negative", t, a_body, np.zeros(n), gyro, cmd_v, cmd_w, v, w,
                   np.full(n, 1.4), rng, "office", [])


def slip_clip(seed=0, duration=20.0, speed=0.3):
    """Split traction: a wheel loses grip (the body slows although the wheels keep their speed), then grips again."""
    rng = np.random.default_rng(seed + 83)
    t = np.arange(0, duration, DT)
    n = len(t)
    cmd = _drive_profile(t, speed, 0.5, duration)
    v = _lag_follow(cmd, 0.08, 3.0)
    wheel_v = v.copy()
    body = v.copy()
    a_body = np.zeros((n, 3))
    gyro = np.zeros((n, 3))
    wheel_w = np.zeros(n)
    for t0 in np.arange(3.0, duration - 3, 4.0):
        dur = rng.uniform(1.0, 2.0)
        frac = rng.uniform(0.35, 0.6)
        entry = rng.uniform(0.08, 0.16)               # s, how fast traction goes
        ramp_in = np.clip((t - t0) / entry, 0, 1)
        ramp_out = np.clip((t - t0 - dur) / 0.25, 0, 1)
        level = 1 - (1 - frac) * ramp_in * (1 - ramp_out)
        body = np.where((t >= t0) & (t < t0 + dur + 0.3), v * level, body)
        spin = np.where((t >= t0) & (t < t0 + dur + 0.1), 1.0, 0.0)
        wheel_w = np.where(spin > 0, 1.1, wheel_w)
        gyro[:, 2] += np.where(spin > 0, 0.45, 0.0)   # the body only turns part of what the wheels do
    a_body[:, 0] = np.gradient(body, DT)
    return _finish(f"slip_{seed}", "slip", "negative", t, a_body, np.zeros(n), gyro, cmd, np.zeros(n), wheel_v, wheel_w,
                   np.full(n, 1.4), rng, "office", [], speed=speed)


def gravel_clip(speed, seed=0, duration=30.0):
    rng = np.random.default_rng(seed + 97)
    t = np.arange(0, duration, DT)
    n = len(t)
    cmd = _drive_profile(t, speed, 0.5, duration)
    v = _lag_follow(cmd, 0.08, 3.0)
    a_body = np.zeros((n, 3))
    a_body[:, 0] = np.gradient(v, DT)
    return _finish(f"gravel_{speed:.1f}_{seed}", "gravel", "negative", t, a_body, np.zeros(n), np.zeros((n, 3)), cmd,
                   np.zeros(n), v, np.zeros(n), np.full(n, 1.4), rng, "gravel", [], speed=speed)


def build_corpus(seeds=4):
    """The full qualification corpus: list of Clip, deterministic."""
    clips = []
    for speed in (0.1, 0.2, 0.3, 0.4):
        for geometry in ("frontal", "oblique"):
            for sonar in ("near", "far", "absent"):
                for s in range(seeds):
                    clips.append(contact_clip(speed, geometry, sonar, seed=s))
    for speed in (0.1, 0.2, 0.3):
        for s in range(seeds):
            clips.append(contact_clip(speed, "frontal", "far", direction=-1, seed=s))
    for speed in (0.2, 0.4):
        for s in range(seeds):
            clips.append(contact_clip(speed, "frontal", "far", surface="gravel", seed=s))
            clips.append(contact_clip(speed, "frontal", "far", soft=True, seed=s))
    for speed in (0.1, 0.2, 0.3, 0.4):
        for s in range(2):
            clips.append(seam_clip(speed, "seam", s))
            clips.append(seam_clip(speed, "bump", s))
            clips.append(gravel_clip(speed, s))
            for kind in ("stop", "reversal", "ramp"):
                clips.append(braking_clip(speed, kind, s))
    for speed in (0.2, 0.4):
        for s in range(3):
            clips.append(pickup_clip(speed, True, s))
    for s in range(2):
        clips.append(pickup_clip(0.0, False, s))
        clips.append(turning_clip(s))
        clips.append(slip_clip(s))
    return clips
