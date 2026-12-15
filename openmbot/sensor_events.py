"""Event layer: sensor features -> timestamped events with confidence (docs/FUSION.md).

Events: IMPACT, STALL, STRAIN, SLIP, STUCK, LIFTED, LINE_CROSSING (with angle), FLOOR_TYPE (change).
Every event has a device time (us), a confidence 0..1 and the evidence that produced it, so a later
estimator (odometry EKF, SLAM, stuck detector) can weigh it. The rules are thresholds on a few
features on purpose: each has a cheap integer version that can run on the ESP32 (EVENT_COST below)
and the thresholds in `EventConfig` are the values to calibrate with real recordings.

`analyze(data)` computes the features once and returns `Analysis` (features + events).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import sensor_features as F

IMPACT, STALL, STRAIN, SLIP, STUCK, LIFTED, LINE_CROSSING, FLOOR_TYPE = (
    "IMPACT", "STALL", "STRAIN", "SLIP", "STUCK", "LIFTED", "LINE_CROSSING", "FLOOR_TYPE")

# Compute cost per event class and where it can run. MIPS are estimates for a 240 MHz LX7 at the
# stated stream rates (not measured on the target).
EVENT_COST = {
    IMPACT: dict(device=True, mips=0.1,
                 how="audio energy onset on 4 ms blocks (one-pole high-pass, multiply-add per sample) AND IMU "
                     "|a_hp| over a threshold within 80 ms; no FFT"),
    STALL: dict(device=True, mips=0.01,
                how="command vs wheel speed for 0.4 s (already in the stall protection); audio pitch only adds confidence"),
    STRAIN: dict(device=False, mips=1.5,
                 how="needs the pitch residual: 8 to 24 Goertzel bins at 4 blocks/s (~0.5 MIPS at 16 kHz per 8 bins) "
                     "plus the speed->pitch map learned on the host"),
    SLIP: dict(device=True, mips=0.01, how="gyro z against wheel yaw rate (the estimator already computes this flag)"),
    STUCK: dict(device=True, mips=0.02, how="commanded motion, wheels turning, no gyro/range-rate progress for 1 s"),
    LIFTED: dict(device=True, mips=0.02, how="STUCK plus accelerometer tilt change over 12 degrees"),
    LINE_CROSSING: dict(device=True, mips=0.02,
                        how="four edge timestamps and a 4-point line fit; needs stamped colour edges (firmware hook)"),
    FLOOR_TYPE: dict(device=False, mips=0.5,
                     how="speed-normalised 2.5-7.5 kHz level over 2 s: one Goertzel bin plus a divide per window"),
}


@dataclass
class Event:
    t_us: float
    kind: str
    confidence: float
    data: dict = field(default_factory=dict)
    sources: tuple = ()

    def t_s(self, t0_us=0.0):
        return (self.t_us - t0_us) * 1e-6


@dataclass
class EventConfig:
    impact_tol_s: float = 0.08          # audio-IMU coincidence window (after the lag estimate)
    impact_min_flatness: float = 0.15
    impact_min_decay_db: float = 6.0
    stall_ratio: float = 0.25           # wheel speed / commanded speed below this = stalled
    stall_min_s: float = 0.4
    strain_rel_residual: float = -0.12  # pitch this far below the speed map
    strain_min_s: float = 0.4
    slip_abs: float = 0.3               # rad/s, plus slip_rel of the gyro rate (firmware slip rule)
    slip_rel: float = 0.25
    slip_min_s: float = 0.3
    noprogress_min_s: float = 1.0
    closing_ratio: float = 0.3          # sonar closing speed / wheel speed under this = no progress
    lifted_tilt_deg: float = 12.0
    floor_window_s: float = 2.0
    floor_step_db: float = 4.0
    floor_band_hz: tuple = (2500.0, 7500.0)
    cmd_min_v: float = 0.05
    cmd_min_w: float = 0.3


@dataclass
class Analysis:
    features: dict
    events: list

    def of(self, kind):
        return [e for e in self.events if e.kind == kind]


def _runs(mask, t, min_dur):
    """Index ranges (i0, i1 inclusive) of True runs lasting at least `min_dur` seconds on time axis `t`."""
    out, start = [], None
    for i, m in enumerate(mask):
        if m and start is None:
            start = i
        if (not m or i == len(mask) - 1) and start is not None:
            end = i if m else i - 1
            if t[end] - t[start] >= min_dur:
                out.append((start, end))
            start = None
    return out


def estimate_audio_lag_s(onset_us, impulse_us, window_s=0.15):
    """Median delay of audio onsets after IMU impulses (s): the unknown audio pipeline latency to calibrate."""
    pairs = F.match_times(np.asarray(impulse_us) * 1e-6, np.asarray(onset_us) * 1e-6, window_s)
    return float(np.median([d for _, _, d in pairs])) if len(pairs) >= 3 else 0.0


def analyze(data, config=None, spot_y_m=F.DEFAULT_SPOT_Y_M):
    cfg = config or EventConfig()
    feats, events = {}, []
    have_audio = len(data.audio) > 2048
    have_imu = len(data.imu_t_us) > 10
    have_wheels = len(data.wheel_t_us) > 5

    # ---- wheels
    if have_wheels:
        wt, vl, vr = F.wheel_side_speeds(data.wheel_t_us, data.wheel_left_m, data.wheel_right_m)
        feats["wheel_t_us"], feats["wheel_v"], feats["wheel_w"] = wt, (vl + vr) / 2, (vr - vl) / F.TRACK_M
        feats["motor_speed"] = 0.5 * (np.abs(vl) + np.abs(vr))

    # ---- audio
    if have_audio:
        x = data.audio.astype(float) / 32768.0
        times, freqs, power = F.spectrogram(x, data.audio_rate)
        t_us = data.audio_t0_us + times * 1e6
        pitch = F.track_motor_pitch(power, freqs, times)
        feats.update(audio_t_us=t_us, pitch_hz=pitch.f0_hz, pitch_conf=pitch.conf)
        sel = (freqs >= cfg.floor_band_hz[0]) & (freqs <= cfg.floor_band_hz[1])
        feats["hf_level_db"] = 10 * np.log10(power[:, sel].mean(axis=1) + 1e-12)
        feats["broadband_db"] = 10 * np.log10(power[:, (freqs >= 1500)].mean(axis=1) + 1e-12)
        feats["centroid_hz"] = F.spectral_centroid(power, freqs)
        onsets = F.detect_onsets(x, data.audio_rate)
        feats["onsets"] = onsets
        if have_wheels:
            feats["pitch_speed"] = F.sample_at(t_us, wt, feats["motor_speed"])
            feats["pitch_fit"] = F.fit_pitch_speed(feats["pitch_speed"], pitch.f0_hz, pitch.conf)

    # ---- IMU
    if have_imu:
        acc_hp = F.remove_gravity(data.imu_t_us, data.imu_acc)
        # Impulses are 1-3 samples wide: the residual against a 7-sample running median keeps them and
        # drops slow ramps (tilting, lifting) that the gravity high-pass lets through.
        spikes = data.imu_acc - np.stack([F.moving_median(data.imu_acc[:, i], 7) for i in range(3)], axis=1)
        imp_t, imp_g, imp_z = F.detect_impulses(data.imu_t_us, spikes)
        feats["impulses"] = (imp_t, imp_g, imp_z)
        vt, vp, band = F.vibration_band_power(data.imu_t_us, acc_hp)
        feats.update(vib_t_us=vt, vib_power=vp, vib_band_hz=band)
        roll, pitch_deg = F.tilt_deg(data.imu_acc)
        feats["tilt_deg"] = np.hypot(roll - np.median(roll), pitch_deg - np.median(pitch_deg))

    # ---- commanded motion on the pitch/wheel grid
    def command_at(tq):
        v = F.hold_at(tq, data.cmd_t_us, data.cmd_v)
        w = F.hold_at(tq, data.cmd_t_us, data.cmd_w)
        return np.abs(v) + 0.5 * F.TRACK_M * np.abs(w), (np.abs(v) >= cfg.cmd_min_v) | (np.abs(w) >= cfg.cmd_min_w)

    events += _impact_events(data, feats, cfg) if (have_audio or have_imu) else []
    if have_wheels and len(data.cmd_t_us):
        events += _stall_events(data, feats, cfg, command_at)
        events += _strain_events(data, feats, cfg) if have_audio else []
        events += _noprogress_events(data, feats, cfg, command_at)
    if have_wheels and have_imu:
        events += _slip_events(data, feats, cfg)
    if len(data.colour_t_us) and have_wheels:
        events += _line_events(data, feats, spot_y_m)
    if have_audio and have_wheels:
        busy = [(e.t_us, e.data.get("until_us", e.t_us)) for e in events if e.kind in (STALL, STUCK, LIFTED, SLIP)]
        events += _floor_events(data, feats, cfg, busy)
    events.sort(key=lambda e: e.t_us)
    return Analysis(feats, events)


# ----------------------------------------------------------------------------- impact

def _impact_events(data, feats, cfg):
    out = []
    on = feats.get("onsets")
    audio_us = (data.audio_t0_us + on.t_s * 1e6) if on is not None else np.zeros(0)
    ok = np.zeros(len(audio_us), bool)
    if on is not None:
        ok = (on.flatness >= cfg.impact_min_flatness) & (on.decay_db >= cfg.impact_min_decay_db)
    imu_us, imu_g, imu_z = feats.get("impulses", (np.zeros(0),) * 3)
    lag = estimate_audio_lag_s(audio_us[ok], imu_us) if ok.any() and len(imu_us) else 0.0
    feats["audio_lag_s"] = lag
    pairs = F.match_times(imu_us * 1e-6 + lag, audio_us * 1e-6, cfg.impact_tol_s)
    matched_imu = {i: j for i, j, _ in pairs if ok[j]}
    used_audio = set(matched_imu.values())
    for i, j in matched_imu.items():
        conf = 0.7 + 0.15 * min(1.0, (on.ratio_db[j] - 10) / 20) + 0.15 * min(1.0, imu_g[i] / 0.7)
        out.append(Event(imu_us[i], IMPACT, float(conf),
                         {"peak_g": float(imu_g[i]), "audio_db": float(on.ratio_db[j]), "lag_s": lag},
                         ("audio", "imu")))
    for i in range(len(imu_us)):
        if i not in matched_imu:
            out.append(Event(imu_us[i], IMPACT, float(0.3 + 0.3 * min(1.0, imu_g[i] / 0.7)),
                             {"peak_g": float(imu_g[i])}, ("imu",)))
    for j in np.flatnonzero(ok):
        if j not in used_audio:
            out.append(Event(audio_us[j], IMPACT, 0.3,
                             {"audio_db": float(on.ratio_db[j]), "note": "sound without shock: clap, voice or soft touch"},
                             ("audio",)))
    return out


# ----------------------------------------------------------------------------- stall, strain, slip

def _stall_events(data, feats, cfg, command_at):
    wt = feats["wheel_t_us"]
    cmd_speed, active = command_at(wt)
    speed = feats["motor_speed"]
    stalled = active & (speed < cfg.stall_ratio * np.maximum(cmd_speed, 1e-6))
    # a stall needs the command to have been active before: ignore the spin-up after a command change
    out = []
    for i0, i1 in _runs(stalled, wt * 1e-6, cfg.stall_min_s):
        t0, t1 = wt[i0], wt[i1]
        conf, ev = 0.55, ["wheels"]
        if "pitch_hz" in feats and "pitch_fit" in feats and np.isfinite(feats["pitch_fit"]["a"]):
            fit = feats["pitch_fit"]
            sel = (feats["audio_t_us"] >= t0) & (feats["audio_t_us"] <= t1)
            expected = fit["a"] + fit["b"] * float(np.median(cmd_speed[i0:i1 + 1]))
            f0 = feats["pitch_hz"][sel]
            if np.isfinite(f0).any() and np.nanmedian(f0) < (1 + cfg.strain_rel_residual) * expected:
                conf += 0.2
                ev.append("pitch_drop")
            base = feats["broadband_db"][~sel]
            if sel.any() and len(base) and np.median(feats["broadband_db"][sel]) > np.median(base) + 3.0:
                conf += 0.2
                ev.append("broadband_strain")
        out.append(Event(t0, STALL, min(conf, 1.0),
                         {"until_us": float(t1), "duration_s": (t1 - t0) * 1e-6}, tuple(ev)))
    return out


def _strain_events(data, feats, cfg):
    """Pitch well below what the measured wheel speed predicts while the wheels still turn."""
    fit = feats.get("pitch_fit")
    if not fit or not np.isfinite(fit["a"]):
        return []
    t = feats["audio_t_us"]
    speed = feats["pitch_speed"]
    pred = fit["a"] + fit["b"] * speed
    rel = (feats["pitch_hz"] - pred) / np.maximum(pred, 1.0)
    mask = (speed > 0.05) & np.isfinite(rel) & (rel < cfg.strain_rel_residual)
    out = []
    for i0, i1 in _runs(mask, t * 1e-6, cfg.strain_min_s):
        out.append(Event(t[i0], STRAIN, float(min(1.0, 0.5 + 2.0 * abs(np.nanmedian(rel[i0:i1 + 1])))),
                         {"rel_residual": float(np.nanmedian(rel[i0:i1 + 1])), "until_us": float(t[i1])},
                         ("audio_pitch", "wheels")))
    return out


def _slip_events(data, feats, cfg):
    wt, ww = feats["wheel_t_us"], feats["wheel_w"]
    gz = data.imu_gyro[:, 2]
    # bias: median gyro z over the first stationary second (cheap estimate; the firmware keeps its own)
    gz = gz - np.median(gz[: max(10, len(gz) // 50)])
    w_at_imu = F.sample_at(data.imu_t_us, wt, ww)
    mismatch = (np.abs(w_at_imu) > cfg.slip_abs) & (np.abs(w_at_imu - gz) > cfg.slip_abs + cfg.slip_rel * np.abs(gz))
    out = []
    for i0, i1 in _runs(mismatch, data.imu_t_us * 1e-6, cfg.slip_min_s):
        deficit = float(np.median(np.abs(w_at_imu[i0:i1 + 1]) - np.abs(gz[i0:i1 + 1])))
        out.append(Event(data.imu_t_us[i0], SLIP, float(min(1.0, 0.6 + deficit / 2)),
                         {"wheel_w": float(np.median(w_at_imu[i0:i1 + 1])), "gyro_w": float(np.median(gz[i0:i1 + 1])),
                          "until_us": float(data.imu_t_us[i1])}, ("wheels", "gyro")))
    return out


# ----------------------------------------------------------------------------- stuck / lifted

def _noprogress_events(data, feats, cfg, command_at):
    """Wheels turn on command but the body does not move: STUCK, or LIFTED when the body is also tilted."""
    wt = feats["wheel_t_us"]
    cmd_speed, active = command_at(wt)
    speed = feats["motor_speed"]
    turning = active & (speed > 0.5 * cmd_speed) & (speed > 0.05)
    moved = np.zeros(len(wt), bool)
    if len(data.imu_t_us):
        gz = data.imu_gyro[:, 2] - np.median(data.imu_gyro[: max(10, len(data.imu_gyro) // 50), 2])
        moved |= np.abs(F.sample_at(wt, data.imu_t_us, gz)) > 0.15
    closing_known = np.zeros(len(wt), bool)
    if len(data.sonar_t_us) > 5:
        rr = F.range_rate(data.sonar_t_us, data.sonar_m)
        closing = -F.sample_at(wt, data.sonar_t_us, rr)
        rng = F.sample_at(wt, data.sonar_t_us, data.sonar_m)
        closing_known = (rng > 0.12) & (rng < 2.9)
        moved |= closing_known & (closing > cfg.closing_ratio * np.abs(feats["wheel_v"]))
    # Straight driving can only be judged while the sonar sees a valid range; turning in place by the gyro.
    straight = np.abs(feats["wheel_w"]) < 0.3
    mask = turning & ~moved & (closing_known | ~straight)
    out = []
    for i0, i1 in _runs(mask, wt * 1e-6, cfg.noprogress_min_s):
        t0, t1 = wt[i0], wt[i1]
        tilt = 0.0
        if "tilt_deg" in feats:
            sel = (data.imu_t_us >= t0) & (data.imu_t_us <= t1)
            tilt = float(np.median(feats["tilt_deg"][sel])) if sel.any() else 0.0
        ev = ["wheels_turn", "no_body_motion"]
        if tilt >= cfg.lifted_tilt_deg:
            conf = 0.7
            ev.append("tilt")
            fit = feats.get("pitch_fit")
            if fit and np.isfinite(fit["a"]):
                sel_a = (feats["audio_t_us"] >= t0) & (feats["audio_t_us"] <= t1)
                pred = fit["a"] + fit["b"] * float(np.median(speed[i0:i1 + 1]))
                if sel_a.any() and np.isfinite(feats["pitch_hz"][sel_a]).any() and np.nanmedian(feats["pitch_hz"][sel_a]) > 1.04 * pred:
                    conf += 0.2
                    ev.append("unloaded_pitch")
            out.append(Event(t0, LIFTED, conf, {"tilt_deg": tilt, "until_us": float(t1)}, tuple(ev)))
        else:
            out.append(Event(t0, STUCK, 0.7, {"tilt_deg": tilt, "until_us": float(t1), "duration_s": (t1 - t0) * 1e-6},
                             tuple(ev)))
    return out


# ----------------------------------------------------------------------------- line crossing

def _line_events(data, feats, spot_y_m, group_s=0.25):
    group_us = group_s * 1e6
    crossings = F.spot_crossings(data.colour_t_us, data.colour)
    if len(crossings) < 4:
        return []
    firsts = sorted(float(t) for c in crossings for t in c)
    out, used = [], set()
    for t_first in firsts:
        if any(abs(t_first - u) < group_us for u in used):
            continue
        used.add(t_first)
        times = np.full(4, np.nan)
        for s, c in enumerate(crossings):
            near = c[(c >= t_first - 0.05 * 1e6) & (c <= t_first + group_us)]
            if len(near):
                times[s] = near[0]
        speed = float(np.interp(np.nanmean(times), feats["wheel_t_us"], feats["wheel_v"])) if len(feats["wheel_t_us"]) else 0.0
        found = int(np.isfinite(times).sum())
        res = F.line_angle(times, speed, spot_y_m)
        if res is None:
            out.append(Event(float(np.nanmin(times)), LINE_CROSSING, 0.3, {"spots": found, "angle_rad": None}, ("colour",)))
            continue
        angle, rms_us = res
        conf = (0.9 if found == 4 else 0.6) * (1.0 if rms_us < 3000 else 0.6)
        out.append(Event(float(np.nanmean(times)), LINE_CROSSING, conf,
                         {"angle_rad": angle, "speed_mps": speed, "spots": found, "fit_rms_us": rms_us},
                         ("colour", "wheels")))
    return out


# ----------------------------------------------------------------------------- floor type

def _floor_events(data, feats, cfg, excluded=()):
    """Speed-normalised high-band level per steady driving window; a step marks a floor change."""
    wt, v = feats["wheel_t_us"], np.abs(feats["wheel_v"])
    at, level = feats["audio_t_us"], feats["hf_level_db"]
    win = cfg.floor_window_s * 1e6
    windows = []
    t = at[0]
    while t + win <= at[-1]:
        sel_w = (wt >= t) & (wt < t + win)
        sel_a = (at >= t) & (at < t + win)
        overlaps = any(t < hi and t + win > lo for lo, hi in excluded)  # wheel speed is not ground speed there
        if sel_w.sum() > 5 and sel_a.sum() > 5 and not overlaps:
            vw = v[sel_w]
            if np.median(vw) > 0.12 and vw.std() < 0.15 * np.median(vw) and np.abs(feats["wheel_w"][sel_w]).max() < 0.3:
                # median over the window rejects impacts; level per speed assumes noise power ~ speed^2
                windows.append((t, float(np.median(level[sel_a]) - 20 * np.log10(np.median(vw) / 0.2))))
        t += win / 2
    out, ref = [], None
    for t, lvl in windows:
        if ref is None:
            ref = lvl
        elif abs(lvl - ref) >= cfg.floor_step_db:
            out.append(Event(t, FLOOR_TYPE, float(min(1.0, 0.5 + abs(lvl - ref) / 20)),
                             {"from_db": ref, "to_db": lvl, "step_db": lvl - ref}, ("audio",)))
            ref = lvl
        else:
            ref = 0.8 * ref + 0.2 * lvl
    feats["floor_windows"] = windows
    return out
