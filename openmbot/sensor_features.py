"""Feature extraction for the synchronized multi-sensor analysis (docs/FUSION.md). numpy only.

Everything here is a pure function of arrays on ONE time base: device microseconds (`esp_timer`,
docs/TIMING.md). Audio is a mono int16 stream with a device time for its first sample; the other
streams carry their own device stamps. Nothing here talks to the robot, so the same functions run on
a recording or on synthetic data (openmbot/sensor_synth.py).

Layers: audio features, IMU features, cross-sensor features. The event layer (sensor_events.py) turns
these into timestamped events. Each function says what it would cost on the ESP32.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

G = 9.80665
TRACK_M = 0.112          # wheel track (docs/ROBOT-MODEL.md: half track 56 mm)
US = 1e-6


def _empty(*shape, dtype=float):
    return np.zeros(shape, dtype=dtype)


@dataclass
class SessionData:
    """All streams of one session on the device clock. Missing streams are empty arrays."""
    audio: np.ndarray = field(default_factory=lambda: _empty(0, dtype=np.int16))
    audio_rate: float = 16000.0
    audio_t0_us: float = 0.0                 # device time of audio sample 0
    imu_t_us: np.ndarray = field(default_factory=lambda: _empty(0))
    imu_acc: np.ndarray = field(default_factory=lambda: _empty(0, 3))    # g, body axes (z ~ +1 g at rest)
    imu_gyro: np.ndarray = field(default_factory=lambda: _empty(0, 3))   # rad/s
    wheel_t_us: np.ndarray = field(default_factory=lambda: _empty(0))
    wheel_left_m: np.ndarray = field(default_factory=lambda: _empty(0))  # cumulative distance, forward positive
    wheel_right_m: np.ndarray = field(default_factory=lambda: _empty(0))
    sonar_t_us: np.ndarray = field(default_factory=lambda: _empty(0))
    sonar_m: np.ndarray = field(default_factory=lambda: _empty(0))
    colour_t_us: np.ndarray = field(default_factory=lambda: _empty(0))
    colour: np.ndarray = field(default_factory=lambda: _empty(0, 4))    # raw quad-sensor bytes
    cmd_t_us: np.ndarray = field(default_factory=lambda: _empty(0))
    cmd_v: np.ndarray = field(default_factory=lambda: _empty(0))        # commanded m/s
    cmd_w: np.ndarray = field(default_factory=lambda: _empty(0))        # commanded rad/s (ccw)
    battery_t_us: np.ndarray = field(default_factory=lambda: _empty(0))
    battery_mv: np.ndarray = field(default_factory=lambda: _empty(0))
    labels: list = field(default_factory=list)                          # [(t_us, text)]
    meta: dict = field(default_factory=dict)

    @property
    def audio_t_us(self):
        return self.audio_t0_us + np.arange(len(self.audio)) * (1e6 / self.audio_rate)

    def duration_s(self):
        stamps = [a[0] for a in (self.imu_t_us, self.wheel_t_us, self.sonar_t_us, self.colour_t_us) if len(a)]
        lo = min([s for s in stamps] + ([self.audio_t0_us] if len(self.audio) else []), default=0.0)
        hi = max([a[-1] for a in (self.imu_t_us, self.wheel_t_us, self.sonar_t_us, self.colour_t_us) if len(a)]
                 + ([self.audio_t0_us + len(self.audio) * 1e6 / self.audio_rate] if len(self.audio) else []),
                 default=0.0)
        return (hi - lo) * US


# ----------------------------------------------------------------------------- generic helpers

def moving_median(x, width):
    """Centered running median (edges shrink). Width is forced odd."""
    x = np.asarray(x, float)
    width = max(1, int(width) | 1)
    if width == 1 or len(x) == 0:
        return x.copy()
    pad = width // 2
    padded = np.pad(x, pad, mode="edge")
    return np.median(np.lib.stride_tricks.sliding_window_view(padded, width), axis=1)


def resample_uniform(t_us, x, rate_hz):
    """Linear resample of a stamped signal onto a uniform grid. Returns (t_us, values)."""
    t_us = np.asarray(t_us, float)
    x = np.asarray(x, float)
    if len(t_us) < 2:
        return t_us.copy(), x.copy()
    grid = np.arange(t_us[0], t_us[-1], 1e6 / rate_hz)
    if x.ndim == 1:
        return grid, np.interp(grid, t_us, x)
    return grid, np.stack([np.interp(grid, t_us, x[:, i]) for i in range(x.shape[1])], axis=1)


def match_times(a, b, tol):
    """Greedy nearest matching of two sorted time arrays. Returns [(ia, ib, b - a)] within +-tol."""
    pairs, j = [], 0
    b = np.asarray(b, float)
    for i, t in enumerate(np.asarray(a, float)):
        if len(b) == 0:
            break
        j = int(np.searchsorted(b, t))
        cands = [k for k in (j - 1, j) if 0 <= k < len(b) and abs(b[k] - t) <= tol]
        if cands:
            k = min(cands, key=lambda k: abs(b[k] - t))
            pairs.append((i, k, float(b[k] - t)))
    return pairs


# ----------------------------------------------------------------------------- audio

def spectrogram(x, rate, win=1024, hop=320):
    """Hann-windowed power spectrogram. Returns (times_s_of_frame_centre, freqs_hz, power[T, F]).

    ESP32 note: a 1024-point real FFT is ~1 ms with esp-dsp but needs float or Q15 and ~16 KiB; the
    device versions use Goertzel bins (below) and the energy detector instead.
    """
    x = np.asarray(x, float)
    if len(x) < win:
        return np.zeros(0), np.fft.rfftfreq(win, 1.0 / rate), np.zeros((0, win // 2 + 1))
    frames = np.lib.stride_tricks.sliding_window_view(x, win)[::hop]
    frames = frames - frames.mean(axis=1, keepdims=True)
    power = np.abs(np.fft.rfft(frames * np.hanning(win), axis=1)) ** 2 / win
    times = (np.arange(len(frames)) * hop + win / 2) / rate
    return times, np.fft.rfftfreq(win, 1.0 / rate), power


BANDS_HZ = {"low": (50, 400), "mid": (400, 1500), "high": (1500, 4000), "air": (4000, 8000)}


def band_energies(power, freqs, bands=None):
    """Mean power per band per frame (linear). Returns {name: array[T]}."""
    out = {}
    for name, (lo, hi) in (bands or BANDS_HZ).items():
        sel = (freqs >= lo) & (freqs < hi)
        out[name] = power[:, sel].mean(axis=1) if sel.any() else np.zeros(len(power))
    return out


def spectral_centroid(power, freqs):
    total = power.sum(axis=1)
    return np.where(total > 0, (power * freqs).sum(axis=1) / np.maximum(total, 1e-30), 0.0)


def spectral_flatness(power, lo_hz=100, freqs=None):
    """Geometric over arithmetic mean per frame: ~1 for noise or a click, ~0 for a tone."""
    p = power if freqs is None else power[:, freqs >= lo_hz]
    p = np.maximum(p, 1e-12)
    return np.exp(np.log(p).mean(axis=1)) / p.mean(axis=1)


def goertzel_power(x, rate, freqs_hz, block=256):
    """Power of single DFT bins per block, the result of a Goertzel recursion.

    Computed here with a dot product per block (identical value). On the ESP32 one Goertzel bin costs
    one multiply-add per sample (about 4 cycles in Q15), so 8 bins at 16 kHz take about 0.5 MIPS.
    Returns (times_s, power[T, len(freqs)]).
    """
    x = np.asarray(x, float)
    n_blocks = len(x) // block
    if n_blocks == 0:
        return np.zeros(0), np.zeros((0, len(freqs_hz)))
    frames = x[:n_blocks * block].reshape(n_blocks, block)
    frames = frames - frames.mean(axis=1, keepdims=True)
    k = np.arange(block)
    kernel = np.exp(-2j * np.pi * np.outer(k, np.asarray(freqs_hz, float)) / rate)
    power = np.abs(frames @ kernel) ** 2 / block
    return (np.arange(n_blocks) * block + block / 2) / rate, power


@dataclass
class PitchTrack:
    t_s: np.ndarray        # seconds from the first audio sample
    f0_hz: np.ndarray      # tracked fundamental (nan where unvoiced)
    conf: np.ndarray       # 0..1 (peak prominence over the in-band median)


def track_motor_pitch(power, freqs, times, fmin=100.0, fmax=1500.0, harmonics=3, min_prominence_db=9.0):
    """Dominant harmonic family in [fmin, fmax] per frame (harmonic sum with 1/h weights).

    The motor-controller PWM / gear whine is a tone with overtones; weighting overtones lower keeps
    the octave below from winning. The fundamental is refined by parabolic interpolation on the
    bin power. Prominence is the candidate's salience over the median salience in the band, in dB;
    frames under `min_prominence_db` are unvoiced (nan).
    Device cost: Goertzel bank on ~24 log-spaced bins at 4 blocks/s, or zero-crossing/autocorrelation
    on a low-passed stream; the full search below is host only.
    """
    df = freqs[1] - freqs[0]
    cand = np.arange(int(np.ceil(fmin / df)), int(fmax / df) + 1)
    weights = 1.0 / np.arange(1, harmonics + 1)
    sal = np.zeros((len(power), len(cand)))
    for h, w in enumerate(weights, start=1):
        idx = np.minimum(cand * h, power.shape[1] - 1)
        sal += w * power[:, idx]
    best = sal.argmax(axis=1)
    top = sal[np.arange(len(sal)), best]
    med = np.median(sal, axis=1)
    prominence_db = 10 * np.log10(np.maximum(top, 1e-12) / np.maximum(med, 1e-12))
    bins = cand[best].astype(float)
    # parabolic refinement on the fundamental bin power
    lo = np.clip(cand[best] - 1, 0, power.shape[1] - 1)
    hi = np.clip(cand[best] + 1, 0, power.shape[1] - 1)
    r = np.arange(len(power))
    a, b, c = np.log(power[r, lo] + 1e-12), np.log(power[r, cand[best]] + 1e-12), np.log(power[r, hi] + 1e-12)
    denom = a - 2 * b + c
    shift = np.where(np.abs(denom) > 1e-9, 0.5 * (a - c) / denom, 0.0)
    f0 = (bins + np.clip(shift, -0.5, 0.5)) * df
    voiced = prominence_db >= min_prominence_db
    conf = np.clip((prominence_db - min_prominence_db) / 15.0, 0.0, 1.0)
    return PitchTrack(np.asarray(times), np.where(voiced, f0, np.nan), np.where(voiced, conf, 0.0))


@dataclass
class OnsetList:
    t_s: np.ndarray        # onset time, seconds from the first audio sample
    ratio_db: np.ndarray   # block energy over the running background
    flatness: np.ndarray   # 0..1, broadband-ness of the onset block
    decay_db: np.ndarray   # peak block energy over the mean 32-64 ms later: large for a click, ~0 for a motor start


def detect_onsets(x, rate, block_ms=4.0, thresh_db=10.0, background_s=0.4, refractory_s=0.08, highpass_hz=400.0):
    """Energy onset detector for impacts (clicks, knocks): block energy vs a running background.

    Per `block_ms` block of the high-passed signal the energy is compared with the running median of
    the last `background_s` (a click occupies a few blocks and never moves the median; a sustained rise
    such as the motor starting is absorbed within about 0.2 s). Peaks above `thresh_db` become onsets;
    each carries the spectral flatness of its block (tonal whine ~0, a click 0.3..1) and the decay
    (a click is gone 32-64 ms later, a motor start is not), which the event layer uses to reject
    non-impacts. Device cost: a one-pole high-pass and a multiply-add per sample plus a few operations
    per 4 ms block, with an EMA that follows upward only slowly instead of the median: integer
    friendly, well under 0.1 MIPS at 16 kHz. This is the audio part that belongs on the ESP32.
    """
    x = np.asarray(x, float)
    block = max(8, int(rate * block_ms / 1000))
    n = len(x) // block
    empty = np.zeros(0)
    if n < 20:
        return OnsetList(empty, empty, empty, empty)
    # High-pass as the signal minus a moving mean (host stand-in for the one-pole IIR on the device).
    taps = max(2, int(rate / highpass_hz))
    hp = x - np.convolve(x, np.ones(taps) / taps, mode="same")
    energy = (hp[:n * block].reshape(n, block) ** 2).mean(axis=1) + 1e-6
    bg = moving_median(energy, int(background_s * 1000 / block_ms))
    ratio_db = 10 * np.log10(energy / bg)
    refr = max(1, int(refractory_s * 1000 / block_ms))
    ts, rs, fs, ds = [], [], [], []
    k = 0
    while k < n:
        if ratio_db[k] >= thresh_db:
            hi = min(n, k + refr)
            peak = k + int(np.argmax(energy[k:hi]))
            seg = hp[k * block:(k + 4) * block]
            spec = np.abs(np.fft.rfft(seg * np.hanning(len(seg)))) ** 2 + 1e-12
            lo = max(1, int(highpass_hz * len(seg) / rate))
            later = energy[peak + 8:peak + 16]
            decay = 10 * np.log10(energy[peak] / later.mean()) if len(later) else 0.0
            ts.append(k * block / rate)
            rs.append(ratio_db[peak])
            fs.append(float(np.exp(np.log(spec[lo:]).mean()) / spec[lo:].mean()))
            ds.append(decay)
            k = hi
        else:
            k += 1
    return OnsetList(np.array(ts), np.array(rs), np.array(fs), np.array(ds))


def fit_pitch_speed(speed, pitch, conf=None, min_speed=0.03, min_conf=0.3, iterations=4):
    """Robust linear map pitch = a + b * |speed| from voiced frames while moving.

    Iteratively reweighted least squares (Tukey-like clipping at 2.5 robust sigma): stalls and strain
    frames, where the pitch departs from the map, do not bias the fit. Returns dict a, b, sigma, n.
    """
    speed = np.abs(np.asarray(speed, float))
    pitch = np.asarray(pitch, float)
    ok = np.isfinite(pitch) & (speed >= min_speed)
    if conf is not None:
        ok &= np.asarray(conf) >= min_conf
    if ok.sum() < 8:
        return {"a": float("nan"), "b": float("nan"), "sigma": float("nan"), "n": int(ok.sum())}
    s, p = speed[ok], pitch[ok]
    w = np.ones(len(s))
    a = b = 0.0
    sigma = 1.0
    for _ in range(iterations):
        A = np.stack([np.ones_like(s), s], axis=1) * np.sqrt(w)[:, None]
        coef = np.linalg.lstsq(A, p * np.sqrt(w), rcond=None)[0]
        a, b = float(coef[0]), float(coef[1])
        res = p - (a + b * s)
        sigma = 1.4826 * np.median(np.abs(res - np.median(res))) + 1e-6
        w = (np.abs(res) < 2.5 * sigma).astype(float)
        if w.sum() < 8:
            break
    return {"a": a, "b": b, "sigma": float(sigma), "n": int(ok.sum())}


def pitch_residual(speed, pitch, fit):
    """Measured pitch minus the speed-predicted pitch in Hz (negative: the motor is under load)."""
    return np.asarray(pitch, float) - (fit["a"] + fit["b"] * np.abs(np.asarray(speed, float)))


# ----------------------------------------------------------------------------- IMU

def remove_gravity(t_us, acc, tau_s=1.0):
    """Subtract a causal low-pass (time constant `tau_s`) from each axis: gravity-removed acceleration.

    First-order, one multiply-add per axis per sample: device-ready. Returns array like `acc` (g).
    """
    acc = np.asarray(acc, float)
    out = np.empty_like(acc)
    if len(acc) == 0:
        return out
    low = acc[0].copy()
    prev = t_us[0]
    for i in range(len(acc)):
        dt = (t_us[i] - prev) * US
        prev = t_us[i]
        alpha = dt / (tau_s + dt) if dt > 0 else 0.0
        low += alpha * (acc[i] - low)
        out[i] = acc[i] - low
    return out


def vibration_band_power(t_us, acc_hp, band=(5.0, 50.0), win_s=0.5, hop_s=0.1):
    """Band power of the gravity-removed acceleration magnitude per window (g^2).

    The band's upper edge is clipped to 90 % of Nyquist: the 50 Hz MAVLink SCALED_IMU stream only
    reaches 22.5 Hz, the native 200 Hz FIFO reaches the 42 Hz DLPF. Returns (t_us, power, effective_band).
    """
    t_us = np.asarray(t_us, float)
    if len(t_us) < 8:
        return np.zeros(0), np.zeros(0), band
    rate = (len(t_us) - 1) / ((t_us[-1] - t_us[0]) * US)
    hi = min(band[1], 0.45 * rate)
    grid, sig = resample_uniform(t_us, np.linalg.norm(acc_hp, axis=1), rate)
    n = max(8, int(win_s * rate))
    step = max(1, int(hop_s * rate))
    if len(sig) < n:
        return np.zeros(0), np.zeros(0), (band[0], hi)
    frames = np.lib.stride_tricks.sliding_window_view(sig, n)[::step]
    frames = frames - frames.mean(axis=1, keepdims=True)
    spec = np.abs(np.fft.rfft(frames * np.hanning(n), axis=1)) ** 2 / n
    f = np.fft.rfftfreq(n, 1.0 / rate)
    sel = (f >= band[0]) & (f <= hi)
    power = spec[:, sel].sum(axis=1) * (f[1] - f[0]) / (np.hanning(n) ** 2).mean() / n
    centres = grid[0] + (np.arange(len(frames)) * step + n / 2) * (1e6 / rate)
    return centres, power, (band[0], hi)


def jerk(t_us, acc_hp):
    """Magnitude of the derivative of the gravity-removed acceleration (g/s)."""
    t = np.asarray(t_us, float) * US
    if len(t) < 2:
        return np.zeros(len(t))
    d = np.diff(acc_hp, axis=0) / np.maximum(np.diff(t), 1e-6)[:, None]
    mag = np.linalg.norm(d, axis=1)
    return np.concatenate([[0.0], mag])


def detect_impulses(t_us, acc_hp, z_thresh=6.0, min_g=0.25, refractory_s=0.12):
    """Acceleration impulses: samples whose |a_hp| is an outlier of the robust noise level.

    Threshold = max(min_g, z_thresh * 1.48 * MAD of the magnitude). Returns (t_us, peak_g, z).
    Device cost: one magnitude and a compare per IMU sample, the MAD level updated every second.
    """
    mag = np.linalg.norm(acc_hp, axis=1)
    if len(mag) < 10:
        return np.zeros(0), np.zeros(0), np.zeros(0)
    sigma = 1.4826 * np.median(np.abs(mag - np.median(mag))) + 1e-4
    thresh = max(min_g, z_thresh * sigma)
    out_t, out_g, out_z = [], [], []
    last = -1e18
    i = 0
    while i < len(mag):
        if mag[i] >= thresh and t_us[i] - last >= refractory_s * 1e6:
            j = i + int(np.argmax(mag[i:i + 3]))
            out_t.append(t_us[j])
            out_g.append(mag[j])
            out_z.append(mag[j] / sigma)
            last = t_us[j]
            i = j
        i += 1
    return np.array(out_t), np.array(out_g), np.array(out_z)


def tilt_deg(acc):
    """Roll and pitch from the accelerometer (quasi-static): returns (roll_deg, pitch_deg)."""
    acc = np.asarray(acc, float)
    roll = np.degrees(np.arctan2(acc[:, 1], acc[:, 2]))
    pitch = np.degrees(np.arctan2(-acc[:, 0], np.hypot(acc[:, 1], acc[:, 2])))
    return roll, pitch


# ----------------------------------------------------------------------------- wheels, sonar, colour

def wheel_side_speeds(t_us, left_m, right_m, smooth_s=0.25):
    """Left and right wheel speed (m/s) by a finite difference over about `smooth_s`. Returns (t_us, vl, vr)."""
    t = np.asarray(t_us, float) * US
    if len(t) < 3:
        return np.zeros(0), np.zeros(0), np.zeros(0)
    k = max(1, int(round(smooth_s * (len(t) - 1) / (t[-1] - t[0]))))
    dt = t[k:] - t[:-k]
    return 0.5 * (t[k:] + t[:-k]) / US, (left_m[k:] - left_m[:-k]) / dt, (right_m[k:] - right_m[:-k]) / dt


def wheel_motion(t_us, left_m, right_m, smooth_s=0.25, track_m=TRACK_M):
    """Forward speed (m/s) and yaw rate (rad/s, ccw) from the wheel distances, smoothed over `smooth_s`.

    Returns (t_us, v, w) at the midpoints of the sample intervals, using a finite difference over about
    `smooth_s` (several samples at the 20 Hz WHEEL_DISTANCE rate).
    """
    mid, vl, vr = wheel_side_speeds(t_us, left_m, right_m, smooth_s)
    return mid, (vl + vr) / 2, (vr - vl) / track_m


def sample_at(t_query_us, t_us, values):
    """Linear interpolation of a stamped signal at query times (edges held)."""
    if len(t_us) == 0:
        return np.zeros(len(t_query_us))
    return np.interp(t_query_us, t_us, values)


def hold_at(t_query_us, t_us, values):
    """Zero-order hold (last value at or before) of a stamped step signal; 0 before the first."""
    if len(t_us) == 0:
        return np.zeros(len(t_query_us))
    idx = np.searchsorted(t_us, t_query_us, side="right") - 1
    out = np.asarray(values, float)[np.clip(idx, 0, None)]
    return np.where(idx < 0, 0.0, out)


def range_rate(t_us, range_m, window_s=0.5):
    """Sonar range rate (m/s, negative while closing) as a sliding-window least-squares slope."""
    t = np.asarray(t_us, float) * US
    r = np.asarray(range_m, float)
    if len(t) < 3:
        return np.zeros(len(t))
    rate = (len(t) - 1) / (t[-1] - t[0])
    n = max(3, int(window_s * rate))
    out = np.zeros(len(t))
    for i in range(len(t)):
        lo, hi = max(0, i - n // 2), min(len(t), i + n // 2 + 1)
        if hi - lo >= 3:
            tt, rr = t[lo:hi] - t[lo:hi].mean(), r[lo:hi]
            out[i] = (tt * (rr - rr.mean())).sum() / max((tt * tt).sum(), 1e-9)
    return out


# Lateral position of the four colour spots (m, left positive). Placeholder geometry: the real
# spacing must be measured (docs/FUSION.md bench step 7) and passed in.
DEFAULT_SPOT_Y_M = (0.0225, 0.0075, -0.0075, -0.0225)


def spot_crossings(t_us, colour, window=9, min_delta=25):
    """Per-spot transition times: where a spot's byte leaves its running median by `min_delta`.

    Returns a list of 4 arrays of device times (us). Works on any monotonic colour byte; the
    firmware has not mapped the byte meaning yet (openmbot.xml), so only a change from the
    floor baseline is used. Needs a stamped colour stream faster than the crossing duration.
    """
    t_us = np.asarray(t_us, float)
    colour = np.asarray(colour, float)
    out = []
    for s in range(colour.shape[1] if colour.ndim == 2 else 0):
        base = moving_median(colour[:, s], window * 4 + 1)
        active = np.abs(colour[:, s] - base) >= min_delta
        edges = np.flatnonzero(active & ~np.concatenate([[False], active[:-1]]))
        out.append(t_us[edges])
    return out


def line_angle(spot_times_us, speed_mps, spot_y_m=DEFAULT_SPOT_Y_M):
    """Line angle from the crossing times of the four spots.

    The spots sit across the robot (lateral axis y, left positive); the robot drives forward at
    `speed_mps`. Spot i meets the line at t_i, so the line passes through points (v t_i, y_i) and its
    angle to the lateral axis is atan(v * dt/dy) from a least-squares fit of t on y. Positive angle:
    the left spots cross later, i.e. the robot is rotated counter-clockwise relative to the line normal
    (the heading error to drive perpendicular to the line). Returns (angle_rad, fit_rms_us) or None.
    """
    t = np.asarray(spot_times_us, float)
    y = np.asarray(spot_y_m, float)
    ok = np.isfinite(t)
    if ok.sum() < 3 or abs(speed_mps) < 0.02:
        return None
    t, y = t[ok] * US, y[ok]
    slope = np.polyfit(y, t, 1)[0]
    rms = float(np.sqrt(np.mean((np.polyval(np.polyfit(y, t, 1), y) - t) ** 2)) / US)
    return float(np.arctan(speed_mps * slope)), rms
