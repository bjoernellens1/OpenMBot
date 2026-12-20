"""Synthetic multi-sensor sessions with ground truth, for tests until real recordings exist.

One 70 s scenario on the device clock: the motor whine follows the wheel speed (f0 = 120 + 1100 * speed
Hz plus two overtones), rolling noise grows with ground speed and differs between floor A and floor B,
impacts are 12 ms broadband bursts that coincide with IMU spikes, a stall drops the pitch and adds
broadband strain while the wheels stop, "stuck" spins the wheels without body motion, "lifted" spins
them freely with the body tilted and a higher pitch, "slip" turns the wheels but not the body, and two
lines cross the four colour spots at known angles. Stream rates follow the real robot (audio 16 kHz,
SCALED_IMU 50 Hz with millisecond stamps, WHEEL_DISTANCE 20 Hz, sonar 10 Hz); the colour stream is
the 200 Hz stamped stream the fusion roadmap asks the firmware for.

`to_mavlink_datagrams` renders the same data as the MAVLink messages the recorder stores, so the
session file round trip can be tested with real framing.
"""
from __future__ import annotations

import numpy as np

from .sensor_features import DEFAULT_SPOT_Y_M, SessionData

BASE_US = 5_000_000          # the device clock does not start at zero
PITCH_A, PITCH_B = 120.0, 1100.0
RATE = 16000
FLOOR = {"A": dict(rolling=0.030, lowpass=0.35, vib=0.012), "B": dict(rolling=0.075, lowpass=0.95, vib=0.030)}

# (t0, t1, name, cmd_v, cmd_w, floor)
SEGMENTS = [
    (0, 4, "idle", 0, 0, "A"),
    (4, 14, "drive_slow", 0.2, 0, "A"),
    (14, 20, "drive_fast", 0.4, 0, "A"),
    (20, 26, "idle", 0, 0, "A"),
    (26, 31, "stall", 0.2, 0, "A"),
    (31, 34, "idle", 0, 0, "A"),
    (34, 44, "drive_floor_b", 0.3, 0, "B"),
    (44, 48, "stuck", 0.2, 0, "B"),
    (48, 52, "idle", 0, 0, "B"),
    (52, 58, "lifted", 0.3, 0, "B"),
    (58, 60, "idle", 0, 0, "B"),
    (60, 65, "slip", 0, 1.0, "B"),
    (65, 70, "spin", 0, 1.0, "B"),
]
DURATION_S = 70.0
SLIP_GYRO_RATE = 0.3
IMPACTS = (6.5, 11.0, 17.0, 20.5, 36.0, 41.5, 26.8)  # audio + IMU (26.8 is the wall contact before the stall)
AUDIO_ONLY = (12.5, 38.0)                              # claps: sound without a body shock
IMU_ONLY = (19.0,)                                     # a soft bump: shock without a distinct sound
LINES = ((8.0, 0.20), (40.0, -0.15))                   # (time the line reaches the spot row, angle rad)


def _profile(grid, key):
    """Piecewise-constant per-segment value of `key` smoothed with a 0.4 s moving average."""
    out = np.zeros(len(grid))
    for t0, t1, name, v, w, floor in SEGMENTS:
        sel = (grid >= t0) & (grid < t1)
        out[sel] = {"v": v, "w": w}[key]
    k = int(0.4 / (grid[1] - grid[0]))
    return np.convolve(np.pad(out, (k, k), mode="edge"), np.ones(k) / k, mode="same")[k:-k]


def _segment_mask(grid, name):
    mask = np.zeros(len(grid), bool)
    for t0, t1, n, *_ in SEGMENTS:
        if n == name:
            mask |= (grid >= t0) & (grid < t1)
    return mask


def make_session(seed=0, audio_latency_s=0.02, snr_scale=1.0, colour_rate_hz=200.0):
    rng = np.random.default_rng(seed)
    dt = 0.01
    grid = np.arange(0, DURATION_S, dt)
    cmd_v, cmd_w = _profile(grid, "v"), _profile(grid, "w")

    stall = _segment_mask(grid, "stall")
    stuck = _segment_mask(grid, "stuck")
    lifted = _segment_mask(grid, "lifted")
    slip = _segment_mask(grid, "slip")
    drive = np.zeros(len(grid), bool)
    floor_b = np.zeros(len(grid), bool)
    for t0, t1, name, v, w, floor in SEGMENTS:
        sel = (grid >= t0) & (grid < t1)
        drive |= sel & (name.startswith("drive") or name == "spin")
        floor_b |= sel & (floor == "B")

    # Ground motion: the body moves only in clean driving and spinning.
    ground_v = np.where(drive, cmd_v, 0.0)
    ground_w = np.where(drive, cmd_w, 0.0)
    # Wheels: they follow the command except in a stall (they stop, with a 0.6 s lag) ...
    wheel_v = np.where(stall, cmd_v * np.exp(-np.clip(grid - 26.0, 0, None) / 0.3), cmd_v)
    wheel_v = np.where(slip | _segment_mask(grid, "spin"), 0.0, wheel_v)
    wheel_w = np.where(slip | _segment_mask(grid, "spin"), cmd_w, 0.0)
    left = wheel_v - wheel_w * 0.056
    right = wheel_v + wheel_w * 0.056
    motor_speed = 0.5 * (np.abs(left) + np.abs(right))

    # Whine pitch: the motor speed, minus load in a stall, plus 8 % when unloaded (lifted).
    stall_ramp = np.where(stall, np.clip((grid - 26.0) / 1.0, 0, 1), 0.0)
    effective_speed = np.where(stall, 0.2 * (1 - 0.45 * stall_ramp), motor_speed)
    f0 = PITCH_A * (effective_speed > 0.02) + PITCH_B * effective_speed
    f0 = f0 * np.where(lifted, 1.08, 1.0)
    f0[effective_speed <= 0.02] = 0.0

    # --- audio
    n = int(DURATION_S * RATE)
    t = np.arange(n) / RATE
    f0_s = np.interp(t, grid, f0)
    amp_s = np.interp(t, grid, (f0 > 0).astype(float))
    amp_s = np.convolve(amp_s, np.ones(160) / 160, mode="same")
    phase = np.cumsum(2 * np.pi * f0_s / RATE)
    whine = amp_s * 0.10 * (np.sin(phase) + 0.5 * np.sin(2 * phase) + 0.25 * np.sin(3 * phase))
    white = rng.standard_normal(n)
    # floor A rolling noise is low-passed (exponential kernel), floor B is white
    low = np.convolve(white, np.exp(-np.arange(64) / 4.0) / 4.0, mode="same")
    low /= low.std()
    floor_b_s = np.interp(t, grid, floor_b.astype(float))
    colour_noise = np.where(floor_b_s > 0.5, white, low * 1.0)
    rolling_gain = np.where(floor_b_s > 0.5, FLOOR["B"]["rolling"], FLOOR["A"]["rolling"])
    ground_speed_s = np.interp(t, grid, np.abs(ground_v) + 0.1 * np.abs(ground_w))
    rolling = rolling_gain * ground_speed_s / 0.2 * colour_noise
    strain = np.interp(t, grid, np.where(stall, 0.06 * np.clip(grid - 26.0, 0, 1), 0.0)) * rng.standard_normal(n)
    strain += 0.015 * np.interp(t, grid, (stuck | lifted).astype(float)) * rng.standard_normal(n)
    ambient = 0.004 / max(snr_scale, 1e-3) * rng.standard_normal(n)
    audio = whine + rolling + strain + ambient

    def add_burst(t_event, amp=1.0, tau=0.005, length=0.03):
        i0 = int((t_event + audio_latency_s) * RATE)
        m = int(length * RATE)
        if 0 <= i0 < n - m:
            audio[i0:i0 + m] += amp * np.exp(-np.arange(m) / (tau * RATE)) * rng.standard_normal(m)

    for te in IMPACTS:
        add_burst(te)
    for te in AUDIO_ONLY:
        add_burst(te, amp=0.8)
    audio_i16 = np.clip(audio * 32767, -32768, 32767).astype(np.int16)

    # --- IMU, SCALED_IMU 50 Hz with millisecond stamps
    t_imu = np.arange(0, DURATION_S, 0.02)
    gv = np.interp(t_imu, grid, np.abs(ground_v) + 0.15 * np.abs(ground_w))
    vib_gain = np.where(np.interp(t_imu, grid, floor_b.astype(float)) > 0.5, FLOOR["B"]["vib"], FLOOR["A"]["vib"])
    vib = vib_gain * gv / 0.2 + 0.0
    acc_imu = rng.standard_normal((len(t_imu), 3)) * (0.006 + vib)[:, None]
    stall_vib = np.interp(t_imu, grid, np.where(stall, 0.02, 0.0))
    acc_imu += rng.standard_normal((len(t_imu), 3)) * stall_vib[:, None]
    tilt = np.deg2rad(25.0) * np.interp(t_imu, grid, lifted.astype(float))
    tilt = np.convolve(tilt, np.ones(10) / 10, mode="same")
    acc_imu[:, 0] += -np.sin(tilt)
    acc_imu[:, 2] += np.cos(tilt)
    gyro = rng.standard_normal((len(t_imu), 3)) * 0.01
    gz_true = np.interp(t_imu, grid, np.where(slip, SLIP_GYRO_RATE, ground_w))
    gyro[:, 2] += gz_true
    for te in list(IMPACTS) + list(IMU_ONLY):
        i = int(round(te / 0.02))
        acc_imu[i, 0] += -0.7
        acc_imu[i + 1, 0] += 0.35
        gyro[i, 1] += 0.4
    t_imu_us = np.round((t_imu * 1000)) * 1000 + BASE_US     # ms resolution like time_boot_ms

    # --- wheels 20 Hz
    t_wh = np.arange(0, DURATION_S, 0.05)
    dist_l = np.cumsum(np.interp(t_wh, grid, left)) * 0.05
    dist_r = np.cumsum(np.interp(t_wh, grid, right)) * 0.05
    dist_l += rng.standard_normal(len(t_wh)) * 2e-4
    dist_r += rng.standard_normal(len(t_wh)) * 2e-4

    # --- sonar 10 Hz: closing at the ground speed within each driving segment
    t_so = np.arange(0, DURATION_S, 0.1)
    x = np.cumsum(np.interp(t_so, grid, ground_v)) * 0.1
    seg_start_x = np.zeros(len(t_so))
    for t0, t1, name, *_ in SEGMENTS:
        sel = (t_so >= t0) & (t_so < t1)
        if sel.any():
            seg_start_x[sel] = x[np.argmax(sel)]
    sonar = np.where(np.interp(t_so, grid, drive.astype(float)) > 0.5 , 2.8 - (x - seg_start_x), 0.5)
    sonar = np.where(np.interp(t_so, grid, stall.astype(float)) > 0.5, 0.06, sonar)
    sonar = np.clip(sonar + rng.standard_normal(len(t_so)) * 0.004, 0.03, 3.0)

    # --- colour spots, 4 bytes at the stamped rate
    t_col = np.arange(0, DURATION_S, 1.0 / colour_rate_hz)
    colour = 200.0 + rng.standard_normal((len(t_col), 4)) * 1.5
    line_truth = []
    for t_line, angle in LINES:
        v = float(np.interp(t_line, grid, ground_v))
        for s, y in enumerate(DEFAULT_SPOT_Y_M):
            ts = t_line + y * np.tan(angle) / v
            sel = (t_col >= ts) & (t_col < ts + 0.03)
            colour[sel, s] = 60.0 + rng.standard_normal(sel.sum()) * 1.5
        line_truth.append({"t": t_line, "angle": angle, "speed": v})
    colour = np.clip(np.round(colour), 0, 255)

    # --- commands 20 Hz
    t_cmd = np.arange(0, DURATION_S, 0.05)
    cmd_v_s = np.interp(t_cmd, grid, cmd_v)
    cmd_w_s = np.interp(t_cmd, grid, cmd_w)

    truth = {
        "impacts": list(IMPACTS), "audio_only": list(AUDIO_ONLY), "imu_only": list(IMU_ONLY),
        "stall": (26.0, 31.0), "stuck": (44.0, 48.0), "lifted": (52.0, 58.0), "slip": (60.0, 65.0),
        "floor_change": 34.0, "lines": line_truth, "pitch_a": PITCH_A, "pitch_b": PITCH_B,
        "segments": SEGMENTS, "base_us": BASE_US, "audio_latency_s": audio_latency_s,
        "f0_t_s": grid, "f0_hz": f0,
    }
    return SessionData(
        audio=audio_i16, audio_rate=float(RATE), audio_t0_us=float(BASE_US),
        imu_t_us=t_imu_us, imu_acc=acc_imu, imu_gyro=gyro,
        wheel_t_us=t_wh * 1e6 + BASE_US, wheel_left_m=dist_l, wheel_right_m=dist_r,
        sonar_t_us=t_so * 1e6 + BASE_US, sonar_m=sonar,
        colour_t_us=t_col * 1e6 + BASE_US, colour=colour,
        cmd_t_us=t_cmd * 1e6 + BASE_US, cmd_v=cmd_v_s, cmd_w=cmd_w_s,
        labels=[(BASE_US + t0 * 1e6, name) for t0, _, name, *_ in SEGMENTS],
        meta={"truth": truth, "synthetic": True},
    )


def to_mavlink_datagrams(data, mav=None):
    """Render the non-audio streams as (device_us, datagram bytes) in time order, like the robot sends them.

    Streams: SCALED_IMU, WHEEL_DISTANCE (right distance sign: forward positive), DISTANCE_SENSOR,
    OPENMBOT_STATE (colour) at `colour` resolution decimated to the real 10 Hz change rate, and
    OPENMBOT_POWER battery. Used only by tests.
    """
    from pymavlink.dialects.v20 import common as common

    from . import mavlink_openmbot as private

    mav = mav or common.MAVLink(None, 1, 1)
    pmav = private.MAVLink(None, 1, 1)
    rows = []
    for t, a, g in zip(data.imu_t_us, data.imu_acc, data.imu_gyro):
        # chip frame (z up) -> FRD, as the firmware sends it
        msg = mav.scaled_imu_encode(int(t // 1000), *(int(round(v * 1000)) for v in (a[0], -a[1], -a[2])),
                                    *(int(round(v * 1000)) for v in (g[0], -g[1], -g[2])), 0, 0, 0, 0)
        rows.append((t, msg.pack(mav)))
    for t, l, r in zip(data.wheel_t_us, data.wheel_left_m, data.wheel_right_m):
        msg = mav.wheel_distance_encode(int(t), 2, [float(l), float(r)] + [0.0] * 14)
        rows.append((t, msg.pack(mav)))
    for t, d in zip(data.sonar_t_us, data.sonar_m):
        msg = mav.distance_sensor_encode(int(t // 1000), 3, 300, int(round(d * 100)), 0, 0, 0, 0)
        rows.append((t, msg.pack(mav)))
    for t, c in zip(data.colour_t_us, data.colour):
        msg = pmav.openmbot_state_encode(int(t // 1000), 0.0, [int(v) for v in c], 255, 0, 4)
        rows.append((t, msg.pack(pmav)))
    rows.sort(key=lambda r: r[0])
    return rows
