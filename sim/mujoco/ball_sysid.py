"""Passive real-ball system identification from IMU and high-speed video captures.

Identifies natural frequency, logarithmic decrement, damping ratio, nonlinear
spring-damper stiffness (k1*d + k3*d^3 + c*d_dot), roll/pitch cross-coupling,
asphericity, rolling resistance decay, and motors-off passive trace agreement.
No motor actuation is required or commanded.
"""

import argparse
import csv
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import find_peaks

from openmbot.model.mass_properties import ASSEMBLED
from sim.mujoco.ball_profiles import (
    BallCalibrationProfile,
    ModalParameters,
    ProvenanceField,
    provisional_profiles,
)

GRAVITY_MPS2 = 9.80665


@dataclass(frozen=True)
class PassiveCapture:
    time_s: np.ndarray
    signal: np.ndarray
    signal_kind: str  # "accel_z_mps2", "disp_z_m", "gyro_x_rad_s", "gyro_y_rad_s"
    sample_rate_hz: float
    gap_count: int
    source: str


@dataclass(frozen=True)
class RingdownResult:
    peak_times_s: list[float]
    peak_amplitudes: list[float]
    log_decrement: float
    log_decrement_std: float
    damping_ratio: float
    damped_freq_hz: float
    natural_freq_hz: float
    effective_mass_kg: float
    effective_stiffness_n_m: float
    stiffness_mass_band_n_m: tuple[float, float]
    equivalent_damping_ns_m: float
    sample_rate_hz: float
    peak_count: int


@dataclass(frozen=True)
class NonlinearFitResult:
    k1_n_m: float
    k3_n_m3: float
    c_ns_m: float
    rmse_m: float
    solref_negative: tuple[float, float]


def load_openmbot_ring_npz(
    path: Path,
    *,
    channel: str = "az",
    accel_counts_per_g: float = 16384.0,
    gyro_counts_per_dps: float = 65.5,
    max_gap_factor: float = 2.5,
) -> PassiveCapture:
    """Load a passive OpenMBot raw `ring` .npz recording (pickle-free)."""
    with np.load(path, allow_pickle=False) as archive:
        rows = archive["ring"]
    time_s = (rows["t_us"].astype(np.float64) - float(rows["t_us"][0])) * 1e-6
    dt = np.diff(time_s)
    positive_dt = dt[dt > 0.0]
    if len(positive_dt) < 4:
        raise ValueError("Capture has too few monotonic samples")
    median_dt = float(np.median(positive_dt))
    gaps = int(np.sum(dt > max_gap_factor * median_dt))

    if channel in ("ax", "ay", "az"):
        axis = ("ax", "ay", "az").index(channel)
        signal = rows["a"][:, axis].astype(np.float64) * (GRAVITY_MPS2 / accel_counts_per_g)
        kind = f"accel_{channel[1]}_mps2"
    elif channel in ("gx", "gy", "gz"):
        axis = ("gx", "gy", "gz").index(channel)
        signal = np.deg2rad(rows["g"][:, axis].astype(np.float64) / gyro_counts_per_dps)
        kind = f"gyro_{channel[1]}_rad_s"
    else:
        raise ValueError(f"Unsupported channel {channel!r}")

    return PassiveCapture(
        time_s=time_s,
        signal=signal,
        signal_kind=kind,
        sample_rate_hz=1.0 / median_dt,
        gap_count=gaps,
        source=str(path),
    )


def load_csv_capture(
    path: Path,
    *,
    time_col: str = "time_s",
    value_col: str = "z_m",
    px_per_m: float | None = None,
    invert_y: bool = True,
) -> PassiveCapture:
    """Load a generic 200 Hz IMU or 120-240 fps video-marker CSV."""
    times, values = [], []
    with Path(path).open(newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            times.append(float(row[time_col]))
            values.append(float(row[value_col]))
    time_s = np.asarray(times, dtype=np.float64)
    time_s = time_s - time_s[0]
    signal = np.asarray(values, dtype=np.float64)
    if px_per_m is not None:
        if px_per_m <= 0.0:
            raise ValueError("px_per_m must be positive")
        signal = (-signal if invert_y else signal) / px_per_m
    dt = np.diff(time_s)
    median_dt = float(np.median(dt[dt > 0.0]))
    gaps = int(np.sum(dt > 2.5 * median_dt))
    kind = "disp_z_m" if ("z" in value_col or "px" in value_col or px_per_m is not None) else value_col
    return PassiveCapture(
        time_s=time_s,
        signal=signal,
        signal_kind=kind,
        sample_rate_hz=1.0 / median_dt,
        gap_count=gaps,
        source=str(path),
    )


def track_video_vertical(
    video_path: Path,
    *,
    px_per_m: float,
    hsv_lower: tuple[int, int, int] = (0, 120, 100),
    hsv_upper: tuple[int, int, int] = (15, 255, 255),
) -> PassiveCapture:
    """Extract vertical centroid displacement from a fixed-camera 120-240 fps clip."""
    import cv2  # optional dependency

    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise RuntimeError(f"Could not open video {video_path}")
    fps = float(cap.get(cv2.CAP_PROP_FPS) or 120.0)
    times, ys = [], []
    frame_idx = 0
    lo = np.asarray(hsv_lower, dtype=np.uint8)
    hi = np.asarray(hsv_upper, dtype=np.uint8)
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, lo, hi)
            moments = cv2.moments(mask)
            if moments["m00"] > 10.0:
                times.append(frame_idx / fps)
                ys.append(-moments["m01"] / moments["m00"] / px_per_m)
            frame_idx += 1
    finally:
        cap.release()
    if len(times) < 10:
        raise ValueError("Tracked marker appeared in fewer than 10 frames")
    time_s = np.asarray(times, dtype=np.float64)
    time_s -= time_s[0]
    dt = np.diff(time_s)
    return PassiveCapture(
        time_s=time_s,
        signal=np.asarray(ys, dtype=np.float64),
        signal_kind="disp_z_m",
        sample_rate_hz=fps,
        gap_count=int(np.sum(dt > 2.5 / fps)),
        source=str(video_path),
    )


def _uniform_resample(time_s: np.ndarray, signal: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """Resample mildly jittered timestamps onto a uniform grid for peak analysis."""
    dt = np.diff(time_s)
    median_dt = float(np.median(dt[dt > 0.0]))
    if np.allclose(dt, median_dt, rtol=0.05, atol=1e-6):
        return time_s, signal, 1.0 / median_dt
    t_uni = np.arange(time_s[0], time_s[-1], median_dt)
    s_uni = np.interp(t_uni, time_s, signal)
    return t_uni, s_uni, 1.0 / median_dt


def identify_ringdown(
    capture: PassiveCapture,
    *,
    robot_mass_kg: float = ASSEMBLED.mass_kg,
    ball_mass_kg: float = 1.45,
    shell_participation: float = 0.12,
    min_freq_hz: float = 1.5,
    max_freq_hz: float = 25.0,
    min_peaks: int = 3,
) -> RingdownResult:
    """Estimate natural frequency, damping ratio, and effective stiffness from ring-down."""
    t_uni, sig_raw, fs = _uniform_resample(capture.time_s, capture.signal)
    # Use tail median as steady-state equilibrium baseline.
    tail_start = max(1, int(0.8 * len(sig_raw)))
    baseline = float(np.median(sig_raw[tail_start:]))
    sig = sig_raw - baseline

    # Pick whichever sign yields the clearer initial positive deflection peak.
    if abs(np.min(sig)) > abs(np.max(sig)):
        sig = -sig
    scale = float(np.max(sig))
    if scale <= 1e-9:
        raise ValueError("Ring-down signal has negligible amplitude")

    min_distance = max(2, int(round(fs / max_freq_hz)))
    peaks, _ = find_peaks(sig, distance=min_distance, prominence=0.004 * scale, height=0.004 * scale)
    if len(sig) >= 2 and sig[0] > sig[1] and sig[0] >= 0.5 * scale:
        if len(peaks) == 0 or peaks[0] >= min_distance:
            peaks = np.concatenate(([0], peaks))
    if len(peaks) < min_peaks:
        raise ValueError(f"Found only {len(peaks)} oscillation peaks (need >= {min_peaks})")

    # Keep the monotonically decaying main ring-down starting at the global peak.
    start_idx = int(np.argmax(sig[peaks]))
    peaks = peaks[start_idx:]
    if len(peaks) < min_peaks:
        raise ValueError(f"Only {len(peaks)} peaks after primary peak (need >= {min_peaks})")

    # Filter out spurious high-period tail spikes.
    kept = [peaks[0]]
    max_period = 1.0 / min_freq_hz
    for idx in peaks[1:]:
        if t_uni[idx] - t_uni[kept[-1]] <= max_period and sig[idx] < sig[kept[-1]] * 1.05:
            kept.append(idx)
    if len(kept) < min_peaks:
        raise ValueError(f"Only {len(kept)} decaying peaks retained (need >= {min_peaks})")

    peak_times = t_uni[kept]
    peak_amps = sig[kept]

    # Pairwise logarithmic decrements across consecutive peaks.
    ratios = peak_amps[:-1] / np.maximum(peak_amps[1:], 1e-12)
    valid_ratios = ratios[ratios > 1.0]
    if len(valid_ratios) == 0:
        raise ValueError("Oscillation peaks are not decaying")
    lambdas = np.log(valid_ratios)
    log_dec = float(np.median(lambdas))
    log_dec_std = float(np.std(lambdas)) if len(lambdas) > 1 else 0.0
    zeta = log_dec / math.sqrt(4.0 * math.pi**2 + log_dec**2)

    periods = np.diff(peak_times)
    f_d = 1.0 / float(np.median(periods))
    f_n = f_d / math.sqrt(max(1.0 - zeta**2, 1e-6))

    m_eff = robot_mass_kg + shell_participation * ball_mass_kg
    omega_n = 2.0 * math.pi * f_n
    k_eff = m_eff * omega_n**2
    c_eq = 2.0 * zeta * math.sqrt(k_eff * m_eff)
    k_lo = robot_mass_kg * omega_n**2
    k_hi = (robot_mass_kg + 0.35 * ball_mass_kg) * omega_n**2

    return RingdownResult(
        peak_times_s=[float(x) for x in peak_times],
        peak_amplitudes=[float(x) for x in peak_amps],
        log_decrement=log_dec,
        log_decrement_std=log_dec_std,
        damping_ratio=float(zeta),
        damped_freq_hz=float(f_d),
        natural_freq_hz=float(f_n),
        effective_mass_kg=float(m_eff),
        effective_stiffness_n_m=float(k_eff),
        stiffness_mass_band_n_m=(float(k_lo), float(k_hi)),
        equivalent_damping_ns_m=float(c_eq),
        sample_rate_hz=float(fs),
        peak_count=len(kept),
    )


def fit_nonlinear_spring_damper(
    time_s: np.ndarray,
    indentation_m: np.ndarray,
    *,
    mass_kg: float,
    static_loads_n: np.ndarray | None = None,
    static_indents_m: np.ndarray | None = None,
    initial_guess: tuple[float, float, float] | None = None,
) -> NonlinearFitResult:
    """Fit F_n = max(0, k1*d + k3*d^3 + c*d_dot) to indentation ring-down + static loads."""
    time_s = np.asarray(time_s, dtype=np.float64)
    indentation_m = np.asarray(indentation_m, dtype=np.float64)
    if len(time_s) < 10:
        raise ValueError("Need at least 10 samples to fit nonlinear spring-damper")

    d0 = float(indentation_m[0])
    dt0 = max(time_s[1] - time_s[0], 1e-6)
    v0 = (
        float((-3.0 * indentation_m[0] + 4.0 * indentation_m[1] - indentation_m[2]) / (2.0 * dt0))
        if len(indentation_m) >= 3
        else float((indentation_m[1] - indentation_m[0]) / dt0)
    )
    weight_n = mass_kg * GRAVITY_MPS2
    d_eq = float(np.median(indentation_m[int(0.8 * len(indentation_m)):]))

    if initial_guess is None:
        if static_loads_n is not None and static_indents_m is not None and len(static_indents_m) >= 2:
            design = np.column_stack((static_indents_m, static_indents_m**3))
            coeff, *_ = np.linalg.lstsq(design, static_loads_n, rcond=None)
            k1_init = max(100.0, float(coeff[0]))
            k3_init = max(0.0, float(coeff[1]))
        else:
            k1_init = max(100.0, weight_n / max(d_eq, 1e-4))
            k3_init = 0.2 * k1_init / max(d_eq**2, 1e-6)
        initial_guess = (k1_init, k3_init, 2.0 * 0.1 * math.sqrt(k1_init * mass_kg))

    def simulate(params):
        k1, k3, c, v_init = params
        out = np.empty_like(indentation_m)
        d, v = d0, float(v_init)
        out[0] = d
        for i in range(len(time_s) - 1):
            dt_seg = time_s[i + 1] - time_s[i]
            n_sub = max(1, int(math.ceil(dt_seg / 0.0005)))
            h = dt_seg / n_sub
            for _ in range(n_sub):
                def acc(di, vi):
                    fn = max(0.0, k1 * di + k3 * (di**3) + c * vi) if di > 0.0 else 0.0
                    return (weight_n - fn) / mass_kg

                a1 = acc(d, v)
                d2, v2 = d + 0.5 * h * v, v + 0.5 * h * a1
                a2 = acc(d2, v2)
                d3, v3 = d + 0.5 * h * v2, v + 0.5 * h * a2
                a3 = acc(d3, v3)
                d4, v4 = d + h * v3, v + h * a3
                a4 = acc(d4, v4)
                d += (h / 6.0) * (v + 2.0 * v2 + 2.0 * v3 + v4)
                v += (h / 6.0) * (a1 + 2.0 * a2 + 2.0 * a3 + a4)
            out[i + 1] = d
        return out

    def residual(params):
        pred = simulate(params)
        res = [pred - indentation_m]
        if static_loads_n is not None and static_indents_m is not None:
            k1, k3, _, _ = params
            f_pred = k1 * static_indents_m + k3 * (static_indents_m**3)
            # Weight static load residuals to match millimeter-scale indentation errors.
            res.append((f_pred - static_loads_n) / max(weight_n, 1.0) * 0.005)
        return np.concatenate(res)

    fit = least_squares(
        residual,
        x0=np.asarray((*initial_guess, v0), dtype=np.float64),
        bounds=([10.0, 0.0, 0.0, -5.0], [1e6, 1e9, 5e3, 5.0]),
        x_scale="jac",
        max_nfev=300,
    )
    k1, k3, c, _ = (float(v) for v in fit.x)
    rmse = float(np.sqrt(np.mean((simulate(fit.x) - indentation_m) ** 2)))
    k_eq = k1 + 3.0 * k3 * (max(d_eq, 0.0) ** 2)
    return NonlinearFitResult(
        k1_n_m=k1,
        k3_n_m3=k3,
        c_ns_m=c,
        rmse_m=rmse,
        solref_negative=(-float(k_eq), -float(c)),
    )


def identify_asphericity(diameters_mm: dict[str, float]) -> dict:
    """Summarize directional unloaded diameter measurements."""
    vals = np.asarray(list(diameters_mm.values()), dtype=np.float64)
    if len(vals) < 2 or np.any(vals <= 0.0):
        raise ValueError("Provide at least two positive directional diameter measurements")
    mean_d = float(np.mean(vals))
    ellipticity = float((np.max(vals) - np.min(vals)) / mean_d)
    return {
        "mean_diameter_mm": mean_d,
        "min_diameter_mm": float(np.min(vals)),
        "max_diameter_mm": float(np.max(vals)),
        "ellipticity_ratio": ellipticity,
        "provenance": "measured",
    }


def identify_coupling_ratio(
    primary_amp: float,
    coupled_amp: float,
    *,
    mode_pair: str = "heave_roll",
) -> dict:
    """Compute dimensionless cross-mode response ratio from unilateral depression."""
    if primary_amp <= 0.0:
        raise ValueError("Primary excitation amplitude must be positive")
    return {
        "mode_pair": mode_pair,
        "coupling_ratio": float(coupled_amp / primary_amp),
        "provenance": "measured",
    }


def identify_rolling_decay(initial_speed_mps: float, stopping_distance_m: float) -> dict:
    """Estimate effective rolling resistance coefficient c_rr = v0^2 / (2*g*s)."""
    if initial_speed_mps <= 0.0 or stopping_distance_m <= 0.0:
        raise ValueError("Initial speed and stopping distance must be positive")
    c_rr = (initial_speed_mps**2) / (2.0 * GRAVITY_MPS2 * stopping_distance_m)
    return {
        "rolling_resistance_coeff": float(c_rr),
        "deceleration_mps2": float(c_rr * GRAVITY_MPS2),
        "provenance": "fitted",
    }


def compare_passive_traces(
    real_capture: PassiveCapture,
    sim_capture: PassiveCapture,
    *,
    real_fallout_s: float | None = None,
    sim_fallout_s: float | None = None,
    freq_tol_rel: float = 0.20,
    damping_tol_abs: float = 0.10,
) -> dict:
    """Compare real vs. simulated motors-off passive behavior (P0+P1 validation gate)."""
    real_rd = identify_ringdown(real_capture)
    sim_rd = identify_ringdown(sim_capture)
    freq_rel_err = abs(sim_rd.natural_freq_hz - real_rd.natural_freq_hz) / max(real_rd.natural_freq_hz, 1e-6)
    damp_abs_err = abs(sim_rd.damping_ratio - real_rd.damping_ratio)
    real_rms = float(np.sqrt(np.mean((real_capture.signal - np.mean(real_capture.signal)) ** 2)))
    sim_rms = float(np.sqrt(np.mean((sim_capture.signal - np.mean(sim_capture.signal)) ** 2)))
    fallout_err = (
        None if real_fallout_s is None or sim_fallout_s is None
        else float(abs(sim_fallout_s - real_fallout_s))
    )
    passed = (freq_rel_err <= freq_tol_rel) and (damp_abs_err <= damping_tol_abs)
    return {
        "gate_passed": bool(passed),
        "real_natural_freq_hz": real_rd.natural_freq_hz,
        "sim_natural_freq_hz": sim_rd.natural_freq_hz,
        "freq_rel_error": float(freq_rel_err),
        "real_damping_ratio": real_rd.damping_ratio,
        "sim_damping_ratio": sim_rd.damping_ratio,
        "damping_abs_error": float(damp_abs_err),
        "rms_ratio_sim_to_real": float(sim_rms / max(real_rms, 1e-9)),
        "fallout_time_abs_error_s": fallout_err,
    }


def update_profile_from_ringdown(
    base: BallCalibrationProfile,
    ringdown: RingdownResult,
    *,
    static_indent_m: float | None = None,
    diameter_mm: float | None = None,
    ball_mass_kg: float | None = None,
) -> BallCalibrationProfile:
    """Apply measured ring-down and static indentation to a calibration profile."""
    k1 = ringdown.effective_stiffness_n_m
    c = ringdown.equivalent_damping_ns_m
    k3 = base.k3_floor_n_m3.value
    k3_prov = base.k3_floor_n_m3.provenance
    if static_indent_m is not None and static_indent_m > 0.0:
        # Static load F = m_robot*g = k1*d + k3*d^3; keep non-negative stiffening.
        k_static = (ASSEMBLED.mass_kg * GRAVITY_MPS2) / static_indent_m
        k1_fit = min(k1, k_static)
        k3 = max(0.0, (k_static - k1_fit) / (static_indent_m**2))
        k1 = k1_fit
        k3_prov = "fitted"

    k_scale = k1 / max(base.k1_floor_n_m.value, 1e-6)
    c_scale = c / max(base.c_floor_ns_m.value, 1e-6)
    modal = replace(
        base.modal,
        stiffness_diag=tuple(v * k_scale for v in base.modal.stiffness_diag),
        damping_diag=tuple(v * c_scale for v in base.modal.damping_diag),
        provenance="fitted",
    )
    return replace(
        base,
        diameter_mm=base.diameter_mm if diameter_mm is None else float(diameter_mm),
        mass_kg=base.mass_kg if ball_mass_kg is None else float(ball_mass_kg),
        k1_floor_n_m=ProvenanceField(float(k1), "fitted", "identified from passive ring-down"),
        k3_floor_n_m3=ProvenanceField(float(k3), k3_prov, "fitted from static/dynamic stiffness split"),
        c_floor_ns_m=ProvenanceField(float(c), "fitted", "identified from logarithmic decrement"),
        floor_solref=(-float(k1), -float(c)),
        tire_solref=(-float(0.92 * k1), -float(0.92 * c)),
        caster_solref=(-float(0.75 * k1), -float(0.75 * c)),
        modal=modal,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    src = parser.add_mutually_exclusive_group(required=True)
    src.add_argument("--imu", type=Path, help="Passive OpenMBot ring .npz recording")
    src.add_argument("--video-csv", type=Path, help="Video vertical marker track CSV")
    parser.add_argument("--channel", default="az", help="IMU channel (az, gx, gy)")
    parser.add_argument("--px-per-m", type=float, default=None, help="Pixels per meter for video CSV")
    parser.add_argument("--profile", choices=("soft", "nominal", "firm"), default="nominal")
    parser.add_argument("--diameter-mm", type=float, default=None)
    parser.add_argument("--ball-mass-kg", type=float, default=1.45)
    parser.add_argument("--static-indent-m", type=float, default=None)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    capture = (
        load_openmbot_ring_npz(args.imu, channel=args.channel)
        if args.imu is not None
        else load_csv_capture(args.video_csv, px_per_m=args.px_per_m)
    )
    ringdown = identify_ringdown(capture, ball_mass_kg=args.ball_mass_kg)
    base = provisional_profiles()[args.profile]
    calibrated = update_profile_from_ringdown(
        base,
        ringdown,
        static_indent_m=args.static_indent_m,
        diameter_mm=args.diameter_mm,
        ball_mass_kg=args.ball_mass_kg,
    )
    report = {
        "capture": {
            "source": capture.source,
            "signal_kind": capture.signal_kind,
            "sample_rate_hz": capture.sample_rate_hz,
            "gap_count": capture.gap_count,
            "samples": int(len(capture.time_s)),
        },
        "ringdown": asdict(ringdown),
        "calibrated_profile": calibrated.to_dict(),
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps(asdict(ringdown), indent=2))


if __name__ == "__main__":
    main()
