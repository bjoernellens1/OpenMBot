"""C5 host replay comparator (docs/ARCHITECTURE.md "Estimation"): replay explicitly timestamped
FLU JSONL IMU samples through the repository native quaternion Mahony filter (compiled from
firmware/core/attitude_logic.c on the host, no firmware/runtime changes) and optionally upstream BasicVQF or Full VQF. Install the optional
vqf package in the replay environment only. The firmware and host runtime gain no dependencies.

Input JSONL, one object per line:
  t_us        int, microseconds, strictly increasing
  accel_g     [x, y, z] accelerometer in g, robot FLU (x forward, y left, z up)
  gyro_rad_s  [x, y, z] body rates, rad/s
  truth_quat  optional [w, x, y, z] known truth, body FLU to local FLU (same convention as
              attitude_t.q; also accepted under the alias "truth")
  v_mps       optional wheel speed (forward positive); present => v_valid for the filter
  still       optional bool rest flag

Timing: dt <= 0 (duplicate/backward timestamps) is always rejected. Gaps above --max-gap-s
(default ATT_MAX_DT_S of the firmware) segment the replay: the filters reset at the next sample
and the gap is reported; --reject-gaps turns the same check into an error.

Errors are measured against the provided truth quaternion only (geodesic angle and the angle
between the gravity directions); the estimators are never compared against each other as truth.
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
import pathlib
import shutil
import subprocess
from statistics import median
import sys
import tempfile
import time
from dataclasses import dataclass, field

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
G_MPS2 = 9.80665
ATT_MAX_DT_S = 0.2  # firmware/core/attitude_logic.c: a longer window re-initialises the filter


class ReplayError(ValueError):
    """Malformed samples or timing that the caller asked to reject."""


# Struct layouts mirror firmware/core/attitude_logic.h exactly as tests/test_attitude.py declares
# them (positionally identical to the C structs; only the C field names differ).
class In(ctypes.Structure):
    _fields_ = [("dt_s", ctypes.c_float), ("ax", ctypes.c_float), ("ay", ctypes.c_float), ("az", ctypes.c_float),
                ("gx", ctypes.c_float), ("gy", ctypes.c_float), ("gz", ctypes.c_float), ("v", ctypes.c_float),
                ("v_valid", ctypes.c_bool), ("still", ctypes.c_bool)]


class Att(ctypes.Structure):
    _fields_ = [("valid", ctypes.c_bool)] + [(n, ctypes.c_float) for n in (
        "gx", "gy", "gz", "bx", "by", "roll", "pitch", "raw_roll", "raw_pitch", "weight", "v_f", "dvdt",
        "lp_x", "lp_y", "lp_z", "hf2", "prev_x", "prev_y", "prev_z", "jolt_s", "age_s", "starve_s")] + \
        [("q", ctypes.c_float * 4)]


def compiler():
    return None if sys.platform == "win32" else shutil.which("cc") or shutil.which("gcc")


def build_mahony():
    """Compile firmware/core/attitude_logic.c for the host and bind attitude_reset/_step."""
    cc = compiler()
    if cc is None:
        raise ReplayError("no C compiler (cc/gcc) to build firmware/core/attitude_logic.c")
    with tempfile.TemporaryDirectory(prefix="attitude_replay_") as folder:
        out = pathlib.Path(folder) / "attitude_logic.so"
        command = [cc, "-O2", "-shared", "-fPIC", "-I", str(CORE), str(CORE / "attitude_logic.c"),
                   "-o", str(out), "-lm"]
        try:
            subprocess.run(command, check=True, timeout=60, capture_output=True, text=True)
        except subprocess.CalledProcessError as exc:
            raise ReplayError(f"cannot build firmware/core/attitude_logic.c on the host:\n{exc.stderr}") from exc
        lib = ctypes.CDLL(str(out))
    lib.attitude_reset.argtypes = [ctypes.POINTER(Att)]
    lib.attitude_step.argtypes = [ctypes.POINTER(Att), ctypes.POINTER(In)]
    return lib


def up_from_quat(q):
    """Body-frame gravity ("up") vector of a unit quaternion, exactly attitude_logic.c refresh_up."""
    w, x, y, z = q
    return (2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y))


def _norm(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v) if n > 0.0 else (0.0, 0.0, 0.0)


def geodesic_rad(q1, q2):
    """Angle between two unit quaternions (sign-invariant, 0..pi)."""
    dot = abs(sum(a * b for a, b in zip(q1, q2)))
    return 2.0 * math.acos(min(1.0, dot))



class Sample:
    __slots__ = ("t_s", "accel_g", "gyro_rad_s", "truth", "v_mps", "still")

    def __init__(self, t_s, accel_g, gyro_rad_s, truth, v_mps, still):
        self.t_s = t_s
        self.accel_g = accel_g
        self.gyro_rad_s = gyro_rad_s
        self.truth = truth
        self.v_mps = v_mps
        self.still = still


def _vector(row, key, length):
    value = row.get(key)
    if not isinstance(value, list) or len(value) != length or not all(type(v) in (int, float) and math.isfinite(v) for v in value):
        raise ReplayError(f"{key} must be a {length}-element numeric list, got {value!r}")
    return tuple(float(v) for v in value)


def load_samples(text):
    """Parse and validate JSONL text into Samples with strictly increasing timestamps."""
    samples = []
    prev_us = None
    for line_no, line in enumerate(text.splitlines(), 1):
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except json.JSONDecodeError as exc:
            raise ReplayError(f"line {line_no}: {exc}") from exc
        if not isinstance(row, dict):
            raise ReplayError(f"line {line_no}: expected a JSON object")
        t_us = row.get("t_us")
        if not isinstance(t_us, int) or isinstance(t_us, bool):
            raise ReplayError(f"line {line_no}: t_us must be an int, got {t_us!r}")
        if prev_us is not None and t_us <= prev_us:
            raise ReplayError(f"line {line_no}: t_us {t_us} is not strictly after {prev_us}")
        prev_us = t_us
        accel_g = _vector(row, "accel_g", 3)
        gyro = _vector(row, "gyro_rad_s", 3)
        truth = None
        for key in ("truth_quat", "truth"):
            if row.get(key) is not None:
                truth = _vector(row, key, 4)
                if abs(math.sqrt(sum(c * c for c in truth)) - 1.0) > 1e-3:
                    raise ReplayError(f"line {line_no}: {key} is not a unit quaternion")
                break
        v_mps = row.get("v_mps")
        if v_mps is not None and (type(v_mps) not in (int, float) or not math.isfinite(v_mps)):
            raise ReplayError(f"line {line_no}: v_mps must be numeric, got {v_mps!r}")
        samples.append(Sample(t_us / 1e6, accel_g, gyro, truth, None if v_mps is None else float(v_mps),
                              bool(row.get("still", False))))
    if not samples:
        raise ReplayError("no samples")
    return samples


def segment(samples, max_gap_s, *, reject_gaps=False):
    """Split into runs where consecutive dt <= max_gap_s. Returns (segments, gaps)."""
    segments = [[0]]
    gaps = []
    for i in range(1, len(samples)):
        dt = samples[i].t_s - samples[i - 1].t_s
        if dt > max_gap_s:
            if reject_gaps:
                raise ReplayError(f"timing gap of {dt:.3f} s before sample {i} exceeds {max_gap_s} s")
            gaps.append((i, dt))
            segments.append([i])
        else:
            segments[-1].append(i)
    return segments, gaps


def run_mahony(lib, segment_samples):
    """Native quaternion Mahony over one contiguous segment. Returns per-sample quaternions."""
    att = Att()
    lib.attitude_reset(ctypes.byref(att))
    quats = []
    prev_t = None
    for s in segment_samples:
        dt = 0.0 if prev_t is None else s.t_s - prev_t  # first window: re-initialise from the accel
        prev_t = s.t_s
        accel_g = s.accel_g
        gyro = s.gyro_rad_s
        inp = In(dt, accel_g[0], accel_g[1], accel_g[2], gyro[0], gyro[1], gyro[2],
                 s.v_mps if s.v_mps is not None else 0.0, s.v_mps is not None, s.still)
        lib.attitude_step(ctypes.byref(att), ctypes.byref(inp))
        quats.append((att.q[0], att.q[1], att.q[2], att.q[3]))
    return quats


def make_vqf_runner(backend):
    try:
        import numpy as np
        from vqf import BasicVQF, VQF
    except ImportError as exc:
        raise ReplayError("install the optional vqf package to use --vqf") from exc
    factory = BasicVQF if backend == "basic" else VQF

    def run(samples):
        periods = [b.t_s - a.t_s for a, b in zip(samples, samples[1:])]
        if not periods:
            raise ReplayError("VQF requires at least two samples per contiguous segment")
        period = median(periods)
        if any(abs(dt - period) > 0.05 * period for dt in periods):
            raise ReplayError("VQF requires uniformly sampled IMU input within 5%; segment timing gaps or resample before replay")
        gyro = np.asarray([s.gyro_rad_s for s in samples])
        accel = np.asarray([s.accel_g for s in samples]) * G_MPS2
        return factory(period).updateBatch(gyro, accel)["quat6D"]

    return run


def _error_stats(quats, truths):
    """Geodesic and gravity-direction errors against the provided truth only."""
    if truths is None:
        return None
    geo, grav = [], []
    for q, truth in zip(quats, truths):
        if truth is None or math.hypot(*q) < 1e-6:
            continue
        q = _norm(q)
        geo.append(math.degrees(geodesic_rad(q, truth)))
        u1, u2 = _norm(up_from_quat(q)), _norm(up_from_quat(truth))
        grav.append(math.degrees(math.acos(min(1.0, max(-1.0, sum(a * b for a, b in zip(u1, u2)))))))
    if not geo:
        return None

    def rms(xs):
        return math.sqrt(sum(x * x for x in xs) / len(xs))
    return {"truth_samples": len(geo), "geodesic_rms_deg": rms(geo), "geodesic_max_deg": max(geo),
            "gravity_rms_deg": rms(grav), "gravity_max_deg": max(grav)}


@dataclass
class EstimatorResult:
    name: str
    samples: int
    host_s: float
    errors: dict | None  # None when the input carried no truth quaternion


@dataclass
class ReplayReport:
    samples: int
    duration_s: float
    segments: list = field(default_factory=list)   # (start_index, end_index) inclusive
    gaps: list = field(default_factory=list)       # (index_of_first_sample_after_gap, gap_s)
    estimators: list = field(default_factory=list)
    truths_present: bool = False


def replay(samples, *, max_gap_s=ATT_MAX_DT_S, reject_gaps=False, vqf_backend=None, lib=None):
    """Run the canonical native filter and, optionally, upstream causal VQF."""
    if not math.isfinite(max_gap_s) or not 0 < max_gap_s <= ATT_MAX_DT_S:
        raise ReplayError(f"max gap must be in (0, {ATT_MAX_DT_S}] seconds")
    segments, gaps = segment(samples, max_gap_s, reject_gaps=reject_gaps)
    lib = lib or build_mahony()
    has_truth = any(s.truth is not None for s in samples)
    estimators = [("mahony", lambda part: run_mahony(lib, part))]
    if vqf_backend is not None:
        estimators.append((f"{vqf_backend}_vqf", make_vqf_runner(vqf_backend)))

    est_results = []
    for name, run in estimators:
        quats = []
        t0 = time.perf_counter()
        for seg in segments:
            quats.extend(run([samples[i] for i in seg]))
        host_s = time.perf_counter() - t0
        truths = [s.truth for s in samples] if has_truth else None
        est_results.append(EstimatorResult(name, len(quats), host_s, _error_stats(quats, truths)))

    return ReplayReport(
        samples=len(samples),
        duration_s=samples[-1].t_s - samples[0].t_s,
        segments=[(seg[0], seg[-1]) for seg in segments],
        gaps=gaps,
        estimators=est_results,
        truths_present=has_truth,
    )


def report_lines(report):
    lines = [f"samples: {report.samples}  duration: {report.duration_s:.3f} s  "
             f"segments: {len(report.segments)}"]
    if report.gaps:
        lines.append("gaps: " + ", ".join(f"{dt:.3f} s before sample {i}" for i, dt in report.gaps))
    else:
        lines.append("gaps: none")
    for est in report.estimators:
        rate = est.host_s / est.samples * 1e6 if est.samples else 0.0
        lines.append(f"{est.name}: {est.samples} samples, host time {est.host_s * 1e3:.2f} ms "
                     f"({rate:.1f} us/sample)")
        if est.errors is None:
            lines.append(f"  {est.name}: no truth quaternion in the input; errors skipped "
                         "(estimators are never compared against each other as truth)")
        else:
            e = est.errors
            lines.append(f"  vs truth ({e['truth_samples']} samples): geodesic rms {e['geodesic_rms_deg']:.3f} deg, "
                         f"max {e['geodesic_max_deg']:.3f} deg; gravity rms {e['gravity_rms_deg']:.3f} deg, "
                         f"max {e['gravity_max_deg']:.3f} deg")
    return lines


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("jsonl", type=pathlib.Path, help="timestamped FLU JSONL samples")
    parser.add_argument("--max-gap-s", type=float, default=ATT_MAX_DT_S,
                        help=f"segment the replay above this timing gap (default {ATT_MAX_DT_S})")
    parser.add_argument("--reject-gaps", action="store_true",
                        help="error instead of segmenting on timing gaps")
    parser.add_argument("--vqf", nargs="?", const="full", choices=("basic", "full"),
                        help="also run upstream causal VQF using the optional vqf package")
    args = parser.parse_args(argv)
    try:
        samples = load_samples(args.jsonl.read_text())
        report = replay(samples, max_gap_s=args.max_gap_s, reject_gaps=args.reject_gaps, vqf_backend=args.vqf)
    except ReplayError as exc:
        parser.error(str(exc))
    print("\n".join(report_lines(report)))
    return 0


if __name__ == "__main__":
    sys.exit(main())