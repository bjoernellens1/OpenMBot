"""Gyro-aided attitude filter (firmware/core/attitude_logic.c): host-compiled synthetic scenarios, the
estimation.c / native_mavlink.c wiring guards and a micro-benchmark. `python3 tests/test_attitude.py`
prints the raw-vs-filtered table that docs/DRIVERS.md quotes."""
import ctypes
import math
import pathlib
import random
import re
import shutil
import subprocess
import sys
import tempfile

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
cc = shutil.which("cc") or shutil.which("gcc")
needs_cc = pytest.mark.skipif(cc is None, reason="no C compiler")
D = math.pi / 180.0
G = 9.80665


class In(ctypes.Structure):
    _fields_ = [("dt_s", ctypes.c_float), ("ax", ctypes.c_float), ("ay", ctypes.c_float), ("az", ctypes.c_float),
                ("gx", ctypes.c_float), ("gy", ctypes.c_float), ("gz", ctypes.c_float), ("v", ctypes.c_float),
                ("v_valid", ctypes.c_bool), ("still", ctypes.c_bool)]


class Att(ctypes.Structure):
    _fields_ = [("valid", ctypes.c_bool)] + [(n, ctypes.c_float) for n in (
        "gx", "gy", "gz", "bx", "by", "roll", "pitch", "weight", "v_f", "dvdt",
        "lp_x", "lp_y", "lp_z", "hf2", "prev_x", "prev_y", "prev_z", "jolt_s", "age_s", "starve_s")] + [("q", ctypes.c_float * 4)]


class Pose(ctypes.Structure):
    _fields_ = [(n, ctypes.c_float) for n in ("corr_x", "corr_y", "z", "path")]


@pytest.fixture(scope="module")
def lib():
    if cc is None:
        pytest.skip("no C compiler")
    if sys.platform == "win32":
        pytest.skip("uses the POSIX shared-library and clock_gettime host harness")
    out = pathlib.Path(tempfile.mkdtemp()) / "att.so"
    subprocess.run([cc, "-O2", "-shared", "-fPIC", "-I", str(CORE), str(CORE / "attitude_logic.c"),
                    str(ROOT / "tests/attitude_bench.c"), "-o", str(out), "-lm"], check=True, timeout=60)
    lib = ctypes.CDLL(str(out))
    lib.attitude_reset.argtypes = [ctypes.POINTER(Att)]
    lib.attitude_step.argtypes = [ctypes.POINTER(Att), ctypes.POINTER(In)]
    lib.attitude_quaternion.argtypes = [ctypes.c_float] * 3 + [ctypes.POINTER(ctypes.c_float)]
    lib.attitude_pose_advance.argtypes = [ctypes.POINTER(Pose)] + [ctypes.c_float] * 4
    lib.attitude_bench_ns.argtypes = [ctypes.c_long]
    lib.attitude_bench_ns.restype = ctypes.c_double
    return lib


SAMPLE_HZ = 200
WINDOW = 5  # samples per estimator step (25 ms), the means the estimator feeds the filter


def up_flu(roll, pitch):
    return (-math.sin(pitch), math.cos(pitch) * math.sin(roll), math.cos(pitch) * math.cos(roll))


def run(lib, seconds, truth, *, bumps=False, bias=(0.0, 0.0), drive=None, comp=True, seed=1, still=False, init=None, track=None):
    """truth(t) -> (roll, pitch, droll, dpitch) true tilt (FRD, rad) and rates. drive(t) -> (v, dv/dt m/s2, w rad/s).
    Returns lists of (t, raw_roll, raw_pitch, roll, pitch, true_roll, true_pitch, weight)."""
    rng = random.Random(seed)
    att = Att()
    lib.attitude_reset(ctypes.byref(att))
    out = []
    n = int(seconds * SAMPLE_HZ)
    acc = [0.0] * 6
    spike = {"left": 0, "v": 0.0, "x": 0.0, "y": 0.0, "wx": 0.0, "wy": 0.0}
    pose = Pose()
    ds_acc = ds_true_h = ds_true_z = 0.0
    truth_xy = [0.0, 0.0]
    for i in range(n):
        t = i / SAMPLE_HZ
        roll, pitch, droll, dpitch = truth(t)
        v, dv, w = drive(t) if drive else (0.0, 0.0, 0.0)
        ux, uy, uz = up_flu(roll, pitch)
        ax = ux + dv / G + rng.gauss(0, 0.02)
        ay = uy + v * w / G + rng.gauss(0, 0.02)
        az = uz + rng.gauss(0, 0.02)
        # Body rates: tilt rates plus the vertical turn rate w resolved in the tilted body (up vector).
        gx = droll + w * ux + bias[0] + rng.gauss(0, 0.5 * D)
        gy = dpitch + w * uy + bias[1] + rng.gauss(0, 0.5 * D)
        gz = w * uz
        if bumps and v > 0.05:  # the tile joints are only felt while rolling
            if spike["left"] <= 0 and rng.random() < 12.0 / SAMPLE_HZ:  # ~12 bumps/s, 5-20 Hz band
                spike = {"left": 2, "v": rng.uniform(0.3, 0.8) * rng.choice((1, 1, -1)), "x": rng.uniform(-0.3, 0.3),
                         "y": rng.uniform(-0.3, 0.3), "wx": rng.uniform(-8, 8) * D, "wy": rng.uniform(-8, 8) * D}
            if spike["left"] > 0:
                az += spike["v"]
                ax += spike["x"]
                ay += spike["y"]
                gx += spike["wx"]
                gy += spike["wy"]
                spike["left"] -= 1
        ds = v / SAMPLE_HZ
        ds_acc += ds
        ds_true_h += ds * math.cos(pitch)
        ds_true_z += -ds * math.sin(pitch)  # test convention: climb angle = -pitch
        for k, val in enumerate((ax, ay, az, gx, gy, gz)):
            acc[k] += val
        if (i + 1) % WINDOW == 0:
            m = [a / WINDOW for a in acc]
            acc = [0.0] * 6
            vm = v + rng.gauss(0, 0.005)
            inp = In(WINDOW / SAMPLE_HZ, m[0], m[1], m[2], m[3], m[4], m[5], vm if comp else 0.0, comp and drive is not None, still or (drive is not None and v == 0.0 and w == 0.0))
            lib.attitude_step(ctypes.byref(att), ctypes.byref(inp))
            if track is not None:
                lib.attitude_pose_advance(ctypes.byref(pose), ds_acc, ds_acc, 0.0, att.gx)
                truth_xy[0] += ds_true_h
                truth_xy[1] += ds_true_z
                track.append((t, ds_acc and pose.z, pose.corr_x, truth_xy[0], truth_xy[1], pose.path))
                ds_acc = ds_true_h = ds_true_z = 0.0
            raw_roll = math.atan2(inp.ay, inp.az)
            raw_pitch = math.atan2(-inp.ax, math.hypot(inp.ay, inp.az))
            out.append((t, raw_roll, raw_pitch, att.roll, att.pitch, roll, pitch, att.weight))
    return out


def rms_err(rows, skip_s, col_a, col_b):
    errs = [(r[col_a] - r[col_b]) for r in rows if r[0] >= skip_s]
    return math.sqrt(sum(e * e for e in errs) / len(errs)) / D, max(abs(e) for e in errs) / D


def flat(t):
    return 0.0, 0.0, 0.0, 0.0


def tile_drive(t):
    # Stop-and-go: 6 s cycle, 0.5 m/s cruise reached in 0.5 s (1 m/s2 = 0.1 g), S-turns up to 1.5 rad/s.
    ph = t % 6.0
    if ph >= 5.0:
        return 0.0, 0.0, 0.0
    v = 0.5 * min(ph / 0.5, 1.0, (5.0 - ph) / 0.5)
    dv = 1.0 if ph < 0.5 else (-1.0 if ph > 4.5 else 0.0)
    return v, dv, 1.5 * math.sin(2 * math.pi * t / 4.0)


@needs_cc
def test_flat_tile_with_bumps_stays_within_a_degree_rms(lib):
    rows = run(lib, 40, flat, bumps=True, bias=(0.4 * D, -0.3 * D), drive=tile_drive)
    for col in (3, 4):
        rms, peak = rms_err(rows, 5.0, col, col + 2)
        assert rms < 0.6 and peak < 1.5, (col, rms, peak)
    raw_rms, raw_peak = rms_err(rows, 5.0, 1, 5)
    assert raw_peak > 10.0, raw_peak  # the unfiltered tilt really swings


def tilt_profile(t):
    # roll: 0 -> 15 deg ramp 2..6 s (1 deg/0.27 s), hold, back 10..14 s; pitch stays flat.
    def f(t):
        if t < 2: return 0.0
        if t < 6: return 15 * D * (t - 2) / 4
        if t < 10: return 15 * D
        if t < 14: return 15 * D * (1 - (t - 10) / 4)
        return 0.0
    rate = (f(t + 1e-3) - f(t - 1e-3)) / 2e-3
    return f(t), 0.0, rate, 0.0


@needs_cc
def test_slow_tilt_to_15_degrees_and_back_tracks_within_a_degree_and_a_half(lib):
    rows = run(lib, 18, tilt_profile, bumps=True, bias=(0.3 * D, 0.0), drive=tile_drive)
    rms, peak = rms_err(rows, 3.0, 3, 5)
    assert rms < 0.8 and peak < 1.5, (rms, peak)
    # lag: the filtered roll reaches 14 degrees within 0.5 s of the truth
    t_true = next(r[0] for r in rows if r[5] >= 14 * D)
    t_filt = next(r[0] for r in rows if r[3] >= 14 * D)
    assert t_filt - t_true < 0.5


def step_tilt(t):
    return (12 * D if t >= 2.0 else 0.0), 0.0, (12 * D / 0.15 if 2.0 <= t < 2.15 else 0.0), 0.0


@needs_cc
def test_step_tilt_is_visible_within_half_a_second(lib):
    def truth(t):  # lift one side by 12 degrees in 0.15 s
        r = 0.0 if t < 2 else (12 * D if t >= 2.15 else 12 * D * (t - 2) / 0.15)
        return r, 0.0, (12 * D / 0.15 if 2 <= t < 2.15 else 0.0), 0.0
    rows = run(lib, 6, truth, bumps=True, drive=tile_drive)
    seen = next(r[0] for r in rows if r[3] >= 8 * D and r[0] > 1.9)
    assert seen - 2.0 < 0.5, seen
    assert abs(rows[-1][3] - 12 * D) < 1.0 * D


@needs_cc
def test_gyro_bias_is_corrected_by_the_accelerometer(lib):
    rows = run(lib, 120, flat, bias=(0.8 * D, -0.8 * D))  # bias at rest, no still flag: the PI term alone
    late = [r for r in rows if r[0] > 90]
    assert max(abs(r[3]) for r in late) < 0.3 * D and max(abs(r[4]) for r in late) < 0.3 * D
    # with the gyro alone it would have wandered 0.8 deg/s * 120 s = 96 deg


@needs_cc
def test_centripetal_compensation_in_a_constant_radius_turn(lib):
    def turn(t):
        return 0.4, 0.0, 2.0  # v = 0.4 m/s, w = 2 rad/s: a_y = 0.8 m/s2 = 4.7 deg of raw "roll"
    with_comp = run(lib, 30, flat, drive=turn)
    without = run(lib, 30, flat, drive=turn, comp=False)
    _, peak_c = rms_err(with_comp, 5.0, 3, 5)
    _, peak_n = rms_err(without, 5.0, 3, 5)
    assert peak_c < 0.7 and peak_n > 2.0, (peak_c, peak_n)


@needs_cc
def test_pickup_shows_through_the_gyro_while_accel_is_gated(lib):
    def truth(t):  # 25 deg pitch in 0.3 s with a 0.5 g jolt on lifting
        p = 0.0 if t < 2 else min(25 * D, 25 * D * (t - 2) / 0.3)
        return 0.0, p, 0.0, (25 * D / 0.3 if 2 <= t < 2.3 else 0.0)
    rows = run(lib, 5, truth)
    assert next(r[0] for r in rows if r[4] > 15 * D and r[0] > 1.9) - 2.0 < 0.5


def climb(profile):
    """truth() from a climb-angle profile c(t) (rad): the test convention has pitch = -climb."""
    def f(t):
        c = profile(t)
        return 0.0, -c, 0.0, -(profile(t + 1e-3) - profile(t - 1e-3)) / 2e-3
    return f


def smooth(t, t0, t1, a0, a1):
    return a0 if t <= t0 else (a1 if t >= t1 else a0 + (a1 - a0) * (t - t0) / (t1 - t0))


@needs_cc
def test_ramp_5_degrees_up_and_down_gives_right_z_and_distance(lib):
    # 0.4 m/s: flat 2 s, up a 5 degree ramp for 6 s (2.4 m), flat 3 s, down 6 s, flat.
    def c(t):
        return (smooth(t, 2.0, 2.3, 0, 5 * D) if t < 8.3 else smooth(t, 8.3, 8.6, 5 * D, 0)) if t < 11.6 else \
            smooth(t, 11.6, 11.9, 0, -5 * D) if t < 17.9 else smooth(t, 17.9, 18.2, -5 * D, 0)
    tr = []
    run(lib, 22, climb(c), bumps=True, drive=lambda t: (0.4, 0.0, 0.0), track=tr)
    crest = next(r for r in tr if r[0] >= 11.5)
    assert abs(crest[1] - crest[4]) < 0.02 * crest[4], crest  # z within 2 % of the true 0.21 m
    last = tr[-1]
    assert abs(last[1] - last[4]) < 0.02 * 0.21 + 0.004, last    # back to ~0 after the descent
    horizontal = last[2] + last[5]  # planar path (ds) + horizontal shortening correction
    assert abs(horizontal - last[3]) < 0.02 * last[3], (horizontal, last[3])


@needs_cc
def test_threshold_bump_returns_z_to_zero_without_xy_error(lib):
    def c(t):  # 10 degree threshold: 0.15 m up, 0.15 m down at 0.4 m/s (0.375 s each), 0.1 s transitions
        pts = ((0.0, 0.0), (3.0, 0.0), (3.1, 10 * D), (3.475, 10 * D), (3.575, -10 * D), (3.85, -10 * D),
               (3.95, 0.0), (99.0, 0.0))
        for (t0, a0), (t1, a1) in zip(pts, pts[1:]):
            if t <= t1:
                return smooth(t, t0, t1, a0, a1)
        return 0.0
    tr = []
    run(lib, 8, climb(c), bumps=True, drive=lambda t: (0.4, 0.0, 0.0), track=tr)
    last = tr[-1]
    assert abs(last[1] - last[4]) < 0.01, last             # z returns to the truth within 1 cm
    assert abs((last[2] + last[5]) - last[3]) < 0.01, last  # no x/y error from the bump


@needs_cc
def test_level_floor_keeps_z_zero_and_xy_exactly_planar(lib):
    tr = []
    run(lib, 40, flat, bumps=True, bias=(0.4 * D, -0.3 * D), drive=tile_drive, track=tr)
    assert max(abs(r[1]) for r in tr) < 0.1 and abs(tr[-1][1]) < 0.01 * tr[-1][5]  # < 10 cm, final < 1 % of the path
    assert max(abs(r[2]) for r in tr) < 0.002          # horizontal correction: < 2 mm


@needs_cc
def test_quaternion_matches_zyx_euler(lib):
    q = (ctypes.c_float * 4)()
    lib.attitude_quaternion(0.0, 0.0, 0.0, q)
    assert list(q) == [1.0, 0.0, 0.0, 0.0]
    lib.attitude_quaternion(0.3, -0.2, 1.1, q)
    w, x, y, z = q
    assert abs(w * w + x * x + y * y + z * z - 1.0) < 1e-6
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(2 * (w * y - z * x))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    assert abs(roll - 0.3) < 1e-5 and abs(pitch + 0.2) < 1e-5 and abs(yaw - 1.1) < 1e-5


@needs_cc
def test_step_cost_is_bounded(lib):
    ns = lib.attitude_bench_ns(200000)
    print("attitude_step host ns/step:", ns)
    assert ns < 5000  # host; the ESP32 budget is 10 us (docs/DRIVERS.md)


def test_logic_is_allocation_free_and_isolated():
    text = (CORE / "attitude_logic.c").read_text()
    assert not re.search(r"\b(malloc|calloc|realloc|free|printf|sprintf|esp_|freertos|pvPort|vTask|memcpy)\b", text)
    assert "while" not in text and not re.search(r"\bfor\s*\(", text)  # bounded: straight-line code
    header = (CORE / "attitude_logic.h").read_text()
    assert "#include \"py/" not in header and "esp_" not in header


@needs_cc
@pytest.mark.parametrize("direction", [-1, 1])
def test_quaternion_stays_continuous_through_vertical_and_inversion(lib, direction):
    att = Att()
    dt = 0.01
    rate = direction * math.pi / 2
    lib.attitude_step(ctypes.byref(att), ctypes.byref(In(dt, 0, 0, 1)))
    previous = tuple(att.q)
    for step in range(1, 401):
        pitch = rate * dt * step
        inp = In(dt, 0, 0, 0, 0, rate)  # gyro-only during saturated or rejected acceleration
        lib.attitude_step(ctypes.byref(att), ctypes.byref(inp))
        assert math.hypot(*att.q) == pytest.approx(1, abs=1e-6)
        assert sum(a * b for a, b in zip(previous, att.q)) > 0.999
        assert att.q[:] == pytest.approx([math.cos(pitch / 2), 0, math.sin(pitch / 2), 0], abs=0.005)
        previous = tuple(att.q)


def test_wiring_guards():
    est = (CORE / "estimation.c").read_text()
    assert "attitude_step(" in est and "attitude_logic.h" in est
    mav = (CORE / "native_mavlink.c").read_text()
    assert "attitude_quaternion(" in mav and "openmbot_attitude_read()" in mav and "-z_up" in mav
    cmake = (CORE / "micropython.cmake").read_text()
    assert "attitude_logic.c" in cmake


if __name__ == "__main__":
    tmp = pathlib.Path(tempfile.mkdtemp()) / "att.so"
    subprocess.run([cc, "-O2", "-shared", "-fPIC", "-I", str(CORE), str(CORE / "attitude_logic.c"),
                    str(ROOT / "tests/attitude_bench.c"), "-o", str(tmp), "-lm"], check=True)
    L = ctypes.CDLL(str(tmp))
    L.attitude_reset.argtypes = [ctypes.POINTER(Att)]
    L.attitude_step.argtypes = [ctypes.POINTER(Att), ctypes.POINTER(In)]
    L.attitude_bench_ns.argtypes = [ctypes.c_long]
    L.attitude_bench_ns.restype = ctypes.c_double
    print("| scenario | raw RMS roll/pitch | raw peak | filtered RMS roll/pitch | filtered peak |")
    for name, args in (("(a) flat tile, bumps, driving", dict(truth=flat, bumps=True, bias=(0.4 * D, -0.3 * D), drive=tile_drive, s=40, skip=5)),
                       ("(b) slow 15 deg tilt and back", dict(truth=tilt_profile, bumps=True, bias=(0.3 * D, 0), drive=tile_drive, s=18, skip=3)),
                       ("(d) bias 0.8 deg/s, 120 s, last 30 s", dict(truth=flat, bias=(0.8 * D, -0.8 * D), s=120, skip=90)),
                       ("(e) constant-radius turn", dict(truth=flat, drive=lambda t: (0.4, 0.0, 2.0), s=30, skip=5))):
        rows = run(L, args["s"], args["truth"], bumps=args.get("bumps", False), bias=args.get("bias", (0, 0)), drive=args.get("drive"))
        rr, rp = rms_err(rows, args["skip"], 1, 5), rms_err(rows, args["skip"], 2, 6)
        fr, fp = rms_err(rows, args["skip"], 3, 5), rms_err(rows, args["skip"], 4, 6)
        print(f"| {name} | {rr[0]:.2f} / {rp[0]:.2f} deg | {max(rr[1], rp[1]):.1f} deg | {fr[0]:.2f} / {fp[0]:.2f} deg | {max(fr[1], fp[1]):.2f} deg |")
    print("ns/step host:", L.attitude_bench_ns(500000))
