"""Wheel stall rule of the motion authority (firmware/core/motion_stall.h, host-compiled) against the
encoder sample stream the pipelined mBuild engine produces: one reply per wheel every 20 ms (right wheel
10 ms behind the left), receipt_us = read time, occasional misses, the shield spinning up from standstill."""
import ctypes
import math
import pathlib
import random
import shutil
import subprocess

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"

pytestmark = pytest.mark.skipif(not shutil.which("cc"), reason="needs a host C compiler")

WRAPPER = """
#include "motion_stall.h"
static stall_watch_t w;
void sw_start(int32_t v, int64_t r, int64_t now, int sign) { stall_start(&w, v, r, now, (int8_t)sign); }
int sw_update(int32_t v, int64_t r, int64_t now) { return stall_update(&w, v, r, now); }
int sw_moved(void) { return w.moved; }
"""

WHEEL_DEG_S = 0.12 / 0.0325 * 180 / math.pi  # 0.12 m/s at the nominal 32.5 mm wheel radius


def _build(tmp, name, flags=()):
    src = tmp / f"{name}.c"
    src.write_text(WRAPPER)
    lib = tmp / f"{name}.so"
    subprocess.run(["cc", "-O1", "-Wall", "-Werror", "-shared", "-fPIC", f"-I{CORE}", *flags, str(src), "-o", str(lib)],
                   check=True)
    dll = ctypes.CDLL(str(lib))
    dll.sw_start.argtypes = [ctypes.c_int32, ctypes.c_int64, ctypes.c_int64, ctypes.c_int]
    dll.sw_update.argtypes = [ctypes.c_int32, ctypes.c_int64, ctypes.c_int64]
    return dll


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    return _build(tmp_path_factory.mktemp("stall"), "real")


@pytest.fixture(scope="module")
def lib_no_grace(tmp_path_factory):
    return _build(tmp_path_factory.mktemp("stall0"), "nograce", ["-DSTALL_START_TIMEOUT_US=220000"])


def angle(t_s, spin_up_s, ramp_s, rate_deg_s, stop_at_s=None):
    """Integer degrees of a wheel that starts after spin_up_s, ramps over ramp_s and optionally stops."""
    if stop_at_s is not None:
        t_s = min(t_s, stop_at_s)
    t = t_s - spin_up_s
    if t <= 0:
        return 0
    if t < ramp_s:
        return int(rate_deg_s * t * t / (2 * ramp_s))
    return int(rate_deg_s * (t - ramp_s / 2))


def samples(wheel, spin_up_s, ramp_s, sign, stop_at_s=None, miss=0.05, seed=1, offset_us=0, duration_s=4.0):
    """(receipt_us, wire_value) as published by the engine: a reply every 20 ms after the reply before it, a miss
    (no sample) costs 40 ms, receipt_us is the read time (monotonic), the value is the angle at the request."""
    rnd = random.Random(seed + wheel)
    out, t = [], 0.003 + offset_us / 1e6
    while t < duration_s:
        if rnd.random() < miss:
            t += 0.040
            continue
        latency = rnd.uniform(0.001, 0.004)
        deg = angle(t + latency / 2, spin_up_s, ramp_s, WHEEL_DEG_S, stop_at_s)
        out.append((int((t + latency) * 1e6), sign * deg))
        t += 0.020
    return out


def first_stall(tmp_path, flags, streams, signs, duration_s=4.0):
    libs = [_build(tmp_path, f"w{i}{abs(hash(tuple(flags)))}", flags) for i in range(2)]
    for dll, sign, stream in zip(libs, signs, streams):
        dll.sw_start(0, 0, 0, sign)
    idx = [0, 0]
    latest = [(0, 0), (0, 0)]
    t_us = 0
    while t_us < duration_s * 1e6:
        t_us += 10000
        for i in range(2):
            while idx[i] < len(streams[i]) and streams[i][idx[i]][0] <= t_us:
                latest[i] = streams[i][idx[i]]
                idx[i] += 1
            if libs[i].sw_update(latest[i][1], latest[i][0], t_us):
                return t_us / 1e6
    return None


@pytest.mark.parametrize("sign", [1, -1])
def test_no_false_stall_at_0_12_m_s_with_the_engine_stream(tmp_path, sign):
    # Measured spin-up of 130 ms and more; give the shield a slow 200 ms start plus a 100 ms ramp, the right wheel
    # delayed by half a period, 5 % misses. Reverse drive: both wheels count down (right already negated by decode).
    streams = [samples(0, 0.20, 0.10, sign), samples(1, 0.20, 0.10, sign, offset_us=10000)]
    assert first_stall(tmp_path, [], streams, [sign, sign]) is None


def test_cold_start_would_stall_without_the_start_allowance(tmp_path):
    streams = [samples(0, 0.20, 0.10, 1), samples(1, 0.20, 0.10, 1, offset_us=10000)]
    stalled = first_stall(tmp_path, ["-DSTALL_START_TIMEOUT_US=220000"], streams, [1, 1])
    assert stalled is not None and 0.21 < stalled < 0.30  # the regression: disarmed before the wheel was seen to move


def test_running_wheel_that_stops_is_a_true_stall(tmp_path):
    streams = [samples(0, 0.15, 0.05, 1), samples(1, 0.15, 0.05, 1, stop_at_s=1.5, offset_us=10000)]
    stalled = first_stall(tmp_path, [], streams, [1, 1])
    assert stalled is not None and 1.5 + 0.22 <= stalled <= 1.5 + 0.22 + 0.06  # running timeout, 10 ms tick, one sample step


def test_wheel_that_never_moves_stalls_after_the_start_allowance(tmp_path):
    streams = [samples(0, 0.15, 0.05, 1), samples(1, 0.15, 0.05, 1, stop_at_s=0.0, offset_us=10000)]
    stalled = first_stall(tmp_path, [], streams, [1, 1])
    assert stalled is not None and 0.45 <= stalled <= 0.47


def test_wrong_direction_and_unordered_receipts_are_no_progress(lib):
    lib.sw_start(1000, 100_000, 100_000, 1)
    assert lib.sw_update(900, 150_000, 160_000) == 0     # backwards
    assert lib.sw_update(1500, 90_000, 170_000) == 0     # forwards, but receipted before the baseline: ignored
    assert lib.sw_moved() == 0
    assert lib.sw_update(1010, 180_000, 190_000) == 0 and lib.sw_moved() == 1   # real progress
    assert lib.sw_update(1010, 400_000, 180_000 + 219_000) == 0                 # running timeout not yet reached
    assert lib.sw_update(1010, 410_000, 180_000 + 221_000) == 1                 # 220 ms without progress


def test_progress_survives_the_modulo_2_32_wrap(lib):
    lib.sw_start(2**31 - 5, 1000, 1000, 1)
    assert lib.sw_update(-(2**31) + 10, 21000, 22000) == 0 and lib.sw_moved() == 1


def test_unmonitored_wheel_never_stalls(lib):
    lib.sw_start(0, 0, 0, 0)
    assert lib.sw_update(0, 5, 10_000_000) == 0
