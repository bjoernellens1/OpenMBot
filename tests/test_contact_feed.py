"""Firmware wiring of the passive IMU contact detector (docs/CONTACT.md "Firmware wiring"): the feed (contact_feed.c) on the host with
raw chip counts, the seqlocks, the per-sample cost, and static guards on the hook in drivers/imu.c and on the estimator/motion plumbing."""

import ctypes
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware" / "core"
STRICT = ["-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", "-D_POSIX_C_SOURCE=200809L"]


class Wire(ctypes.Structure):
    _fields_ = [("seq", ctypes.c_uint32), ("time_us", ctypes.c_int64), ("detect_us", ctypes.c_int64), ("direction", ctypes.c_uint8),
                ("sonar_state", ctypes.c_uint8), ("flags", ctypes.c_uint8)] + [
        (n, ctypes.c_float) for n in ("peak_decel", "jerk", "dv", "confidence", "sonar_range", "speed")]


class FeedStats(ctypes.Structure):
    _fields_ = [(n, ctypes.c_uint32) for n in ("samples", "skipped_no_up", "resyncs", "ctx_misses", "clipped")]


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    gcc = shutil.which("gcc")
    if gcc is None:
        pytest.skip("no gcc")
    out = tmp_path_factory.mktemp("feed") / "feed.so"
    subprocess.run([gcc, *STRICT, "-DCONTACT_FEED_TEST", "-shared", "-fPIC", "-I", str(CORE), "-o", str(out), str(ROOT / "tests/contact_feed_host.c"),
                    str(CORE / "contact_feed.c"), str(CORE / "contact_capture.c"), str(CORE / "contact_logic.c"), "-lpthread"], check=True, capture_output=True)
    lib = ctypes.CDLL(str(out))
    lib.h_ctx.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_int64, ctypes.c_float, ctypes.c_int64, ctypes.c_float]
    lib.h_begin.argtypes = [ctypes.c_int64, ctypes.c_int32, ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_uint32]
    lib.h_sample.argtypes = [ctypes.c_int] * 4
    lib.h_event.argtypes = [ctypes.POINTER(Wire)]
    lib.h_stats.argtypes = [ctypes.POINTER(FeedStats)]
    lib.h_stress.argtypes = [ctypes.c_long, ctypes.POINTER(ctypes.c_long)]
    lib.h_stress.restype = ctypes.c_long
    lib.h_bench_ns.argtypes = [ctypes.c_long, ctypes.c_long]
    lib.h_bench_ns.restype = ctypes.c_double
    assert lib.h_event_size() == ctypes.sizeof(Wire) and lib.h_stats_size() == ctypes.sizeof(FeedStats)
    return lib


LSB = 16384.0          # +/-2 g counts per g
G = 9.80665


def counts(ms2, lsb=LSB):
    return int(round(ms2 / G * lsb))


def drive(lib, seconds, *, start_us, pulse_at=None, pulse_ms2=-6.0, pulse_samples=8, lsb=LSB, up_valid=1, sonar=(1.0, 1),
          cmd=300, period_ns=5_000_000, v=0.3):
    """Feed `seconds` of straight driving at v in bursts of 4 samples (a 20 ms FIFO poll); a deceleration pulse at sample `pulse_at`."""
    t = start_us
    n = int(seconds * 200)
    for i in range(0, n, 4):
        newest = t + 4 * 5000 - 5000
        lib.h_ctx(up_valid, 1, v, 0.0, newest, sonar[0], newest - 20_000 if sonar[1] else 0, 0.0)
        lib.h_begin(newest, period_ns, 4, lsb, 65.5, cmd)
        for k in range(4):
            j = i + k
            hit = pulse_at is not None and pulse_at <= j < pulse_at + pulse_samples
            lib.h_sample(counts(pulse_ms2 if hit else 0.0, lsb), 0, counts(G, lsb), 0)
        t += 20_000
    return t


def test_a_frontal_hit_through_the_feed_makes_one_event(lib):
    lib.h_init()
    end = drive(lib, 2.0, start_us=10_000_000, pulse_at=300)
    e = Wire()
    assert lib.h_event(ctypes.byref(e)) == 1
    assert e.seq == 1 and e.direction == 1                       # FRONT
    assert e.sonar_state == 3 and abs(e.sonar_range - 1.0) < 1e-3  # FAR: the sonar saw something at 1 m, the robot hit anyway
    assert 5.0 < e.peak_decel < 6.5 and e.dv >= 0.14 and abs(e.speed - 0.3) < 0.02
    assert e.flags == 0
    # the onset is on the sample clock: within one sample of the true pulse start (sample 300 = 1.5 s after the first sample)
    first = 10_000_000
    assert abs(e.time_us - (first + 300 * 5000)) <= 10_000, e.time_us - (first + 300 * 5000)
    s = FeedStats()
    lib.h_stats(ctypes.byref(s))
    assert s.samples == 400 and s.skipped_no_up == 0 and s.resyncs == 0 and s.ctx_misses == 0 and s.clipped == 0
    # a second contact later is the second event (seq counts up by one)
    drive(lib, 1.0, start_us=end, pulse_at=100)
    lib.h_event(ctypes.byref(e))
    assert e.seq == 2


def test_no_event_without_a_valid_attitude_or_a_travel_direction(lib):
    lib.h_init()
    drive(lib, 2.0, start_us=10_000_000, pulse_at=300, up_valid=0)
    e = Wire()
    assert lib.h_event(ctypes.byref(e)) == 0
    s = FeedStats()
    lib.h_stats(ctypes.byref(s))
    assert s.skipped_no_up == s.samples == 400
    lib.h_init()
    drive(lib, 2.0, start_us=10_000_000, pulse_at=300, v=0.0)    # standing still: nothing to hit
    assert lib.h_event(ctypes.byref(e)) == 0


def test_a_command_that_stops_the_robot_explains_the_deceleration(lib):
    lib.h_init()
    # same pulse, but the command dropped to zero 100 ms before: braking, not a contact
    t = drive(lib, 1.4, start_us=10_000_000)
    t = drive(lib, 0.1, start_us=t, cmd=0)
    drive(lib, 0.5, start_us=t, cmd=0, pulse_at=0)
    assert lib.h_event(ctypes.byref(Wire())) == 0


def test_clock_jump_resets_the_detector_and_is_counted(lib):
    lib.h_init()
    t = drive(lib, 1.0, start_us=10_000_000)
    drive(lib, 1.0, start_us=t + 400_000)                       # 400 ms of samples lost
    s = FeedStats()
    lib.h_stats(ctypes.byref(s))
    assert s.resyncs == 1


def test_clipped_samples_set_the_flag_and_the_range_follows_the_chip_scale(lib):
    lib.h_init()
    # a wall stop at +/-2 g: two samples at the full-scale code
    t = drive(lib, 1.5, start_us=10_000_000)
    lib.h_ctx(1, 1, 0.3, 0.0, t, 1.0, t, 0.0)
    lib.h_begin(t + 15_000, 5_000_000, 4, LSB, 65.5, 300)
    for a in (-32768, -32768, -20000, -12000):
        lib.h_sample(a, 0, counts(G), 0)
    lib.h_ctx(1, 1, 0.3, 0.0, t, 1.0, t, 0.0)
    lib.h_begin(t + 35_000, 5_000_000, 4, LSB, 65.5, 300)
    for a in (-9000, -6000, -3000, 0):
        lib.h_sample(a, 0, counts(G), 0)
    e = Wire()
    assert lib.h_event(ctypes.byref(e)) == 1 and e.flags & 1
    s = FeedStats()
    lib.h_stats(ctypes.byref(s))
    assert s.clipped == 2
    # the same acceleration at +/-8 g (4096 counts per g) is not clipped and is detected without the flag
    lib.h_init()
    t = drive(lib, 1.5, start_us=10_000_000, lsb=4096.0)
    lib.h_ctx(1, 1, 0.3, 0.0, t, 1.0, t, 0.0)
    lib.h_begin(t + 15_000, 5_000_000, 4, 4096.0, 65.5, 300)
    for ms2 in (-30.0, -30.0, -20.0, -12.0):
        lib.h_sample(counts(ms2, 4096.0), 0, counts(G, 4096.0), 0)
    lib.h_begin(t + 35_000, 5_000_000, 4, 4096.0, 65.5, 300)
    for ms2 in (-9.0, -6.0, -3.0, 0.0):
        lib.h_sample(counts(ms2, 4096.0), 0, counts(G, 4096.0), 0)
    assert lib.h_event(ctypes.byref(e)) == 1 and e.flags & 1 == 0 and e.peak_decel > 15


def test_context_seqlock_never_returns_a_torn_record(lib):
    torn = ctypes.c_long(0)
    ok = lib.h_stress(300_000, ctypes.byref(torn))
    assert ok > 100 and torn.value == 0


# -- performance pass ----------------------------------------------------------------------------------------------------------------
def test_per_sample_cost_is_pinned(lib):
    idle = min(lib.h_bench_ns(400_000, 0) for _ in range(5))
    busy = min(lib.h_bench_ns(400_000, 20) for _ in range(5))
    print(f"per-sample feed path: idle {idle:.1f} ns, busy {busy:.1f} ns")
    assert idle < 600 and busy < 900, (idle, busy)   # about 20 ns on a desktop core; the bound catches a structural regression


def _code(path):
    return re.sub(r"//[^\n]*|/\*.*?\*/", "", Path(path).read_text(), flags=re.S)


FORBIDDEN = (r"\b(malloc|calloc|realloc|free|heap_caps_\w+|printf|fprintf|snprintf|puts|ESP_LOG\w*|ets_printf|vTask\w*|xTask\w*|xQueue\w*|"
             r"xSemaphore\w*|xEventGroup\w*|portENTER\w*|portEXIT\w*|taskENTER\w*|usleep|sleep|delay\w*|mp_\w+|esp_timer\w*|sinf|cosf|tanf|expf|"
             r"logf|powf|sqrtf|atan2f|acosf|fmodf|memcpy|memmove|memset|i2c_\w+|read_regs|write_reg|read_raw|fifo_\w+|lock\w*)\s*\(")


def test_imu_hook_and_the_per_sample_path_call_nothing_forbidden():
    imu = (CORE / "drivers/imu.c").read_text()
    blocks = re.findall(r"#if OPENMBOT_CONTACT\n(.*?)#endif", imu, re.S)
    assert len(blocks) == 7, "include, read-only diagnostics, FIFO begin and sample hooks, the direct hook, the cycle counter, the capture storage"
    hook = re.sub(r"//[^\n]*", "", "\n".join(blocks[2:5]))
    calls = set(re.findall(r"\b([A-Za-z_]\w*)\s*\(", hook))
    assert calls == {"contact_feed_begin", "contact_feed_sample", "contact_feed_direct_sample", "openmbot_motion_command_word"}, calls
    assert not re.search(FORBIDDEN, hook)
    feed = _code(CORE / "contact_feed.c")
    for fn in ("contact_feed_begin", "contact_feed_sample", "contact_feed_direct_sample"):
        body = feed[feed.index(f"void {fn}("):]
        body = body[:body.index("\n}\n")]
        assert not re.search(FORBIDDEN, body), (fn, re.search(FORBIDDEN, body).group(0))
        assert not re.search(r"\b(for|while|do)\b", body.replace("for (int", "FOR")) or fn == "contact_feed_begin"
    sample = feed[feed.index("void contact_feed_sample("):]
    sample = sample[:sample.index("\n}\n")]
    assert not re.search(r"\b(for|while)\b", sample) and set(re.findall(r"\b([a-z_]\w*)\s*\(", sample)) <= {"contact_feed_sample", "rate_note", "feed_one", "if", "sizeof"}
    one = feed[feed.index("static void feed_one("):]
    one = one[:one.index("\n}\n")]
    assert not re.search(r"\b(for|while)\b", one) and set(re.findall(r"\b([a-z_]\w*)\s*\(", one)) <= {"feed_one", "contact_step", "publish_event", "contact_capture_push", "if", "sizeof"}
    # the whole file: no allocation, logging, blocking or ESP-IDF include; init is the only memset user
    assert not re.search(FORBIDDEN.replace("|memset", ""), feed.replace("memset(", "MEMSET("))
    assert sorted(re.findall(r'#include\s+[<"]([^>"]+)[>"]', feed)) == ["contact_capture.h", "contact_feed.h", "string.h"]
    assert feed.count("memset(") == 4 and "contact_feed_init" in feed[:feed.index("memset(") + 200]


def test_default_build_does_not_compile_the_wiring():
    cmake = (CORE / "micropython.cmake").read_text()
    marker = cmake.index("# Opt-in passive IMU contact detector")
    assert "contact" not in cmake[:marker].lower()
    assert "contact_feed.c" in cmake[marker:] and "contact_logic.c" in cmake[marker:]
    # every mention of the feature in a firmware C file is inside an `#if OPENMBOT_CONTACT` region (or the detector/feed themselves)
    for path in CORE.rglob("*.[ch]"):
        if path.name.startswith(("contact_", "mavlink_msg_openmbot_contact")):
            continue
        depth, kept = [], []
        for line in path.read_text(errors="ignore").splitlines():
            s = line.strip()
            if re.match(r"#\s*if", s):
                depth.append(bool(re.match(r"#\s*if\s+OPENMBOT_CONTACT\b", s)))
            elif re.match(r"#\s*endif", s) and depth:
                depth.pop()
            elif not any(depth) and re.search(r"contact", line, re.I) and not s.startswith(("//", "/*", "*")):
                kept.append(line)
        assert not kept, (path.name, kept)


def test_capture_adds_a_bounded_cost_per_sample(lib):
    base = min(lib.h_bench_ns(400_000, 20) for _ in range(5))
    with_capture = min(lib.h_bench_ns(400_000, -20) for _ in range(5))
    print(f"per-sample feed path with the capture ring attached: {with_capture:.1f} ns (without {base:.1f} ns)")
    assert with_capture < 1200, with_capture
