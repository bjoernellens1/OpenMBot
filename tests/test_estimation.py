"""Integration math and static guards for firmware/core/estimation.c (OPENMBOT_ESTIMATION).

The C integrate() step is extracted from the source and compiled with the host C compiler,
so the tests exercise the firmware code itself, not only a mirror.
"""
import ctypes
import math
import pathlib
import re
import shutil
import subprocess
import time

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
SOURCE = ROOT / "firmware/core/estimation.c"
R = 0.0325
B = 0.056
DEG = math.pi / 180


def _text():
    text = SOURCE.read_text()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def mirror(state, left_deg, right_deg, dt_us):
    """Python mirror of integrate(): (x, y, yaw) -> (x, y, yaw, v, w)."""
    x, y, yaw = state
    dl, dr = left_deg * DEG * R, right_deg * DEG * R
    ds, dyaw = 0.5 * (dl + dr), (dr - dl) / (2 * B)
    mid = yaw + 0.5 * dyaw
    return x + ds * math.cos(mid), y + ds * math.sin(mid), yaw + dyaw, ds / (dt_us * 1e-6), dyaw / (dt_us * 1e-6)


def run_mirror(steps, dt_us=40000):
    s = (0.0, 0.0, 0.0)
    out = None
    for left, right in steps:
        out = mirror(s, left, right, dt_us)
        s = out[:3]
    return out


def test_straight_one_metre():
    deg = 1.0 / R / DEG
    x, y, yaw, v, w = run_mirror([(deg / 25, deg / 25)] * 25)
    assert x == pytest.approx(1.0, abs=1e-9) and y == pytest.approx(0, abs=1e-9) and yaw == 0
    assert v == pytest.approx(1.0 / 25 / 0.04) and w == 0


def test_spin_in_place_quarter_turn():
    # Opposite wheels: yaw = (dr - dl) / track; a quarter turn needs arc 2*B*pi/2 per... total wheel arc.
    arc = B * math.pi / 2
    deg = arc / R / DEG
    x, y, yaw, v, w = run_mirror([(-deg / 10, deg / 10)] * 10)
    assert yaw == pytest.approx(math.pi / 2, abs=1e-9)
    assert x == pytest.approx(0, abs=1e-12) and y == pytest.approx(0, abs=1e-12) and v == pytest.approx(0, abs=1e-12)
    assert w > 0  # counter-clockwise positive


def test_arc_quarter_circle_radius_half_metre():
    radius = 0.5
    sweep = math.pi / 2
    left = (radius - B) * sweep
    right = (radius + B) * sweep
    n = 200
    x, y, yaw, v, w = run_mirror([(left / R / DEG / n, right / R / DEG / n)] * n)
    assert yaw == pytest.approx(sweep, abs=1e-9)
    assert x == pytest.approx(radius * math.sin(sweep), abs=1e-4)
    assert y == pytest.approx(radius * (1 - math.cos(sweep)), abs=1e-4)


def _compile():
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        pytest.skip("no host C compiler")
    text = SOURCE.read_text()
    func = re.search(r"static void integrate\(.*?\n}\n", text, re.S).group(0)
    consts = "\n".join(re.findall(r"#define (?:WHEEL_RADIUS_M|HALF_TRACK_M|DEG_TO_RAD) .*", text))
    limits = re.search(r"enum \{\s*POLL_MS.*?MAX_RATE_GAP_US = \d+,", text, re.S).group(0) + "};"
    source = f"""
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
typedef struct {{ bool valid, rate_valid; float x_m, y_m, yaw_rad, v_mps, w_rps;
  int64_t time_us, oldest_receipt_us; uint32_t pairs; }} openmbot_estimation_t;
{limits}
{consts}
{func}
void step(openmbot_estimation_t *s, int32_t l, int32_t r, int64_t dt) {{ integrate(s, l, r, dt); }}
void loop(openmbot_estimation_t *s, int32_t l, int32_t r, int64_t dt, long n) {{
  for (long i = 0; i < n; ++i) integrate(s, l, r, dt); }}
"""
    tmp = pathlib.Path(pytest.importorskip("tempfile").mkdtemp())
    (tmp / "h.c").write_text(source)
    subprocess.run([cc, "-O2", "-shared", "-fPIC", "-o", str(tmp / "h.so"), str(tmp / "h.c"), "-lm"], check=True)
    lib = ctypes.CDLL(str(tmp / "h.so"))

    class State(ctypes.Structure):
        _fields_ = [("valid", ctypes.c_bool), ("rate_valid", ctypes.c_bool), ("x", ctypes.c_float),
                    ("y", ctypes.c_float), ("yaw", ctypes.c_float), ("v", ctypes.c_float), ("w", ctypes.c_float),
                    ("t", ctypes.c_int64), ("o", ctypes.c_int64), ("pairs", ctypes.c_uint32)]

    lib.step.argtypes = [ctypes.POINTER(State), ctypes.c_int32, ctypes.c_int32, ctypes.c_int64]
    lib.loop.argtypes = lib.step.argtypes + [ctypes.c_long]
    return lib, State


def test_c_step_matches_mirror():
    lib, State = _compile()
    s = State()
    steps = [(10, 10)] * 20 + [(-6, 6)] * 20 + [(12, 5)] * 40
    for left, right in steps:
        lib.step(ctypes.byref(s), left, right, 40000)
    x, y, yaw, v, w = run_mirror(steps)
    assert (s.x, s.y, s.yaw) == pytest.approx((x, y, yaw), abs=2e-4)
    assert (s.v, s.w) == pytest.approx((v, w), rel=1e-4)
    assert s.rate_valid
    lib.step(ctypes.byref(s), 5, 5, 400000)  # gap: pose advances, rates withheld
    assert not s.rate_valid and s.v == 0 and s.w == 0


def test_microbenchmark_step_cost():
    lib, State = _compile()
    s = State()
    n = 2_000_000
    t0 = time.perf_counter()
    lib.loop(ctypes.byref(s), 3, 4, 40000, n)
    host_ns = (time.perf_counter() - t0) / n * 1e9
    print(f"integrate step host-native: {host_ns:.1f} ns/step")
    # 25 steps/s on the robot: even a 1000x slower core stays far below one poll period.
    assert host_ns * 1000 < 10_000_000


def test_counter_wrap_is_modular():
    text = _text()
    assert "(uint32_t)wheels[0].wire_value - (uint32_t)last_deg[0]" in text
    assert (int((0x7FFFFFF0 + 0x20) & 0xFFFFFFFF) - 0x7FFFFFF0) == 0x20  # sanity of the mirror idea


def test_tick_path_has_no_allocation_or_printing():
    text = _text()
    task = re.search(r"static void estimate\(.*?\n}\n", text, re.S).group(0)
    step = re.search(r"static void integrate\(.*?\n}\n", text, re.S).group(0)
    forbidden = r"\b(malloc|calloc|realloc|free|printf|ESP_LOG\w|mp_printf|m_new\w*|heap_caps_\w+|mp_obj_new\w*)\s*\("
    assert not re.search(forbidden, task) and not re.search(forbidden, step)
    assert "heap_caps_malloc(" in text  # one-time history allocation in start only


def test_critical_sections_hold_no_float_math():
    text = _text()
    for body in re.findall(r"portENTER_CRITICAL\(&lock\);(.*?)portEXIT_CRITICAL\(&lock\);", text, re.S):
        assert not re.search(r"\b(sinf|cosf|sin|cos|sqrtf|mp_\w+)\s*\(", body)
        assert len(body.strip().splitlines()) <= 8
    task = re.search(r"static void estimate\(.*?\n}\n", text, re.S).group(0)
    assert len(re.findall(r"portENTER_CRITICAL", task)) == 1
    assert "integrate(&next" in task and task.index("integrate(&next") < task.index("portENTER_CRITICAL")


def test_unavailable_estimates_are_not_faked():
    text = _text()
    assert re.search(r"STORE\(MP_QSTR_gyro_only, mp_const_none\)", text)
    assert re.search(r"STORE\(MP_QSTR_fused, mp_const_none\)", text)


def test_build_wiring():
    cmake = (ROOT / "firmware/core/micropython.cmake").read_text()
    assert "OPENMBOT_ESTIMATION" in cmake and "estimation.c" in cmake and "recording.c" in cmake
    # the QEMU profiles keep their own flags
    assert "OPENMBOT_SIM_ODOMETRY" in cmake and "OPENMBOT_SIM_RECORDING" in cmake
    mav = (ROOT / "firmware/core/native_mavlink.c").read_text()
    assert "mavlink_msg_odometry_pack(" in mav and "MAV_FRAME_LOCAL_FRD" in mav
    assert "schedule_t odometry = {50000," in mav
