"""Integration math and static guards for firmware/core/estimation.c (OPENMBOT_ESTIMATION).

The C integrate() step is extracted from the source and compiled with the host C compiler,
so the tests exercise the firmware code itself, not only a mirror.
"""
import ctypes
import math
import pathlib
import re
import shutil
import sys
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


def _compile(c_flags=()):
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        pytest.skip("no host C compiler")
    if sys.platform == "win32":
        pytest.skip("builds a POSIX shared library (-fPIC .so)")
    text = SOURCE.read_text()
    header = (ROOT / "firmware/core/estimation.h").read_text()
    fn = lambda name: re.search(r"static \w+ %s\(.*?\n}\n" % name, text, re.S).group(0)
    funcs = "\n".join(fn(n) for n in ("wheel_increments", "integrate", "clampf", "advance", "rest_step", "fusion_gyro_lost", "fuse_step"))
    consts = "\n".join(re.findall(r"#define (?:WHEEL_RADIUS_M|HALF_TRACK_M|DEG_TO_RAD|GYRO_BIAS_PRIOR_RPS|BIAS_CLAMP_RPS|REST_\w+|BIAS_TAU_S|FUSE_GYRO_WEIGHT|SLIP_\w+) .*", text))
    consts += "\n" + "\n".join(re.findall(r"#define GYRO_Z_SIGN .*", header))
    limits = re.search(r"enum \{\s*WAIT_MS.*?MAX_RATE_GAP_US = \d+,", text, re.S).group(0) + "};"
    fusion_t = re.search(r"typedef struct \{\s*bool gyro_valid;.*?\} openmbot_fusion_t;", header, re.S).group(0)
    source = f"""
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include "odometry_calibration.h"
typedef struct {{ bool valid, rate_valid; float x_m, y_m, yaw_rad, v_mps, w_rps;
  int64_t time_us, oldest_receipt_us; uint32_t pairs; }} openmbot_estimation_t;
{fusion_t}
{limits}
{consts}
{funcs}
void step(openmbot_estimation_t *s, int32_t l, int32_t r, int64_t dt) {{ integrate(s, l, r, dt); }}
void loop(openmbot_estimation_t *s, int32_t l, int32_t r, int64_t dt, long n) {{
  for (long i = 0; i < n; ++i) integrate(s, l, r, dt); }}
void fuse(openmbot_fusion_t *f, float ds, float dyaw_w, float dt, bool still, float gdt, float grate, float acc, float gxy) {{
  fuse_step(f, ds, dyaw_w, dt, still, gdt, grate, acc, gxy); }}
void lost(openmbot_fusion_t *f) {{ fusion_gyro_lost(f); }}
void rest(openmbot_fusion_t *f, float dt, float grate, float acc, float gxy) {{ rest_step(f, true, dt, grate, acc, gxy); }}
void fuse_loop(openmbot_fusion_t *f, long n) {{
  for (long i = 0; i < n; ++i) fuse_step(f, 0.002f, 0.01f, 0.04f, false, 0.04f, 0.2f, 1.0f, 0.001f); }}
"""
    tmp = pathlib.Path(pytest.importorskip("tempfile").mkdtemp())
    (tmp / "h.c").write_text(source)
    subprocess.run([cc, "-O2", "-shared", "-fPIC", "-I", str(ROOT / "firmware/core"), *c_flags,
                    "-o", str(tmp / "h.so"), str(tmp / "h.c"), "-lm"], check=True)
    lib = ctypes.CDLL(str(tmp / "h.so"))
    c = ctypes

    class State(c.Structure):
        _fields_ = [("valid", c.c_bool), ("rate_valid", c.c_bool), ("x", c.c_float),
                    ("y", c.c_float), ("yaw", c.c_float), ("v", c.c_float), ("w", c.c_float),
                    ("t", c.c_int64), ("o", c.c_int64), ("pairs", c.c_uint32)]

    class Fusion(c.Structure):
        _fields_ = [(n, c.c_bool) for n in ("gyro_valid", "gyro_fresh", "bias_valid", "stationary", "slip")] + [
            (n, c.c_float) for n in ("bias", "gx", "gy", "gyaw", "gw", "fx", "fy", "fyaw", "fw", "accel_g",
                                     "still_s", "still_rate_s", "rest_min", "rest_max")] + [("slip_pairs", c.c_uint8), ("hold", c.c_bool)]

    lib.step.argtypes = [c.POINTER(State), c.c_int32, c.c_int32, c.c_int64]
    lib.loop.argtypes = lib.step.argtypes + [c.c_long]
    lib.fuse.argtypes = [c.POINTER(Fusion)] + [c.c_float] * 2 + [c.c_float, c.c_bool] + [c.c_float] * 4
    lib.fuse_loop.argtypes = [c.POINTER(Fusion), c.c_long]
    lib.lost.argtypes = [c.POINTER(Fusion)]
    lib.rest.argtypes = [c.POINTER(Fusion)] + [c.c_float] * 4
    lib.State, lib.Fusion = State, Fusion
    return lib, State


def test_device_calibration_corrects_turn_without_rescaling_distance():
    nominal, state_type = _compile()
    calibrated, calibrated_state_type = _compile(
        ("-DOPENMBOT_ODOMETRY_TRACK_MM=116.6", "-DOPENMBOT_GYRO_YAW_SCALE=0.9596")
    )
    a, b = state_type(), calibrated_state_type()
    nominal.step(ctypes.byref(a), 12, 12, 40_000)
    calibrated.step(ctypes.byref(b), 12, 12, 40_000)
    assert b.x == pytest.approx(a.x)
    nominal.step(ctypes.byref(a), -30, 30, 40_000)
    calibrated.step(ctypes.byref(b), -30, 30, 40_000)
    assert b.yaw == pytest.approx(a.yaw * 112.0 / 116.6)
    f = calibrated.Fusion()
    f.bias = 0.08
    calibrated.fuse(ctypes.byref(f), 0.0, 0.0, 0.04, False, 0.04, 0.50, 1.0, 0.0)
    assert f.gyaw == pytest.approx((0.50 - 0.08) * 0.9596 * 0.04)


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


# ---- gyro-only / fused ----------------------------------------------------------------------
DT = 0.04
PRIOR = -0.177 * DEG


class Mirror:
    """Python mirror of fuse_step (kept line-for-line; test_c_fuse_matches_mirror pins them)."""

    def __init__(self):
        self.bias, self.valid, self.still_s, self.still_rate = PRIOR, False, 0.0, 0.0
        self.lo = self.hi = 0.0
        self.stationary = self.slip = False
        self.slip_pairs = 0
        self.g = [0.0, 0.0, 0.0]
        self.f = [0.0, 0.0, 0.0]

    def step(self, ds, dyaw_w, dt, still, gdt, grate, acc, gxy):
        have = gdt > 0
        dyaw_g = dyaw_w
        if have and dt > 0:
            quiet = still and abs(acc - 1) < 0.06 and abs(grate - self.bias) < 3 * DEG and gxy < 3 * DEG
            if quiet:
                if self.still_s <= 0:
                    self.lo = self.hi = acc
                else:
                    self.lo, self.hi = min(self.lo, acc), max(self.hi, acc)
                if self.hi - self.lo > 0.04:
                    self.still_s = self.still_rate = 0.0
                    self.lo = self.hi = acc
                self.still_s += dt
                self.still_rate += grate * dt
            else:
                self.still_s = self.still_rate = 0.0
            self.stationary = self.still_s > 1.0
            if self.stationary:
                if not self.valid:
                    cand = self.still_rate / self.still_s
                    if abs(cand) <= 5 * DEG:
                        self.bias, self.valid = cand, True
                    else:
                        self.still_s = self.still_rate = 0.0
                else:
                    k = 1.0 if dt >= 2.0 else dt / 2.0
                    self.bias = max(-5 * DEG, min(5 * DEG, self.bias + k * (grate - self.bias)))
        else:
            self.still_s = self.still_rate = 0.0
            self.stationary = False
        if have:
            rate = grate - self.bias
            dyaw_g = rate * gdt
            if dt > 0:
                if abs(dyaw_w / dt - rate) > 0.3 + 0.25 * abs(rate):
                    self.slip_pairs = min(255, self.slip_pairs + 1)
                elif self.slip_pairs > 0:
                    self.slip_pairs -= 1
                self.slip = self.slip_pairs >= 3 or (self.slip and self.slip_pairs > 0)
        weight = (1.0 if self.slip else 0.98) if have else 0.0
        dyaw_f = weight * dyaw_g + (1 - weight) * dyaw_w
        for pose, d in ((self.g, dyaw_g), (self.f, dyaw_f)):
            mid = pose[2] + 0.5 * d
            pose[0] += ds * math.cos(mid)
            pose[1] += ds * math.sin(mid)
            pose[2] += d


def drive(m, pairs, ds, dyaw_w, true_rate, bias_true, still=False, acc=1.0, noise=0.0, seed=1):
    import random
    rng = random.Random(seed)
    for _ in range(pairs):
        measured = true_rate + bias_true + rng.gauss(0, noise)
        m.step(ds, dyaw_w, DT, still, DT, measured, acc, 0.001)


def test_bias_estimated_at_rest_and_removed():
    m = Mirror()
    drive(m, 30, 0, 0, 0.0, 0.8 * DEG, still=True, noise=0.002)  # 1.2 s at rest
    assert m.stationary and m.valid
    assert m.bias == pytest.approx(0.8 * DEG, abs=0.003)
    m.g = [0.0, 0.0, 0.0]
    drive(m, 250, 0, 0, 0.0, 0.8 * DEG, still=True, noise=0.002)  # 10 s: gyro-only yaw stays put
    assert abs(m.g[2]) < 0.005


def test_bias_not_updated_while_moving_or_accel_not_at_rest():
    m = Mirror()
    drive(m, 30, 0, 0, 0.0, 0.8 * DEG, still=True)
    bias = m.bias
    drive(m, 50, 0, 0, 0.0, 3.0 * DEG, still=False)          # wheels move: no update
    assert m.bias == bias and not m.stationary
    drive(m, 50, 0, 0, 0.0, 2.0 * DEG, still=True, acc=1.2)  # accel says shaken
    assert m.bias == bias and not m.stationary
    drive(m, 50, 0, 0, 0.0, 6.0 * DEG, still=True, acc=1.0)  # gyro away from bias beyond the gate
    assert not m.stationary


def test_accel_variance_blocks_rest():
    m = Mirror()
    for i in range(60):
        m.step(0, 0, DT, True, DT, 0.0, 1.0 + (0.045 if i % 2 else -0.0), 0.001)
    assert not m.stationary or m.still_s < 1.5 and m.still_s > 0  # restarts, never accumulates


def test_gyro_straight_with_noise_beats_wheel_yaw_drift():
    # 2 m straight; wheels report a yaw drift (uneven wheels) of 0.02 rad/s, the gyro is truthful.
    m = Mirror()
    drive(m, 30, 0, 0, 0.0, 0.5 * DEG, still=True)       # calibrate bias
    m.g, m.f = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]          # (yaw before the bias is valid uses the prior)
    ds = 0.2 / 25
    drive(m, 50, ds, 0.02 * DT, 0.0, 0.5 * DEG, noise=0.003)
    assert abs(m.g[2]) < 0.02 and abs(m.g[1]) < 0.01     # heading holds, lateral error small
    wheel_yaw = 50 * 0.02 * DT
    assert abs(m.f[2]) < wheel_yaw * 0.1                # fused follows the gyro
    assert m.g[0] == pytest.approx(50 * ds, abs=0.01)


def test_spin_in_place_quarter_turn_gyro_and_fused():
    m = Mirror()
    drive(m, 30, 0, 0, 0.0, 0.0, still=True)
    rate = (math.pi / 2) / (25 * DT)
    drive(m, 25, 0, rate * DT, rate, 0.0)
    assert m.g[2] == pytest.approx(math.pi / 2, abs=0.03) and m.f[2] == pytest.approx(math.pi / 2, abs=0.03)
    assert not m.slip and m.g[2] > 0  # counter-clockwise positive


def test_slip_flag_and_fused_follows_gyro():
    m = Mirror()
    drive(m, 30, 0, 0, 0.0, 0.0, still=True)
    # wheels spin (0.8 rad/s of wheel yaw) while the chassis does not turn: stuck/slipping
    drive(m, 10, 0.0, 0.8 * DT, 0.0, 0.0)
    assert m.slip and abs(m.f[2]) < 0.01
    drive(m, 10, 0.0, 0.0, 0.0, 0.0)
    assert not m.slip


def test_c_fuse_matches_mirror():
    lib, _ = _compile()
    f, m = lib.Fusion(), Mirror()
    f.bias = PRIOR
    script = ([(0, 0, True, 1.0, 0.8 * DEG)] * 40 + [(0.008, 0.02 * DT, False, 1.0, 0.8 * DEG)] * 40
              + [(0, 0.8 * DT, False, 1.0, 0.8 * DEG)] * 8 + [(0, 0, True, 1.1, 0.8 * DEG)] * 5)
    for ds, dw, still, acc, grate in script:
        lib.fuse(ctypes.byref(f), ds, dw, DT, still, DT, grate, acc, 0.001)
        m.step(ds, dw, DT, still, DT, grate, acc, 0.001)
    assert f.bias == pytest.approx(m.bias, abs=1e-5) and f.bias_valid == m.valid
    assert (f.gx, f.gy, f.gyaw) == pytest.approx(tuple(m.g), abs=2e-4)
    assert (f.fx, f.fy, f.fyaw) == pytest.approx(tuple(m.f), abs=2e-4)
    assert f.slip == m.slip and f.stationary == m.stationary


def test_microbenchmark_fusion_step_cost():
    lib, _ = _compile()
    f = lib.Fusion()
    n = 2_000_000
    t0 = time.perf_counter()
    lib.fuse_loop(ctypes.byref(f), n)
    host_ns = (time.perf_counter() - t0) / n * 1e9
    print(f"fuse_step host-native: {host_ns:.1f} ns/step")
    assert host_ns * 1000 < 10_000_000  # 25 steps/s: a 1000x slower core is still < 10 ms/step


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
    assert "mp_obj_t gyro_only = mp_const_none, fused = mp_const_none" in text
    assert "if (f.gyro_valid)" in text and "STORE(MP_QSTR_gyro_only, gyro_only)" in text


def test_fusion_step_is_pure_float_math():
    text = _text()
    step = re.search(r"static void fuse_step\(.*?\n}\n", text, re.S).group(0)
    forbidden = r"\b(malloc|calloc|realloc|free|printf|ESP_LOG\w|mp_\w+|m_new\w*|heap_caps_\w+|xSemaphore\w+|vTask\w+|portENTER\w+)\s*\("
    assert not re.search(forbidden, step)
    task = re.search(r"static void estimate\(.*?\n}\n", text, re.S).group(0)
    assert "fuse_step(" in task and task.index("fuse_step(") < task.index("portENTER_CRITICAL")
    assert len(re.findall(r"portENTER_CRITICAL", task)) == 1 and "openmbot_imu_read()" in task


def test_imu_driver_static_guard():
    text = re.sub(r"//[^\n]*", "", re.sub(r"/\*.*?\*/", "", (ROOT / "firmware/core/drivers/imu.c").read_text(), flags=re.S))
    start = text.index("static void imu_task(")
    end = text.index("void openmbot_imu_start")
    loop = text[start:end]
    assert not re.search(r"\b(malloc|calloc|realloc|printf|ESP_LOG\w|mp_\w+|heap_caps_\w+|pvPortMalloc)\s*\(", loop)
    for body in re.findall(r"portENTER_CRITICAL\(&lock\);(.*?)portEXIT_CRITICAL\(&lock\);", text, re.S):
        assert len(body.strip().splitlines()) <= 3 and not re.search(r"\(.*i2c|vTask", body)
    assert "0x69" in text and "SoftI2C" not in text and "DMP" not in text
    assert "board_io_bus()" in text and "FIFO_EN, 0x78" in text.replace("REG_", "")
    assert "i2c_master_transmit_receive" in text  # batch reads, one transaction per burst


def test_history_record_is_64_bytes_with_fused():
    text = _text()
    assert '_Static_assert(sizeof(history_t) == 64' in SOURCE.read_text()
    assert "fx_m = fusion.fx_m" in text and "stationary" in text


def test_build_wiring():
    cmake = (ROOT / "firmware/core/micropython.cmake").read_text()
    assert "OPENMBOT_ESTIMATION" in cmake and "estimation.c" in cmake and "recording.c" in cmake
    # the QEMU profiles keep their own flags
    assert "OPENMBOT_SIM_ODOMETRY" in cmake and "OPENMBOT_SIM_RECORDING" in cmake
    mav = (ROOT / "firmware/core/native_mavlink.c").read_text()
    assert "mavlink_msg_odometry_pack(" in mav and "MAV_FRAME_LOCAL_FRD" in mav
    assert "mavlink_msg_scaled_imu_pack(" in mav and "mavlink_msg_attitude_pack(" in mav
    assert "schedule_t imu_stream = {IMU_FULL_US," in mav and "IMU_FULL_US = 40000" in mav and "use_fused" in mav
    assert "imu.c" in cmake and "OPENMBOT_IMU" in cmake
    assert "openmbot_mavlink_pose_ready();" in _text()
    assert "stamp <= *sent_stamp_us" in mav and "*sent_stamp_us = stamp" in mav
    assert mav.index("openmbot_mavlink_cmd_poll(now_us)") < mav.index("send_odometry(now_us, &pose_stamp_sent_us)")


def test_gyro_loss_holds_yaw_then_rest_remeasures_bias():
    lib, _ = _compile()
    f = lib.Fusion()
    f.bias = PRIOR
    for _ in range(60):  # healthy: wheels still, gyro at the bias, bias measured
        lib.fuse(ctypes.byref(f), 0, 0, DT, True, DT, -0.2 * DEG, 1.0, 0.001)
    assert f.bias_valid and f.gyro_fresh and not f.hold
    yaw = f.gyaw
    lib.lost(ctypes.byref(f))
    assert f.hold and not f.bias_valid
    # While held a (bogus) high rate must not be integrated; yaw follows the wheels.
    lib.fuse(ctypes.byref(f), 0, 0.001, DT, False, DT, 8.7, 1.0, 0.001)
    assert not f.gyro_fresh and f.gyaw == pytest.approx(yaw + 0.001, abs=1e-6)
    for _ in range(40):  # ~1.6 s at rest: bias re-measured, the gyro is trusted again
        lib.fuse(ctypes.byref(f), 0, 0, DT, True, DT, -0.2 * DEG, 1.0, 0.001)
    assert f.bias_valid and not f.hold and f.gyro_fresh
    assert f.bias == pytest.approx(-0.2 * DEG, abs=1e-4)


def test_bias_reestimated_from_accel_rest_alone_without_encoders():
    lib, _ = _compile()
    f = lib.Fusion()
    f.bias = PRIOR
    lib.lost(ctypes.byref(f))
    for _ in range(9):  # 0.9 s: not yet enough
        lib.rest(ctypes.byref(f), 0.1, 0.4 * DEG, 1.0, 0.001)
    assert not f.bias_valid and f.hold
    for _ in range(3):
        lib.rest(ctypes.byref(f), 0.1, 0.4 * DEG, 1.0, 0.001)
    assert f.bias_valid and not f.hold and f.stationary
    assert f.bias == pytest.approx(0.4 * DEG, abs=1e-4)


def test_accel_motion_blocks_encoderless_rest():
    lib, _ = _compile()
    f = lib.Fusion()
    f.bias = PRIOR
    lib.lost(ctypes.byref(f))
    for i in range(40):  # accel not at 1 g (being carried): no bias
        lib.rest(ctypes.byref(f), 0.1, 0.4 * DEG, 1.3 if i % 2 else 0.7, 0.001)
    assert not f.bias_valid and f.hold


def test_encoderless_rest_and_validity_wiring_static():
    text = _text()
    assert "idle_rest(&fusion, &idle_base, &idle_since_us, now)" in text
    assert "imu->gyro_bad != base->gyro_bad" in text and "fusion_gyro_lost(&fusion)" in text
    mav = (ROOT / "firmware/core/native_mavlink.c").read_text()
    assert "MAV_SYS_STATUS_SENSOR_3D_GYRO" in mav and "gyro_healthy()" in mav
    assert "const bool gyro_ok = imu.gyro_valid && !fusion.hold;" in mav
