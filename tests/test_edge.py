"""Edge / cliff guard (firmware/core/edge_logic.c): host-compiled scenarios from openmbot/sim_edge.py, the
stopping margins that docs/EDGE.md quotes, false-stop checks, wiring and static guards, a micro-benchmark.
`python3 tests/test_edge.py` prints the margin table."""
import ctypes
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
CORE = ROOT / "firmware/core"
cc = shutil.which("cc") or shutil.which("gcc")
needs_cc = pytest.mark.skipif(cc is None, reason="no C compiler")

from openmbot import sim_edge  # noqa: E402


def build():
    out = pathlib.Path(tempfile.mkdtemp()) / "edge.so"
    subprocess.run([cc, "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC", "-I", str(CORE), str(CORE / "edge_logic.c"),
                    str(ROOT / "tests/edge_bench.c"), "-o", str(out), "-lm"], check=True, timeout=60)
    lib = ctypes.CDLL(str(out))
    lib.eb_new.restype = ctypes.c_void_p
    lib.eb_new.argtypes = [ctypes.c_int, ctypes.c_int]
    lib.eb_free.argtypes = [ctypes.c_void_p]
    lib.eb_step.restype = ctypes.c_int
    lib.eb_step.argtypes = [ctypes.c_void_p, ctypes.c_longlong, ctypes.c_int, ctypes.c_char_p, ctypes.c_int,
                            ctypes.c_float, ctypes.c_float, ctypes.c_int, ctypes.c_float, ctypes.c_int,
                            ctypes.c_float, ctypes.c_int, ctypes.c_float]
    lib.eb_blocked.argtypes = [ctypes.c_void_p]
    lib.eb_armed.argtypes = [ctypes.c_void_p]
    lib.eb_override.argtypes = [ctypes.c_void_p, ctypes.c_longlong]
    lib.eb_counts.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint)]
    lib.eb_bench_ns.restype = ctypes.c_double
    lib.eb_bench_ns.argtypes = [ctypes.c_long]
    return lib


class EdgeGuard:
    """ctypes wrapper with the interface sim_edge expects."""

    def __init__(self, lib, sensitivity=1, enabled=True):
        self.lib, self.p = lib, lib.eb_new(int(enabled), sensitivity)

    def __del__(self):
        self.lib.eb_free(self.p)

    def step(self, now_us, *, color_valid, color, pose_valid, pitch, rate, accel_valid, accel, v_valid, v, driving, cmd_linear):
        return self.lib.eb_step(self.p, now_us, color_valid, bytes(color), pose_valid, pitch, rate, accel_valid, accel,
                                v_valid, v, driving, cmd_linear)

    def forward_blocked(self):
        return bool(self.lib.eb_blocked(self.p))

    def armed(self):
        return bool(self.lib.eb_armed(self.p))

    def override(self, until_us):
        self.lib.eb_override(self.p, until_us)

    def counts(self):
        out = (ctypes.c_uint * 3)()
        self.lib.eb_counts(self.p, out)
        return tuple(out)


@pytest.fixture(scope="module")
def lib():
    if cc is None:
        pytest.skip("no C compiler")
    return build()


SPEEDS = (0.10, 0.15, 0.20, 0.25, 0.30, 0.40)
PHASES = (0.0, 0.25, 0.5, 0.75, 0.97)   # where the colour module's sampling instant falls (worst case last)


def run(lib, scenario, speed, *, sens=1, lag=sim_edge.SHIELD_LAG_S, phase=0.0, seed=1, period=sim_edge.COLOR_PERIOD_S):
    guard = EdgeGuard(lib, sens)
    r = sim_edge.EdgeRun(scenario, guard, speed, lag_s=lag, color_phase=phase, seed=seed, color_period_s=period)
    # Warm start: the robot has been driving on the floor for 0.6 m, so the floor baseline exists.
    return guard, r, r.run()


def worst_margin(lib, speed, *, lag=sim_edge.SHIELD_LAG_S, sens=1, angle=0.0, period=sim_edge.COLOR_PERIOD_S):
    worst = None
    for phase in PHASES:
        for seed in (1, 2, 3):
            _, _, res = run(lib, sim_edge.table_edge(angle_deg=angle), speed, sens=sens, lag=lag, phase=phase, seed=seed, period=period)
            m = res.axle_margin_m if res.stopped or res.fell else -1.0
            if res.fell:
                m = min(m, -0.001)
            worst = m if worst is None else min(worst, m)
    return worst


@needs_cc
@pytest.mark.parametrize("speed,lags", [(0.10, (0.2, 0.25, 0.3)), (0.15, (0.2, 0.25, 0.3)), (0.20, (0.2,))])
def test_stops_before_the_axle_passes_the_edge(lib, speed, lags):
    # Refined CAD QUAD_X = 0.07764 m: 0.20 m/s stops cleanly at 0.2 s lag (+1.0 cm),
    # and reaches the edge at >=0.25 s worst-case lag (docs/EDGE.md recommends <=0.15 m/s).
    for lag in lags:
        margin = worst_margin(lib, speed, lag=lag)
        print(f"speed {speed} lag {lag}: worst axle margin {margin * 100:.1f} cm")
        assert margin > 0.0, (speed, lag, margin)


@needs_cc
def test_caster_and_sensor_margins_and_event_kind(lib):
    guard, run_, res = run(lib, sim_edge.table_edge(), 0.15)
    assert res.stopped and not res.fell and res.event == "pre"
    assert res.sensor_margin_m < 0 < res.axle_margin_m  # the sensor is over the void, the axle is not
    assert guard.forward_blocked() and guard.counts() == (1, 0, 0)


@needs_cc
def test_fast_speeds_are_reported_unsafe(lib):
    # The limit that docs/EDGE.md states: at 0.4 m/s the 8.2 cm sensor lead cannot cover the shield lag.
    assert worst_margin(lib, 0.40) < 0.0


@needs_cc
def test_angled_edge_stops(lib):
    for angle in (-30.0, 30.0):
        assert worst_margin(lib, 0.15, angle=angle) > 0.0, angle


@needs_cc
@pytest.mark.parametrize("scenario", [
    sim_edge.tape(width=0.02), sim_edge.tape(width=0.05), sim_edge.tape(width=0.03, dark=0.12),
    sim_edge.floor_change(factor=0.55), sim_edge.floor_change(factor=0.25),
    sim_edge.ramp(-5.0), sim_edge.ramp(5.0), sim_edge.bump(0.005), sim_edge.bump(0.004, 0.03),
], ids=lambda s: s.name)
def test_no_false_stop(lib, scenario):
    for speed in SPEEDS:
        for phase in PHASES:
            for seed in (1, 2):
                guard, _, res = run(lib, scenario, speed, phase=phase, seed=seed)
                assert not res.stopped and res.event == "none", (scenario.name, speed, phase, seed, res)
                assert guard.counts() == (0, 0, 0) and not guard.forward_blocked()


@needs_cc
def test_pose_only_edge_with_blind_colour_sensor(lib):
    # The colour sensor is dead: the nose dip alone stops the robot (late: the margin is not guaranteed).
    _, _, res = run(lib, sim_edge.table_edge(color_ok=False), 0.10)
    assert res.event == "at" and (res.stopped or res.fell)


@needs_cc
def test_free_fall_stops_immediately(lib):
    guard, r, res = run(lib, sim_edge.freefall(), 0.2)
    assert res.event == "fall" and guard.counts() == (0, 0, 1) and res.stopped
    assert r.arena.pose[0] - 0.0 < 0.2 * (0.06 + 0.01) + 0.2 * 0.25 + 0.02  # confirm + tick + shield lag + decel


@needs_cc
def test_reverse_allowed_forward_refused_then_cleared(lib):
    guard, run_, res = run(lib, sim_edge.table_edge(), 0.15)
    refused, reverse_ok, cleared_m, forward_ok = sim_edge.reverse_and_retry(guard, run_)
    assert refused and reverse_ok
    assert cleared_m is not None and 0.04 <= cleared_m <= 0.07  # BACKOFF_M = 5 cm
    assert forward_ok


@needs_cc
def test_override_clears_latch_and_suppresses_colour_but_not_free_fall(lib):
    guard, run_, res = run(lib, sim_edge.table_edge(), 0.15)
    assert guard.forward_blocked()
    now = int(run_.t * 1e6)
    guard.override(now + 3_000_000)
    assert not guard.forward_blocked()
    dark = bytes([0, 0, 0, 0])
    ev = guard.step(now + 10_000, color_valid=True, color=dark, pose_valid=True, pitch=0.0, rate=0.0, accel_valid=True,
                    accel=1.0, v_valid=True, v=0.1, driving=True, cmd_linear=0.1)
    for i in range(20):
        ev = guard.step(now + 20_000 + 10_000 * i, color_valid=True, color=dark, pose_valid=True, pitch=0.0, rate=0.0,
                        accel_valid=True, accel=1.0, v_valid=True, v=0.1, driving=True, cmd_linear=0.1)
        assert ev == 0
    for i in range(12):
        ev = guard.step(now + 300_000 + 10_000 * i, color_valid=True, color=dark, pose_valid=True, pitch=0.0, rate=0.0,
                        accel_valid=True, accel=0.1, v_valid=True, v=0.1, driving=True, cmd_linear=0.1)
    assert ev == 3


@needs_cc
def test_disabled_policy_never_fires(lib):
    guard = EdgeGuard(lib, enabled=False)
    r = sim_edge.EdgeRun(sim_edge.table_edge(), guard, 0.15)
    res = r.run()
    assert res.event == "none" and res.fell


@needs_cc
def test_unarmed_without_baseline_and_invalid_colour_is_no_evidence(lib):
    guard = EdgeGuard(lib)
    for i in range(30):
        ev = guard.step(10_000 * (i + 1), color_valid=True, color=bytes([0, 0, 0, 0]), pose_valid=False, pitch=0.0, rate=0.0,
                        accel_valid=False, accel=0.0, v_valid=True, v=0.2, driving=True, cmd_linear=0.2)
        assert ev == 0
    assert not guard.armed()
    guard.step(400_000, color_valid=True, color=bytes([70] * 4), pose_valid=False, pitch=0.0, rate=0.0, accel_valid=False,
               accel=0.0, v_valid=True, v=0.2, driving=True, cmd_linear=0.2)
    assert guard.armed()
    for i in range(30):  # the colour data goes stale: nothing is concluded from the last frame
        ev = guard.step(410_000 + 10_000 * i, color_valid=False, color=bytes([0] * 4), pose_valid=False, pitch=0.0, rate=0.0,
                        accel_valid=False, accel=0.0, v_valid=True, v=0.2, driving=True, cmd_linear=0.2)
        assert ev == 0


@needs_cc
def test_step_cost_is_bounded(lib):
    ns = lib.eb_bench_ns(500000)
    print("edge_step host ns/tick:", ns)
    assert ns < 3000  # host; the budget on the 10 ms control tick is a few microseconds on the ESP32


def test_logic_is_allocation_free_and_bounded():
    text = re.sub(r"//[^\n]*|/\*.*?\*/", "", (CORE / "edge_logic.c").read_text(), flags=re.S)
    assert not re.search(r"\b(malloc|calloc|realloc|free|printf|sprintf|esp_|freertos|pvPort|vTask|memcpy)\b", text)
    assert not re.search(r"\bwhile\b|\bgoto\b|\bdo\s*\{", text)
    loops = re.findall(r"\bfor\s*\(([^)]*)\)", text)
    assert loops and all("EDGE_SPOTS" in loop for loop in loops)  # every loop is bounded by the 4 spots
    header = (CORE / "edge_logic.h").read_text()
    assert "#include \"py/" not in header and "esp_" not in header
    glue = re.sub(r"//[^\n]*|/\*.*?\*/", "", (CORE / "edge.c").read_text(), flags=re.S)
    assert not re.search(r"\b(malloc|calloc|realloc|printf|snprintf|vTaskDelay|xQueue|mp_obj_new)\b", glue)
    assert not re.search(r"\bwhile\b", glue)
    assert all("EDGE_SPOTS" in loop for loop in re.findall(r"\bfor\s*\(([^)]*)\)", glue))


def test_wiring_guards():
    motion = (CORE / "motion.c").read_text()
    assert "MOTION_EDGE" in motion and "openmbot_edge_tick(" in motion and "openmbot_edge_filter_drive(" in motion
    assert "MOTION_EDGE" in (CORE / "motion.h").read_text()
    assert re.search(r"MOTION_EDGE\s*=\s*14", (CORE / "motion.h").read_text())
    mav = (CORE / "native_mavlink.c").read_text()
    assert "openmbot_edge_blocked()" in mav and "128" in mav
    core = (CORE / "native_core.c").read_text()
    assert "edge_policy" in core and "edge_override" in core and "openmbot_edge_health" in core
    cmake = (CORE / "micropython.cmake").read_text()
    assert "edge_logic.c" in cmake and "edge.c" in cmake and "OPENMBOT_EDGE=1" in cmake
    assert "edge: stopped at a drop ahead" in (CORE / "edge.c").read_text()


if __name__ == "__main__":
    L = build()
    print("| speed m/s | lag 0.20 s | lag 0.25 s | lag 0.30 s | 0.25 s, fast colour (25 ms) | detect delay at 0.25 s (ms) |")
    print("|---|---|---|---|---|---|")
    for speed in (0.10, 0.15, 0.20, 0.25, 0.30, 0.40):
        cols = [worst_margin(L, speed, lag=lag) for lag in (0.2, 0.25, 0.3)]
        fast = worst_margin(L, speed, period=0.025)
        delays = []
        for phase in PHASES:
            _, _, res = run(L, sim_edge.table_edge(), speed, phase=phase)
            if res.detect_s is not None:
                delays.append(res.detect_s * 1000)
        print(f"| {speed:.2f} | " + " | ".join(f"{m * 100:+.1f} cm" for m in cols) + f" | {fast * 100:+.1f} cm | {min(delays):.0f} - {max(delays):.0f} |")
    print("ns/tick host:", L.eb_bench_ns(1000000))
