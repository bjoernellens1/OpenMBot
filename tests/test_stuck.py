"""Stuck / lifted detector (firmware/core/stuck_logic.c, docs/STUCK.md): host-compiled C against the sim streams of
openmbot/sim_stuck.py, the reaction policy, static guards of the firmware wiring and a step-cost micro-benchmark."""
import pathlib
import re
import shutil

import pytest

from openmbot import sim_stuck as S

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"

pytestmark = pytest.mark.skipif(not shutil.which("cc") and not shutil.which("gcc"), reason="needs a host C compiler")

OK, SLIPPING, STUCK, LIFTED = 0, 1, 2, 3


@pytest.fixture(scope="module")
def det():
    return S.load_detector(ROOT)


def run(det, kind, speed, seed=1):
    sim, segs, onset, _ = S.make_stuck_scenario(kind, speed=speed, seed=seed)
    trace = sim.run(segs)
    onset = onset if onset is not None else sim.contact_t
    return S.evaluate(det, trace, onset_s=onset), trace


@pytest.mark.parametrize("kind", ["wall_push", "box_push"])
@pytest.mark.parametrize("speed", [0.15, 0.25, 0.35])
@pytest.mark.parametrize("seed", [1, 2, 3])
def test_wall_push_is_stuck_within_0_8_s(det, kind, speed, seed):
    result, _ = run(det, kind, speed, seed)
    assert result["kind"] == "stuck" and 0.0 < result["latency_s"] <= 0.8
    assert "lifted" not in result["first"] and result["alarms"] == 1


@pytest.mark.parametrize("speed", [0.15, 0.25, 0.35])
@pytest.mark.parametrize("kind", ["low_friction", "low_friction_start"])
def test_wheel_spin_on_low_friction_is_stuck(det, kind, speed):
    result, _ = run(det, kind, speed)
    assert result["kind"] == "stuck" and result["latency_s"] <= 1.5 and "lifted" not in result["first"]


@pytest.mark.parametrize("kind,limit", [("stand", 1.0), ("pickup", 0.8), ("drop", 0.3), ("turn_stuck", 1.0)])
@pytest.mark.parametrize("speed", [0.15, 0.35])
def test_lifted_robot_is_detected(det, kind, speed, limit):
    result, _ = run(det, kind, speed)
    assert result["kind"] == "lifted" and result["latency_s"] <= limit and "stuck" not in result["first"]


@pytest.mark.parametrize("seed", [1, 2, 3, 4])
def test_no_false_positive_over_normal_drives(det, seed):
    total = 0.0
    for name, sim, segs, bumps in S.normal_scenarios(seed):
        trace = sim.run(segs, bumps=bumps)
        result = S.evaluate(det, trace)
        assert result["alarms"] == 0 and result["first"] == {}, (name, result["first"])
        total += trace.duration_s
    assert total > 200.0


def test_state_clears_when_the_wheels_stop(det):
    sim, segs, onset, _ = S.make_stuck_scenario("wall_push", speed=0.25)
    trace = sim.run(segs + [S.Seg(2.0)])
    states = S.evaluate(det, trace)["states"]
    assert STUCK in states and states[-1] == OK


def test_sim_streams_are_realistic():
    sim, segs, _, _ = S.make_stuck_scenario("wall_push", speed=0.25)
    trace = sim.run(segs)
    assert sim.contact_t is not None
    after = [r for r in trace.rows if r["t"] > sim.contact_t + 0.5]
    assert all(abs(r["body_v"]) < 1e-9 and abs(r["wheel_v"]) > 0.2 for r in after)   # blocked, wheels turn
    assert any(r["sonar"] is not None and r["sonar"] > 0 for r in trace.rows)         # sonar echoes exist
    assert len({round(r["ax"], 4) for r in trace.rows}) > 100                         # noisy, not constant


def reaction(det, state, held_s, fresh=True, grace_ms=1000, enabled=True):
    return det.lib.st_reaction(state, int(held_s * 1e6), int(fresh), grace_ms, int(enabled))


def test_reaction_policy(det):
    assert reaction(det, OK, 10) == 0 and reaction(det, SLIPPING, 10) == 0
    assert reaction(det, STUCK, 0.99) == 0 and reaction(det, STUCK, 1.0) == 1
    assert reaction(det, STUCK, 0.4, grace_ms=300) == 1 and reaction(det, STUCK, 0.2, grace_ms=300) == 0
    assert reaction(det, LIFTED, 0.0) == 2                                  # no grace in the air
    assert reaction(det, STUCK, 5, fresh=False) == 0 and reaction(det, LIFTED, 5, fresh=False) == 0
    assert reaction(det, STUCK, 5, enabled=False) == 0 and reaction(det, LIFTED, 0, enabled=False) == 0


def test_motion_stops_after_the_grace_period_in_the_sim(det):
    """Run the detector and the motion rule together: the wheels stop STUCK + 1.0 s after the detector reports."""
    for kind, expected, limit in (("wall_push", 1, 0.8 + 1.0 + 0.05), ("stand", 2, 1.0 + 0.05)):
        sim, segs, onset, _ = S.make_stuck_scenario(kind, speed=0.25)
        trace = sim.run(segs)
        start = onset if onset is not None else sim.contact_t
        det.reset()
        entered = None
        stop_t = None
        prev = OK
        for row in trace.rows:
            state = det.step(row)
            if state != prev:
                entered = row["t"]
                prev = state
            held = row["t"] - entered if entered is not None else 0.0
            if det.lib.st_reaction(state, int(held * 1e6), 1, 1000, 1) == expected:
                stop_t = row["t"]
                break
        assert stop_t is not None and stop_t - start <= limit, (kind, stop_t, start)


def source(name):
    text = (CORE / name).read_text()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def test_logic_is_allocation_free_and_bounded():
    for name in ("stuck_logic.c", "stuck_logic.h", "stuck.c"):
        text = source(name)
        assert not re.search(r"\b(malloc|calloc|realloc|free|printf|snprintf|qsort)\s*\(", text), name
        assert "while" not in text and "do {" not in text, name        # no unbounded loops
    for loop in re.findall(r"for \(([^)]*)\)", source("stuck_logic.c")):
        assert re.search(r"< (3|s->speed_n|s->sonar_n)\b|i < 3", loop), loop   # fixed axes or a bounded ring


def test_firmware_wiring():
    est = source("estimation.c")
    assert est.count("openmbot_stuck_pair(") == 1                      # the estimator hook stays one call
    assert "ds = 0.0f" in est                                          # fused pose holds while STUCK / LIFTED
    motion = source("motion.c")
    assert "openmbot_stuck_reaction(" in motion and "MOTION_STUCK" in motion and "MOTION_LIFTED" in motion
    header = source("motion.h")
    names = re.search(r"typedef enum \{\s*MOTION_IDLE,(.*?)\} motion_stop_t", header, re.S).group(1)
    order = [n.strip() for n in names.split(",") if n.strip()]
    assert order[10] == "MOTION_BATTERY_CRITICAL" and order[11:13] == ["MOTION_STUCK", "MOTION_LIFTED"]
    cmd = (CORE / "native_mavlink_cmd.c").read_text()
    assert '"battery critical", "stuck", "lifted"' in cmd
    import openmbot.mavlink_telemetry as _mt
    telemetry = pathlib.Path(_mt.__file__).read_text()
    assert '"battery_critical", "stuck", "lifted"' in telemetry
    cmake = (CORE / "micropython.cmake").read_text()
    assert "stuck.c" in cmake and "stuck_logic.c" in cmake


def test_step_cost_benchmark(det, capsys):
    ns = min(det.lib.st_bench(200000) for _ in range(3))
    with capsys.disabled():
        print(f"\nstuck_step: {ns:.0f} ns per call on the host (50 Hz: {ns * 50e-3:.1f} us per second)")
    assert ns < 5000   # ESP32 at 240 MHz is roughly 20-40 x slower: < 200 us per pair, 1 % of the 20 ms pair period
