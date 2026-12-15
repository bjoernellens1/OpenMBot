"""The sim emits each sensor at its real rate with its own device timestamps, drifts realistically and
echoes like a sonar (incidence limit, cone, range window)."""

import math
import re
from collections import Counter
from pathlib import Path

import pytest

from openmbot.model import mbot2_spec
from openmbot.sim import Room
from openmbot.sim_arena import Box, ArenaRobot, SENSOR_PERIOD_S

ROOT = Path(__file__).resolve().parents[1]


def run(arena, clock, seconds, command=None, step=0.02):
    events = []
    for _ in range(round(seconds / step)):
        clock[0] += step
        if command and arena.pose is not None:
            command(arena)
        events += arena.sync_events()
    return events


def make(boxes=None):
    clock = [100.0]
    arena = ArenaRobot(clock=lambda: clock[0], sonar_noise=False, **({} if boxes is None else {"boxes": boxes}))
    arena.sync_events()
    return arena, clock


def test_each_sensor_streams_at_its_real_rate_with_own_timestamps():
    arena, clock = make()
    arena.command_velocity(0.1, 0.0, 5.0)
    events = run(arena, clock, 2.0)
    counts = Counter(e["kind"] for e in events)
    for kind, period in SENSOR_PERIOD_S.items():
        expect = 2.0 / period
        if kind == "batt":
            assert 1 <= counts[kind] <= 3
            continue
        assert counts[kind] == pytest.approx(expect, rel=0.10), kind
    sonar = [e["t_us"] for e in events if e["kind"] == "sonar"]
    gaps = [b - a for a, b in zip(sonar, sonar[1:])]
    assert all(g > 0 for g in gaps) and 27_000 <= min(gaps) and max(gaps) <= 33_000
    assert len({e["t_us"] for e in events if e["kind"] in ("sonar", "color")}) == counts["sonar"] + counts["color"]


def test_imu_stays_within_3_degrees_of_odometry_over_a_3_minute_drive():
    arena, clock = make(boxes=())
    worst = 0.0
    for seg in range(36):                                   # 3 min: drive and turn, never faster than the walls allow
        arena.command_velocity(0.0, 0.8 if seg % 2 else -0.8, 5.0) if seg % 3 == 0 else arena.command_velocity(0.0, 0.0, 5.0)
        run(arena, clock, 5.0)
        worst = max(worst, abs(math.degrees(math.atan2(math.sin(arena.imu_yaw - arena._yaw), math.cos(arena.imu_yaw - arena._yaw)))))
    assert worst < 3.0
    still, c2 = make()
    run(still, c2, 60.0)
    assert still.imu_yaw == still._yaw                      # no drift at rest


def test_sonar_ignores_steep_incidence_and_respects_range_window():
    arena, _ = make(boxes=())
    assert arena.sonar_range() == pytest.approx(2.0 - mbot2_spec.FRAME["sonar_link"].xyz[0], abs=1e-6)
    narrow = ArenaRobot(room=Room(min_x_m=-4.0, max_x_m=0.5, min_y_m=-4.0, max_y_m=4.0), boxes=(), sonar_noise=False)
    # looking along +y (80 deg): the +x wall at 0.5 m is grazed at >= 65 deg incidence and returns nothing,
    # so the first echo is the +y wall 4 m away
    assert narrow._cone_echo(0.0, 0.0, math.radians(80.0)) is not None
    assert narrow._cone_echo(0.0, 0.0, math.radians(80.0)) >= 3.9
    assert narrow._cone_echo(0.0, 0.0, 0.0) == pytest.approx(0.5)          # head on: the same wall echoes
    near = ArenaRobot(boxes=(Box(0.02, 0.0, 0.01, 0.5),), sonar_noise=False)                 # a surface inside the 3 cm dead zone
    near._x = -0.02 - mbot2_spec.FRAME["sonar_link"].xyz[0] + 0.02
    assert near.sonar_range() is None


def test_sonar_offset_comes_from_the_spec_not_a_literal():
    text = (ROOT / "scripts/teleop_web.py").read_text()
    assert not re.search(r"\(\s*0\.08\s*,\s*0\.0\s*\)", text)
    import importlib.util, sys
    sys.path.insert(0, str(ROOT / "scripts"))
    spec = importlib.util.spec_from_file_location("teleop_web_t", ROOT / "scripts/teleop_web.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert mod.SONAR_LINK_XY == tuple(mbot2_spec.FRAME["sonar_link"].xyz[:2])


def test_sonar_beam_covers_a_wider_area_farther_from_the_transducer():
    # Both targets are 12 cm to the side. Only the farther target is within the 15-degree half-angle.
    origin = mbot2_spec.FRAME["sonar_link"].xyz[0]
    close, _ = make(boxes=(Box(origin + 0.25, 0.12, 0.02, 0.02),))
    far, _ = make(boxes=(Box(origin + 0.65, 0.12, 0.02, 0.02),))
    assert close.sonar_range() > 1.8
    assert 0.62 < far.sonar_range() < 0.68
