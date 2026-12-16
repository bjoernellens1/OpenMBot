"""Deterministic unit tests for the simulation-only navigation slice (no Gazebo needed)."""

import ast
import io
import math
import threading
from pathlib import Path

import numpy as np
import pytest

from openmbot.nav.control import ControlLimits, Watchdog, WaypointController
from openmbot.nav.correction import CorrectionGate, GateConfig, compose, inverse
from openmbot.nav.grid import InflatedGrid
from openmbot.nav.planner import path_blocked, plan
from openmbot.nav.stack import Goal, NavStack, StackConfig
from openmbot.sparse_map import SparseMap
from sim.gazebo import nav
from sim.gazebo.bench import Bench
from sim.gazebo.nav_geometry import Box, KinematicPlant, footprint_clearance


def empty_grid(inflate=0.17):
    return InflatedGrid((0.0, 4.0, -2.0, 2.0), res=0.04, inflate_m=inflate)


def block(grid, x0, x1, y0, y1):
    iy0, ix0 = grid.cell(x0, y0)
    iy1, ix1 = grid.cell(x1, y1)
    grid.core[iy0:iy1 + 1, ix0:ix1 + 1] = True
    grid._inflate()


def test_late_gazebo_sensor_callback_after_recording_closes():
    bench = Bench.__new__(Bench)
    bench.lock = threading.Lock()
    trace = bench.trace = io.StringIO()
    bench.samples = {}
    bench.record(0.1, "imu", [1])
    bench.close_trace()
    bench.record(0.2, "imu", [2])
    assert trace.closed and bench.samples == {"imu": [(0.1, [1])]}


# -- occupancy and inflation ----------------------------------------------------------------------------------------
def test_inflation_radius_is_robot_radius_plus_margin():
    grid = empty_grid()
    block(grid, 2.0, 2.0, 0.0, 0.0)
    assert grid.blocked_at(2.0 + 0.16, 0.0) and not grid.blocked_at(2.0 + 0.24, 0.0)
    assert grid.blocked_at(2.0, -0.16) and not grid.blocked_at(2.0, 0.24)
    assert grid.near.any() and not (grid.near & grid.inflated).any()


def test_grid_reads_only_sonar_evidence_from_the_sparse_map():
    smap = SparseMap(resolution_m=0.04)
    for i in range(40):                                   # approach a wall 1.5 m ahead in steps (new viewpoints)
        x = 0.01 * i
        smap.add_sample(0.2 * i, x + 0.1, 0.0, 0.0, 1.5 - x, pivot=(x, 0.0))
    grid = empty_grid()
    grid.update_from_map(smap)
    assert grid.occupied_cells() > 0
    assert grid.blocked_at(1.5 + 0.1 - 0.05, 0.0) or grid.blocked_at(1.5 + 0.1, 0.0)
    assert not grid.blocked_at(0.2, 1.5)                  # unknown space is free


# -- planner -------------------------------------------------------------------------------------------------------
def test_astar_goes_straight_in_free_space_and_around_a_wall():
    grid = empty_grid()
    straight = plan(grid, (0.2, 0.0), (3.5, 0.0))
    assert straight is not None and len(straight) == 2
    block(grid, 1.8, 2.0, -0.8, 0.8)
    path = plan(grid, (0.2, 0.0), (3.5, 0.0))
    assert path is not None and len(path) > 2
    assert not path_blocked(grid, path)
    assert max(abs(p[1]) for p in path) > 0.8             # it passed beyond the wall end
    assert path[0] == (0.2, 0.0) and path[-1] == (3.5, 0.0)


def test_astar_reports_no_route_and_escapes_inflation():
    grid = empty_grid()
    block(grid, 1.8, 2.0, -2.0, 2.0)                      # a full wall
    assert plan(grid, (0.2, 0.0), (3.5, 0.0)) is None
    grid = empty_grid()
    block(grid, 1.0, 1.0, 0.0, 0.0)
    inside = (1.1, 0.0)                                   # inside the inflation of a late-seen obstacle
    assert grid.blocked_at(*inside)
    assert plan(grid, inside, (3.0, 0.5)) is not None


def test_path_blocked_when_new_obstacle_appears_on_the_path():
    grid = empty_grid()
    path = plan(grid, (0.2, 0.0), (3.5, 0.0))
    assert not path_blocked(grid, path)
    block(grid, 2.0, 2.1, -0.1, 0.1)
    assert path_blocked(grid, path)


# -- controller ------------------------------------------------------------------------------------------------------
def test_controller_is_bounded_and_turns_in_place_first():
    lim = ControlLimits()
    ctl = WaypointController(lim)
    path = [(0.0, 0.0), (0.0, 2.0)]
    t, outs = 0.0, []
    for _ in range(200):
        t += 0.02
        outs.append(ctl.command(t, (0.0, 0.0, 0.0), path))
    assert all(abs(v) <= lim.v_max + 1e-9 and abs(w) <= lim.w_max + 1e-9 for v, w, _ in outs)
    assert all(v == 0.0 for v, _, _ in outs[:10])         # facing 90 degrees away: no forward motion yet


def test_controller_slows_for_a_close_sonar_range_and_stops_at_the_goal():
    lim = ControlLimits()
    ctl = WaypointController(lim)
    path = [(0.0, 0.0), (3.0, 0.0)]
    t = 0.0
    for _ in range(100):
        t += 0.02
        v, _, _ = ctl.command(t, (0.0, 0.0, 0.0), path, front_range=None)
    assert v > 0.25
    for _ in range(100):
        t += 0.02
        v, _, _ = ctl.command(t, (0.0, 0.0, 0.0), path, front_range=lim.stop_margin + 0.02)
    assert v < 0.08
    ctl2 = WaypointController(lim)
    assert ctl2.command(0.1, (2.95, 0.0, 0.0), path)[2] is True


# -- watchdog timing -------------------------------------------------------------------------------------------------
def test_watchdog_bounds_and_forward_only_sonar_rule():
    wd = Watchdog(pose_bound_s=0.2, sonar_bound_s=0.25)
    assert wd.check(1.0, 0.9, 0.9, True) is None
    assert wd.check(1.21, 1.0, 1.2, True) == ("stale pose", pytest.approx(1.2))
    assert wd.check(1.3, 1.29, 1.0, True) == ("stale sonar", pytest.approx(1.25))
    assert wd.check(1.3, 1.29, 1.0, False) is None       # stale sonar only matters while driving forward
    assert wd.check(1.0, None, 1.0, False)[0] == "stale pose"


def kinematic_run(boxes, goals, config, limit_s=60.0, hook=None, dt=0.01):
    plant = KinematicPlant(boxes)
    stack = NavStack(goals, config)
    next_sonar = 0.0
    while plant.t < limit_s and not stack.done and stack.stop_reason is None:
        if hook:
            hook(plant, stack)
        if not getattr(stack, "drop_pose", False):
            stack.on_odometry(plant.t, plant.x, plant.y, plant.yaw)
        if plant.t >= next_sonar:
            if not getattr(stack, "drop_sonar", False):
                stack.on_sonar(plant.t, plant.sonar())
            next_sonar += 0.05
        plant.step(dt, stack.step(plant.t))
    return plant, stack


def arena(x1=4.0):
    return [Box(-0.84, 0, 0.08, 2.9, name="w"), Box(x1 + 0.04, 0, 0.08, 2.9, name="e"),
            Box(x1 / 2, -1.44, x1 + 1, 0.08, name="s"), Box(x1 / 2, 1.44, x1 + 1, 0.08, name="n")]


def config():
    return StackConfig(bounds=(-1.2, 4.4, -1.7, 1.7), initial_sweep=False,
                       gate=GateConfig(max_unverified_travel_m=100.0, max_unverified_s=1e9))


def test_stale_pose_stops_within_the_bound_and_records_latency():
    def hook(plant, stack):
        if plant.x > 1.0 and not hasattr(stack, "drop_pose"):
            stack.drop_pose = True
            stack.t_drop = stack.odom[0]
    plant = KinematicPlant(arena())
    stack = NavStack([Goal(3.5, 0.0)], config())
    plant, stack = kinematic_run(arena(), [Goal(3.5, 0.0)], config(), 12.0, hook, dt=0.01)
    event = stack.watchdog.events[0]
    assert event.reason == "stale pose"
    assert event.latency <= 0.02 + 1e-9                   # one control tick after the 200 ms bound
    assert event.expiry_t - stack.t_drop == pytest.approx(0.2, abs=1e-6)
    assert stack.cmd == (0.0, 0.0)


def test_stale_sonar_stops_while_moving_forward_only():
    def hook(plant, stack):
        if plant.x > 1.0 and not hasattr(stack, "drop_sonar"):
            stack.drop_sonar = True
    plant, stack = kinematic_run(arena(), [Goal(3.5, 0.0)], config(), 12.0, hook)
    event = stack.watchdog.events[0]
    assert event.reason == "stale sonar" and event.latency <= 0.02 + 1e-9
    assert abs(plant.v) < 0.02 and stack.stops == {"stale sonar": 1}


# -- correction gate ------------------------------------------------------------------------------------------------
def offer(gate, t, shift=(0.0, 0.0, 0.0), std=(0.02, math.radians(1)), generation=0, ambiguity=None, odom=(1.0, 0.5, 0.2)):
    slam = compose(shift, odom)
    return gate.offer(t, slam, odom, std[0], std[1], generation, ambiguity)


def test_gate_accepts_consistent_corrections_and_holds_the_last_credible_one():
    gate = CorrectionGate()
    assert offer(gate, 0.0).verdict == "reference"
    assert offer(gate, 1.0, (0.03, 0.0, 0.01)).verdict == "accept"
    held = gate.correction
    d = offer(gate, 2.0, (0.9, 0.0, 0.0))                 # large jump
    assert d.verdict == "hold" and "innovation" in d.reason
    assert gate.correction == held                         # the last credible value stays in force
    assert offer(gate, 3.0, (0.04, 0.0, 0.01)).verdict == "accept"


def test_gate_rejects_uncertain_covariance_and_waits_after_a_generation_change():
    gate = CorrectionGate()
    offer(gate, 0.0)
    assert offer(gate, 1.0, (0.02, 0, 0), std=(0.5, 0.01)).reason == "covariance"
    assert offer(gate, 2.0, (0.02, 0, 0), generation=1).reason == "map_generation settling"
    assert offer(gate, 3.0, (0.02, 0, 0), generation=1).reason == "map_generation settling"
    assert offer(gate, 4.0, (0.02, 0, 0), generation=1).verdict == "accept"


def test_gate_flagged_ambiguity_holds_then_stops_beyond_the_bound():
    gate = CorrectionGate(GateConfig(ambiguous_rejects=3))
    offer(gate, 0.0)
    verdicts = [offer(gate, 1.0 + i, ambiguity="competing association").verdict for i in range(3)]
    assert verdicts == ["hold", "hold", "ambiguous"] and gate.ambiguous
    assert offer(gate, 9.0).verdict == "accept" and not gate.ambiguous


def test_gate_competing_consistent_hypothesis_becomes_ambiguous():
    gate = CorrectionGate()
    offer(gate, 0.0)
    d = [offer(gate, 1.0 + 0.5 * i, (1.0, 0.0, 0.0)) for i in range(3)]       # three agreeing offers, 1 m from the held value
    assert [x.verdict for x in d] == ["hold", "hold", "ambiguous"]
    assert "localization ambiguous" in d[-1].reason


def test_gate_stops_after_continuous_disagreement_time():
    gate = CorrectionGate(GateConfig(ambiguous_hold_s=3.0, ambiguous_rejects=99))
    offer(gate, 0.0)
    assert offer(gate, 1.0, (0.7, 0.2, 0.0)).verdict == "hold"
    assert offer(gate, 4.5, (-0.8, 0.1, 0.0)).verdict == "ambiguous"


def test_gate_unverified_dead_reckoning_budget_latches_ambiguity():
    gate = CorrectionGate(GateConfig(max_unverified_travel_m=2.0))
    for _ in range(19):
        assert not gate.note_travel(0.1)
    assert gate.note_travel(0.2)
    offer(gate, 0.0)                                        # a credible reference clears it
    assert not gate.ambiguous and gate.travel == 0.0


def test_gate_unverified_time_budget_latches_ambiguity():
    gate = CorrectionGate(GateConfig(max_unverified_s=30.0))
    assert not gate.note_time(100.0) and not gate.note_time(129.0)
    assert gate.note_time(131.0)
    offer(gate, 140.0)
    assert not gate.ambiguous and not gate.note_time(150.0)


def test_correction_applies_and_inverts():
    gate = CorrectionGate()
    gate.correction = (0.3, -0.1, 0.2)
    pose = (1.0, 2.0, 0.5)
    mapped = gate.apply(pose)
    back = compose(inverse(gate.correction), mapped)
    assert np.allclose(back, pose, atol=1e-9)
    assert np.allclose(gate.to_odom(mapped[:2]), pose[:2], atol=1e-9)


# -- integrated stack on the kinematic plant -----------------------------------------------------------------------
def test_detour_reaches_the_goal_without_contact_and_replans():
    boxes = arena() + [Box(1.6, 0.0, 0.3, 0.9, name="blocker")]
    plant, stack = kinematic_run(boxes, [Goal(3.2, 0.0)], config(), 80.0)
    assert stack.done and stack.stop_reason is None
    assert math.hypot(plant.x - 3.2, plant.y) < 0.2
    assert plant.min_clearance > 0.03 and stack.replans >= 1
    assert plant.path_m < 6.5


def test_unmapped_obstacle_inside_stopping_distance_stops_before_contact():
    popup = Box(2.0, 0.0, 0.2, 0.6, name="popup")

    def hook(plant, stack):
        if plant.x > 1.5 and popup not in plant.boxes:
            popup.x = plant.x + 0.40                      # appears 0.19 m ahead of the sonar at full speed
            plant.boxes = plant.boxes + [popup]
    plant, stack = kinematic_run(arena(), [Goal(3.6, 0.0)], config(), 90.0, hook)
    assert stack.stops.get("obstacle within stopping distance", 0) >= 1
    obstacle = next(e for e in stack.events if e["kind"] == "obstacle")
    assert obstacle["t"] - obstacle["sample_t"] <= 0.02 + 1e-9      # zero command within one control tick of the echo
    assert plant.min_clearance > 0.0
    assert stack.done and stack.stop_reason is None and math.hypot(plant.x - 3.6, plant.y) < 0.2


def test_stack_never_imports_ground_truth_code():
    for path in Path(nav.__file__).resolve().parents[2].joinpath("openmbot/nav").glob("*.py"):
        tree = ast.parse(path.read_text())
        for node in ast.walk(tree):
            names = []
            if isinstance(node, ast.Import):
                names = [a.name for a in node.names]
            elif isinstance(node, ast.ImportFrom):
                names = [node.module or ""]
            assert not any(n.startswith("sim") or "nav_geometry" in n for n in names), (path.name, names)


def test_footprint_clearance_and_table_rendering(tmp_path):
    box = Box(1.0, 0.0, 0.2, 0.2)
    assert footprint_clearance([box], 0.0, 0.0, 0.0) == pytest.approx(1.0 - 0.1 - 0.110, abs=0.011)
    assert footprint_clearance([box], 0.89, 0.0, 0.0) <= 0.0
    base = {"scene": "x", "options": {}, "end_reason": "goal reached", "goal_error_m": 0.1, "path_length_m": 4.0,
            "min_clearance_m": 0.2, "contact_samples": 0, "stops": {}, "stop_events": [], "replans": 2,
            "stop_distance_after_command_m": None, "max_pose_error_moving_m": 0.1, "max_odom_error_moving_m": 0.1,
            "correction": {"verdicts": {}}, "sim_s": 1, "wall_s": 1}
    for name, trial in (("a", "A-detour"), ("b", "B-stale-pose")):
        d = tmp_path / name
        d.mkdir()
        (d / "result.json").write_text(nav.json.dumps(dict(base, trial=trial)))
    text = nav.table([tmp_path])
    assert text.index("A-detour") < text.index("Safety-failure") < text.index("B-stale-pose")
