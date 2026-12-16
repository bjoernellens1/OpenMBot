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
from openmbot.nav.validity import (OdometryNoise, SonarMapConsistency, StallDetector, UncertaintyTracker, ValidityConfig,
                                   ROBOT_RADIUS_M)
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


PERFECT_ODOMETRY = OdometryNoise(0.0, 0.0, 0.0, 0.0, 0.0, 0.004)      # the kinematic plant has no odometry error


def kinematic_run(boxes, goals, config, limit_s=60.0, hook=None, dt=0.01):
    plant = KinematicPlant(boxes)
    stack = NavStack(goals, config)
    next_sonar = 0.0
    while plant.t < limit_s and not stack.done and stack.stop_reason is None:
        if hook:
            hook(plant, stack)
        if not getattr(stack, "drop_pose", False):
            stack.on_odometry(plant.t, plant.x, plant.y, plant.yaw, noise=PERFECT_ODOMETRY)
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
    return StackConfig(bounds=(-1.2, 4.4, -1.7, 1.7), initial_sweep=False)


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


# -- localization validity ------------------------------------------------------------------------------------------
def test_validity_limits_follow_the_planning_geometry():
    cfg = ValidityConfig()
    assert cfg.margin_m == pytest.approx(0.17 - ROBOT_RADIUS_M)
    assert cfg.pos_limit_m == pytest.approx(cfg.margin_m / 2.0)
    assert cfg.lookahead_m * 2.0 * cfg.yaw_limit_rad == pytest.approx(cfg.margin_m)       # lateral error at the lookahead point


def drive(tracker, metres, speed=0.3, rate=200.0, t0=0.0, yaw=0.0):
    t, ds = t0, speed / rate
    for _ in range(int(metres / ds)):
        t += 1.0 / rate
        tracker.propagate(t, ds, yaw)
    return t


def test_tracker_grows_with_travel_and_heading_error_and_resets_on_a_correction():
    n = OdometryNoise(bias_var=0.0)                         # a calibrated bias: only wheel and gyro noise remain
    tracker = UncertaintyTracker(n)
    tracker.reset(0.01, math.radians(0.5))
    drive(tracker, 1.0)
    # closed form: wheel noise sqrt(sigma_wheel^2 * 1 m + ...) plus the 0.5 deg heading error carried over 1 m
    expected_pos = math.sqrt(n.sigma_wheel ** 2 * 1.0 + n.sigma_wheel0 ** 2 * (1 / 0.3) + 0.01 ** 2)
    assert tracker.pos_sigma > expected_pos and tracker.pos_sigma < math.hypot(expected_pos, math.radians(0.5) * 1.0) + 0.01
    far = drive(tracker, 3.0, t0=4.0)
    assert tracker.pos_sigma > 0.02 and tracker.check() is not None and "position" in tracker.check()
    tracker.reset(0.01, math.radians(0.5))
    assert tracker.check() is None


def test_tracker_gyro_bias_uncertainty_bounds_the_time_between_corrections():
    n = OdometryNoise(bias_var=0.01 ** 2)                   # the estimator's default 0.01 rad/s prior
    tracker = UncertaintyTracker(n)
    tracker.reset(0.005, math.radians(0.5))
    t = 0.0
    while tracker.check() is None and t < 60.0:
        t += 0.005
        tracker.propagate(t, 0.0, 0.0)                      # standing still: only the heading uncertainty grows
    limit = ValidityConfig().yaw_limit_rad
    assert 5.0 < t < 8.0                                    # sigma_yaw ~ 0.01 rad/s * t reaches the 0.072 rad heading limit
    assert "heading" in tracker.check()
    assert tracker.yaw_sigma == pytest.approx(limit, rel=0.05)


def test_stack_stops_navigation_when_uncertain_but_not_during_an_in_place_sweep():
    stack = NavStack([Goal(3.0, 0.0)], StackConfig(initial_sweep=False, max_relocalizations=0))
    noisy = OdometryNoise(bias_var=0.01 ** 2)
    stack.state = "navigate"
    t = x = 0.0
    while t < 12.0 and stack.stop_reason is None:
        t += 0.01
        x += stack.cmd[0] * 0.01                            # the chassis follows the command
        stack.on_odometry(t, x, 0.0, 0.0, noise=noisy)
        stack.on_sonar(t, 3.0)
        stack.step(t)
    assert stack.stop_reason == "localization uncertain" and stack.stops == {"localization uncertain": 1}
    assert any(e["kind"] == "validity" and "position" in e["detail"] for e in stack.events) and t < 8.0   # heading error becomes lateral error while driving
    sweeping = NavStack([Goal(3.0, 0.0)], StackConfig(initial_sweep=True))      # the in-place sweep is how uncertainty is reduced
    t = 0.0
    while t < 12.0:
        t += 0.01
        sweeping.on_odometry(t, 0.0, 0.0, 0.0, noise=noisy)
        sweeping.on_sonar(t, 2.0)
        sweeping.step(t)
    assert sweeping.stop_reason is None and sweeping.state == "sweep"


def test_stack_relocalizes_before_the_bound_when_the_next_offer_period_would_break_it():
    stack = NavStack([Goal(3.0, 0.0)], StackConfig(initial_sweep=False))
    noisy = OdometryNoise(bias_var=0.01 ** 2)
    stack.state = "navigate"
    t = x = 0.0
    while t < 12.0 and stack.state == "navigate" and stack.stop_reason is None:
        t += 0.01
        x += stack.cmd[0] * 0.01
        stack.on_odometry(t, x, 0.0, 0.0, noise=noisy)
        stack.on_sonar(t, 3.0)
        stack.step(t)
    assert stack.stop_reason is None and stack.state == "sweep" and stack.relocalizations == 1
    assert stack.tracker.check() is None                                # still inside the bound when it chose to spin
    assert any(e["kind"] == "relocalize" for e in stack.events)


def mapped_wall(x_wall, y_half=0.6):
    """A consistency checker that knows one wall segment at x = x_wall, |y| <= y_half."""
    check = SonarMapConsistency()
    check.set_walls([(x_wall, -y_half, x_wall, y_half)])
    return check


def test_consistency_accepts_echoes_that_match_the_map_within_noise():
    check = mapped_wall(2.0)
    for _ in range(50):
        assert check.update(0.0, 0.0, 0.0, 2.0 + 0.01, 0.01, 0.005) is None
    assert check.streak == 0 and check.max_streak == 0


def test_consistency_flags_a_run_of_echoes_beyond_a_mapped_surface():
    check = mapped_wall(2.0)
    reasons = [check.update(0.0, 0.0, 0.0, 2.45, 0.01, 0.005) for _ in range(5)]    # the mapped wall is 0.45 m "missing"
    assert reasons[:4] == [None] * 4 and "mapped wall" in reasons[4]


def test_consistency_ignores_shorter_echoes_missing_echoes_and_unmapped_space():
    check = mapped_wall(2.0)
    for _ in range(20):
        assert check.update(0.0, 0.0, 0.0, 1.0, 0.01, 0.005) is None        # a new obstacle in front of a mapped wall
        assert check.update(0.0, 0.0, 0.0, None, 0.01, 0.005) is None       # dropped echo
        assert check.update(0.0, 1.5, math.pi / 2, 2.4, 0.01, 0.005) is None   # looking at unmapped space
    one_off = mapped_wall(2.0)
    one_off.update(0.0, 0.0, 0.0, 2.45, 0.01, 0.005)
    one_off.update(0.0, 0.0, 0.0, 2.0, 0.01, 0.005)
    assert one_off.streak == 0                                               # a run is consecutive


def test_consistency_sigma_widens_with_pose_uncertainty():
    check = SonarMapConsistency()
    assert check.sigma(2.0, 0.02, math.radians(2.0)) > 1.3 * check.sigma(2.0, 0.0, 0.0)
    assert check.sigma(1.0, 0.0, 0.0) == pytest.approx(math.sqrt((0.004 + 0.006) ** 2 + 0.01 ** 2), rel=1e-6)


def run_stall(v_cmd, wheel, accel, seconds=3.0, dt=0.005, progress=None, impact_at=None):
    det = StallDetector()
    t, reason = 0.0, None
    while t < seconds and reason is None:
        t += dt
        impact = impact_at is not None and t >= impact_at
        moved = (wheel if progress is None else progress) * dt
        a = -wheel / dt if impact and abs(t - impact_at) < dt / 2 else (accel if not impact else 0.0)
        reason = det.update(t, v_cmd, moved, wheel_speed=wheel, forward_accel=a)
    return t, reason


def test_stall_detector_stays_quiet_when_the_chassis_follows_the_command():
    t, reason = run_stall(0.3, 0.3, 0.0, seconds=5.0)
    assert reason is None
    t, reason = run_stall(0.0, 0.0, 0.0, seconds=5.0, progress=0.0)          # nothing commanded, nothing moving
    assert reason is None


def test_stall_detector_flags_wheels_spinning_against_a_fixed_obstacle_from_the_imu():
    t, reason = run_stall(0.3, 0.3, 0.0, seconds=3.0, impact_at=1.0)         # IMU sees the stop, wheels keep turning
    assert reason is not None and "IMU" in reason and 1.2 < t < 1.6
    det_limit = StallDetector().limit
    assert det_limit == pytest.approx(3 * 9.81 * 0.0072 * 0.5, rel=1e-6)      # 3 sigma of the tilt-induced steady mismatch


def test_stall_detector_holds_its_verdict_while_the_command_ramps():
    det = StallDetector()
    reason = None
    for k in range(400):                                   # 0 -> 0.3 m/s over 0.3 s; the wheels lead the IMU by 0.17 m/s
        t = 0.005 * (k + 1)
        v = min(0.3, 1.0 * t)
        reason = reason or det.update(t, v, v * 0.005, wheel_speed=v, forward_accel=0.0)
    assert reason is None


def test_stall_detector_flags_commanded_motion_without_fused_travel():
    t, reason = run_stall(0.3, 0.0, 0.0, seconds=3.0, progress=0.0)          # wheels, IMU and fused travel all agree: not moving
    assert reason is not None and "fused travel" in reason and 0.9 < t < 1.1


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


class FakeSlam:
    """Just enough of LineSlam for the correction path: a pose that the forward updates keep nudging, and a sweep summary."""

    def __init__(self):
        self.frame_set, self.n, self.events, self.rejected, self.merged = True, 1, [], 0, 0
        self.obs, self.k, self.x, self.ext = np.array([1]), np.array([0]), np.zeros(8), np.zeros((1, 2))
        self.shift = 0.0
        self.sweep_summary = {"sweep": 0, "associations": [], "rejected": 0, "skipped": 0, "merges": [], "first_new_id": 1}

    def finish_sweep(self, associations=(), merges=(), rejected=0, shift=None):
        """associations: (id, axis, new) of the sweep just completed."""
        n = self.sweep_summary["sweep"] + 1
        first_new = 1 + 10 * (n - 1)
        self.sweep_summary = {
            "sweep": n, "first_new_id": first_new, "rejected": rejected, "skipped": 0,
            "associations": [{"id": i, "k": axis, "axis": axis, "new": new, "revisit": not new, "d_innovation": 0.0}
                             for i, axis, new in associations],
            "merges": [{"removed": r, "survivor": v} for r, v in merges]}
        if shift is not None:
            self.shift = shift

    def pose(self):
        return (self.shift, 0.0, 0.0)

    def spread(self):
        return (0.02, math.radians(1.0))

    def segments(self, min_obs=1):
        return []

    def begin_sweep(self):
        pass

    def end_sweep(self):
        pass

    def add_sample(self, *args, **kwargs):
        pass


def sweep_stack():
    stack = NavStack([Goal(3.0, 0.0)], StackConfig(initial_sweep=False))
    stack.slam = FakeSlam()
    stack.slam_odom = (0.0, 0.0, 0.0)
    stack.state = "sweep"
    stack._begin_sweep(0.0)
    stack.slam.finish_sweep([(1, 0, True), (2, 1, True)])                 # first sweep: new walls only
    stack._offer_correction(1.0, force=True)
    return stack


def test_forward_updates_never_move_the_exported_correction():
    stack = sweep_stack()
    assert stack.gate.reference is not None and stack.events[-1]["source"] == "sweep"
    stack.tracker.P[0, 0] = 1e-4                                          # some dead-reckoning uncertainty has accumulated
    for k in range(14):                                                   # each shift is small, each would pass the chi2 gate alone
        stack.slam.shift = 0.015 * (k + 1)
        stack._offer_correction(2.0 + k, force=False)
    assert stack.gate.correction == (0.0, 0.0, 0.0)                       # 0.21 m of accumulated SLAM shift was never exported
    assert {e["verdict"] for e in stack.events[-14:]} == {"suppressed"}
    assert stack.tracker.P[0, 0] == pytest.approx(1e-4)                   # and none of them reset the uncertainty budget


def test_sweep_without_reobserved_walls_exports_nothing():
    stack = sweep_stack()
    stack._begin_sweep(0.0)
    stack.slam.finish_sweep([(11, 0, True), (12, 1, True)], shift=0.05)    # only new walls
    stack._offer_correction(20.0, force=True)
    assert stack.events[-1]["source"] == "sweep-no-revisit" and stack.gate.correction == (0.0, 0.0, 0.0)


def test_parallel_single_axis_revisit_does_not_shift_the_tangential_axis():
    stack = sweep_stack()
    stack._begin_sweep(0.0)
    stack.slam.finish_sweep([(1, 0, False), (11, 0, True)], shift=0.05)    # one x-normal wall seen again: y is unconstrained
    stack._offer_correction(20.0, force=True)
    assert stack.events[-1]["source"] == "revisit-one-axis" and stack.events[-1]["verdict"] == "suppressed"
    assert stack.gate.correction == (0.0, 0.0, 0.0)


def test_merged_or_ambiguous_revisit_holds():
    stack = sweep_stack()
    stack._begin_sweep(0.0)
    stack.slam.finish_sweep([(1, 0, False), (2, 1, False)], merges=[(11, 2)], shift=0.05)    # slot merge touches a re-observed wall
    stack._offer_correction(20.0, force=True)
    assert stack.events[-1]["source"] == "revisit-merged" and stack.gate.correction == (0.0, 0.0, 0.0)
    stack._begin_sweep(0.0)
    stack.slam.finish_sweep([(1, 0, False), (2, 1, False)], rejected=1, shift=0.05)         # a refused association
    stack._offer_correction(30.0, force=True)
    assert stack.events[-1]["source"] == "revisit-ambiguous" and stack.gate.correction == (0.0, 0.0, 0.0)


def test_two_axis_revisit_shifts_the_frame_and_resets_the_budget():
    stack = sweep_stack()
    stack.tracker.P[0, 0] = 1e-4
    stack._begin_sweep(0.0)
    stack.slam.finish_sweep([(1, 0, False), (2, 1, False), (11, 0, True)], shift=0.03)
    stack._offer_correction(30.0, force=True)
    assert stack.events[-1]["source"] == "revisit" and stack.events[-1]["verdict"] == "accept"
    assert stack.gate.correction[0] == pytest.approx(0.03) and stack.tracker.P[0, 0] == 0.0


def test_an_unprocessed_sweep_cannot_set_the_reference_from_stale_associations():
    stack = NavStack([Goal(3.0, 0.0)], StackConfig(initial_sweep=False))
    stack.slam = FakeSlam()
    stack.slam_odom = (0.0, 0.0, 0.0)
    stack.slam.finish_sweep([(1, 0, True), (2, 1, True)])
    stack.summary_seen = stack.slam.sweep_summary["sweep"]                # that summary was already consumed (or is carried over)
    stack.state = "sweep"
    stack._begin_sweep(0.0)                                               # a sweep that is then skipped: no new summary
    stack.slam.shift = 0.04                                               # forward updates moved the SLAM pose in between
    stack._offer_correction(5.0, force=True)
    assert stack.gate.reference is None and stack.events[-1]["source"] == "sweep-unprocessed"
    assert stack.events[-1]["verdict"] == "suppressed"


def test_forward_updates_option_defaults_to_the_shared_behaviour_and_can_be_disabled():
    from openmbot.slam_lines import LineSlam
    assert NavStack([], StackConfig()).slam.forward_updates is True
    assert NavStack([], StackConfig(slam_forward_updates=False)).slam.forward_updates is False
    s = LineSlam(forward_updates=False)
    s.x[:3] = 0.0
    before = (s.x.copy(), s.P.copy())
    s._forward(1.0)
    assert (s.x == before[0]).all() and (s.P == before[1]).all()


def oblique_wall(angle_deg):
    """A long wall through (2, 0) whose normal is rotated by angle_deg from the beam axis (x)."""
    a = math.radians(angle_deg)
    check = SonarMapConsistency()
    check.set_walls([(2.0 - 3.0 * math.sin(a), 3.0 * math.cos(a), 2.0 + 3.0 * math.sin(a), -3.0 * math.cos(a))])
    return check


def test_consistency_predicts_an_echo_only_within_15_degrees_of_the_wall_normal():
    from openmbot.nav.validity import AMBIGUOUS
    # The +-15 deg beam sees wall normals rotated up to 15 + 15 deg from the axis: only its edge ray meets a wall rotated 30 deg.
    assert oblique_wall(0.0).expected(0.0, 0.0, 0.0) == pytest.approx(2.0, abs=1e-6)          # normal incidence unchanged
    assert oblique_wall(20.0).expected(0.0, 0.0, 0.0) is not AMBIGUOUS                          # edge rays at 5 deg: certain
    assert oblique_wall(20.0).expected(0.0, 0.0, 0.0) is not None
    boundary = oblique_wall(30.0)                                                               # best ray at 15 deg: inside the 12-18 band
    assert boundary.expected(0.0, 0.0, 0.0) == AMBIGUOUS
    assert all(boundary.update(0.0, 0.0, 0.0, 2.9, 0.01, 0.005) is None for _ in range(20)) and boundary.max_streak == 0
    grazing = oblique_wall(40.0)                                                                # best ray at 25 deg: no echo is predicted
    assert grazing.expected(0.0, 0.0, 0.0) is None
    assert all(grazing.update(0.0, 0.0, 0.0, 2.9, 0.01, 0.005) is None for _ in range(20)) and grazing.max_streak == 0


def test_recorded_doorway_trace_produces_no_inconsistency_evidence():
    """Replay of the last 3 s before a false 'localization inconsistent' stop (B-doorway-recorded, seed 42): the nearest predicted wall
    intersections there were at 41-56 deg incidence, outside the sonar's 15 deg limit, so no echo is predicted and none is judged."""
    fx = nav.json.loads((Path(__file__).parent / "fixtures" / "nav_doorway_false_inconsistent.json").read_text())
    check = SonarMapConsistency()
    check.set_walls(fx["walls"])
    evidence_after_scan = []
    for t, x, y, yaw, rng in fx["rows"]:
        sx, sy = x + 0.1065 * math.cos(yaw), y + 0.1065 * math.sin(yaw)
        assert check.update(sx, sy, yaw, rng, fx["pos_sigma"], math.radians(fx["yaw_sigma_deg"])) is None     # never a stop
        if t > 69.0 and check.last is not None:
            evidence_after_scan.append(check.last[2])
    # the rows right before the false stop (turning towards the doorway, walls at 41-56 deg incidence) are consistent
    assert all(z < 3.0 for z in evidence_after_scan) and check.max_streak < 5 and len(fx["rows"]) > 40


def test_would_exceed_uses_the_travel_heading_for_an_anisotropic_covariance():
    tracker = UncertaintyTracker(OdometryNoise(bias_var=0.0))
    tracker.P[:] = 0.0
    tracker.P[2, 2] = math.radians(1.0) ** 2             # heading error carried over the travel becomes lateral error
    tracker.P[1, 1] = 0.0203 ** 2                          # corridor: already uncertain along y, tight along x
    tracker.P[0, 0] = 0.002 ** 2
    assert tracker.check() is None
    along_y = tracker.would_exceed(1.0, 0.3, yaw=math.pi / 2)
    along_x = tracker.would_exceed(1.0, 0.3, yaw=0.0)
    assert along_x and not along_y                        # lateral growth (heading error) lands on y when travelling along x
    assert along_x != along_y


def reacquire_stack(max_relocalizations=3):
    stack = NavStack([Goal(3.0, 0.0)], StackConfig(initial_sweep=False, max_relocalizations=max_relocalizations))
    stack.slam = FakeSlam()
    stack.slam_odom = (0.0, 0.0, 0.0)
    stack.state = "sweep"
    stack._begin_sweep(0.0)
    stack.slam.finish_sweep([(1, 0, True), (2, 1, True)])
    stack._offer_correction(1.0, force=True)
    stack.state = "navigate"
    noisy = OdometryNoise(bias_var=0.01 ** 2)
    return stack, noisy


def drive_until(stack, noisy, t0, predicate, limit=15.0):
    t, x = t0, 0.0
    while t < t0 + limit and not predicate(stack) and stack.stop_reason is None:
        t += 0.01
        x += stack.cmd[0] * 0.01
        stack.on_odometry(t, x, 0.0, 0.0, noise=noisy)
        stack.on_sonar(t, 3.0)
        stack.step(t)
    return t


def test_bound_reached_while_clear_reacquires_in_place_and_continues_after_a_credible_sweep():
    stack, noisy = reacquire_stack()
    stack.relocalizations = 0
    t = drive_until(stack, noisy, 2.0, lambda s: s.state == "sweep")
    assert stack.state == "sweep" and stack.stop_reason is None and stack.relocalizations == 1
    stack._begin_sweep(0.0)
    stack.slam.finish_sweep([(1, 0, False), (2, 1, False)], shift=0.01)         # a new processed two-axis revisit
    stack.sweep_acc = 7.0
    stack.step(t + 0.01)                                                        # the sweep completes
    assert stack.state == "navigate" and stack.tracker.check() is None and stack.stop_reason is None


def test_bound_with_a_blocked_footprint_stops_instead_of_sweeping():
    stack, noisy = reacquire_stack()
    stack.grid.blocked_at = lambda x, y: True
    drive_until(stack, noisy, 2.0, lambda s: s.stop_reason is not None, limit=15.0)
    assert stack.stop_reason == "localization uncertain" and stack.relocalizations == 0
    assert "footprint" in next(e for e in stack.events if e["kind"] == "validity")["detail"]


def test_bound_with_attempts_exhausted_stops():
    stack, noisy = reacquire_stack(max_relocalizations=0)
    drive_until(stack, noisy, 2.0, lambda s: s.stop_reason is not None, limit=15.0)
    assert stack.stop_reason == "localization uncertain" and stack.state == "navigate"
    assert "reacquisition sweeps used" in next(e for e in stack.events if e["kind"] == "validity")["detail"]


def test_no_second_reacquisition_sweep_from_the_same_viewpoint():
    stack, noisy = reacquire_stack()
    stack.relocalizations = 0
    t = drive_until(stack, noisy, 2.0, lambda s: s.state == "sweep")
    pose = stack.pose_map()[:2]
    stack._begin_sweep(0.0)
    stack.slam.finish_sweep([(1, 0, False), (11, 0, True)], shift=0.0)          # only one axis: unsuccessful
    stack.sweep_acc = 7.0
    stack.step(t + 0.01)
    assert stack.state == "navigate" and stack.failed_reacq_pose == pytest.approx(pose)
    assert not stack.reacquire_allowed()                                        # same viewpoint: deferred
    assert "no new viewpoint" in stack._reacquire_note()
    stack.odom = (t, stack.odom[1] + 0.31, 0.0, 0.0)                            # one lookahead further along the route
    assert stack.reacquire_allowed()


def test_deferred_reacquisition_stops_at_the_hard_bound_before_a_new_viewpoint():
    stack, _ = reacquire_stack()
    fast = OdometryNoise(sigma_gyro=3.0, bias_var=1e-4)                                     # the bound is reached within a few centimetres
    stack.on_odometry(1.9, 0.0, 0.0, 0.0, noise=fast)
    stack.failed_reacq_pose = stack.pose_map()[:2]                              # an unsuccessful sweep right here
    drive_until(stack, fast, 2.0, lambda s: s.stop_reason is not None)
    assert stack.stop_reason == "localization uncertain" and stack.relocalizations == 0
    detail = next(e for e in stack.events if e["kind"] == "validity")["detail"]
    assert "no new viewpoint" in detail and stack.odom[1] < stack.cfg.new_viewpoint_m


def test_deferred_reacquisition_still_stops_for_stale_sonar():
    stack, noisy = reacquire_stack()
    stack.on_odometry(1.9, 0.0, 0.0, 0.0, noise=noisy)
    stack.failed_reacq_pose = stack.pose_map()[:2]
    t = drive_until(stack, noisy, 2.0, lambda s: s.cmd[0] > 0.1, limit=2.0)
    for k in range(60):                                                         # sonar stops arriving while driving
        t += 0.01
        stack.on_odometry(t, 0.0, 0.0, 0.0, noise=noisy)
        stack.step(t)
    assert stack.stopped_for == "stale sonar" and stack.cmd == (0.0, 0.0)


def test_a_merged_outcome_does_not_defer_the_next_reacquisition():
    stack, noisy = reacquire_stack()
    stack.relocalizations = 0
    t = drive_until(stack, noisy, 2.0, lambda s: s.state == "sweep")
    stack._begin_sweep(0.0)
    stack.slam.finish_sweep([(1, 0, False), (2, 1, False)], merges=[(11, 2)])
    stack.sweep_acc = 7.0
    stack.step(t + 0.01)
    assert stack.last_source == "revisit-merged" and stack.failed_reacq_pose is None
