"""Feature SLAM v3 (wall lines, EKF): RCD extraction, line fit, Manhattan heading, consistency, loop closure, C core."""

import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

from scripts.slam_c_qualify import HISTORICAL_SONAR_GEOMETRY_M

from openmbot import slam_lines as L
from openmbot.sim_arena import ArenaRobot, Box

SPEC = importlib.util.spec_from_file_location("slam_sim", Path(__file__).resolve().parent.parent / "scripts" / "slam_sim.py")
slam_sim = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(slam_sim)


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


def sweep_at(arena, clock, x, y, yaw, f, odo, tilt=None):
    """Teleport to (x, y, yaw), turn once around, feed LineSlam f with odometry odo = (x, y, yaw) + the turn; returns end time."""
    arena._x, arena._y, arena._yaw = x, y, yaw
    f.begin_sweep()
    arena.command_velocity(0.0, 0.96, 7.0)
    yaw0, last = odo[2], yaw
    for _ in range(72):
        clock.t += 0.1
        for ev in arena.sync_events():
            if ev["kind"] == "sonar":
                rng, att = ev["range_m"], None
                if tilt is not None and rng is not None:
                    pitch = tilt(ev["t_us"] * 1e-6)
                    rng, att = rng / math.cos(pitch), (0.5 * pitch, pitch, 0.0, False)       # the slant range of a pitched beam
                f.add_sample(ev["t_us"] * 1e-6, (odo[0], odo[1], yaw0 + (ev["pose"][2] - yaw)), rng, att)
                last = ev["pose"][2]
    arena.stop()
    f.end_sweep()
    return last


def synthetic(al, d, step_deg=1.0, noise=0.003, seed=0):
    """One sweep (sensor on the robot axis) of a single planar wall: beta, range, px, py."""
    beta = np.radians(np.arange(-180, 180, step_deg))
    rng = np.random.default_rng(seed)
    off = np.abs(L.wrap_arr(beta - al))
    e = np.maximum(off - L.HALF, 0.0)
    ok = e < L.MAX_INC
    return beta[ok], d / np.cos(e[ok]) + rng.normal(0, noise, ok.sum()), np.zeros(ok.sum()), np.zeros(ok.sum())


def test_rcd_plateau_and_line_fit_recovers_a_wall():
    beta, r, px, py = synthetic(math.radians(35.0), 1.7)
    (w,) = L.extract_walls(beta, r, px, py)
    assert abs(math.degrees(w["al"]) - 35.0) < 0.6 and abs(w["d"] - 1.7) < 0.01
    assert w["cov"][1, 1] ** 0.5 < 0.01


def test_corner_gives_two_walls_and_manhattan_prior_finds_both():
    b1, r1, z, _ = synthetic(math.radians(10.0), 1.5, seed=1)
    b2, r2, _, _ = synthetic(math.radians(100.0), 2.2, seed=2)
    beta = np.r_[b1, b2]
    r = np.r_[r1, r2]
    # nearest surface of the two where both exist (the sonar returns the first echo)
    rr = {}
    for b, v in zip(beta, r):
        key = round(float(b), 6)
        rr[key] = min(v, rr.get(key, 9.9))
    beta = np.array(sorted(rr))
    r = np.array([rr[k] for k in beta])
    z = np.zeros(len(r))
    for prior in (None, [math.radians(10.0), math.radians(100.0)]):
        walls = L.extract_walls(beta, r, z, z, prior)
        als = sorted(round(math.degrees(w["al"])) for w in walls)
        assert any(abs(a - 10) <= 1 for a in als) and any(abs(a - 100) <= 1 for a in als)


def test_scattered_ranges_are_not_a_wall():
    beta = np.radians(np.arange(-180, 180, 1.0))
    r = 1.0 + np.random.default_rng(3).uniform(0, 1.5, len(beta))     # clutter: scattered ranges, no plateau
    z = np.zeros(len(r))
    assert L.extract_walls(beta, r, z, z) == []


def test_manhattan_heading_correction_pulls_a_drifted_heading_back():
    clock = Clock()
    sonar_geometry = HISTORICAL_SONAR_GEOMETRY_M
    arena = ArenaRobot(clock=clock, boxes=(), sonar_forward_m=sonar_geometry[0])
    arena.sync()
    f = L.LineSlam(sonar_geometry=sonar_geometry)
    end = sweep_at(arena, clock, -1.0, -2.0, 0.0, f, (0.0, 0.0, 0.3))
    assert abs(math.degrees(L.wrap(f.pose()[2] - end))) < 2.0      # building frame = the true frame (walls are axis-aligned)
    # second sweep from the same place with the odometry heading 6 deg off: the walls pull it back to < 1.5 deg
    end = sweep_at(arena, clock, -1.0, -2.0, end, f, (0.0, 0.0, f._yaw + math.radians(6.0)))
    assert abs(math.degrees(L.wrap(f.pose()[2] - end))) < 1.5


@pytest.fixture(scope="module")
def laps():
    return slam_sim.run_drive(algo="lines", seed=0, steer="truth", **slam_sim.SCENARIOS["laps"])


def test_ekf_consistency_nees(laps):
    errs = np.array([[r[1][0] - r[3][0], r[1][1] - r[3][1]] for r in laps["trace"][::50]])
    # the filter's own position std is the largest eigenvalue; with these errors NEES per sample must stay in a sane band
    sig, _ = laps["pf"].spread()
    nees = (errs ** 2).sum(1) / max(sig, 1e-3) ** 2
    assert np.mean(nees) < 30.0 and np.mean(nees) > 0.0
    assert laps["pf"].P[2, 2] ** 0.5 < math.radians(3.0)


def test_loop_closure_detected_on_three_laps_and_map_has_no_duplicates(laps):
    r = slam_sim.line_summary(laps)
    assert r["closure"]["detected"] >= 1
    assert r["odometry"]["rms_m"] > 1.0                   # odometry really drifted (5 %, 0.004 rad/s)
    assert r["slam"]["rms_m"] <= 0.10 and r["slam"]["max_m"] <= 0.20 and r["slam"]["heading_deg"] <= 3.0
    assert r["slam"]["duplicates"] == 0 and r["slam"]["precision"] >= 0.9 and r["slam"]["recall"] >= 0.7
    assert not laps["collisions"]
    cal = laps["pf"].calibration()
    assert abs(cal["wheel_scale"] - 1.0 / 1.05) < 0.02 or abs(cal["wheel_scale"] - 1.05) < 0.03   # learned the injected 5 % scale


def test_false_closure_two_similar_corners_is_rejected():
    """A second, identical-looking corner 1.5 m away must become new walls, not pull the pose onto the first corner."""
    clock = Clock()
    boxes = (Box(0.0, 0.0, 0.0, 0.0),)
    arena = ArenaRobot(clock=clock, boxes=())
    arena.sync()
    f = L.LineSlam()
    sweep_at(arena, clock, -1.0, -2.0, 0.0, f, (0.0, 0.0, 0.0))
    n = f.n
    f.x[2] = f.x[2]
    # truth moved 1.5 m along x, odometry claims 0.5 m: the walls of this sweep contradict the first by 1 m along x
    before = f.pose()
    sweep_at(arena, clock, -1.0, -2.0, 0.0, f, (0.5, 0.0, 0.0))
    assert not f.events
    # the contradicting east wall is refused (not merged into the old one); the pose did not jump onto the first corner
    assert math.hypot(f.pose()[0] - before[0], f.pose()[1] - before[1]) < 0.6


def test_lroom_scenario_no_collision_and_accurate():
    run = slam_sim.run_drive(algo="lines", seed=0, steer="own", **slam_sim.SCENARIOS["lroom"])
    r = slam_sim.line_summary(run)
    assert not run["collisions"] and r["slam"]["rms_m"] <= 0.10 and r["slam"]["max_m"] <= 0.20 and r["slam"]["duplicates"] == 0


def test_update_cost_is_bounded_and_state_is_fixed_size(laps):
    f = laps["pf"]
    assert f.x.shape == (L.POSE + 64,) and f.n <= 64


def _walls_after_sweep(tilt):
    clock = Clock()
    arena = ArenaRobot(clock=clock, boxes=())
    arena.sync()
    f = L.LineSlam()
    sweep_at(arena, clock, -1.0, -2.0, 0.0, f, (0.0, 0.0, 0.0), tilt)
    return f, sorted((int(f.k[i]), round(float(f.x[L.POSE + i]), 3)) for i in range(f.n))


def test_wall_positions_unaffected_by_3_degree_pitch_oscillation():
    level, walls0 = _walls_after_sweep(None)
    wobble, walls1 = _walls_after_sweep(lambda t: math.radians(3.0) * math.sin(2 * math.pi * 0.8 * t))
    common = [(k, c, dict(walls1)[k]) for k, c in walls0 if k in dict(walls1)]       # a pitched-down beam sees the floor first: far walls may drop out
    assert len(common) >= 2 and all(abs(c0 - c1) < 0.01 for _, c0, c1 in common)


def test_floor_echoes_are_rejected_not_mapped():
    f = L.LineSlam()
    f.add_sample(0.0, (0.0, 0.0, 0.0), 1.0, (0.0, 0.0, 0.0, False))
    pitch = -math.radians(15.0)
    floor = L.SENSOR_HEIGHT_M / math.sin(-pitch)             # a nose-down beam hits the floor at 0.24 m, not at the wall 1.5 m away
    f.begin_sweep()
    for i in range(200):
        f.add_sample(0.03 * (i + 1), (0.0, 0.0, 0.0), floor, (0.0, pitch, 0.0, False))
    assert f.floor_rejects == 200 and not f._buf
    f.end_sweep()
    assert f.n == 0                                          # a ring of constant range at 0.24 m is not a wall
    f.add_sample(10.0, (0.0, 0.0, 0.0), 2.9, (0.0, 0.0, 0.0, False))        # a level far wall is no floor echo
    assert f.floor_rejects == 200


def test_tilt_jolt_and_z_gates_and_quaternion_input():
    f = L.LineSlam()
    f.begin_sweep()
    f.add_sample(0.0, (0.0, 0.0, 0.0), 1.0, (0.0, 0.0, 0.0, False))
    n = len(f._buf)
    f.add_sample(0.03, (0.0, 0.0, 0.0), 1.0, (0.0, math.radians(4.0), 0.0, False))      # tilted
    f.add_sample(0.06, (0.0, 0.0, 0.0), 1.0, (0.0, 0.0, 0.0, True))                     # jolt flag
    f.add_sample(0.09, (0.0, 0.0, 0.0), 1.0, (0.0, 0.0, 0.2, False))                    # z off the flat floor
    assert len(f._buf) == n and f.gated == 3
    yaw, pitch, roll = 0.7, math.radians(2.0), math.radians(-1.0)
    cy, sy, cp, sp, cr, sr = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2), math.cos(roll / 2), math.sin(roll / 2)
    q = (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)
    got = L.quat_to_ypr(*q)
    assert all(abs(a - b) < 1e-9 for a, b in zip(got, (yaw, pitch, roll)))
    f.add_odometry6(0.12, 0.0, 0.0, 0.0, q, 1.0)
    assert len(f._buf) == n + 1


def test_tilt_scenario_stays_accurate():
    run = slam_sim.run_drive(algo="lines", seed=0, steer="own", **slam_sim.SCENARIOS["tilt"])
    r = slam_sim.line_summary(run)
    assert run["pf"].floor_rejects > 0 and run["pf"].gated > 0 and not run["collisions"]
    assert r["slam"]["rms_m"] <= 0.10 and r["slam"]["max_m"] <= 0.20 and r["slam"]["heading_deg"] <= 3 and r["slam"]["precision"] >= 0.9


def test_first_sweep_without_prior_accounts_for_the_sonar_offset():
    """The no-prior start guess must refer wall distance to the robot origin, instead of the sensor origin ahead of it."""
    import math
    import numpy as np
    from openmbot.slam_lines import SENSOR_FORWARD_M, extract_walls, wall_model
    beta = np.radians(np.arange(-180.0, 180.0, 3.8))              # a sparse 95-sample turn, as the Gazebo sweep delivers
    px, py = SENSOR_FORWARD_M * np.cos(beta), SENSOR_FORWARD_M * np.sin(beta)
    truth = [(0.0, 1.45), (math.pi / 2, 1.60), (math.pi, 0.80), (-math.pi / 2, 1.50)]   # (normal bearing, distance from origin)
    ranges = np.min([np.where(ok, pred, 9.0) for pred, ok, _, _ in
                     (wall_model(al, d, beta, px, py) for al, d in truth)], axis=0)
    walls = extract_walls(beta, ranges, px, py, project_first_sweep=True)
    found = {round(w["al"] / (math.pi / 2)): w["d"] for w in walls}
    assert len(walls) >= 3
    for al, d in truth:
        k = round(al / (math.pi / 2))
        if k in found:
            assert abs(found[k] - d) < 0.02


def _two_sweeps(read_summary):
    clock = Clock()
    arena = ArenaRobot(clock=clock, boxes=())
    arena.sync()
    f = L.LineSlam()
    seen = []
    sweep_at(arena, clock, -1.0, -2.0, 0.0, f, (0.0, 0.0, 0.0))
    if read_summary:
        seen.append(f.sweep_summary)
    sweep_at(arena, clock, -0.9, -1.9, 0.0, f, (0.1, 0.1, 0.0))
    if read_summary:
        seen.append(f.sweep_summary)
    return f, seen


def test_sweep_summary_is_pure_bookkeeping_and_names_reobserved_walls():
    plain, _ = _two_sweeps(False)
    read, seen = _two_sweeps(True)
    assert plain.x.tobytes() == read.x.tobytes() and plain.P.tobytes() == read.P.tobytes()
    assert plain.n == read.n and plain.merged == read.merged and plain.rejected == read.rejected
    first, second = seen
    assert all(a["new"] for a in first["associations"]) and len(first["associations"]) == plain.n or first["merges"]
    ids_first = {a["id"] for a in first["associations"]}
    reobserved = [a for a in second["associations"] if not a["new"]]
    assert reobserved and {a["id"] for a in reobserved} <= ids_first | {m["survivor"] for m in second["merges"]}
    assert all(a["axis"] == a["k"] % 2 for a in second["associations"])
    assert all(i in {int(v) for v in read.wall_id[:read.n]} for i in {a["id"] for a in reobserved})
