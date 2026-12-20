"""Sparse-sensing SLAM in the sim arena: deterministic seeds, a short drive with injected odometry drift."""

import importlib.util
import math
import time
from pathlib import Path

import numpy as np
import pytest

from scripts.slam_c_qualify import HISTORICAL_SONAR_GEOMETRY_M

from openmbot import slam, sparse_map
from openmbot.mapping import Calibration
from openmbot.sim_arena import floor_rgb
from openmbot.slam_live import LiveSlam, real_filter

SPEC = importlib.util.spec_from_file_location("slam_sim", Path(__file__).resolve().parent.parent / "scripts" / "slam_sim.py")
slam_sim = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(slam_sim)


@pytest.fixture(scope="module")
def run():
    # 5 % wheel scale error and a 0.004 rad/s gyro bias: odometry is 1.2 m off after two minutes
    return slam_sim.run_drive(waypoints=slam_sim.WAYPOINTS[:4], particles=40, seed=1, scale=1.05, gyro_bias_rps=0.004,
                              sonar_geometry=HISTORICAL_SONAR_GEOMETRY_M)


def test_true_pose_stays_inside_the_particle_cloud(run):
    pf = run["pf"]
    truth = run["trace"][-1][1]
    d = np.hypot(pf.poses[:, 0] - truth[0], pf.poses[:, 1] - truth[1])
    assert d.min() < 0.15
    yaw = np.abs(slam.wrap(pf.poses[:, 2] - truth[2]))
    assert yaw.min() < math.radians(5)
    assert pf.spread()[0] < 0.3


def test_slam_pose_beats_drifting_odometry(run):
    odo, est = slam_sim.pose_errors(run["trace"], 2), slam_sim.pose_errors(run["trace"], 3)
    assert odo[1] > 1.0                       # the injected drift really hurts
    assert est[0] < 0.5 * odo[0] and est[1] < 0.5 * odo[1]
    assert est[2] < 0.5 * odo[2]


def test_map_precision_not_worse_than_odometry_only(run):
    rows = slam_sim.summary(run)
    assert rows["slam"]["precision"] >= rows["odometry"]["precision"]
    assert rows["slam"]["recall"] >= rows["odometry"]["recall"]


def test_memory_scales_with_the_explored_area_not_the_window(run):
    pf = run["pf"]
    mem = pf.memory()
    assert mem["dense_per_particle"] == pf.nbx * pf.nby * 16 * 16 * 4 + 3 * 8            # one dense float32 window per particle
    assert mem["per_particle"] < 0.4 * mem["dense_per_particle"]                           # blocks only where something was seen
    assert mem["total"] < 0.4 * pf.n * mem["dense_per_particle"]
    empty = slam.GridSlam(60, seed=0).memory()
    assert empty["blocks"] == 0 and empty["total"] < 0.05 * 60 * mem["dense_per_particle"]
    assert np.array_equal(pf.refs[1:], np.bincount(pf.tab.ravel(), minlength=len(pf.refs))[1:])   # reference counts are exact


def _sweep(f, t0, x=0.0, y=0.0, yaw0=0.0, range_m=1.2, odom=(0.0, 0.0, 0.0)):
    """One 360 deg sweep at (x, y) over a ring of constant range; odom is an offset the odometry adds to the true pose."""
    f.begin_sweep()
    for i in range(215):
        yaw = slam.wrap(yaw0 + i / 32.0 * slam.SWEEP_RATE_RPS)
        f.add_sample(t0 + i / 32.0, (x + odom[0], y + odom[1], slam.wrap(yaw + odom[2])), range_m)
    f.end_sweep()


def test_resampled_particles_share_blocks_and_copy_on_write():
    f = slam.GridSlam(3, seed=0, noise=slam.Noise.none(), match=False)
    _sweep(f, 0.0)
    one = f.memory()["blocks"]
    assert one > 0 and f.refs[1:].max() == 1                       # every particle owns its blocks
    f.logw[:] = [0.0, -60.0, -60.0]
    f._resample()                                                   # all three descend from particle 0
    assert f.memory()["blocks"] <= one // 3 + 1 and f.refs[1:].max() == 3
    maps = [f.particle_grid(i).copy() for i in range(3)]
    assert all(np.array_equal(maps[0], m) for m in maps)
    _sweep(f, 10.0, range_m=1.0)                                    # writing copies only what it touches
    assert (f.refs[1:] == 1).any() and f.memory()["blocks"] > one // 3 + 1
    assert np.array_equal(f.pool[0], np.zeros((16, 16)))            # the shared empty block was never written


def _square_room_range(sx, sy, a, half=1.5):
    """Range of a ray from (sx, sy) at angle a to the walls of a square room of half-size `half` centred on the origin."""
    c, s = math.cos(a), math.sin(a)
    return min((math.copysign(half, d) - o) / d for o, d in ((sx, c), (sy, s)) if abs(d) > 1e-9)


def test_scan_matching_pulls_a_mis_odometered_sweep_back():
    end_yaw = slam.wrap(214 / 32.0 * slam.SWEEP_RATE_RPS)
    noise = slam.Noise(trans_per_m=0.01, rot_per_rad=0.01, yaw_walk=0.002, scale_prior=0, bias_prior=0)
    err = {False: [], True: []}
    for seed in (3, 4, 5):
        for match in (False, True):
            f = slam.GridSlam(20, seed=seed, noise=noise, match=match)
            for t0, yaw_off in ((0.0, 0.0), (10.0, math.radians(5.0))):                 # the second sweep's odometry is 5 deg off
                f.begin_sweep()
                for i in range(215):
                    yaw = slam.wrap(i / 32.0 * slam.SWEEP_RATE_RPS)
                    r = _square_room_range(slam.SENSOR_FORWARD_M * math.cos(yaw), slam.SENSOR_FORWARD_M * math.sin(yaw), yaw)
                    f.add_sample(t0 + i / 32.0, (0.0, 0.0, slam.wrap(yaw + yaw_off)), r)
                f.end_sweep()
            err[match].append(math.degrees(abs(slam.wrap(f.pose()[2] - end_yaw))))
            assert match is False or f.matched > 0
    assert np.mean(err[False]) - np.mean(err[True]) > 0.8                              # about a degree closer on average


def test_collapsed_cloud_triggers_the_recovery_rule():
    f = slam.GridSlam(40, seed=0)
    f.logw[:] = -80.0
    f.logw[0] = 0.0
    before = f.neff()
    f._resample()
    assert before < 4 and f.recoveries == 1 and f.poses[:, 0].std() > 0.015      # roughening tripled
    f.logw[:] = 0.0
    f._resample()
    assert f.recoveries == 1


def test_sweep_planner_triggers_on_distance_and_uncertainty():
    p = slam.SweepPlanner()
    assert p.update((0, 0, 0))                       # fresh robot sweeps first
    p.swept()
    assert not p.update((0, 0, 0))
    assert not p.update((0.5, 0, 0))
    assert not p.update((0.9, 0, 0))
    assert p.update((1.0, 0, 0))                     # about every metre travelled
    p.swept()
    assert not p.update((1.1, 0, 0), sigma_m=0.2)    # too soon after the last sweep
    assert p.update((1.4, 0, 0), sigma_m=0.2)        # uncertain after min_gap
    p.swept()
    assert p.update((1.8, 0, 0), sigma_yaw_rad=0.2)


def test_sweep_profile_is_slow_enough_for_sonar_coverage():
    p = slam.SweepPlanner()
    prof = p.profile()
    assert all(v == 0.0 and abs(w) <= math.radians(60) for v, w, _ in prof)
    assert sum(abs(w) * s for _, w, s in prof) >= 2 * math.pi
    assert 32.0 / math.degrees(max(abs(w) for _, w, _ in prof)) >= 0.5      # samples per degree at 32 Hz
    with pytest.raises(ValueError):
        slam.SweepPlanner(rate_rps=math.radians(90))


def test_multiscan_assembles_one_scan_per_sweep():
    f = slam.GridSlam(5, seed=0, noise=slam.Noise.none())
    f.begin_sweep()
    for i in range(215):
        f.add_sample(i / 32.0, (0.0, 0.0, slam.wrap(i / 32.0 * slam.SWEEP_RATE_RPS)), 1.5)
    n = len(f._scan["beams"])
    assert 100 <= n <= 125                               # decimated to about one beam per 3 degrees
    f.end_sweep()
    assert f.scans == 1 and f._scan is None


def test_reverse_odometry_preserves_heading_and_signed_travel():
    f = slam.GridSlam(particles=1, noise=slam.Noise.none())
    f.add_sample(0.0, (0.0, 0.0, 0.0), 0.8)
    f.add_sample(0.1, (-0.05, 0.0, -0.02), 0.85)
    f.add_sample(0.2, (-0.10, 0.001, -0.04), 0.9)
    assert f.pose() == pytest.approx((-0.10, 0.001, -0.04))


def test_live_slam_deduplicates_and_accepts_new_clock_after_reset():
    worker = LiveSlam(lambda: real_filter(Calibration(), (0.1, 0.0)))

    def wait_for_stamp(stamp):
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            stats = worker.snapshot()
            if stats.get("stamp_us") == stamp:
                return stats
            time.sleep(0.005)
        pytest.fail(f"SLAM did not process timestamp {stamp}")

    try:
        for i in range(14):
            stamp = 1_000_000 + i * 50_000
            pose = (2.0, -1.0, math.radians(i * 6))
            worker.submit(stamp, pose, 1.5)
            worker.submit(stamp, pose, 1.5)
        stats = wait_for_stamp(stamp)
        assert stats["samples"] == 14 and stats["scans"] == 1 and stats["dropped"] == 0
        worker.reset()
        assert worker.snapshot()["samples"] == 0
        worker.submit(10_000, (3.0, 2.0, 0.5), 1.2)
        assert wait_for_stamp(10_000)["pose"] == pytest.approx({"x": 3.0, "y": 2.0, "yaw": 0.5})
        during_gap = worker.snapshot((3.0, 3.0, 1.0), 1_000_000)
        assert during_gap["pose"] == pytest.approx({"x": 3.0, "y": 3.0, "yaw": 1.0})
        assert during_gap["stamp_us"] == 10_000 and during_gap["pose_t_us"] == 1_000_000
        assert during_gap["samples"] == 1 and during_gap["scans"] == 0
    finally:
        worker.close()


def test_exported_map_uses_the_sparse_map_block_format(run):
    sm = run["pf"].to_sparse_map()
    snap = sm.snapshot()
    assert snap["block"] == 16 and snap["res"] == run["res"] and snap["blocks"]
    key, sdf, w, occ = sparse_map.decode_block(snap["blocks"][0])
    assert len(occ) == 256 and isinstance(key, tuple)
    assert any(v >= sparse_map.OCC_SHOW for b in snap["blocks"] for v in sparse_map.decode_block(b)[3])


def test_floor_marks_are_conservative():
    marks = slam.FloorMarks(floor_rgb)
    spots = lambda x, y, yaw=0.0: [floor_rgb(x + slam.mbot2_spec.QUAD_X * math.cos(yaw) - s * math.sin(yaw),
                                             y + slam.mbot2_spec.QUAD_X * math.sin(yaw) + s * math.cos(yaw)) for s in slam.mbot2_spec.QUAD_SPOT_Y]
    cloud = np.array([(-1.0, -1.0, 0.0), (-1.0, -0.9, 0.0), (-1.0, -1.1, 0.0), (-1.0, -0.8, 0.0)])
    on_red = spots(-1.0, -1.0)
    assert marks.log_weights(cloud, on_red)[3] < 0.0                     # compact cloud on a mark: the off-mark particle loses
    grey = spots(-1.0, 0.2)
    assert not marks.log_weights(cloud, grey).any()                       # no mark seen: silent, nobody is penalised
    assert not marks.log_weights(cloud, [on_red[0], on_red[0], floor_rgb(0.3, 1.6 + 0.3), floor_rgb(0.3, 1.6 + 0.3)]).any()   # two colours: ambiguous
    far = np.array([(-1.0, 0.2, 0.0), (-1.0, 0.25, 0.0), (-1.0, 0.3, 0.0)])
    assert not marks.log_weights(far, on_red).any()                       # no particle predicts that colour: the mark is out of reach
    wide = np.array([(-1.0, -1.0, 0.0), (-1.0, 2.0, 0.0), (1.0, 0.0, 0.0), (-2.0, 1.5, 0.0)])
    assert not marks.log_weights(wide, on_red).any()                      # a cloud spread over metres is too uncertain to trust a mark


def test_own_pose_steering_reaches_the_waypoints_without_collisions():
    r = slam_sim.run_drive(waypoints=slam_sim.WAYPOINTS[:3], particles=30, seed=2, scale=1.05, gyro_bias_rps=0.004, steer="own")
    assert r["steer"] == "own" and r["reached"] == 3 and r["collisions"] == 0
    odo, est = slam_sim.pose_errors(r["trace"], 2), slam_sim.pose_errors(r["trace"], 3)
    assert est[0] < odo[0]


def test_floor_marks_penalise_a_wrong_pose():
    marks = slam.FloorMarks(floor_rgb)
    on_red_line = (-1.0, -1.0, 0.0)                       # the red line y = -1.0 runs under the quad sensor
    seen = [floor_rgb(on_red_line[0] + slam.mbot2_spec.QUAD_X, on_red_line[1] + y) for y in slam.mbot2_spec.QUAD_SPOT_Y]
    lw = marks.log_weights(np.array([on_red_line, (-1.0, -0.4, 0.0)]), seen)
    assert lw[0] == 0.0 and lw[1] < 0.0
