"""Sparse-sensing SLAM in the sim arena: deterministic seeds, a short drive with injected odometry drift."""

import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

from openmbot import slam, sparse_map
from openmbot.sim_arena import floor_rgb

SPEC = importlib.util.spec_from_file_location("slam_sim", Path(__file__).resolve().parent.parent / "scripts" / "slam_sim.py")
slam_sim = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(slam_sim)


@pytest.fixture(scope="module")
def run():
    # 5 % wheel scale error and a 0.004 rad/s gyro bias: odometry is 1.2 m off after two minutes
    return slam_sim.run_drive(waypoints=slam_sim.WAYPOINTS[:4], particles=60, seed=1, scale=1.05, gyro_bias_rps=0.004)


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


def test_memory_is_bounded_per_particle(run):
    pf = run["pf"]
    before = pf.grids.nbytes
    assert pf.bytes_per_particle == pf.h * pf.w * 4 + 3 * 8
    assert pf.bytes_per_particle < 200_000
    pf._resample()
    assert pf.grids.nbytes == before and pf.grids.shape[0] == pf.n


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


def test_exported_map_uses_the_sparse_map_block_format(run):
    sm = run["pf"].to_sparse_map()
    snap = sm.snapshot()
    assert snap["block"] == 16 and snap["res"] == run["res"] and snap["blocks"]
    key, sdf, w, occ = sparse_map.decode_block(snap["blocks"][0])
    assert len(occ) == 256 and isinstance(key, tuple)
    assert any(v >= sparse_map.OCC_SHOW for b in snap["blocks"] for v in sparse_map.decode_block(b)[3])


def test_floor_marks_penalise_a_wrong_pose():
    marks = slam.FloorMarks(floor_rgb)
    on_red_line = (-1.0, -1.0, 0.0)                       # the red line y = -1.0 runs under the quad sensor
    seen = [floor_rgb(on_red_line[0] + slam.mbot2_spec.QUAD_X, on_red_line[1] + y) for y in slam.mbot2_spec.QUAD_SPOT_Y]
    lw = marks.log_weights(np.array([on_red_line, (-1.0, -0.4, 0.0)]), seen)
    assert lw[0] == 0.0 and lw[1] < 0.0
