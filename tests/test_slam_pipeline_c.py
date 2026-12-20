"""The portable C pipeline (firmware/core/slam/slam_pipeline.c) against the Python reference (openmbot/slam_lines.py).

The C sources are built by scripts/slam_c_qualify.py with the strict host flags (-Wall -Wextra -Werror -Wshadow -Wconversion
-Wdouble-promotion -Wfloat-equal -Wvla -Wstack-usage=2048) and once more with -fsanitize=address,undefined; tests/slam_pipeline_harness.c
replays a sample stream through them. The C port stays disconnected from the native firmware (see docs/SLAM.md, "C pipeline qualification").
"""

import importlib.util
import math
import random
import shutil
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
SPEC = importlib.util.spec_from_file_location("slam_c_qualify", ROOT / "scripts" / "slam_c_qualify.py")
Q = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(Q)
L = Q.L

pytestmark = pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")
D_WALL = 1.0            # at 1 m the 3 mm + 0.5 % noise (8 mm) still gives a 2 mm offset (max 1.9 mm over 20 seeds)


@pytest.fixture(scope="module")
def exe(tmp_path_factory):
    return Q.build(tmp_path_factory.mktemp("slam_c"))


@pytest.fixture(scope="module")
def exe_historical(tmp_path_factory):
    return Q.build(tmp_path_factory.mktemp("slam_c_historical"), extra=Q.sonar_geom_flags(Q.HISTORICAL_SONAR_GEOMETRY_M))


@pytest.fixture(scope="module")
def exe_san(tmp_path_factory):
    try:
        return Q.build(tmp_path_factory.mktemp("slam_c_san"), sanitize=True)
    except Q.subprocess.CalledProcessError:
        pytest.skip("no ASan/UBSan runtime for gcc on this host (set SLAM_SAN_LIBDIR to a directory with libasan.so / libubsan.so)")


def check_wall(exe, bearing_deg, start_deg, seed):
    """One sweep of one wall: exactly one wall, offset within 2 mm and heading (bearing) within 0.5 deg of the analytic truth, and the
    same result as the Python reference to float32 precision. Returns (C result, Python result)."""
    bearing, start = math.radians(bearing_deg), math.radians(start_deg)
    events = Q.synthetic_sweep(bearing, D_WALL, start, seed)
    c, p = Q.run_c(exe, events), Q.run_py(events)
    k, heading = Q.single_wall_truth(bearing, start)
    assert len(c["lines"]) == 1 and c["walls"] == 1 and c["stats"]["sweeps"] == 1, c
    assert len(p["lines"]) == 1
    (off, kk, lo, hi), (poff, pk, plo, phi) = c["lines"][0], p["lines"][0]
    assert kk == k == pk
    assert abs(off - D_WALL) < 0.002                                           # offset vs the analytic distance
    assert math.degrees(abs(L.wrap(c["pose"][2] - heading))) < 0.5             # the wall bearing, seen as the building-frame heading
    assert abs(off - poff) < 5e-5 and abs(lo - plo) < 1e-3 and abs(hi - phi) < 1e-3
    assert math.degrees(abs(L.wrap(c["pose"][2] - p["pose"][2]))) < 0.01
    assert c["stats"]["rejected"] == c["stats"]["merged"] == c["stats"]["dropped"] == c["stats"]["overflow"] == 0
    return c, p


@pytest.mark.parametrize("seed", [0, 1, 2])
@pytest.mark.parametrize("bearing_deg", [25.0, -40.0])
def test_straight_wall_matches_truth_and_python(exe, bearing_deg, seed):
    check_wall(exe, bearing_deg, 0.0, seed)


@pytest.mark.parametrize("seed", [0, 1, 2])
@pytest.mark.parametrize("bearing_deg,start_deg", [
    (0.0, 0.0),            # start mid-plateau: the plateau is cut at the sweep start / end (the 0 / 2 pi boundary of the heading)
    (180.0, 180.0),        # the same, with the odometry quaternion yaw wrapping at +-pi inside the plateau
    (90.0, 90.0),
    (3.0, -3.0),           # start 6 deg before the normal
    (186.0, 0.0),          # the normal ends at +-180 deg of the end frame: the plateau straddles the +-pi wrap of the fitted bearing
    (-174.0, 0.0),
])
def test_wraparound_sweep_gives_one_wall(exe, bearing_deg, start_deg, seed):
    check_wall(exe, bearing_deg, start_deg, seed)


def check_sanitized_result(plain, sanitized):
    # Instrumented and ordinary binaries can round float32 operations
    # differently. Wall associations and counters still agree exactly.
    assert plain["stats"] == sanitized["stats"]
    assert plain["pose"] == pytest.approx(sanitized["pose"], rel=1e-6, abs=1e-6)
    assert len(plain["lines"]) == len(sanitized["lines"])
    for normal, instrumented in zip(plain["lines"], sanitized["lines"]):
        assert normal[1] == instrumented[1]
        assert normal == pytest.approx(instrumented, rel=1e-6, abs=1e-6)


def test_sanitizer_build_runs_clean_and_gives_the_same_result(exe, exe_san):
    cases = [(25.0, 0.0), (0.0, 0.0), (180.0, 180.0), (186.0, 0.0)]
    for bearing_deg, start_deg in cases:
        events = Q.synthetic_sweep(math.radians(bearing_deg), D_WALL, math.radians(start_deg), 5)
        a, b = Q.run_c(exe, events), Q.run_c(exe_san, events)          # run_c raises on a non-zero exit or any sanitizer report on stderr
        check_sanitized_result(a, b)


def garbage_stream(seed):
    """Hostile input: NaN / inf / negative / huge ranges and poses, more samples than SLAM_MAX_SAMPLES in a sweep, empty and nested sweeps."""
    rnd = random.Random(seed)
    ev, t = [], 100_000_000
    for sweep in range(6):
        ev.append(("B",))
        if sweep == 3:
            ev.append(("B",))
        for i in range(150 if sweep == 1 else (600 if sweep == 4 else 90)):
            t += 31250
            kind = rnd.random()
            r = rnd.choice([0.0, 0.02, 0.5, 1.0, 2.9, 3.0, 50.0, 1e6, -1.0, float("inf"), float("nan")]) if kind < 0.3 else rnd.uniform(0.2, 3.0)
            yaw = 0.0174 * i * (1.0 + 0.01 * sweep)
            ev.append(("S", t, Q.f32(rnd.uniform(-1, 1) * (1e6 if kind > 0.99 else 0.05)), 0.0, Q.f32(0.0), Q.quat_ypr(yaw, 0.0, 0.0), 0, Q.f32(r)))
        ev.append(("E",))
        if sweep == 2:
            ev.append(("E",))
        for i in range(30):                                          # driving samples between the sweeps (forward updates, tilted attitude)
            t += 31250
            ev.append(("S", t, Q.f32(0.01 * i), 0.0, Q.f32(0.0), Q.quat_ypr(0.0, 0.1 * (i % 3) - 0.1, 0.05), i % 5 == 0, Q.f32(rnd.uniform(0.1, 3.0))))
    return ev


@pytest.mark.parametrize("seed", range(3))
def test_hostile_input_stays_in_bounds_under_asan_ubsan(exe_san, seed):
    res = Q.run_c(exe_san, garbage_stream(seed))
    assert res["stats"]["overflow"] > 0                                # the 600-sample sweep really overran SLAM_MAX_SAMPLES
    assert 0 <= res["stats"]["lines"] <= 64


@pytest.mark.parametrize("name", ["rect+box", "L-shape"])
def test_real_sweeps_and_corrupted_ranges_under_asan_ubsan(exe, exe_san, name):
    """Multi-sweep room streams (walls, association, merging, forward updates) clean under the sanitizers, as is, and with 4 % of the
    ranges replaced by garbage / NaN / inf / huge values."""
    room, boxes, stops = Q.ROOMS[name]
    events, _, _ = Q.arena_sweeps(room, boxes, stops, 7)
    plain, san = Q.run_c(exe, events), Q.run_c(exe_san, events)
    check_sanitized_result(plain, san)
    assert plain["stats"]["lines"] >= 6
    rnd = random.Random(3)
    bad = [e if e[0] != "S" or rnd.random() > 0.04 else e[:7] + (Q.f32(rnd.choice([-1.0, 0.0, 1e-9, 7.0, 1e6, float("inf"), float("nan")])),) for e in events]
    Q.run_c(exe_san, bad)
    # non-finite / huge odometry poses and attitudes (a corrupt MAVLink frame) must not reach an int cast or an index
    nan, inf = float("nan"), float("inf")
    poses = [(nan, 0.0, 0.0), (inf, 0.0, 0.0), (1e30, -1e30, 0.0), (0.0, 0.0, nan), (0.0, 0.0, 1e30)]
    for period in (97, 500):
        worse = [(e[:2] + poses[i % 5] + e[5:]) if e[0] == "S" and i % period == 0 else e for i, e in enumerate(events)]
        worse = [e[:5] + ((nan,) * 4,) + e[6:] if e[0] == "S" and i % 211 == 0 else e for i, e in enumerate(worse)]
        res = Q.run_c(exe_san, worse)
        assert res["stats"]["gated"] > 0 and res["stats"]["lines"] >= 6          # corrupt poses are dropped, the map survives


def test_sparse_sweep_keeps_a_wall_across_missing_echoes(exe):
    bearing = math.radians(35)
    distance = 0.9
    bearings_per_turn = 96
    events = [("B",)]
    for i in range(2 * bearings_per_turn):
        yaw = i * math.tau / bearings_per_turn
        offset = math.remainder(yaw - bearing, math.tau)
        shoulder = max(abs(offset) - math.radians(15), 0.0)
        echo = None
        if shoulder < math.radians(38) and i % bearings_per_turn % 9:
            echo = (distance - Q.SF * math.cos(offset)) / math.cos(shoulder)
        events.append(Q.odo_sample(1_000_000 + i * 100_000, 0, 0, yaw, echo))
    events.append(("E",))
    native = Q.run_c(exe, events)
    reference = Q.run_py(events)
    assert len(native["lines"]) == len(reference["lines"]) == 1
    assert native["lines"][0][0] == pytest.approx(distance, abs=0.002)
    assert Q.compare(native, reference)["max_dc_m"] < 0.0001


def test_sweep_request_follows_the_python_sweep_planner(exe):
    """slam_sweep_request(): due for a fresh robot, cleared by the sweep, due again after the distance / uncertainty rule of
    slam.SweepPlanner (checked at every 3rd sample = the 10 Hz planner tick of the sim)."""
    sweep = Q.synthetic_sweep(math.radians(25.0), D_WALL, 0.0, 0)
    t0, yaw_end = 100_000_000, math.radians(366.0)
    first = [Q.odo_sample(t0 - 100_000, 0.0, 0.0, 0.0, None), ("Q",)]
    events = first + sweep[:1] + [("Q",)] + sweep[1:]
    drive = []
    for i in range(1, 160):                                            # 0.3 m/s straight on at 32 Hz after the sweep: 1.5 m
        drive.append(Q.odo_sample(sweep[-2][1] + i * 31250, 0.009375 * i, 0.0, yaw_end, None))
        if i % 3 == 0:
            drive.append(("Q",))
    events += drive
    res = Q.run_c(exe, events)
    assert res["req"][0] == (1, pytest.approx(math.radians(55.0), rel=1e-6), pytest.approx(math.radians(366.0), rel=1e-6))
    assert res["req"][1][0] == 0                                       # cleared by slam_sweep_begin()
    c_due = [r[0] for r in res["req"][2:]]
    # Python: same samples, planner ticked at the same instants
    planner, s, py_due, tick = Q.slam.SweepPlanner(), Q.L.LineSlam(), [], 0
    for e in events:
        if e[0] == "S":
            s.add_odometry6(e[1] * 1e-6, e[2], e[3], e[4], e[5], e[7] if e[7] > 0.0 else None, bool(e[6]))
            pose = (e[2], e[3], 0.0)
        elif e[0] == "B":
            planner.swept()
            s.begin_sweep()
        elif e[0] == "E":
            s.end_sweep()
        else:
            tick += 1
            if tick > 2:
                py_due.append(int(planner.update(pose, *s.spread())))
    assert len(py_due) == len(c_due) and 1 in c_due and 1 in py_due
    first_c, first_py = c_due.index(1), py_due.index(1)
    assert abs(first_c - first_py) <= 2 and first_c > 9               # not before 0.3 m (= 32 samples) of driving


@pytest.mark.parametrize("name", ["rect+box", "L-shape"])
@pytest.mark.parametrize("seed", [0, 1, 2])
def test_held_out_rooms_agree_with_python(exe, name, seed):
    """Rooms and boxes not used when SLAM v3 was tuned: C and Python find the same walls and the same EKF pose."""
    room, boxes, stops = Q.ROOMS[name]
    r = Q.room_case(name, room, boxes, stops, seed, exe)
    assert r["collisions"] == 0
    assert r["n_c"] == r["n_py"] == r["matched"] and r["only_c"] == r["only_py"] == 0
    assert r["max_dc_m"] < 1e-4 and r["max_dext_m"] < 5e-3
    assert r["pose_pos_m"] < 1e-3 and r["pose_yaw_deg"] < 0.02
    assert r["wheel_scale_d"] < 1e-4 and r["gyro_bias_d"] < 1e-5
    assert r["stats_c"]["closures"] == r["stats_py"]["closures"] and r["stats_c"]["rejected"] == r["stats_py"]["rejected"]
    assert r["c_truth_unmatched"] == r["py_truth_unmatched"] == 0
    assert abs(r["c_truth_max"] - r["py_truth_max"]) < 1e-3
    assert r["truth_pos_err_c"] < 0.15


@pytest.mark.parametrize("scenario,seed,merges,profile,binary", [
    ("lroom", 0, 0, Q.MODEL_SONAR_GEOMETRY_M, "exe"),
    # Preserve the exact published duplicate-merge witness, including its transducer geometry.
    ("laps", 3, 1, Q.HISTORICAL_SONAR_GEOMETRY_M, "exe_historical"),
])
def test_recorded_sim_drive_replays_identically(request, scenario, seed, merges, profile, binary):
    """Record the same sweep samples for C and Python without the C scheduler."""
    r = Q.replay_case(scenario, request.getfixturevalue(binary), seed, profile)
    assert r["stats_c"]["merged"] == r["stats_py"]["merged"] == merges
    assert r["n_c"] == r["n_py"] == r["matched"]
    assert r["max_dc_m"] < 1e-4 and r["pose_pos_m"] < 1e-3 and r["max_sweep_pose_m"] < 1e-3 and r["sweeps_with_line_count_diff"] == 0
    assert r["stats_c"]["closures"] == r["stats_py"]["closures"] and r["stats_c"]["rejected"] == r["stats_py"]["rejected"]
    assert r["stats_c"]["fwd_updates"] == r["stats_py"]["fwd_updates"]
