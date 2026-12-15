"""The on-device SLAM bench (firmware/core/slam/slam_bench.c, docs/SLAM.md "On-device bench") on the host.

slam_bench.c is compiled with the strict flags of the pipeline qualification and replays the frozen input (slam_bench_data.h); the result
(walls, pose, counts) must equal the x86 harness replay of the same decoded data (tests/slam_pipeline_harness.c) and the reference values
documented for the device. The result struct is decoded with the same decoder as scripts/slam_bench_read.py.
"""

import importlib.util
import shutil
import struct
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "firmware" / "core" / "slam"


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, ROOT / path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


Q = _load("slam_c_qualify", "scripts/slam_c_qualify.py")
G = _load("gen_slam_bench_data", "scripts/gen_slam_bench_data.py")
R = _load("slam_bench_read", "scripts/slam_bench_read.py")

pytestmark = pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")
# Reference of the frozen fixture (independent regeneration, 810 records, host C and Python): device float32 result within 1e-4 m / rad.
REF = {"x": 0.619169772, "y": 0.009545073, "yaw": 1.15837312}
TOL = 1e-4


@pytest.fixture(scope="module")
def bench(tmp_path_factory):
    out = tmp_path_factory.mktemp("slam_bench")
    objs = []
    for name in ("slam_core", "slam_pipeline", "slam_bench"):
        obj = out / f"{name}.o"
        subprocess.run(["gcc", *Q.STRICT, "-I", str(SRC), "-c", str(SRC / f"{name}.c"), "-o", str(obj)], check=True)
        objs.append(str(obj))
    host = out / "host.o"
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-I", str(SRC), "-c", str(ROOT / "tests" / "slam_bench_host.c"),
                    "-o", str(host)], check=True)
    exe = out / "bench"
    subprocess.run(["gcc", "-o", str(exe), str(host), *objs, "-lm"], check=True)
    return exe


def run_bench(exe, reps=1):
    return R.decode(subprocess.run([str(exe), str(reps)], capture_output=True, check=True, timeout=120).stdout)


def test_checked_in_data_is_current():
    assert (SRC / "slam_bench_data.h").read_text() == G.render(G.records())


def test_default_run_matches_harness_replay_and_reference(bench):
    res = run_bench(bench)
    events = G.decode(G.records())
    assert len(events) == res["records"] == 810
    h = Q.run_c(Q.build(bench.parent), events)
    assert res["walls"] == h["walls"] == 3
    assert res["sweeps"] == h["stats"]["sweeps"] == 3
    assert res["lines"] == h["stats"]["lines"]
    assert res["fwd_updates"] == h["stats"]["fwd_updates"] == 61
    for key, i in (("x", 0), ("y", 1), ("yaw", 2)):
        assert abs(res[key] - h["pose"][i]) < TOL, key
        assert abs(res[key] - REF[key]) < TOL, key
    assert res["closures"] == h["stats"]["closures"] and res["merged"] == h["stats"]["merged"] and res["rejected"] == h["stats"]["rejected"]
    assert (res["ring_overflow"], res["ring_dropped"], res["ring_full"]) == (0, 0, 0)
    assert len(res["wall_list"]) == 3


def test_default_run_times_every_step(bench):
    res = run_bench(bench)
    assert res["timing_dropped"] == 0 and res["steps_recorded"] == res["step_calls"] > 0       # the percentiles cover the full trace
    s = res["step_cycles"]
    assert s["count"] == res["step_calls"] and 0 <= s["median"] <= s["p95"] <= s["max"]
    assert sum(p["count"] for p in res["phase_step_cycles"].values()) == s["count"]
    assert res["phase_step_cycles"]["fit"]["count"] > 0 and res["phase_step_cycles"]["integ"]["count"] > 0
    assert res["sweep0_cycles"] > 0 and res["total_cycles"] >= res["sweep0_cycles"]
    assert res["done"] == 1 and res["atomic"] == 0 and res["reps"] == 1


def test_repetitions_replay_identically_and_report_the_dropped_timing(bench):
    one, three = run_bench(bench), run_bench(bench, 3)
    for key in ("walls", "sweeps", "lines", "fwd_updates", "digest", "x", "y", "yaw"):
        assert one[key] == three[key], key
    assert three["reps"] == 3 and three["timing_dropped"] > 0 and three["steps_recorded"] == 4096    # only the first 4096 calls are timed


def test_decoder_rejects_bad_blobs_and_reads_a_synthetic_one():
    blob = bytearray(R.SIZE)
    struct.pack_into("<2I", blob, 0, R.MAGIC, 1)
    struct.pack_into("<I", blob, 4 * R.HEAD.index("walls"), 1)
    struct.pack_into("<I", blob, 4 * R.HEAD.index("cpu_hz"), 240_000_000)
    pos = 4 * (len(R.HEAD) + 3 + len(R.TAIL)) + 20 * (1 + len(R.PHASES))
    struct.pack_into("<4f2i", blob, pos, 1.0, 2.0, 3.0, 4.0, 2, 7)
    d = R.decode(bytes(blob))
    assert d["wall_list"] == [{"x0": 1.0, "y0": 2.0, "x1": 3.0, "y1": 4.0, "k": 2, "obs": 7}] and d["cpu_mhz"] == 240.0
    with pytest.raises(ValueError):
        R.decode(bytes(blob[:-4]))
    blob[0] ^= 1
    with pytest.raises(ValueError):
        R.decode(bytes(blob))


def test_result_layout_matches_the_c_struct(bench):
    assert len(subprocess.run([str(bench)], capture_output=True, check=True).stdout) == R.SIZE


def test_bench_is_opt_in_and_publishes_with_release_acquire():
    """Static checks: the device part exists only behind OPENMBOT_SLAM_BENCH, the result is published with release / acquire."""
    task = (SRC / "slam_bench_task.c").read_text()
    assert "__ATOMIC_RELEASE" in task and "__ATOMIC_ACQUIRE" in task and "PENDING_VERIFY" in task
    assert "mark_app_valid" not in task and "esp_restart" not in task          # the bench image never confirms itself
    ota = (ROOT / "firmware" / "core" / "native_ota.c").read_text()
    assert ota.count("#if OPENMBOT_SLAM_BENCH") == 3 and "OP_SLAM_BENCH" in ota          # include, reply size, the op: all guarded
    case = ota[ota.index("case OP_SLAM_BENCH"):]
    assert case.index("OPENMBOT_SLAM_BENCH_DONE") < case.index("openmbot_slam_bench_result()")   # copied only after DONE was seen
    core = (ROOT / "firmware" / "core" / "native_core.c").read_text()
    assert core.count("openmbot_slam_bench_start") == 1 and "#if OPENMBOT_SLAM_BENCH\n    openmbot_slam_bench_start" in core.replace("    #if", "#if")
    cmake = (ROOT / "firmware" / "core" / "micropython.cmake").read_text()
    default = cmake.split("# Temporary SLAM bench image")[0]
    assert "slam" not in default.lower()                                        # the default source list does not mention SLAM
