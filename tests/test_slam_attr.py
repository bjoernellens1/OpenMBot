"""Host cost attribution (scripts/slam_attr.py, firmware/core/slam/slam_attr.h, tests/slam_attr_host.c): the instrumentation is inert unless
-DSLAM_ATTR, the instrumented replay of the frozen bench fixture reproduces the device bench's step / phase counts and reference pose, and
the full-state parity check separates identical from modified sources."""

import importlib.util
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
SPEC = importlib.util.spec_from_file_location("slam_attr", ROOT / "scripts" / "slam_attr.py")
A = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(A)

pytestmark = pytest.mark.skipif(
    not A.HOST_SUPPORTED or shutil.which("gcc") is None,
    reason="uses the Linux x86-64 timestamp counter and GCC host harness",
)
REF = (0.619169772, 0.009545073, 1.15837312)          # device-bench reference of the fixture (tests/test_slam_bench_c.py)


@pytest.mark.parametrize("name", ["slam_core", "slam_pipeline"])
def test_default_build_has_no_instrumentation(name):
    pre = subprocess.run(["gcc", "-E", "-P", "-I", str(A.SRC), str(A.SRC / f"{name}.c")], capture_output=True, text=True, check=True).stdout
    assert "slam_attr" not in pre and "attr_" not in pre and "ATTR_" not in pre      # every macro expands to nothing
    on = subprocess.run(["gcc", "-E", "-P", "-DSLAM_ATTR", "-I", str(A.SRC), str(A.SRC / f"{name}.c")], capture_output=True, text=True, check=True).stdout
    assert "slam_attr_cyc" in on


@pytest.fixture(scope="module")
def run(tmp_path_factory):
    exe = A.build_attr(tmp_path_factory.mktemp("attr"))
    return A.run_attr(exe, 3, True)


def test_replay_matches_device_bench_counts(run):
    assert run["records"] == 810 and run["sweeps"] == 3 and run["lines"] == 3 and run["fwd_updates"] == 61
    for got, ref in zip(run["pose"], REF):
        assert abs(got - ref) < 1e-4
    steps = {k: v["steps"] for k, v in run["categories"].items()}
    assert steps["ph_asm"] == 6 and steps["ph_starts"] == 14 and steps["ph_fit"] == 478 and steps["ph_select"] == 33
    assert steps["ph_frame"] == 3 and steps["ph_head"] == 6 and steps["ph_integ"] == 10 and steps["ph_merge"] == 3
    assert sum(v for k, v in steps.items() if k.startswith("idle")) == 813          # PH_IDLE steps of the device bench


def test_counts_of_the_idle_record_path(run):
    s = run["categories"]["idle_sonar_sweep_sample"]
    lib = {}
    for x in s["sections_mean_ns"].values():
        for f, n in x["lib"].items():
            lib[f] = lib.get(f, 0) + n
    assert round(lib["atan2f"]) == 2 and round(lib["asinf"]) == 1                    # quaternion conversion: yaw + roll + pitch
    assert s["counters_mean"]["poll_hit"] == 1 and s["counters_mean"]["poll_miss"] == 1   # one record per step, the second poll finds the ring empty
    assert run["categories"]["idle_empty_poll"]["steps"] == 3


def test_parity_separates_identical_and_modified_sources(tmp_path):
    same = A.parity(A.SRC, A.SRC, cases=("fixture",))["fixture"]
    assert same["bit_exact"] and same["max_dP"] == 0.0
    mod = tmp_path / "mod"
    mod.mkdir()
    shutil.copy(A.SRC / "slam_core.c", mod)
    src = (A.SRC / "slam_pipeline.c").read_text()
    assert "G.q = (slam_noise_t){0.01f," in src
    (mod / "slam_pipeline.c").write_text(src.replace("G.q = (slam_noise_t){0.01f,", "G.q = (slam_noise_t){0.0101f,"))
    assert not A.parity(mod, A.SRC, cases=("fixture",))["fixture"]["bit_exact"]
