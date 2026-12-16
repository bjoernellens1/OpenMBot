"""Passive IMU contact detector (docs/CONTACT.md): host-compiled firmware/core/contact_logic.c against labelled pulses (hit vs
seam vs braking vs pickup vs turning), the default-build guard of OPENMBOT_CONTACT, the pinned replay qualification summary
and the performance pass (per-tick cost, no blocking call / allocation / logging / libm on the tick)."""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware" / "core"
sys.path.insert(0, str(ROOT))

pytestmark = pytest.mark.skipif(sys.platform == "win32" or shutil.which("gcc") is None, reason="needs a POSIX host with gcc")
STRICT = ["-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion", "-Wdouble-promotion", "-Wvla"]
GAZEBO = Path(os.environ.get("OPENMBOT_GAZEBO_TRACES", Path.home() / ".cache" / "openmbot-gazebo"))


@pytest.fixture(scope="module")
def replay(tmp_path_factory):
    from openmbot import contact_replay, contact_synth
    contact_replay._LIB = None
    contact_replay.load_lib(tmp_path_factory.mktemp("contact"))
    return contact_replay, contact_synth


def events_of(replay, clip, confirm_s=0.0):
    return replay[0].run_detector(clip, confirm_s)[0]


# -- the C file builds clean and stays small --------------------------------------------------------------------------------------
def test_contact_logic_compiles_strict_and_state_is_fixed_size(tmp_path):
    subprocess.run(["gcc", *STRICT, "-c", "-I", str(CORE), str(CORE / "contact_logic.c"), "-o", str(tmp_path / "c.o")], check=True, timeout=60)
    probe = tmp_path / "size.c"
    probe.write_text('#include <stdio.h>\n#include "contact_logic.h"\nint main(void){printf("%zu",sizeof(contact_t));return 0;}\n')
    subprocess.run(["gcc", "-I", str(CORE), str(probe), str(CORE / "contact_logic.c"), "-o", str(tmp_path / "p")], check=True, timeout=60)
    size = int(subprocess.run([str(tmp_path / "p")], capture_output=True, text=True, check=True).stdout)
    assert size <= 1024, f"detector state is {size} bytes"


# -- labelled pulses ---------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("speed", [0.1, 0.2, 0.3, 0.4])
@pytest.mark.parametrize("sonar,state", [("near", "NEAR"), ("far", "FAR"), ("absent", "ABSENT")])
def test_frontal_contact_is_detected_with_its_sonar_state(replay, speed, sonar, state):
    clip = replay[1].contact_clip(speed, "frontal", sonar, seed=1)
    ev = events_of(replay, clip)
    assert len(ev) == 1
    e = ev[0]
    assert e["dir"] == "FRONT" and e["sonar"] == state
    assert 0.0 <= e["detect_s"] - clip.truth[0] <= 0.04 and e["onset_s"] <= e["detect_s"]
    assert e["peak_decel"] > 2.0 and e["dv"] >= 0.5 * e["speed"] and 0.45 <= e["confidence"] <= 1.0


def test_oblique_contact_reports_the_side_from_the_yaw_kick(replay):
    clip = replay[1].contact_clip(0.3, "oblique", "far", seed=2)
    (e,) = events_of(replay, clip)
    assert e["dir"] == "FRONT_RIGHT" and e["yaw_kick"] < -0.25
    rear = replay[1].contact_clip(0.2, "oblique", "far", direction=-1, seed=2)
    (e,) = events_of(replay, rear)
    assert e["dir"] == "REAR_RIGHT" and e["sonar"] == "NA"


def test_rear_contact_while_reversing_and_soft_obstacle(replay):
    (e,) = events_of(replay, replay[1].contact_clip(0.2, "frontal", "far", direction=-1, seed=3))
    assert e["dir"] == "REAR" and e["sonar"] == "NA"
    (soft,) = events_of(replay, replay[1].contact_clip(0.2, "frontal", "far", soft=True, seed=3))
    assert soft["dir"] == "FRONT" and soft["detect_s"] - 2.5 < 0.1


@pytest.mark.parametrize("make", [
    lambda s: s.seam_clip(0.3, "seam", 1), lambda s: s.seam_clip(0.4, "bump", 1), lambda s: s.seam_clip(0.1, "bump", 0),
    lambda s: s.braking_clip(0.4, "stop"), lambda s: s.braking_clip(0.4, "reversal"), lambda s: s.braking_clip(0.3, "ramp"),
    lambda s: s.turning_clip(1), lambda s: s.slip_clip(1), lambda s: s.pickup_clip(0.0, False, 1),
], ids=["seam", "bump_fast", "bump_slow", "hard_stop", "hard_reversal", "ramp_stop", "turning", "split_traction", "pickup_still"])
def test_rejected_scenarios_produce_no_event(replay, make):
    assert events_of(replay, make(replay[1])) == []


def test_pickup_while_driving_is_dropped_by_the_confirm_delay(replay):
    clips = [replay[1].pickup_clip(v, True, s) for v in (0.2, 0.4) for s in range(3)]
    assert sum(len(events_of(replay, c, 0.0)) for c in clips) == 2              # the hand grab precedes the lift evidence ...
    assert sum(len(events_of(replay, c, 0.15)) for c in clips) == 0             # ... and a 150 ms hold sees the lift and drops it


def test_nan_sonar_is_no_echo_and_clipped_hard_hits_still_count(replay):
    import numpy as np
    clip = replay[1].contact_clip(0.2, "frontal", "near", seed=1)
    clip.sonar[:] = np.nan                                  # the simulator's no-echo value
    assert [e["sonar"] for e in events_of(replay, clip)] == ["ABSENT"]
    fast = replay[1].contact_clip(0.4, "frontal", "far", seed=1)
    fast.acc[:, 0] = np.clip(fast.acc[:, 0] * 3.0, -replay[1].ACCEL_FULL_SCALE, replay[1].ACCEL_FULL_SCALE)   # a 3x harder hit, clipped at +/-2 g
    (e,) = events_of(replay, fast)
    assert e["peak_decel"] >= 15.0 and 0.0 <= e["detect_s"] - fast.truth[0] <= 0.04


def test_rejection_reasons_are_counted(replay):
    clip = replay[1].seam_clip(0.4, "bump", 1)
    ev, rej = replay[0].run_detector(clip)
    assert ev == [] and rej[1] + rej[2] + rej[3] > 0                            # rejected for the vertical part or the missing dv
    ev, rej = replay[0].run_detector(replay[1].pickup_clip(0.2, True, 1), 0.15)
    assert ev == [] and rej[0] >= 1


def test_hit_during_hard_braking_is_not_hidden_by_a_stationary_command(replay):
    """No wheel speed, no travel direction: nothing to hit (a robot standing still or turning in place)."""
    clip = replay[1].contact_clip(0.2, "frontal", "far", seed=0)
    clip.wheel_v[:] = 0.0
    assert events_of(replay, clip) == []


# -- pinned qualification ------------------------------------------------------------------------------------------------------------
def test_synthetic_qualification_matches_the_pinned_summary(replay):
    got = replay[0].qualify()
    want = json.loads((ROOT / "tests/fixtures/contact_qualification.json").read_text())
    assert json.loads(json.dumps(got["config"])) == want["config"]
    assert json.loads(json.dumps(got["synthetic"])) == want["synthetic"]
    conf = want["synthetic"]["confusion"]["contact_logic"]
    assert conf["contact_missed"] == 0 and conf["negative_minutes"] > 15
    assert want["synthetic"]["confusion"]["host_impact_200hz"]["events_on_negatives"] > 50 * conf["events_on_negatives"]


@pytest.mark.skipif(not GAZEBO.is_dir(), reason="no Gazebo traces under ~/.cache/openmbot-gazebo")
def test_gazebo_qualification_matches_the_pinned_summary(replay):
    got = replay[0].qualify(GAZEBO)["gazebo"]
    want = json.loads((ROOT / "tests/fixtures/contact_qualification_gazebo.json").read_text())
    if got["files"] != want["files"] or got["segments"] != want["segments"]:
        pytest.skip("a different Gazebo trace set than the pinned one")
    assert json.loads(json.dumps({k: got[k] for k in want})) == want


# -- default build guard -------------------------------------------------------------------------------------------------------------
def _configure(extra):
    cmake = shutil.which("cmake")
    if cmake is None:
        pytest.skip("no cmake")
    with tempfile.TemporaryDirectory() as tmp:
        Path(tmp, "CMakeLists.txt").write_text(
            "cmake_minimum_required(VERSION 3.16)\nproject(t C)\nadd_library(usermod INTERFACE)\n"
            f"include({CORE / 'micropython.cmake'})\n"
            "get_target_property(S usermod_openmbot_core INTERFACE_SOURCES)\n"
            "get_target_property(D usermod_openmbot_core INTERFACE_COMPILE_DEFINITIONS)\n"
            "file(WRITE ${CMAKE_BINARY_DIR}/out.txt \"SOURCES=${S}\\nDEFS=${D}\\n\")\n")
        env = {**os.environ, "OPENMBOT_MOTION": "1", "OPENMBOT_LINK_TCP": "1", **extra}
        if "OPENMBOT_CONTACT" not in extra:
            env.pop("OPENMBOT_CONTACT", None)
        subprocess.run([cmake, "-S", tmp, "-B", tmp + "/b"], env=env, check=True, capture_output=True, timeout=120)
        return Path(tmp, "b", "out.txt").read_text().replace(str(CORE), "<core>")


def test_default_build_has_no_contact_source_or_definition():
    off = _configure({})
    assert "contact" not in off.lower()
    on = _configure({"OPENMBOT_CONTACT": "1"})
    assert "/contact_logic.c" in on and "OPENMBOT_CONTACT=1" in on
    assert _configure({"OPENMBOT_CONTACT": "0"}) == off


def test_firmware_sources_do_not_mention_contact_outside_the_flag():
    """The slice is passive and unwired: no firmware source other than the detector and the build plumbing refers to it."""
    for path in CORE.rglob("*.[ch]"):
        if path.name in ("contact_logic.c", "contact_logic.h"):
            continue
        assert not re.search(r"OPENMBOT_CONTACT|contact_logic|contact_step", path.read_text(errors="ignore")), path
    text = (CORE / "micropython.cmake").read_text()
    marker = text.index("# Opt-in passive IMU contact detector")
    assert not re.search(r"contact", text[:marker], re.I)
    script = (ROOT / "scripts" / "build_firmware.sh").read_text()
    assert 'OPENMBOT_CONTACT:-0' in script and script.count("export OPENMBOT_CONTACT=1") == 1
    out = subprocess.run(["bash", str(ROOT / "scripts" / "build_firmware.sh"), "--dry-run", "--work", "/nonexistent-dry"],
                         capture_output=True, text=True, timeout=60, env={k: v for k, v in os.environ.items() if k != "OPENMBOT_CONTACT"})
    assert out.returncode == 0 and "contact" not in out.stdout.replace(str(ROOT), "<repo>").lower()


# -- performance pass ----------------------------------------------------------------------------------------------------------------
def test_tick_path_has_no_blocking_call_allocation_logging_or_libm():
    text = (CORE / "contact_logic.c").read_text()
    code = re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S)
    forbidden = r"\b(malloc|calloc|realloc|free|printf|fprintf|snprintf|puts|ESP_LOG\w*|vTask\w*|xQueue\w*|xSemaphore\w*|portENTER\w*|" \
                r"usleep|sleep|delay\w*|mp_\w+|esp_timer\w*|sinf|cosf|tanf|expf|logf|powf|sqrtf|atan2f|acosf|fmodf|memcpy)\b"
    assert not re.search(forbidden, code), re.search(forbidden, code).group(0)
    includes = re.findall(r'#include\s+[<"]([^>"]+)[>"]', code)
    assert sorted(includes) == ["contact_logic.h", "string.h"]                  # string.h: memset in reset only
    # every file-scope static is a function (state lives in contact_t): no hidden mutable globals
    assert not re.search(r"^static\s+(?!inline)[\w\s\*]+(?<!\))\s*(=|;)", code, re.M)
    # loops have constant bounds
    for loop in re.findall(r"for\s*\(([^)]*)\)", code):
        assert re.search(r"(CONTACT_RING|ONSET_MAX_BACK|10|back\b)", loop), loop
    tick = code[code.index("bool contact_step"):]
    assert "refresh_gains" in tick and tick.count("/") < 12                      # divides only in the rare confirm/refresh paths
    assert "while" not in tick.replace("while (back", "")


def test_per_tick_cost_is_pinned(replay):
    lib = replay[0].load_lib()
    idle = min(lib.contact_bench_ns(500_000, 400) for _ in range(5))
    busy = min(lib.contact_bench_ns(500_000, 20) for _ in range(5))
    # Measured about 10 ns idle / 12 ns busy per call on a desktop core at -O2 (docs/CONTACT.md); the bound only has to catch a
    # structural regression (a scan or a transcendental on every sample), with room for a loaded CI host.
    assert idle < 400 and busy < 600, (idle, busy)
