"""Opt-in SLAM test release in the firmware (docs/SLAM.md "Firmware test release"): default build guard, signed control command,
lock-free feed (pairing, drop-new, ordered markers, session resets), the threaded feed-path simulation against the existing C harness on
the frozen fixture, and the performance pass (push cost, no blocking call on the estimator tick)."""
import ctypes
import importlib.util
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware" / "core"
SLAM = CORE / "slam"
sys.path.insert(0, str(Path(__file__).parent))

pytestmark = pytest.mark.skipif(sys.platform == "win32" or shutil.which("gcc") is None, reason="needs a POSIX host with gcc")
STRICT = ["-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion", "-Wdouble-promotion", "-Wfloat-equal", "-Wvla"]
POSIX = ["-D_POSIX_C_SOURCE=200809L", "-D_DEFAULT_SOURCE"]
FEED_SOURCES = [str(SLAM / n) for n in ("slam_core.c", "slam_pipeline.c", "slam_feed.c", "slam_svc.c")]
SLAM_FILES = ("slam_feed.c", "slam_svc.c", "slam_task.c", "slam_core.c", "slam_pipeline.c")


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, ROOT / path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# -- default build guard ------------------------------------------------------------------------------------------------------------
def test_default_build_has_no_slam_sources_or_definitions():
    """micropython.cmake with OPENMBOT_SLAM unset adds no SLAM source and no SLAM definition; with =1 it adds exactly the five files."""
    cmake = shutil.which("cmake")
    if cmake is None:
        pytest.skip("no cmake")
    import os
    import tempfile
    base = {"OPENMBOT_MOTION": "1", "OPENMBOT_LINK_TCP": "1"}

    def configure(extra):
        with tempfile.TemporaryDirectory() as tmp:
            Path(tmp, "CMakeLists.txt").write_text(
                "cmake_minimum_required(VERSION 3.16)\nproject(t C)\nadd_library(usermod INTERFACE)\n"
                f"include({CORE / 'micropython.cmake'})\n"
                "get_target_property(S usermod_openmbot_core INTERFACE_SOURCES)\n"
                "get_target_property(D usermod_openmbot_core INTERFACE_COMPILE_DEFINITIONS)\n"
                "file(WRITE ${CMAKE_BINARY_DIR}/out.txt \"SOURCES=${S}\\nDEFS=${D}\\n\")\n")
            env = {**os.environ, **base, **extra}
            env.pop("OPENMBOT_SLAM", None) if "OPENMBOT_SLAM" not in extra else None
            subprocess.run([cmake, "-S", tmp, "-B", tmp + "/b"], env=env, check=True, capture_output=True, timeout=120)
            return Path(tmp, "b", "out.txt").read_text().replace(str(CORE), "<core>")

    off = configure({})
    assert "slam" not in off.lower() and "OPENMBOT_SLAM" not in off
    on = configure({"OPENMBOT_SLAM": "1"})
    for name in SLAM_FILES:
        assert f"/slam/{name}" in on
    assert "OPENMBOT_SLAM=1" in on and "SLAM_STATE_IN_PSRAM=1" in on
    with pytest.raises(subprocess.CalledProcessError):                           # needs the connected profile
        configure({"OPENMBOT_SLAM": "1", "OPENMBOT_LINK_TCP": "0"})


def _guarded_lines(path):
    """Lines of `path` that mention SLAM outside any `#if OPENMBOT_SLAM` ... `#endif` region."""
    unguarded, depth_stack, slam_depth = [], [], 0
    for number, line in enumerate(path.read_text().splitlines(), 1):
        stripped = line.strip()
        if re.match(r"#\s*if", stripped):
            is_slam = bool(re.match(r"#\s*if\s+OPENMBOT_SLAM\b", stripped))
            depth_stack.append(is_slam)
            slam_depth += is_slam
        elif re.match(r"#\s*endif", stripped):
            slam_depth -= depth_stack.pop()
        elif re.match(r"#\s*else", stripped) and depth_stack and depth_stack[-1]:
            slam_depth -= 1
            depth_stack[-1] = False
        if slam_depth == 0 and re.search(r"slam|SLAM", line) and not stripped.startswith(("//", "/*", "*")) \
                and not re.match(r"#\s*(if|endif)", stripped):
            unguarded.append((number, line))
    return unguarded


@pytest.mark.parametrize("name", ["estimation.c", "native_mavlink.c", "native_mavlink_cmd.c", "native_core.c"])
def test_firmware_sources_mention_slam_only_inside_the_flag(name):
    assert _guarded_lines(CORE / name) == []


def test_cmake_slam_block_is_the_only_slam_reference():
    text = (CORE / "micropython.cmake").read_text()
    marker = text.index("# Opt-in passive SLAM test release")
    assert not re.search(r"slam", text[:marker], re.I)


def test_build_script_passes_the_flag_only_behind_the_option():
    script = (ROOT / "scripts" / "build_firmware.sh").read_text()
    assert 'OPENMBOT_SLAM:-0' in script and "export OPENMBOT_SLAM=1" in script
    assert script.count("export OPENMBOT_SLAM=1") == 1 and "sdkconfig.slam" in script
    assert 'mv "$BUILD_DIR/sdkconfig" "$BUILD_DIR/sdkconfig.openmbot-previous"' in script
    assert '#if !CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY' in (SLAM / 'slam.h').read_text()
    assert (CORE / "sdkconfig.slam").read_text().strip().splitlines()[-1] == "CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY=y"
    out = subprocess.run(["bash", str(ROOT / "scripts" / "build_firmware.sh"), "--dry-run", "--work", "/nonexistent-dry"], capture_output=True,
                         text=True, timeout=60)
    assert out.returncode == 0 and "slam" not in out.stdout.replace(str(ROOT), "<repo>").lower()


# -- signed control command ------------------------------------------------------------------------------------------------------
@pytest.fixture(scope="module")
def m3():
    import test_mavlink_m3
    return test_mavlink_m3


def _cmd_lib(tmp, with_slam):
    cc = shutil.which("cc") or shutil.which("gcc")
    out = tmp / ("cmd_slam.so" if with_slam else "cmd_plain.so")
    extra = ["-DOPENMBOT_SLAM=1", "-I", str(SLAM), str(SLAM / "slam_feed.c")] if with_slam else []
    subprocess.run([cc, "-O2", "-std=gnu11", "-Wall", "-Wextra", "-Wno-address-of-packed-member", "-shared", "-fPIC", "-DOPENMBOT_HOST_TEST",
                    "-I", str(CORE), "-o", str(out), str(ROOT / "tests/mavlink_cmd_host.c"), str(CORE / "native_mavlink_cmd.c"), *extra, "-lm"],
                   check=True)
    dll = ctypes.CDLL(str(out))
    dll.t_init.argtypes = [ctypes.c_char_p]
    dll.t_feed.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int64]
    dll.t_poll.argtypes = [ctypes.c_int64]
    dll.t_reply.argtypes = [ctypes.c_uint, ctypes.c_char_p]
    dll.t_set.argtypes = [ctypes.c_int] * 4
    if with_slam:
        dll.slam_ctl_request.argtypes = [ctypes.c_int, ctypes.c_uint]
        dll.slam_feed_init.argtypes = []
    return dll


@pytest.fixture(scope="module")
def slam_cmd(tmp_path_factory, m3):
    return _cmd_lib(tmp_path_factory.mktemp("cmd"), True)


@pytest.fixture(scope="module")
def plain_cmd(tmp_path_factory, m3):
    return _cmd_lib(tmp_path_factory.mktemp("cmdp"), False)


def _send(m3, lib, p1=1.0, p2=0.0, p3=0.0, key=True, robot=None):
    robot = robot or m3.Robot(lib)
    sender = m3.Sender(key=m3.KEY if key else None)
    robot.feed(sender.command(42120, p1, p2, p3))
    return robot, robot.ack()


def test_default_build_answers_unsupported_and_sends_no_slam_traffic(m3, plain_cmd):
    """OPENMBOT_SLAM unset: command 42120 is UNSUPPORTED; native_mavlink.c has no sender for 42260 / 42261 (guard tests above)."""
    _, ack = _send(m3, plain_cmd, 1.0)
    assert (ack.command, ack.result, ack.result_param2) == (42120, m3.mav2.MAV_RESULT_UNSUPPORTED, m3.UNSUPPORTED)
    assert "OPENMBOT_SLAM_STATE" not in _strip_slam_blocks((CORE / "native_mavlink.c").read_text())


def _strip_slam_blocks(text):
    out, skip, depth = [], 0, []
    for line in text.splitlines():
        s = line.strip()
        if re.match(r"#\s*if", s):
            depth.append(bool(re.match(r"#\s*if\s+OPENMBOT_SLAM\b", s)))
            skip += depth[-1]
        elif re.match(r"#\s*endif", s):
            skip -= depth.pop()
        elif not skip:
            out.append(line)
    return "\n".join(out)


def test_enable_is_signed_queued_and_duplicate_is_accepted(m3, slam_cmd):
    slam_cmd.slam_feed_init()
    robot, ack = _send(m3, slam_cmd, 1.0)
    assert (ack.result, ack.result_param2) == (m3.mav2.MAV_RESULT_ACCEPTED, 0) and ack._signed
    assert slam_cmd.slam_ctl_enabled() == 1
    _, ack = _send(m3, slam_cmd, 1.0, robot=robot)
    assert (ack.result, ack.result_param2) == (m3.mav2.MAV_RESULT_ACCEPTED, 20)          # duplicate: already applied / queued
    assert robot.motion()["arms"] == 0 and robot.motion()["drives"] == 0                 # passive: no motion path touched


def test_unsigned_wrong_key_and_bad_params_are_refused(m3, slam_cmd):
    slam_cmd.slam_feed_init()
    _, ack = _send(m3, slam_cmd, 1.0, key=False)
    assert (ack.result, ack.result_param2) == (m3.mav2.MAV_RESULT_DENIED, m3.UNSIGNED) and slam_cmd.slam_ctl_enabled() == 0
    for p1, p2, p3 in ((0.0, 0, 0), (6.0, 0, 0), (1.5, 0, 0), (1.0, 1.5, 0), (1.0, -1.0, 0), (1.0, 0, 1.0)):
        _, ack = _send(m3, slam_cmd, p1, p2, p3)
        assert (ack.result, ack.result_param2) == (m3.mav2.MAV_RESULT_DENIED, m3.BAD_PARAMS), (p1, p2, p3)
    assert slam_cmd.slam_ctl_enabled() == 0


def test_actions_need_enable_and_sweep_guard_and_duplicates(m3, slam_cmd):
    slam_cmd.slam_feed_init()
    robot, ack = _send(m3, slam_cmd, 4.0)                                                # begin while disabled
    assert (ack.result, ack.result_param2) == (m3.mav2.MAV_RESULT_DENIED, 17)
    _, ack = _send(m3, slam_cmd, 3.0, robot=robot)                                       # reset while disabled
    assert ack.result_param2 == 17
    _, ack = _send(m3, slam_cmd, 2.0, robot=robot)                                       # disable while disabled: duplicate
    assert (ack.result, ack.result_param2) == (m3.mav2.MAV_RESULT_ACCEPTED, 20)
    _send(m3, slam_cmd, 1.0, robot=robot)
    gen = slam_cmd.slam_ctl_generation()
    _, ack = _send(m3, slam_cmd, 4.0, float(gen + 1), robot=robot)                       # generation guard mismatch
    assert (ack.result, ack.result_param2) == (m3.mav2.MAV_RESULT_DENIED, 19)
    _, ack = _send(m3, slam_cmd, 4.0, float(gen), robot=robot)
    assert (ack.result, ack.result_param2) == (m3.mav2.MAV_RESULT_ACCEPTED, 0)
    _, ack = _send(m3, slam_cmd, 4.0, 0.0, robot=robot)                                  # begin again: duplicate
    assert ack.result_param2 == 20 and ack.result == m3.mav2.MAV_RESULT_ACCEPTED
    _, ack = _send(m3, slam_cmd, 5.0, robot=robot)
    assert ack.result_param2 == 0
    _, ack = _send(m3, slam_cmd, 5.0, robot=robot)                                       # end again: duplicate
    assert ack.result_param2 == 20
    _, ack = _send(m3, slam_cmd, 3.0, robot=robot)                                       # reset: never a duplicate
    assert ack.result_param2 == 0 and slam_cmd.slam_ctl_generation() == gen + 1


def test_disable_stops_and_a_new_enable_starts_a_new_generation(m3, slam_cmd):
    slam_cmd.slam_feed_init()
    robot, _ = _send(m3, slam_cmd, 1.0)
    gen = slam_cmd.slam_ctl_generation()
    _send(m3, slam_cmd, 2.0, robot=robot)
    assert slam_cmd.slam_ctl_enabled() == 0
    _send(m3, slam_cmd, 1.0, robot=robot)
    assert slam_cmd.slam_ctl_enabled() == 1 and slam_cmd.slam_ctl_generation() == gen + 1


# -- feed: pairing, drop-new, ordering --------------------------------------------------------------------------------------------
class Rec(ctypes.Structure):
    _fields_ = [("t_us", ctypes.c_uint64), ("x", ctypes.c_float), ("y", ctypes.c_float), ("z", ctypes.c_float), ("q", ctypes.c_float * 4),
                ("range_m", ctypes.c_float), ("gen", ctypes.c_uint16), ("type", ctypes.c_uint8)]


@pytest.fixture(scope="module")
def feed_lib(tmp_path_factory):
    out = tmp_path_factory.mktemp("feed") / "feed.so"
    subprocess.run(["gcc", *STRICT, "-shared", "-fPIC", "-I", str(SLAM), "-o", str(out), str(SLAM / "slam_feed.c"), "-lm"], check=True)
    lib = ctypes.CDLL(str(out))
    lib.slam_feed_pose.argtypes = [ctypes.c_int64] + [ctypes.c_float] * 3 + [ctypes.POINTER(ctypes.c_float)]
    lib.slam_feed_sonar.argtypes = [ctypes.c_int64, ctypes.c_float]
    lib.slam_feed_pop.argtypes = [ctypes.POINTER(Rec)]
    lib.slam_ctl_request.argtypes = [ctypes.c_int, ctypes.c_uint]
    for name in ("slam_feed_drops", "slam_feed_bracket_rejects", "slam_feed_session_resets", "slam_feed_pending"):
        getattr(lib, name).restype = ctypes.c_uint32
    lib.slam_ctl_generation.restype = ctypes.c_uint16
    return lib


class Feed:
    def __init__(self, lib):
        self.lib = lib
        lib.slam_feed_init()

    def enable(self):
        assert self.lib.slam_ctl_request(1, 0) == 0

    def pose(self, t, x=0.0, y=0.0, yaw=0.0):
        import math
        q = (ctypes.c_float * 4)(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
        self.lib.slam_feed_pose(t, x, y, 0.0, q)

    def sonar(self, t, r=1.0):
        self.lib.slam_feed_sonar(t, r)

    def pop_all(self):
        out = []
        rec = Rec()
        while self.lib.slam_feed_pop(ctypes.byref(rec)):
            out.append(Rec.from_buffer_copy(rec))
        return out


def test_sonar_is_paired_with_the_bracketing_poses_by_its_own_stamp(feed_lib):
    f = Feed(feed_lib)
    f.enable()
    f.pose(1_000_000, 0.0, 0.0, 0.0)
    f.pose(1_020_000, 0.2, 0.0, 0.4)
    f.sonar(1_005_000, 2.5)                                                              # a quarter of the way
    recs = f.pop_all()
    reset, sonar = recs[0], recs[1]
    assert reset.type == 3 and sonar.type == 0 and sonar.t_us == 1_005_000 and abs(sonar.range_m - 2.5) < 1e-6
    assert abs(sonar.x - 0.05) < 1e-6 and abs(2 * sonar.q[3] - 0.1) < 1e-2
    assert abs(sum(v * v for v in sonar.q) - 1.0) < 1e-5


def test_sonar_newer_than_the_pose_waits_for_the_next_pose_and_old_ones_are_rejected(feed_lib):
    f = Feed(feed_lib)
    f.enable()
    f.pose(1_000_000)
    f.sonar(1_015_000)                                                                   # no pose after it yet
    assert [r.type for r in f.pop_all()] == [3]
    f.pose(1_020_000, 0.4)
    sonar = f.pop_all()[0]
    assert sonar.t_us == 1_015_000 and abs(sonar.x - 0.3) < 1e-6
    before = feed_lib.slam_feed_bracket_rejects()
    f.sonar(500_000)                                                                     # older than every stored pose
    f.sonar(1_020_000 + 200_000)                                                         # more than 150 ms past the newest pose
    f.pose(1_030_000)                                                                    # a gap of <= 150 ms stays inside the session
    assert feed_lib.slam_feed_bracket_rejects() - before == 2 and f.pop_all() == []


def test_gap_between_poses_rejects_the_bracket(feed_lib):
    f = Feed(feed_lib)
    f.enable()
    f.pose(1_000_000)
    f.pose(1_300_000)
    before = feed_lib.slam_feed_bracket_rejects()
    f.sonar(1_150_000)
    assert feed_lib.slam_feed_bracket_rejects() - before == 1
    assert [r.type for r in f.pop_all()] == [3]


def test_ring_is_drop_new_and_never_rewrites_unread_records(feed_lib):
    f = Feed(feed_lib)
    f.enable()
    t = 1_000_000
    f.pose(t)
    f.pose(t + 10_000_000 // 1000)                                                       # a second pose so that every sonar is bracketed
    for i in range(200):
        f.sonar(t + 5_000 + (i % 2), 1.0 + i * 0.001)                                    # 200 samples, nothing consumed
    drops = feed_lib.slam_feed_drops()
    assert drops == 200 - (128 - 8 - 1)                                                  # ring 128, 8 reserved for control, 1 slot used by RESET
    recs = f.pop_all()
    ranges = [r.range_m for r in recs if r.type == 0]
    assert ranges == pytest.approx([1.0 + i * 0.001 for i in range(len(ranges))])         # the oldest 119 survive in order, the newest were dropped
    f.sonar(t + 6_000, 9.0)
    assert f.pop_all()[0].range_m == pytest.approx(9.0)                                  # and the ring works again


def test_control_records_use_the_reserve_when_samples_fill_the_ring(feed_lib):
    f = Feed(feed_lib)
    f.enable()
    f.pose(1_000_000)
    f.pose(1_010_000)
    for i in range(200):
        f.sonar(1_005_000, 1.0)
    assert feed_lib.slam_ctl_request(4, 0) == 0                                          # sweep begin
    f.pose(1_020_000)
    types = [r.type for r in f.pop_all()]
    assert types[-1] == 1 and types.count(1) == 1                                        # the BEGIN marker got in although samples were dropped


def test_accepted_reset_waits_for_a_slot_even_when_reserve_is_full(feed_lib):
    f = Feed(feed_lib)
    f.enable()
    f.pose(1_000_000)
    f.pose(1_010_000)
    for _ in range(119):
        f.sonar(1_005_000)
    for _ in range(8):
        assert feed_lib.slam_ctl_request(3, 0) == 0
    f.pose(1_020_000)
    assert feed_lib.slam_feed_pending() == 128
    assert feed_lib.slam_ctl_request(3, 0) == 0
    generation = feed_lib.slam_ctl_generation()
    f.pose(1_030_000)
    assert len(f.pop_all()) == 128
    f.pose(1_040_000)
    assert [(r.type, r.gen) for r in f.pop_all()] == [(3, generation)]
    assert feed_lib.slam_feed_drops() == 0


def test_markers_stay_in_order_with_samples_and_wait_for_a_pending_sample(feed_lib):
    f = Feed(feed_lib)
    f.enable()
    f.pose(1_000_000)
    f.pose(1_020_000)
    f.sonar(1_010_000, 1.0)
    f.sonar(1_030_000, 2.0)                                                              # pending: no pose after it yet
    assert feed_lib.slam_ctl_request(4, 0) == 0
    f.pose(1_040_000)                                                                    # resolves the sample, then the marker may go
    assert feed_lib.slam_ctl_request(5, 0) == 0
    f.pose(1_060_000)
    types = [(r.type, round(r.range_m, 1)) for r in f.pop_all()]
    assert types == [(3, 0.0), (0, 1.0), (0, 2.0), (1, 0.0), (2, 0.0)]


def test_reset_command_issued_right_after_enable_keeps_a_following_begin(feed_lib):
    f = Feed(feed_lib)
    assert feed_lib.slam_ctl_request(1, 0) == 0 and feed_lib.slam_ctl_request(4, 0) == 0         # enable, then begin before the first tick
    f.pose(1_000_000)
    assert [r.type for r in f.pop_all()] == [3, 1]


def test_session_gap_and_backwards_time_bump_the_generation(feed_lib):
    f = Feed(feed_lib)
    f.enable()
    f.pose(1_000_000)
    gen = feed_lib.slam_ctl_generation()
    f.pop_all()
    f.pose(1_000_000 + 3_000_000)                                                        # no pose for 3 s (sleep / chassis off)
    recs = f.pop_all()
    assert [r.type for r in recs] == [3] and recs[0].gen == feed_lib.slam_ctl_generation() == (gen % 65535) + 1
    assert feed_lib.slam_feed_session_resets() == 1
    f.pose(500_000)                                                                      # the clock restarted
    assert [r.type for r in f.pop_all()] == [3] and feed_lib.slam_feed_session_resets() == 2


def test_disabled_feed_records_nothing(feed_lib):
    f = Feed(feed_lib)
    f.pose(1_000_000)
    f.pose(1_020_000)
    f.sonar(1_010_000)
    assert f.pop_all() == [] and feed_lib.slam_feed_drops() == 0
    assert feed_lib.slam_ctl_request(1, 0) == 0
    assert feed_lib.slam_ctl_request(2, 0) == 0
    f.pose(1_030_000)
    assert f.pop_all() == [] or [r.type for r in f.pop_all()] == [3]


# -- feed path simulation against the existing harness ---------------------------------------------------------------------------------
@pytest.fixture(scope="module")
def sim(tmp_path_factory):
    exe = tmp_path_factory.mktemp("sim") / "sim"
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", *POSIX, "-I", str(SLAM), "-o", str(exe),
                    str(ROOT / "tests/slam_feed_sim.c"), *FEED_SOURCES, "-lm", "-pthread"], check=True)
    return exe


def _fixture_events():
    Q = _load("slam_c_qualify", "scripts/slam_c_qualify.py")
    text = (SLAM / "slam_bench_data.h").read_text()
    t0, dt = int(re.search(r"T0_US (\d+)u", text).group(1)), int(re.search(r"DT_US (\d+)u", text).group(1))
    events, t = [], t0
    for x, y, yaw, r in re.findall(r"\{(-?\d+), (-?\d+), (-?\d+), (\d+)\},", text):
        x, y, yaw, r = int(x), int(y), int(yaw), int(r)
        if r == 65535:
            events.append(("B",) if x == 1 else ("E",))
        else:
            events.append(Q.odo_sample(t, x * 0.001, y * 0.001, yaw * 1e-4, r * 0.001 if r else None))
            t += dt
    return Q, events


def _run_sim(exe, *args):
    out = subprocess.run([str(exe), *map(str, args)], capture_output=True, text=True, timeout=300, check=True).stdout
    res = {"walls": []}
    for line in out.splitlines():
        t = line.split()
        if t[0] == "POSE":
            res["pose"] = tuple(map(float, t[1:4]))
        elif t[0] == "STATS":
            res["stats"] = dict(zip("lines sweeps closures rejected merged skipped fwd_updates gated floor_rejects dropped overflow full".split(), map(int, t[1:13])))
        elif t[0] == "WALL":
            res["walls"].append((int(t[2]), *map(float, t[3:7])))
        elif t[0] == "FEED":
            res["feed"] = dict(zip(("drops", "bracket", "auto", "snaps"), map(int, t[1:5])))
        elif t[0] == "READER":
            res["reader"] = dict(zip(("reads", "fails", "torn", "nonmono"), map(int, t[1:5])))
    return res


def test_feed_path_matches_the_harness_on_the_frozen_fixture(sim, tmp_path):
    """Estimator-like producer (50 Hz poses, 32 Hz sonar from the fixture, 20x compressed) feeding the lock-free ring while the worker
    thread runs slam_svc_iter: same walls, sweeps and forward updates as the existing harness; pose within 2 mm / 0.3 deg."""
    Q, events = _fixture_events()
    ref = Q.run_c(Q.build(tmp_path), events)
    got = _run_sim(sim, 20)
    assert (got["stats"]["sweeps"], got["stats"]["lines"], got["stats"]["fwd_updates"]) == (ref["stats"]["sweeps"], ref["stats"]["lines"], ref["stats"]["fwd_updates"]) == (3, 3, 61)
    assert got["stats"]["dropped"] == got["stats"]["overflow"] == got["stats"]["gated"] == 0
    assert abs(got["pose"][0] - ref["pose"][0]) < 2e-3 and abs(got["pose"][1] - ref["pose"][1]) < 2e-3
    assert abs(got["pose"][2] - ref["pose"][2]) < 0.3 * 3.14159265 / 180
    ref_lines = sorted((k, off) for off, k, lo, hi in ref["lines"])
    got_lines = sorted((k, None) for k, *_ in got["walls"])
    assert [k for k, _ in ref_lines] == [k for k, _ in got_lines]
    for (k, x0, y0, x1, y1) in got["walls"]:                                              # offset of each wall against the harness
        import math
        off = x0 * math.cos(k * math.pi / 2) + y0 * math.sin(k * math.pi / 2)
        assert any(rk == k and abs(roff - off) < 2e-3 for rk, roff in ref_lines), (k, off)
    assert got["feed"]["drops"] == 0 and got["feed"]["bracket"] == 0 and got["feed"]["auto"] == 0
    assert got["reader"]["torn"] == 0 and got["reader"]["nonmono"] == 0 and got["reader"]["reads"] > 100 and got["feed"]["snaps"] > 5


def test_feed_path_at_a_lower_sonar_rate_has_no_drops_and_is_deterministic(sim):
    a, b = _run_sim(sim, 20, 3), _run_sim(sim, 50, 3)                                      # a third of the samples (about 10 Hz), two speeds
    assert a["feed"]["drops"] == a["feed"]["bracket"] == 0 and a["feed"]["snaps"] > 0 and a["stats"]["gated"] == 0
    assert a["pose"] == b["pose"] and a["stats"] == b["stats"]


def test_snapshot_publication_survives_a_reader_hammering_every_iteration(tmp_path):
    exe = tmp_path / "sim_fast"
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", *POSIX, "-Wno-type-limits", "-DSLAM_SVC_MIN_PUBLISH_US=0", "-DSLAM_SVC_PUBLISH_US=0",
                    "-I", str(SLAM), "-o", str(exe), str(ROOT / "tests/slam_feed_sim.c"), *FEED_SOURCES, "-lm", "-pthread"], check=True)
    got = _run_sim(exe, 20)
    assert got["feed"]["snaps"] > 1000 and got["reader"]["torn"] == 0 and got["reader"]["nonmono"] == 0 and got["reader"]["reads"] > 1000
    assert got["stats"]["sweeps"] == 3


def test_thread_sanitizer_finds_no_race_in_the_feed_path(tmp_path):
    exe = tmp_path / "sim_tsan"
    r = subprocess.run(["gcc", "-std=c11", "-O1", "-g", "-fsanitize=thread", *POSIX, "-I", str(SLAM), "-o", str(exe), str(ROOT / "tests/slam_feed_sim.c"),
                        *FEED_SOURCES, "-lm", "-pthread"], capture_output=True, text=True)
    if r.returncode != 0:
        pytest.skip("no ThreadSanitizer runtime")
    out = subprocess.run([str(exe), "5"], capture_output=True, text=True, timeout=300)
    assert "data race" not in out.stderr, out.stderr[:3000].replace("\n", "\n")


# -- performance pass ----------------------------------------------------------------------------------------------------------------
ALLOWED_TICK_CALLS = {
    # slam_feed.c producer side
    "atomic_load_explicit", "atomic_store_explicit", "atomic_fetch_add_explicit", "atomic_fetch_add", "atomic_load", "atomic_store", "memset",
    "sqrtf", "push", "emit", "resolve", "settle_pending", "sync_control", "clear_pairing", "reset_record", "slam_ctl_generation", "at",
    "slam_feed_rec_t", "if", "for", "while", "switch", "return", "sizeof",
}
FORBIDDEN = re.compile(r"\b(malloc|calloc|realloc|free|printf|fprintf|snprintf|puts|ESP_LOG\w*|ESP_EARLY_LOG\w*|xQueue\w+|xSemaphore\w+|xTask\w+|ulTaskNotify\w+"
                       r"|vTaskDelay\w*|vTaskSuspend\w*|portENTER_CRITICAL\w*|portEXIT_CRITICAL\w*|taskENTER_CRITICAL\w*|pthread_\w+|usleep|nanosleep|sleep|esp_timer_\w+"
                       r"|heap_caps_\w+|SLAM_LOCK|SLAM_UNLOCK|mutex\w*|lock\w*)\s*\(")


def _functions(text):
    """name -> body of the top-level functions (brace matching; good enough for this file's formatting)."""
    funcs = {}
    for m in re.finditer(r"^(?:static\s+)?(?:[\w\s\*]+?)\b(\w+)\s*\([^;{}]*\)\s*\{", text, re.M):
        depth, i = 1, m.end()
        while depth and i < len(text):
            depth += (text[i] == "{") - (text[i] == "}")
            i += 1
        funcs[m.group(1)] = text[m.end():i - 1]
    return funcs


def _strip_comments(text):
    return re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S)


TICK_FUNCS = ("slam_feed_pose", "slam_feed_sonar", "sync_control", "push", "emit", "resolve", "settle_pending", "clear_pairing", "reset_record", "at")


def test_tick_side_feed_code_calls_nothing_blocking():
    """Static guard (performance pass): the estimator-tick entry points and everything they reach in slam_feed.c may only call atomics,
    memset and sqrtf (an allow-list) and never malloc/free, printf, ESP_LOG, queues with a timeout, a mutex take or vTaskDelay."""
    text = _strip_comments((SLAM / "slam_feed.c").read_text())
    funcs = _functions(text)
    assert set(TICK_FUNCS) <= set(funcs), set(TICK_FUNCS) - set(funcs)
    for name in TICK_FUNCS:
        body = funcs[name]
        assert not FORBIDDEN.search(body), name
        for callee in re.findall(r"\b([A-Za-z_]\w*)\s*\(", body):
            assert callee in ALLOWED_TICK_CALLS or callee in funcs, (name, callee)


def test_estimator_tick_slam_hooks_call_only_the_wait_free_feed():
    text = _strip_comments((CORE / "estimation.c").read_text())
    blocks = re.findall(r"#if OPENMBOT_SLAM\n(.*?)#endif", text, re.S)
    assert len(blocks) >= 4
    allowed = {"slam_ctl_enabled", "openmbot_core_snapshot", "openmbot_core_sample_current", "slam_feed_sonar", "slam_feed_pose", "slam_feed_impact",
               "cosf", "sinf", "slam_sonar_tick", "if", "for"}
    for block in blocks:
        assert not FORBIDDEN.search(block), block
        for callee in re.findall(r"\b([A-Za-z_]\w*)\s*\(", block):
            assert callee in allowed, callee
    assert "slam_step" not in text and "slam_get_" not in text                           # the tick never calls into the SLAM state


def test_telemetry_never_calls_into_the_slam_state():
    text = _strip_comments((CORE / "native_mavlink.c").read_text())
    block = re.search(r"#if OPENMBOT_SLAM\n// SLAM test release.*?#endif", text, re.S)
    body = block.group(0) if block else _strip_comments(re.search(r"#if OPENMBOT_SLAM\n.*?static void send_slam.*?\n#endif", (CORE / "native_mavlink.c").read_text(), re.S).group(0))
    assert "slam_svc_read" in body and not re.search(r"\bslam_(step|get_|add_|init|sweep_|stats|spread|calibration|phase)\w*\s*\(", body)


def test_push_cost_micro_benchmark(tmp_path):
    exe = tmp_path / "bench"
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", *POSIX, "-I", str(SLAM), "-o", str(exe), str(ROOT / "tests/slam_feed_bench.c"),
                    str(SLAM / "slam_feed.c"), "-lm"], check=True)
    out = subprocess.run([str(exe)], capture_output=True, text=True, timeout=120, check=True).stdout
    nums = {k: float(v) for k, v in re.findall(r"(\w+_NS) ([\d.]+)", out)}
    print("push cost ns:", nums)
    assert nums["DISABLED_PAIR_NS"] < 100 and nums["POSE_NS"] < 500 and nums["SONAR_NS"] < 1500, nums           # generous: measured about 3 / 3 / 18 ns on the host
    assert "DROPS 0 BRACKET 0" in out
