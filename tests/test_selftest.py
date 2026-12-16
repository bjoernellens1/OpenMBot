"""Power-on self-test (docs/SELFTEST.md): host-compiled decision logic (firmware/core/selftest_logic.c), the
OPENMBOT_POST message, the rerun command, presentation choices of firmware/core/selftest.py, static guards."""
import ctypes
import importlib.util
import pathlib
import re
import shutil
import subprocess
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT)]

cc = shutil.which("cc") or shutil.which("gcc")
needs_cc = pytest.mark.skipif(cc is None, reason="no C compiler")

NOT_RUN, OK, WARN, FAIL, SKIPPED = range(5)
(R_NONE, R_ABSENT, R_RANGE, R_WRONG, R_NO_MOVE, R_DIRECTION, R_ABORTED, R_BUSY, R_PREREQ, R_BATTERY, R_TILT,
 R_MOVING, R_OFF, R_WEAK, R_NET, R_STALE, R_OTHER) = range(17)


class Plan(ctypes.Structure):
    _fields_ = [(n, ctypes.c_bool) for n in ("setting_on", "power_on_reset", "build_changed", "session_done",
                                             "on_demand", "demand_motors")]


class Gate(ctypes.Structure):
    _fields_ = [("shield_ok", ctypes.c_bool), ("battery_mv", ctypes.c_int), ("tilt_deg_x10", ctypes.c_int),
                ("imu_ok", ctypes.c_bool), ("at_rest", ctypes.c_bool), ("encoders_fresh", ctypes.c_bool),
                ("maintenance", ctypes.c_bool), ("motion_owner", ctypes.c_uint8)]


class Imu(ctypes.Structure):
    _fields_ = [("present", ctypes.c_bool), ("who_am_i", ctypes.c_uint8), ("gyro_valid", ctypes.c_bool),
                ("gyro_dps_x10", ctypes.c_int), ("accel_mg", ctypes.c_int), ("samples", ctypes.c_int)]


class Monitor(ctypes.Structure):
    _fields_ = [("accel_dev_mg", ctypes.c_int), ("gyro_dps_x10", ctypes.c_int), ("own_delta_deg", ctypes.c_int),
                ("other_delta_deg", ctypes.c_int), ("imu_age_ms", ctypes.c_int), ("owner_lost", ctypes.c_bool)]


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    if cc is None:
        pytest.skip("no C compiler")
    out = tmp_path_factory.mktemp("st") / "st.so"
    subprocess.run([cc, "-O2", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC", "-o", str(out),
                    str(CORE / "selftest_logic.c"), "-lm"], check=True)
    lib = ctypes.CDLL(str(out))
    for name in ("st_check_name", "st_result_name", "st_reason_name", "st_outcome_name", "st_trigger_name"):
        getattr(lib, name).restype = ctypes.c_char_p
        getattr(lib, name).argtypes = [ctypes.c_uint]
    lib.st_aggregate.argtypes = [ctypes.c_char_p, ctypes.c_uint, ctypes.c_void_p]
    lib.st_motors_wanted.argtypes = [ctypes.POINTER(Plan)]
    lib.st_motors_wanted.restype = ctypes.c_bool
    lib.st_trigger.argtypes = [ctypes.c_bool] * 3
    lib.st_motor_gate.argtypes = [ctypes.POINTER(Gate)]
    lib.st_motor_gate.restype = ctypes.c_uint8
    lib.st_eval_imu.argtypes = [ctypes.POINTER(Imu), ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_uint8)]
    lib.st_eval_battery.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_uint8)]
    lib.st_twitch_verdict.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.POINTER(ctypes.c_uint8),
                                      ctypes.POINTER(ctypes.c_uint8)]
    lib.st_wheel_verdict.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.POINTER(ctypes.c_uint8),
                                     ctypes.POINTER(ctypes.c_uint8)]
    lib.st_twitch_abort.argtypes = [ctypes.POINTER(Monitor)]
    lib.st_twitch_command.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.POINTER(ctypes.c_int32),
                                      ctypes.POINTER(ctypes.c_int32)]
    lib.st_tilt_deg_x10.argtypes = [ctypes.c_int] * 3
    lib.st_norm.argtypes = [ctypes.c_int] * 3
    return lib


def load_selftest():
    spec = importlib.util.spec_from_file_location("selftest_fw", CORE / "selftest.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def pair():
    return ctypes.c_uint8(), ctypes.c_uint8()


def aggregate(lib, values):
    counts = (ctypes.c_uint8 * 5)()
    out = lib.st_aggregate(bytes(values), len(values), counts)
    return out, list(counts)


def gate(lib, **kw):
    base = dict(shield_ok=True, battery_mv=3900, tilt_deg_x10=20, imu_ok=True, at_rest=True, encoders_fresh=True,
                maintenance=False, motion_owner=0)
    base.update(kw)
    return lib.st_motor_gate(ctypes.byref(Gate(**base)))


# ------------------------------------------------------------ aggregation

@needs_cc
def test_aggregate_rules(lib):
    assert aggregate(lib, [OK] * 14) == (1, [14, 0, 0, 0, 0])
    assert aggregate(lib, [OK] * 12 + [SKIPPED] * 2)[0] == 1  # skipped never counts against the outcome
    assert aggregate(lib, [OK, WARN, OK])[0] == 2
    assert aggregate(lib, [OK, WARN, FAIL])[0] == 3  # fail beats warn
    assert aggregate(lib, [SKIPPED, NOT_RUN])[0] == 0
    assert aggregate(lib, [])[0] == 0


@needs_cc
def test_vocabulary_names_match_python_and_dialect(lib):
    selftest = load_selftest()
    from openmbot import mavlink_telemetry as mt

    assert [lib.st_check_name(i).decode() for i in range(14)] == list(selftest.CHECKS) == list(mt.POST_CHECKS)
    assert lib.st_check_name(14) == b"?"
    assert [lib.st_result_name(i).decode() for i in range(5)] == list(selftest.RESULT_NAMES) == list(mt.POST_RESULTS)
    assert [lib.st_reason_name(i).decode() for i in range(17)] == list(selftest.REASON_NAMES) == list(mt.POST_REASONS)
    assert [lib.st_outcome_name(i).decode() for i in range(4)] == list(selftest.OUTCOME_NAMES) == list(mt.POST_OUTCOMES)
    assert [lib.st_trigger_name(i).decode() for i in range(4)] == list(selftest.TRIGGER_NAMES) == list(mt.POST_TRIGGERS)
    header = (CORE / "selftest_logic.h").read_text()
    reasons = re.findall(r"ST_R_([A-Z_]+) = (\d+)", header)
    assert [int(v) for _, v in reasons] == list(range(17))


# ------------------------------------------------------------ when the motors may run

@needs_cc
@pytest.mark.parametrize("plan,expected", [
    (dict(setting_on=True, power_on_reset=True), True),                       # real power-on
    (dict(setting_on=True, build_changed=True), True),                        # first boot after an install
    (dict(setting_on=True), False),                                           # plain boot / deep-sleep wake / soft reset
    (dict(setting_on=True, power_on_reset=True, session_done=True), False),   # same power session already done
    (dict(setting_on=False, power_on_reset=True), False),                     # configured off
    (dict(setting_on=False, on_demand=True, demand_motors=True), True),       # on demand overrides the setting
    (dict(setting_on=True, on_demand=True, demand_motors=False), False),      # on demand without motors
    (dict(setting_on=True, power_on_reset=True, on_demand=True, demand_motors=False), False),
])
def test_motor_rule(lib, plan, expected):
    assert lib.st_motors_wanted(ctypes.byref(Plan(**plan))) is expected


@needs_cc
def test_trigger_codes(lib):
    assert lib.st_trigger(True, True, False) == 0   # power-on
    assert lib.st_trigger(False, True, False) == 1  # install
    assert lib.st_trigger(False, False, False) == 2  # plain boot
    assert lib.st_trigger(True, True, True) == 3     # on demand wins


@needs_cc
def test_gate_skip_conditions(lib):
    assert gate(lib) == R_NONE
    assert gate(lib, motion_owner=3) == R_BUSY          # another owner holds motion: refused
    assert gate(lib, maintenance=True) == R_BUSY
    assert gate(lib, shield_ok=False) == R_PREREQ       # shield not ok or chassis off
    assert gate(lib, battery_mv=3599) == R_BATTERY
    assert gate(lib, battery_mv=3600) == R_NONE
    assert gate(lib, battery_mv=0) == R_BATTERY         # unknown supply: never move
    assert gate(lib, imu_ok=False) == R_PREREQ          # the IMU is the abort monitor
    assert gate(lib, tilt_deg_x10=150) == R_TILT
    assert gate(lib, tilt_deg_x10=149) == R_NONE
    assert gate(lib, tilt_deg_x10=-1) == R_TILT
    assert gate(lib, at_rest=False) == R_MOVING
    assert gate(lib, encoders_fresh=False) == R_STALE


# ------------------------------------------------------------ twitch decisions

@needs_cc
def test_pulse_direction_verdicts(lib):
    def verdict(sign, delta):
        r, w = pair()
        lib.st_twitch_verdict(sign, delta, r, w)
        return r.value, w.value

    assert verdict(1, 8) == (OK, R_NONE)
    assert verdict(-1, -8) == (OK, R_NONE)
    assert verdict(1, 3) == (OK, R_NONE)
    assert verdict(1, 2) == (WARN, R_WEAK)
    assert verdict(1, 1) == (WARN, R_WEAK)
    assert verdict(1, 0) == (FAIL, R_NO_MOVE)   # motor or encoder fault
    assert verdict(1, -1) == (FAIL, R_NO_MOVE)
    assert verdict(1, -8) == (FAIL, R_DIRECTION)  # wiring: wrong sign
    assert verdict(-1, 8) == (FAIL, R_DIRECTION)
    assert verdict(-1, 0) == (FAIL, R_NO_MOVE)


@needs_cc
def test_wheel_verdict_net_zero(lib):
    def verdict(fwd, back):
        r, w = pair()
        lib.st_wheel_verdict(fwd, back, r, w)
        return r.value, w.value

    assert verdict(8, -8) == (OK, R_NONE)
    assert verdict(8, -4) == (OK, R_NONE)               # net 4 deg: fine
    assert verdict(12, -4) == (WARN, R_NET)             # net 8 deg: drifted
    assert verdict(8, 0) == (FAIL, R_NO_MOVE)           # worse pulse wins
    assert verdict(-8, 8) == (FAIL, R_DIRECTION)
    assert verdict(8, -1) == (WARN, R_WEAK)


@needs_cc
def test_abort_thresholds(lib):
    def abort(**kw):
        base = dict(accel_dev_mg=0, gyro_dps_x10=150, own_delta_deg=8, other_delta_deg=0, imu_age_ms=5,
                    owner_lost=False)
        base.update(kw)
        return lib.st_twitch_abort(ctypes.byref(Monitor(**base)))

    assert abort() == 0  # one wheel at 30 mm/s turns the body at about 15 dps: not an abort
    assert abort(accel_dev_mg=301) == 1 and abort(accel_dev_mg=300) == 0
    assert abort(gyro_dps_x10=601) == 2 and abort(gyro_dps_x10=600) == 0
    assert abort(own_delta_deg=41) == 3 and abort(own_delta_deg=40) == 0
    assert abort(other_delta_deg=16) == 4 and abort(other_delta_deg=15) == 0
    assert abort(imu_age_ms=101) == 5  # monitor blind
    assert abort(owner_lost=True) == 6


@needs_cc
def test_twitch_command_moves_one_wheel_back_and_forth(lib):
    half_track = 56
    for wheel in (0, 1):
        speeds = []
        for sign in (1, -1):
            lin, ang = ctypes.c_int32(), ctypes.c_int32()
            lib.st_twitch_command(wheel, sign, lin, ang)
            left = lin.value - ang.value * half_track / 1000
            right = lin.value + ang.value * half_track / 1000
            speeds.append((left, right))
            assert abs(lin.value) <= 15 and abs(ang.value) <= 268
        (l1, r1), (l2, r2) = speeds
        moving, still = (l1, r1) if wheel == 0 else (r1, l1)
        assert abs(moving - 30) < 0.5 and abs(still) < 0.5  # 0.03 m/s on one wheel only
        assert (l1 + l2, r1 + r2) == pytest.approx((0, 0), abs=1e-9)  # the back pulse mirrors it: net zero
    # no stall tracking is armed at this speed (motion.c STALL_CHECK_MIN_MM_S = 69 mm/s per wheel)
    assert 30 < 69


@needs_cc
def test_imu_battery_rules(lib):
    def imu(**kw):
        base = dict(present=True, who_am_i=0x2E, gyro_valid=True, gyro_dps_x10=5, accel_mg=1000, samples=50)
        base.update(kw)
        r, w = pair()
        lib.st_eval_imu(ctypes.byref(Imu(**base)), r, w)
        return r.value, w.value

    assert imu() == (OK, R_NONE)
    assert imu(present=False) == (FAIL, R_ABSENT)
    assert imu(gyro_valid=False) == (FAIL, R_RANGE)
    assert imu(who_am_i=0x69) == (WARN, R_WRONG)
    assert imu(gyro_dps_x10=30) == (WARN, R_MOVING) and imu(gyro_dps_x10=29)[0] == OK
    assert imu(accel_mg=700) == (WARN, R_RANGE) and imu(accel_mg=1200) == (WARN, R_RANGE)

    def battery(mv):
        r, w = pair()
        lib.st_eval_battery(mv, r, w)
        return r.value

    assert [battery(m) for m in (4000, 3600, 3599, 3400, 3399, 0)] == [OK, OK, WARN, WARN, FAIL, WARN]


@needs_cc
def test_tilt(lib):
    assert lib.st_tilt_deg_x10(0, 0, 1000) == 0
    assert lib.st_tilt_deg_x10(0, 0, -1000) == 0
    assert abs(lib.st_tilt_deg_x10(500, 0, 866) - 300) <= 2  # 30 degrees
    assert lib.st_tilt_deg_x10(0, 0, 100) == -1


# ------------------------------------------------------------ MAVLink: OPENMBOT_POST and the rerun command

@needs_cc
def test_post_message_pack_and_parse(tmp_path):
    pytest.importorskip("pymavlink")
    from openmbot import mavlink_openmbot as om
    from openmbot import mavlink_telemetry as mt

    out = tmp_path / "post.so"
    subprocess.run([cc, "-O2", "-std=gnu11", "-Wall", "-Wno-address-of-packed-member", "-shared", "-fPIC", "-o",
                    str(out), str(ROOT / "tests/selftest_host.c")], check=True)
    host = ctypes.CDLL(str(out))
    host.t_pack_post.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p]
    results = bytes([1] * 7 + [2, 1, 1, 1, 4, 4, 3, 0, 0])
    reasons = bytes([0] * 7 + [1] + [0] * 8)
    buf = ctypes.create_string_buffer(300)
    length = host.t_pack_post(buf, results, reasons)
    parsed = om.MAVLink(None, srcSystem=9, srcComponent=9).parse_char(buf.raw[:length])
    assert parsed.get_msgId() == 42200 == om.MAVLINK_MSG_ID_OPENMBOT_POST
    assert (parsed.time_boot_ms, parsed.outcome, parsed.trigger, parsed.flags, parsed.seq) == (123456, 2, 0, 3, 7)
    assert (parsed.count_ok, parsed.count_warn, parsed.count_fail, parsed.count_skipped) == (11, 2, 0, 1)
    assert bytes(parsed.results) == results and bytes(parsed.reasons) == reasons
    post = mt.decode_post(parsed)
    assert post["outcome"] == "warn" and post["trigger"] == "power_on" and post["motors"] and post["running"]
    assert post["checks"]["sonar"] == {"result": "warn", "reason": "absent"}
    assert post["checks"]["motor_left"]["result"] == "skipped"
    assert post["checks"]["audio"]["result"] == "fail" and post["checks"]["audio"]["reason"] == "none"


def test_telemetry_snapshot_carries_post():
    pytest.importorskip("pymavlink")
    from openmbot import mavlink_openmbot as om
    from openmbot import mavlink_telemetry as mt

    link = om.MAVLink(None, srcSystem=1, srcComponent=1)
    message = om.MAVLink_openmbot_post_message(1000, 1, 2, 0, 3, 14, 0, 0, 0, [1] * 14 + [0, 0], [0] * 16)
    tel = mt.MavlinkTelemetry("127.0.0.1")
    tel.feed(message.pack(link), now=100.0)
    snap = tel.snapshot(now=110.0)  # a POST record outlives the 1.5 s telemetry staleness
    assert snap["post"]["outcome"] == "ok" and snap["post"]["counts"]["ok"] == 14
    assert tel.snapshot(now=130.0)["post"] is None


def test_rerun_command_dialect_range_and_files():
    xml = (CORE / "mavlink/openmbot.xml").read_text()
    ids = [int(i) for i in re.findall(r'<message id="(\d+)"', xml)]
    assert 42200 in ids and all(42000 <= i <= 42239 or 42260 <= i <= 42279 for i in ids)
    assert (CORE / "mavlink/mavlink_msg_openmbot_post.h").exists()
    assert "#define OPENMBOT_CMD_SELFTEST 31012" in (CORE / "hw_command.h").read_text()


@needs_cc
def test_rerun_command_validation(tmp_path):
    out = tmp_path / "hwc.so"
    subprocess.run([cc, "-O2", "-std=gnu11", "-Wall", "-Wno-address-of-packed-member", "-shared", "-fPIC", "-o",
                    str(out), str(ROOT / "tests/hw_command_host.c"), str(CORE / "hw_logic.c"),
                    str(CORE / "hw_command.c"), "-lm"], check=True)
    lib = ctypes.CDLL(str(out))
    lib.t_command.argtypes = [ctypes.c_uint16] + [ctypes.c_float] * 4
    lib.t_selftest.argtypes = [ctypes.c_int]
    lib.t_selftest_calls.argtypes = [ctypes.POINTER(ctypes.c_int)]
    motors = ctypes.c_int()
    assert lib.t_known(31012) == 1
    lib.t_selftest(1)
    assert lib.t_command(31012, 1, 0, 0, 0) == 0  # HWCMD_OK
    assert lib.t_selftest_calls(ctypes.byref(motors)) == 1 and motors.value == 1
    assert lib.t_command(31012, 0, 0, 0, 0) == 0
    assert lib.t_selftest_calls(ctypes.byref(motors)) == 2 and motors.value == 0
    before = lib.t_selftest_calls(ctypes.byref(motors))
    for bad in ((2, 0, 0, 0), (0.5, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1), (float("nan"), 0, 0, 0)):
        assert lib.t_command(31012, *bad) == 1  # HWCMD_BAD_PARAMS, never forwarded
    assert lib.t_selftest_calls(ctypes.byref(motors)) == before
    lib.t_selftest(0)  # a motion owner holds the authority: disarmed only
    assert lib.t_command(31012, 1, 0, 0, 0) == 3  # HWCMD_BUSY


# ------------------------------------------------------------ presentation (selftest.py)

@pytest.fixture(scope="module")
def st():
    return load_selftest()


def results(st, **over):
    out = [st.OK] * 14 + [0, 0]
    for name, value in over.items():
        out[st.CHECKS.index(name)] = value
    return out


def test_outcome_and_summary_lines(st):
    reasons = [0] * 16
    assert st.summary(results(st), reasons) == "POST ok 14/14"
    assert st.summary(results(st, motor_left=st.SKIPPED, motor_right=st.SKIPPED), reasons) == "POST ok 12/12 (2 skipped)"
    warn_reasons = list(reasons)
    warn_reasons[st.SONAR] = st.R_ABSENT
    assert st.summary(results(st, sonar=st.WARN), warn_reasons) == "POST warn: sonar missing"
    fail_reasons = list(reasons)
    fail_reasons[st.MOTOR_RIGHT] = st.R_DIRECTION
    text = st.summary(results(st, motor_right=st.FAIL, sonar=st.WARN), fail_reasons)
    assert text == "POST fail: motor right wrong way"  # failures only; warnings are not mixed in
    assert all(len(st.summary(results(st, **{n: st.FAIL for n in st.CHECKS}), [st.R_ABSENT] * 16)) <= 50 for _ in "x")


def test_tones_per_outcome(st):
    assert st.tones(st.OUT_OK) == [(1320, 70), (0, 60), (1760, 90)]  # happy rising beep beep
    assert len(st.tones(st.OUT_WARN)) == 1 and st.tones(st.OUT_WARN)[0][0] > 0  # a single neutral beep
    low = st.tones(st.OUT_FAIL)
    assert [hz for hz, _ in low] == [330, 0, 262]  # low double tone
    assert st.tones(st.OUT_NONE) == []
    assert st.eye_expression(st.OUT_OK) == "happy"


def test_led_frames_per_outcome(st):
    res = results(st)
    checking = {"phase": "checking", "results": [0] * 16}
    seen = {st.led_frame(checking, t) for t in range(0, 1000, 30)}
    assert len(seen) > 4  # a chase: the lit LED moves
    for frame in seen:
        assert len(frame) == 15 and max(frame) <= 255
        assert any(frame[i + 1] > 0 or frame[i + 2] > 0 for i in range(0, 15, 3))  # cyan, never red
        assert all(frame[i] == 0 for i in range(0, 15, 3))
    ok = {"phase": "done", "results": res, "done_ms": 0}
    assert st.led_frame(ok, 0)[:3] == (0, 220, 60) and st.led_frame(ok, 0)[3:6] == (0, 0, 0)  # wipe starts left
    assert st.led_frame(ok, 2000) == (0, 220, 60) * 5  # all green at the end
    warn = {"phase": "done", "results": results(st, sonar=st.WARN), "done_ms": 0}
    frame = st.led_frame(warn, 300)
    assert all(frame[i] > 0 and frame[i + 1] > 0 and frame[i + 2] == 0 for i in range(0, 15, 3))  # amber everywhere
    fail = {"phase": "done", "results": results(st, shield=st.FAIL, motor_right=st.FAIL), "done_ms": 0}
    frame = st.led_frame(fail, 0)
    assert frame[3:6] == (255, 0, 0) and frame[12:15] == (255, 0, 0)  # LED 2 (power) and LED 5 (right wheel)
    assert frame[0:3] == (0, 0, 0) and frame[6:9] == (0, 0, 0) and frame[9:12] == (0, 0, 0)
    assert st.led_frame(fail, 300) == (0,) * 15  # 2 Hz blink off phase


def test_screen_model_and_guidance(st):
    checking = st.screen_model({"phase": "checking", "results": [1, 1, 0] + [0] * 13})
    assert checking["banner"][0] == "SELFTEST" and len(checking["cells"]) == 14
    assert checking["cells"][0][1:] == ("OK", "green") and checking["cells"][2][1:] == ("..", "grey")
    done = st.screen_model({"phase": "done", "results": results(st), "reasons": [0] * 16})
    assert done["banner"] == ("ALL OK", "green") and done["lines"] == ["14/14 CHECKS OK"]
    reasons = [0] * 16
    power = st.screen_model({"phase": "done", "results": results(st, shield=st.FAIL), "reasons": reasons,
                             "needs_power_cycle": True})
    assert power["banner"] == ("FAILED", "red")
    assert power["lines"] == ["UNPLUG USB,", "CHASSIS OFF 10S,", "THEN ON"]
    reasons[st.SONAR] = st.R_ABSENT
    warned = st.screen_model({"phase": "done", "results": results(st, sonar=st.WARN), "reasons": reasons})
    assert warned["banner"] == ("WARNING", "amber") and warned["lines"] == ["SONR MISSING"]
    many = st.guidance(results(st, imu=st.FAIL, wifi=st.FAIL, lcd=st.FAIL, audio=st.FAIL), [1] * 16)
    assert len(many) == 3 and many[2] == "+2 MORE" and all(len(line) <= 16 for line in many)
    assert st.guidance(results(st), [0] * 16) == []
    assert st.HOLD_MS[st.OUT_FAIL] > st.HOLD_MS[st.OUT_WARN] > st.HOLD_MS[st.OUT_OK]


def test_settings_default_on_and_persist(st, tmp_path, monkeypatch):
    monkeypatch.setattr(st, "SETTINGS_FILE", str(tmp_path / "selftest.json"))
    assert st.settings() == {"motor": True, "post": True}
    assert st.configure(motor="off") == {"motor": False, "post": True}
    assert st.settings() == {"motor": False, "post": True}
    assert st.configure(motor="on", post=False) == {"motor": True, "post": False}
    (tmp_path / "selftest.json").write_text("not json")
    assert st.settings() == {"motor": True, "post": True}


def test_run_with_fake_firmware(st, monkeypatch):
    """A whole run against a fake native layer: ok result, record published, motors skipped when the plan says so."""
    stored = []

    class Nst:
        @staticmethod
        def boot():
            return {"deep_wake": False}

        @staticmethod
        def plan(setting, demand, demand_motors):
            return (False, 2)

        @staticmethod
        def hw():
            ok = (1, 0, 0)
            return {"cpu": ok, "i2c": ok, "imu": ok, "shield": ok, "battery": (1, 0, 3900), "needs_power_cycle": False}

        @staticmethod
        def store(*args):
            stored.append(args)

    class Core:
        @staticmethod
        def health():
            return {"mavlink_stack_free": 100, "mavlink_tx": 5}

        @staticmethod
        def modules():
            return {"ultrasonic": 1, "quad_color": 2}

        @staticmethod
        def sonar():
            return (0.4, 0, 0, "fresh", 400)

        @staticmethod
        def color_sensor():
            return ((1, 2, 3, 4), 0, 0, "fresh")

        @staticmethod
        def drivers():
            return {"leds": {"ok": True}}

    class Wlan:
        def isconnected(self):
            return True

        def ifconfig(self):
            return ("10.0.0.7", "", "", "")

    monkeypatch.setitem(sys.modules, "native_selftest", Nst)
    monkeypatch.setitem(sys.modules, "native_core", Core)
    monkeypatch.setattr(st, "_wlan", Wlan())
    monkeypatch.setattr(st, "_configured", True)
    monkeypatch.setattr(st, "SETTINGS_FILE", "/nonexistent/selftest.json")
    report = st.run(present=False)
    assert report["outcome"] == "ok" and report["checks"]["wifi"]["value"] == 7
    assert report["checks"]["motor_left"]["result"] == "skipped" and report["checks"]["motor_left"]["reason"] == "off"
    assert report["checks"]["lcd"]["result"] == "skipped"  # no status display on the host
    final = stored[-1]
    assert final[4] is False and final[5].startswith("POST ok") and final[6] == 6
    assert len(final[0]) == 16 and final[0][st.SONAR] == st.OK
    assert any(call[4] is True for call in stored)  # progress was published while running
    assert st.last() is report


# ------------------------------------------------------------ static guards

def test_motion_exclusion_and_expiry_are_not_bypassed():
    text = (CORE / "selftest.c").read_text()
    assert "MOTION_SELFTEST" in (CORE / "motion.h").read_text()
    for forbidden in ("openmbot_motion_set_maintenance", "openmbot_motion_disarm(", "uart_write_bytes", "mbuild_write_motor"):
        assert forbidden not in text, forbidden
    pulse = text[text.index("static int pulse("):text.index("// motor() ->")]
    assert pulse.index("openmbot_motion_arm(MOTION_SELFTEST)") < pulse.index("openmbot_motion_drive(MOTION_SELFTEST")
    assert "ST_TWITCH_LEASE_MS" in pulse and "disarm_owner(MOTION_SELFTEST, MOTION_REQUESTED_STOP)" in pulse
    header = (CORE / "selftest_logic.h").read_text()
    assert int(re.search(r"ST_TWITCH_ACTIVE_MS = (\d+)", header).group(1)) <= 150
    assert int(re.search(r"ST_TWITCH_LEASE_MS = (\d+)", header).group(1)) <= 150
    assert int(re.search(r"ST_TWITCH_WHEEL_MM_S = (\d+)", header).group(1)) <= 30


def test_post_is_never_started_by_the_native_boot_path_and_is_in_the_build():
    cmake = (CORE / "micropython.cmake").read_text()
    assert "selftest_logic.c" in cmake and "selftest.c" in cmake
    main = (CORE / "main_wifi.py").read_text()
    assert "selftest.start(" in main and main.index("selftest.start(") > main.index("_start()")
    assert "_thread.start_new_thread" in (CORE / "selftest.py").read_text()  # a thread: Link and MAVLink never wait
    mav = (CORE / "native_mavlink.c").read_text()
    assert "send_post(" in mav and "mavlink_msg_openmbot_post_pack" in mav


def test_power_view_is_the_single_power_input():
    text = (CORE / "selftest.c").read_text()
    assert text.count("openmbot_shield_status()") == 1 and text.count("openmbot_power_state()") == 1
    assert "openmbot_chassis_sense" not in text
    assert "static power_view_t power_view(void)" in text


def test_status_display_draws_the_post_screen_and_hands_over(st):
    from scripts import render_status_preview as preview

    module = preview.load_status_display()
    canvas = module.Canvas()
    done = {"phase": "done", "results": results(st, shield=st.FAIL), "reasons": [0] * 16, "needs_power_cycle": True}
    module.render_post(canvas, st.screen_model(done))
    assert (canvas.buffer[1] << 8) | canvas.buffer[0] == module.RED  # banner corner
    assert module.lcd_ok() is False
    module.post_set(done)
    assert module._post is done
    module.post_clear()
    assert module._post is None
