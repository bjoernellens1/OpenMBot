"""Hardware reset, shield recovery and peripheral power (docs/POWER.md): host-compiled decision logic
(firmware/core/hw_logic.c, hw_command.c), static guards on the firmware sources, OPENMBOT_HW pack/parse."""
import ctypes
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
pytestmark = pytest.mark.skipif(cc is None, reason="no C compiler")

OK, SILENT, UNPOWERED, CHASSIS_OFF = 0, 1, 2, 3
ACT_NONE, ACT_ENUM, ACT_REENGAGE = 0, 1, 2
ACTIVE, IDLE, STANDBY, DEEP = 0, 1, 2, 3
U32_MAX = 0xFFFFFFFF
STEPS = ["motors_stop", "mbuild", "motors_engage", "imu", "expander_58", "expander_5b", "lcd", "audio", "mic_adc",
         "radio", "restart"]
PERIPH = ["lcd_backlight", "lcd_panel", "leds", "imu", "sonar", "color", "audio", "mic", "bluetooth", "wifi", "cpu"]
P = {name: i for i, name in enumerate(PERIPH)}
AUTO, ON, OFF = 0, 1, 2
S_OFF, S_ON, S_REDUCED, S_UNKNOWN = 0, 1, 2, 3


class Inputs(ctypes.Structure):
    _fields_ = [("now_ms", ctypes.c_uint32), ("reply_age_ms", ctypes.c_uint32),
                ("battery_constant_ms", ctypes.c_uint32), ("chassis_mv", ctypes.c_int32),
                ("chassis_threshold_mv", ctypes.c_int32), ("chassis_high_is_on", ctypes.c_bool),
                ("modules_ever_seen", ctypes.c_bool), ("modules_now", ctypes.c_uint8),
                ("motor_stage_dead", ctypes.c_bool)]


class Recovery(ctypes.Structure):
    _fields_ = [("state", ctypes.c_int), ("since_ms", ctypes.c_uint32), ("next_attempt_ms", ctypes.c_uint32),
                ("attempts", ctypes.c_uint8), ("needs_power_cycle", ctypes.c_bool), ("had_failure", ctypes.c_bool),
                ("recoveries", ctypes.c_uint32)]


class Record(ctypes.Structure):
    _fields_ = [("magic", ctypes.c_uint32), ("level", ctypes.c_uint8), ("seq", ctypes.c_uint8),
                ("source", ctypes.c_uint8), ("finished", ctypes.c_uint8), ("result", ctypes.c_uint8 * 11)]


RUN = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.c_void_p, ctypes.c_int)
PERSIST = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.POINTER(Record))


class Ops(ctypes.Structure):
    _fields_ = [("run", RUN), ("persist", PERSIST)]


class Context(ctypes.Structure):
    _fields_ = [("level", ctypes.c_int), ("attention", ctypes.c_bool), ("gamepad_mode", ctypes.c_bool),
                ("estimator_paused", ctypes.c_bool), ("in_motion", ctypes.c_bool)]


class Table(ctypes.Structure):
    _fields_ = [("mode", ctypes.c_int * 11), ("applied_want", ctypes.c_int * 11), ("actual", ctypes.c_int * 11)]


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    out = tmp_path_factory.mktemp("hw") / "hw.so"
    subprocess.run([cc, "-O2", "-std=gnu11", "-Wall", "-Wextra", "-Wno-address-of-packed-member", "-shared", "-fPIC",
                    "-o", str(out), str(ROOT / "tests/hw_command_host.c"), str(CORE / "hw_logic.c"),
                    str(CORE / "hw_command.c"), "-lm"], check=True)
    lib = ctypes.CDLL(str(out))
    lib.shield_classify.argtypes = [ctypes.POINTER(Inputs)]
    lib.shield_state_name.restype = ctypes.c_char_p
    lib.shield_backoff_ms.restype = ctypes.c_uint32
    lib.shield_recovery_init.argtypes = [ctypes.POINTER(Recovery), ctypes.c_uint32]
    lib.shield_recovery_step.argtypes = [ctypes.POINTER(Recovery), ctypes.c_int, ctypes.c_uint32]
    lib.hw_reset_plan.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_int), ctypes.c_size_t]
    lib.hw_reset_plan.restype = ctypes.c_size_t
    lib.hw_reset_execute.argtypes = [ctypes.POINTER(Ops), ctypes.c_void_p, ctypes.c_int, ctypes.c_uint8,
                                     ctypes.POINTER(Record)]
    lib.hw_reset_execute.restype = ctypes.c_uint
    lib.hw_reset_mask.argtypes = [ctypes.POINTER(Record), ctypes.c_int]
    lib.hw_reset_mask.restype = ctypes.c_uint32
    lib.hw_step_name.restype = ctypes.c_char_p
    lib.periph_name.restype = ctypes.c_char_p
    lib.periph_id_from_name.argtypes = [ctypes.c_char_p]
    lib.periph_want.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.POINTER(Context)]
    lib.periph_auto_want.argtypes = [ctypes.c_int, ctypes.POINTER(Context)]
    lib.periph_table_init.argtypes = [ctypes.POINTER(Table)]
    lib.periph_table_step.argtypes = [ctypes.POINTER(Table), ctypes.POINTER(Context)]
    lib.periph_table_step.restype = ctypes.c_uint32
    lib.periph_table_invalidate.argtypes = [ctypes.POINTER(Table)]
    lib.t_command.argtypes = [ctypes.c_uint16] + [ctypes.c_float] * 4
    lib.t_command5.argtypes = [ctypes.c_uint16] + [ctypes.c_float] * 5
    lib.t_audio_last.argtypes = [ctypes.POINTER(ctypes.c_int)]
    lib.t_known.argtypes = [ctypes.c_uint16]
    lib.t_last.argtypes = [ctypes.POINTER(ctypes.c_uint32)]
    lib.t_pack_hw.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p]
    return lib


def classify(lib, **kw):
    base = dict(now_ms=60000, reply_age_ms=100, battery_constant_ms=0, chassis_mv=-1, chassis_threshold_mv=300,
                chassis_high_is_on=True, modules_ever_seen=True, modules_now=2, motor_stage_dead=False)
    base.update(kw)
    return lib.shield_classify(ctypes.byref(Inputs(**base)))


# ---------------------------------------------------------------- shield state classifier

def test_healthy_shield_is_ok(lib):
    assert classify(lib) == OK
    assert lib.shield_state_name(OK) == b"ok"


def test_boot_grace_never_reports_bad(lib):
    assert classify(lib, now_ms=1000, reply_age_ms=U32_MAX) == OK


def test_silent_when_no_replies(lib):
    assert classify(lib, reply_age_ms=U32_MAX) == SILENT
    assert classify(lib, reply_age_ms=9000) == SILENT
    assert lib.shield_state_name(SILENT) == b"silent"


def test_silent_with_chassis_rail_on_stays_silent(lib):
    assert classify(lib, reply_age_ms=U32_MAX, chassis_mv=500) == SILENT


def test_chassis_off_needs_silence_and_the_sense(lib):
    assert classify(lib, reply_age_ms=U32_MAX, chassis_mv=150) == CHASSIS_OFF
    assert classify(lib, reply_age_ms=U32_MAX, chassis_mv=-1) == SILENT  # sense unknown or unused


def test_answering_but_chassis_off_is_unpowered(lib):
    got = classify(lib, chassis_mv=148)
    assert got == UNPOWERED
    assert lib.shield_state_name(UNPOWERED) == b"answering_but_unpowered"


def test_chassis_polarity_is_configurable(lib):
    assert classify(lib, chassis_mv=500, chassis_high_is_on=False) == UNPOWERED
    assert classify(lib, chassis_mv=148, chassis_high_is_on=False) == OK


def test_frozen_battery_with_lost_modules_is_unpowered(lib):
    assert classify(lib, battery_constant_ms=25000, modules_now=0) == UNPOWERED


def test_frozen_battery_alone_is_not_a_fault(lib):
    assert classify(lib, battery_constant_ms=600000) == OK  # a full battery may read the same mV for minutes
    assert classify(lib, battery_constant_ms=25000, modules_now=0, modules_ever_seen=False) == OK
    assert classify(lib, battery_constant_ms=5000, modules_now=0) == OK


def test_motor_stage_dead_is_unpowered(lib):
    assert classify(lib, motor_stage_dead=True) == UNPOWERED


# ---------------------------------------------------------------- recovery and backoff

def test_backoff_sequence_is_1_2_5_10_seconds(lib):
    assert [lib.shield_backoff_ms(i) for i in range(7)] == [1000, 2000, 5000, 10000, 10000, 10000, 10000]


def run_recovery(lib, states):
    """states: (time_ms, shield_state) classifications; returns [(time_ms, action)] and the recovery record."""
    r = Recovery()
    lib.shield_recovery_init(ctypes.byref(r), 0)
    actions = []
    for t, state in states:
        actions.append((t, lib.shield_recovery_step(ctypes.byref(r), state, t)))
    return actions, r


def test_silent_shield_is_enumerated_with_backoff(lib):
    times = list(range(5000, 62000, 250))
    actions, _ = run_recovery(lib, [(t, SILENT) for t in times])
    enumerations = [t for t, a in actions if a == ACT_ENUM]
    gaps = [b - a for a, b in zip(enumerations, enumerations[1:])]
    assert enumerations[0] == 5000  # the first attempt happens right away
    assert gaps[:4] == [1000, 2000, 5000, 10000]
    assert set(gaps[3:]) == {10000}  # never 60 s


def test_needs_power_cycle_after_giving_up(lib):
    r = Recovery()
    lib.shield_recovery_init(ctypes.byref(r), 0)
    seen = None
    for t in range(5000, 90000, 250):
        lib.shield_recovery_step(ctypes.byref(r), SILENT, t)
        if r.needs_power_cycle and seen is None:
            seen = t
    assert seen is not None and 35000 <= seen <= 36000  # 30 s after the state went bad (at 5 s) and >= 4 attempts
    assert r.attempts >= 4


def test_unpowered_also_escalates(lib):
    _, r = run_recovery(lib, [(t, UNPOWERED) for t in range(5000, 50000, 250)])
    assert r.needs_power_cycle


def test_chassis_off_waits_without_enumerating_or_escalating(lib):
    actions, r = run_recovery(lib, [(t, CHASSIS_OFF) for t in range(5000, 120000, 500)])
    assert all(a == ACT_NONE for _, a in actions)
    assert not r.needs_power_cycle


def test_recovery_reengages_motors_once_and_clears_the_flag(lib):
    states = [(t, SILENT) for t in range(5000, 50000, 500)] + [(t, OK) for t in range(50000, 53000, 500)]
    actions, r = run_recovery(lib, states)
    assert [a for _, a in actions if a == ACT_REENGAGE] == [ACT_REENGAGE]
    assert not r.needs_power_cycle and r.recoveries == 1 and r.attempts == 0


def test_ok_without_a_failure_never_reengages(lib):
    actions, _ = run_recovery(lib, [(t, OK) for t in range(5000, 20000, 500)])
    assert all(a == ACT_NONE for _, a in actions)


# ---------------------------------------------------------------- reset sequencing

def execute(lib, level, fail=(), ops_log=None):
    log = [] if ops_log is None else ops_log
    persisted = []

    @RUN
    def run(ctx, step):
        log.append(("run", STEPS[step]))
        return STEPS[step] not in fail

    @PERIPH_CB
    def persist(ctx, record):
        log.append(("persist", None))
        persisted.append(bytes(record.contents.result))

    ops = Ops(run, persist)
    record = Record()
    failed = lib.hw_reset_execute(ctypes.byref(ops), None, level, 1, ctypes.byref(record))
    return log, record, failed, persisted


PERIPH_CB = PERSIST


def test_full_reset_order(lib):
    log, record, failed, _ = execute(lib, 3)
    assert [name for kind, name in log if kind == "run"] == STEPS
    assert failed == 0 and record.finished == 1 and record.level == 3 and record.source == 1


def test_motors_are_stopped_first_and_reengaged_after_the_chain_restart(lib):
    log, _, _, _ = execute(lib, 3)
    order = [name for kind, name in log if kind == "run"]
    assert order.index("motors_stop") == 0
    assert order.index("motors_stop") < order.index("mbuild") < order.index("motors_engage") < order.index("imu")
    assert order[-1] == "restart"


def test_record_is_persisted_before_the_restart_step(lib):
    log, _, _, persisted = execute(lib, 3)
    assert log.index(("persist", None)) == len(log) - 2  # right before the last (restart) step
    assert persisted and persisted[0][STEPS.index("restart")] == 0  # restart had not run when it was saved


def test_failed_step_does_not_stop_the_sequence(lib):
    log, record, failed, _ = execute(lib, 3, fail={"imu", "lcd"})
    assert failed == 2
    assert [name for kind, name in log if kind == "run"] == STEPS
    assert record.result[STEPS.index("imu")] == 2 and record.result[STEPS.index("lcd")] == 2
    assert lib.hw_reset_mask(ctypes.byref(record), 2) == (1 << 3) | (1 << 6)
    assert lib.hw_reset_mask(ctypes.byref(record), 1) & (1 << STEPS.index("radio"))


def test_plain_reboot_only_stops_the_motors_and_restarts(lib):
    log, record, _, _ = execute(lib, 1)
    assert [name for kind, name in log if kind == "run"] == ["motors_stop", "restart"]
    assert record.result[STEPS.index("imu")] == 3  # skipped


def test_unknown_level_runs_nothing(lib):
    log, record, _, _ = execute(lib, 2)
    assert [e for e in log if e[0] == "run"] == []
    buf = (ctypes.c_int * 11)()
    assert lib.hw_reset_plan(2, buf, 11) == 0 and lib.hw_reset_plan(0, buf, 11) == 0


def test_step_names(lib):
    assert [lib.hw_step_name(i).decode() for i in range(11)] == STEPS


def test_there_is_no_motor_release_step_or_call():
    """encoder_motor_release (command 21) left the wheels disengaged after the next boot: never in the reset path."""
    for name in ("hw_logic.c", "hw_logic.h", "hw_reset.c", "peripherals.c", "shield_supervisor.c"):
        text = (CORE / name).read_text()
        assert "encoder_release" not in text, name
        assert not re.search(r"mbuild_frame_.*release", text), name
    native = (CORE / "native_core.c").read_text()
    jobs = native[native.index("static void hw_motors_engage"):native.index("bool openmbot_hw_uart_job")]
    assert "encoder_speed(frame, 1, 0.0f)" in jobs and "encoder_speed(frame, 2, 0.0f)" in jobs
    assert "mbuild_frame_encoder_release" not in jobs
    assert "mbuild_frame_car_stop" in jobs


def test_reset_motor_step_goes_through_the_acquisition_task():
    text = (CORE / "hw_reset.c").read_text()
    assert "openmbot_hw_uart_job(HW_UART_JOB_MOTORS_STOP" in text
    assert "mbuild_write_motor" not in text and "uart_write_bytes" not in text  # only the UART2 owner writes
    assert "openmbot_motion_disarm" in text


def test_full_reset_ends_in_a_deep_sleep_wake_with_a_restart_fallback():
    text = (CORE / "hw_reset.c").read_text()
    body = text[text.index("static bool step_restart"):text.index("static bool step_run")]
    assert "esp_deep_sleep_start" in body and "esp_sleep_enable_timer_wakeup(RESET_SLEEP_US)" in body
    assert body.index("esp_deep_sleep_start();") < body.rindex("esp_restart();")
    assert "RESET_SLEEP_US 100000" in text
    assert "RTC_DATA_ATTR static hw_reset_record_t rtc_record" in text  # the record survives the restart


def test_reset_wake_is_not_a_checkin():
    power = (CORE / "power.c").read_text()
    assert "openmbot_hw_reset_woke()" in power
    assert "wake_cause == ESP_SLEEP_WAKEUP_TIMER && !reset_wake" in power


def test_reset_is_only_requested_while_disarmed():
    text = (CORE / "hw_reset.c").read_text()
    request = text[text.index("bool openmbot_hw_reset_request("):text.index("bool openmbot_hw_reset_running")]
    assert "status.owner != 0 || status.driving" in request


# ---------------------------------------------------------------- peripheral state machine

def ctx(level=ACTIVE, **kw):
    return Context(level=level, **kw)


def want(lib, name, mode=AUTO, level=ACTIVE, **kw):
    return lib.periph_want(P[name], mode, ctypes.byref(ctx(level, **kw)))


def test_names_round_trip(lib):
    assert [lib.periph_name(i).decode() for i in range(11)] == PERIPH
    assert all(lib.periph_id_from_name(n.encode()) == i for i, n in enumerate(PERIPH))
    assert lib.periph_id_from_name(b"nope") == -1


def test_auto_follows_the_power_manager(lib):
    for name in ("lcd_backlight", "lcd_panel", "leds", "color"):
        assert want(lib, name, level=ACTIVE) == S_ON
        assert want(lib, name, level=IDLE) == S_ON
        assert want(lib, name, level=STANDBY) == S_OFF
    assert want(lib, "sonar", level=STANDBY) == S_REDUCED and want(lib, "sonar", level=IDLE) == S_ON
    assert want(lib, "wifi", level=ACTIVE) == S_ON
    assert want(lib, "wifi", level=IDLE) == S_REDUCED and want(lib, "wifi", level=STANDBY) == S_REDUCED
    assert want(lib, "audio", level=ACTIVE) == S_ON and want(lib, "audio", level=IDLE) == S_OFF
    assert want(lib, "mic", level=STANDBY) == S_OFF


def test_always_on_estimation_keeps_the_gyro(lib):
    for level in (ACTIVE, IDLE, STANDBY, DEEP):
        assert want(lib, "imu", level=level) == S_ON
    assert want(lib, "imu", OFF) == S_ON  # explicit off is ignored while the estimator is not paused
    assert want(lib, "imu", OFF, estimator_paused=True) == S_OFF


def test_explicit_modes_override_auto(lib):
    assert want(lib, "leds", OFF, level=ACTIVE) == S_OFF
    assert want(lib, "leds", ON, level=STANDBY) == S_ON
    assert want(lib, "wifi", OFF) == S_OFF


def test_bluetooth_follows_gamepad_mode_in_auto(lib):
    assert want(lib, "bluetooth") == S_OFF
    assert want(lib, "bluetooth", gamepad_mode=True) == S_ON
    assert want(lib, "bluetooth", OFF, gamepad_mode=True) == S_OFF


def test_attention_keeps_display_and_leds_on(lib):
    for name in ("lcd_backlight", "lcd_panel", "leds"):
        assert want(lib, name, OFF, level=STANDBY, attention=True) == S_ON
    assert want(lib, "sonar", OFF, attention=True) == S_OFF  # only the display and LEDs are overridden


def test_motion_keeps_sensors_on_unless_explicitly_off(lib):
    assert want(lib, "sonar", AUTO, level=STANDBY, in_motion=True) == S_ON
    assert want(lib, "sonar", OFF, in_motion=True) == S_OFF
    assert want(lib, "color", AUTO, level=STANDBY, in_motion=True) == S_ON


def test_table_applies_only_changes(lib):
    t = Table()
    lib.periph_table_init(ctypes.byref(t))
    first = lib.periph_table_step(ctypes.byref(t), ctypes.byref(ctx(ACTIVE)))
    assert first == (1 << 11) - 1  # everything applied once at boot
    assert lib.periph_table_step(ctypes.byref(t), ctypes.byref(ctx(ACTIVE))) == 0
    changed = lib.periph_table_step(ctypes.byref(t), ctypes.byref(ctx(STANDBY)))
    expect = sum(1 << P[n] for n in ("lcd_backlight", "lcd_panel", "leds", "sonar", "color", "audio", "mic", "wifi"))
    assert changed == expect
    back = lib.periph_table_step(ctypes.byref(t), ctypes.byref(ctx(ACTIVE)))
    assert back == expect  # everything switched off in STANDBY comes back on use
    t.mode[P["leds"]] = OFF
    assert lib.periph_table_step(ctypes.byref(t), ctypes.byref(ctx(ACTIVE))) == 1 << P["leds"]
    lib.periph_table_invalidate(ctypes.byref(t))
    assert lib.periph_table_step(ctypes.byref(t), ctypes.byref(ctx(ACTIVE))) == (1 << 11) - 1


def test_power_manager_integration_is_wired():
    """peripherals.c reads the power level, power.c leaves the STANDBY sensor policy to it, and the CPU ceiling is
    applied by the power task."""
    periph = (CORE / "peripherals.c").read_text()
    assert "openmbot_power_level()" in periph and "periph_table_step" in periph
    assert "openmbot_power_set_cpu_max" in periph
    power = (CORE / "power.c").read_text()
    assert "#if !OPENMBOT_HW" in power and "power_quiesce_standby();" in power
    assert "cpu_max_dirty" in power and "power_apply_pm(applied_level)" in power


def test_imu_off_is_gated_in_the_api():
    text = (CORE / "peripherals.c").read_text()
    assert "PERIPH_SET_NEEDS_FORCE" in text and "mode == PERIPH_MODE_OFF && !force" in text


# ---------------------------------------------------------------- MAVLink command validation and message

def test_peripheral_command_validation(lib):
    cmd = 31011
    assert lib.t_known(cmd) == 1 and lib.t_known(400) == 0
    lib.t_set_result(0)
    assert lib.t_command(cmd, P["sonar"], OFF, 0, 0) == 0
    out = (ctypes.c_uint32 * 4)()
    assert lib.t_last(out) == 1 and list(out) == [P["sonar"], OFF, 0, 0]
    lib.t_set_result(0)
    assert lib.t_command(cmd, P["cpu"], ON, 160, 0) == 0
    lib.t_last(out)
    assert list(out) == [P["cpu"], ON, 160, 0]
    for bad in ((11, 0, 0, 0), (-1, 0, 0, 0), (0, 3, 0, 0), (0, 0, -1, 0), (0, 0, 0, 2), (0.5, 0, 0, 0),
                (float("nan"), 0, 0, 0)):
        lib.t_set_result(0)
        assert lib.t_command(cmd, *bad) == 1, bad  # HWCMD_BAD_PARAMS
        assert lib.t_calls() == 0


AUDIO = 31013


def audio_cmd(lib, p1, p2=1000, p3=600, p4=0, p5=0, result=0):
    lib.t_audio_result(result)
    return lib.t_command5(AUDIO, p1, p2, p3, p4, p5)


def test_park_sound_lease_command(lib):
    command = 31014
    assert lib.t_known(command) == 1
    assert lib.t_command(command, 1800, 0, 0, 0) == 0
    assert lib.t_park_hold_ms() == 1800
    for bad in (-1, 1.5, 2001, float("nan")):
        assert lib.t_command(command, bad, 0, 0, 0) == 1
    assert lib.t_command(command, 1800, 1, 0, 0) == 1
    assert lib.t_park_hold_ms() == 1800
    assert lib.t_command(command, 0, 0, 0, 0) == 0
    assert lib.t_park_hold_ms() == 0


def test_audio_test_command_allow_list_and_parameters(lib):
    assert lib.t_known(AUDIO) == 1
    out = (ctypes.c_int * 4)()
    for pin in (5, 25, 27):
        assert audio_cmd(lib, pin) == 0
        assert lib.t_audio_last(out) == 1 and list(out) == [pin, 1000, 600, 0]
    assert audio_cmd(lib, 27, 800, 300, 0, 1) == 0
    lib.t_audio_last(out)
    assert list(out) == [27, 800, 300, 1]  # keep
    # GPIO26 (LCD SPI MISO) only with the explicit override, and the override only for 26
    assert audio_cmd(lib, 26, p4=1) == 0
    for bad in (dict(p1=26), dict(p1=5, p4=1), dict(p1=13), dict(p1=14), dict(p1=0), dict(p1=35), dict(p1=2),
                dict(p1=5.5), dict(p1=float("nan")), dict(p1=-2), dict(p1=5, p2=49), dict(p1=5, p2=8001),
                dict(p1=5, p3=49), dict(p1=5, p3=5001), dict(p1=5, p5=2), dict(p1=5, p4=2),
                dict(p1=5, p3=0), dict(p1=5, p2=1000, p3=0, p5=1),  # no tone: keep only, Hz must be 0
                dict(p1=-1, p2=0, p3=0, p5=0), dict(p1=-1, p2=0, p3=600, p5=1)):
        assert audio_cmd(lib, **bad) == 1, bad  # HWCMD_BAD_PARAMS
        assert lib.t_audio_last(out) == 0, bad  # never forwarded to audio.c


def test_audio_test_command_save_only_and_clear(lib):
    out = (ctypes.c_int * 4)()
    assert audio_cmd(lib, 27, 0, 0, 0, 1) == 0
    assert lib.t_audio_last(out) == 1 and list(out) == [27, 0, 0, 1]
    assert audio_cmd(lib, -1, 0, 0, 0, 1) == 0
    lib.t_audio_last(out)
    assert list(out) == [-1, 0, 0, 1]


def test_audio_test_command_disarmed_only_and_unavailable(lib):
    assert audio_cmd(lib, 5, result=1) == 3   # HWCMD_BUSY: armed, driving or a test is running
    assert audio_cmd(lib, 5, result=2) == 2   # HWCMD_REFUSED: no audio in the image
    assert audio_cmd(lib, 5, result=3) == 1


def test_audio_test_is_signed_only_and_disarmed_in_the_firmware_sources():
    mav = (CORE / "native_mavlink.c").read_text()
    start = mav.index("static bool hw_handle(const mavlink_message_t *message) {")
    handler = mav[start:start + 2600]
    assert handler.index("MAVCMD_UNSIGNED") < handler.index("openmbot_hw_command(")  # unsigned never reaches it
    audio = (CORE / "drivers/audio.c").read_text()
    request = audio[audio.index("int openmbot_audio_test_request"):]
    assert request.index("motion.owner != 0 || motion.driving") < request.index("xTaskCreate")
    assert "dout_allowed(pin)" in request and "om_spkpin" in mav and "om_spkerr" in mav
    assert "nvs_set_i8" in audio and "load_saved_pin();" in audio[audio.index("static bool ensure"):audio.index("static void ensure_raise")]


def test_wifi_off_is_refused_over_the_air(lib):
    lib.t_set_result(0)
    assert lib.t_command(31011, P["wifi"], OFF, 0, 0) == 2  # HWCMD_REFUSED
    assert lib.t_calls() == 0
    assert lib.t_command(31011, P["wifi"], AUTO, 0, 0) == 0


def test_imu_off_needs_the_pause_confirmation(lib):
    lib.t_set_result(-3)
    assert lib.t_command(31011, P["imu"], OFF, 0, 0) == 2
    lib.t_set_result(0)
    assert lib.t_command(31011, P["imu"], OFF, 0, 1) == 0
    out = (ctypes.c_uint32 * 4)()
    lib.t_last(out)
    assert out[3] == 1


def test_mavlink_handler_is_in_native_mavlink_and_leaves_the_motion_file_alone():
    mav = (CORE / "native_mavlink.c").read_text()
    assert "static bool hw_handle" in mav and "OPENMBOT_REBOOT_FULL" in mav
    receive = mav[mav.index("static bool receive(void)"):mav.index("static bool wifi_has_ip")]
    assert receive.index("hw_handle(&in_message)") < receive.index("openmbot_mavlink_cmd_handle")
    assert "hw_reset" not in (CORE / "native_mavlink_cmd.c").read_text()  # motion authority file untouched
    assert "authentic" in mav[mav.index("static bool hw_handle"):] and "MAVCMD_UNSIGNED" in mav


def test_openmbot_hw_message_c_and_python_agree(lib):
    pytest.importorskip("pymavlink")
    from openmbot import mavlink_openmbot as om

    actual = bytes(range(1, 13))
    mode = bytes([0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 0])
    buf = ctypes.create_string_buffer(300)
    length = lib.t_pack_hw(buf, actual, mode)
    mav = om.MAVLink(None, srcSystem=9, srcComponent=9)
    parsed = mav.parse_char(buf.raw[:length])
    assert parsed.get_msgId() == 42150 == om.MAVLINK_MSG_ID_OPENMBOT_HW
    assert (parsed.time_boot_ms, parsed.reset_ok_mask, parsed.reset_failed_mask) == (123456, 0x3FF, 0x400)
    assert (parsed.shield_since_ms, parsed.chassis_mv, parsed.cpu_mhz) == (5000, -1, 240)
    assert (parsed.shield_state, parsed.shield_flags, parsed.shield_attempts) == (2, 5, 4)
    assert (parsed.reset_level, parsed.reset_seq, parsed.power_level) == (3, 7, 1)
    assert bytes(parsed.periph_actual) == actual and bytes(parsed.periph_mode) == mode


def test_openmbot_hw_message_in_dialect_id_range():
    xml = (CORE / "mavlink/openmbot.xml").read_text()
    ids = [int(i) for i in re.findall(r'<message id="(\d+)"', xml)]
    assert 42150 in ids and all(42000 <= i <= 42239 or 42260 <= i <= 42279 for i in ids)
    assert (CORE / "mavlink/mavlink_msg_openmbot_hw.h").exists()


def test_new_firmware_files_are_in_the_build():
    cmake = (CORE / "micropython.cmake").read_text()
    for name in ("hw_logic.c", "hw_command.c", "hw_reset.c", "peripherals.c", "shield_supervisor.c", "chassis_sense.c"):
        assert name in cmake, name
    assert "OPENMBOT_HW=1" in cmake


def test_python_surface_is_registered():
    text = (CORE / "native_core.c").read_text()
    for name in ("system_reset", "last_reset", "shield_state", "chassis_sense", "peripheral", "peripherals",
                 "peripheral_report", "lcd_panel_request", "hw_step", "aw_probe"):
        assert "MP_QSTR_%s)" % name in text, name
    assert "STORE(MP_QSTR_hw, hw)" in text  # health()['hw']


def test_acquisition_hot_path_additions_stay_cheap():
    """The shield supervisor runs inside the acquisition loop: rate limited, no allocation, formatting or float."""
    text = (CORE / "shield_supervisor.c").read_text()
    assert "STEP_PERIOD_US 250000" in text and "now_us - last_step_us < STEP_PERIOD_US" in text
    assert not re.search(r"\b(malloc|calloc|realloc|free|printf|snprintf|ESP_LOG\w*|heap_caps_\w+)\s*\(", text)
    assert not re.search(r"\d\.\d|\d[fF]\b", text)
    core = (CORE / "native_core.c").read_text()
    acquire = core[core.index("static void acquire(void *arg)"):core.index("void openmbot_micropython_main(void)")]
    assert not re.search(r"\b(malloc|calloc|realloc|free|printf|snprintf|ESP_LOG\w*|heap_caps_\w+)\s*\(", acquire)
    assert "openmbot_shield_step(esp_timer_get_time())" in acquire
