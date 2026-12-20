"""Power policy (firmware/core/power_policy.c): host-compiled state machine tests."""
import ctypes
import os
import pathlib
import re
import shutil
import subprocess

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"

ACTIVE, IDLE, STANDBY, DEEP = 0, 1, 2, 3


class Config(ctypes.Structure):
    _fields_ = [
        ("idle_after_ms", ctypes.c_uint32),
        ("standby_after_ms", ctypes.c_uint32),
        ("deep_after_ms", ctypes.c_uint32),
        ("deep_no_wifi_after_ms", ctypes.c_uint32),
        ("checkin_interval_s", ctypes.c_uint32),
        ("low_battery_checkin_s", ctypes.c_uint32),
        ("low_battery_percent", ctypes.c_uint8),
        ("critical_deep_after_ms", ctypes.c_uint32),
        ("charge_deep_after_ms", ctypes.c_uint32),
    ]


class State(ctypes.Structure):
    _fields_ = [
        ("level", ctypes.c_int),
        ("last_activity_ms", ctypes.c_uint32),
        ("wifi_lost_since_ms", ctypes.c_uint32),
    ]


class Inputs(ctypes.Structure):
    _fields_ = [
        ("armed", ctypes.c_bool),
        ("driving", ctypes.c_bool),
        ("teleop_client", ctypes.c_bool),
        ("gamepad_mode", ctypes.c_bool),
        ("maintenance", ctypes.c_bool),
        ("ota_in_progress", ctypes.c_bool),
        ("usb_link_active", ctypes.c_bool),
        ("host_keep_awake", ctypes.c_bool),
        ("wifi_connected", ctypes.c_bool),
        ("mavlink_peer", ctypes.c_bool),
        ("motion_detected", ctypes.c_bool),
        ("battery_percent", ctypes.c_uint8),
        ("now_ms", ctypes.c_uint32),
        ("battery_critical_ms", ctypes.c_uint32),
        ("chassis_off_usb", ctypes.c_bool),
    ]


class Decision(ctypes.Structure):
    _fields_ = [
        ("level", ctypes.c_int),
        ("deep_sleep_s", ctypes.c_uint32),
        ("changed", ctypes.c_bool),
    ]


HOLDS = ["armed", "driving", "teleop_client", "gamepad_mode", "maintenance",
         "ota_in_progress", "usb_link_active", "host_keep_awake"]


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    if not shutil.which("cc"):
        pytest.skip("needs a host C compiler")
    tmp = tmp_path_factory.mktemp("power")
    so = tmp / "power_policy.so"
    cmd = ["cc", "-std=c99", "-shared", "-fPIC", "-I", str(CORE),
           "-o", str(so), str(CORE / "power_policy.c")]
    if shutil.which("ld") is None and shutil.which("ld.bfd") is not None:
        # Some minimal hosts ship ld.bfd without an "ld" symlink; collect2 needs one.
        bindir = tmp / "bin"
        bindir.mkdir(exist_ok=True)
        os.symlink(shutil.which("ld.bfd"), str(bindir / "ld"))
        cmd[1:1] = ["-B", str(bindir)]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        pytest.fail("host cc failed: %s\n%s" % (" ".join(map(str, proc.args)), proc.stderr))
    lib = ctypes.CDLL(str(so))
    lib.power_config_default.restype = None
    lib.power_config_default.argtypes = [ctypes.POINTER(Config)]
    lib.power_state_init.restype = None
    lib.power_state_init.argtypes = [ctypes.POINTER(State), ctypes.c_uint32]
    lib.power_policy_step.restype = Decision
    lib.power_policy_step.argtypes = [ctypes.POINTER(State), ctypes.POINTER(Config),
                                      ctypes.POINTER(Inputs)]
    lib.power_level_name.restype = ctypes.c_char_p
    lib.power_level_name.argtypes = [ctypes.c_int]
    return lib


def make_config(lib, **overrides):
    config = Config()
    lib.power_config_default(ctypes.byref(config))
    for name, value in overrides.items():
        setattr(config, name, value)
    return config


def make_inputs(now=0, **overrides):
    inputs = Inputs()
    inputs.wifi_connected = True
    inputs.battery_percent = 255
    inputs.now_ms = now
    for name, value in overrides.items():
        setattr(inputs, name, value)
    return inputs


def step(lib, state, config, inputs):
    return lib.power_policy_step(ctypes.byref(state), ctypes.byref(config), ctypes.byref(inputs))


def test_defaults_and_level_names(lib):
    config = Config()
    lib.power_config_default(ctypes.byref(config))
    assert config.idle_after_ms == 30000
    assert config.standby_after_ms == 120000
    assert config.deep_after_ms == 600000
    assert config.deep_no_wifi_after_ms == 300000
    assert config.checkin_interval_s == 60
    assert config.low_battery_checkin_s == 600
    assert config.low_battery_percent == 15
    assert lib.power_level_name(ACTIVE) == b"active"
    assert lib.power_level_name(IDLE) == b"idle"
    assert lib.power_level_name(STANDBY) == b"standby"
    assert lib.power_level_name(DEEP) == b"deep"


def test_init(lib):
    state = State()
    lib.power_state_init(ctypes.byref(state), 12345)
    assert state.level == ACTIVE
    assert state.last_activity_ms == 12345
    assert state.wifi_lost_since_ms == 0


@pytest.mark.parametrize("hold", HOLDS)
def test_every_hard_hold_forces_active(lib, hold):
    config = make_config(lib)
    state = State()
    lib.power_state_init(ctypes.byref(state), 0)
    # Push it into STANDBY first, then reassert the hold at a fresh time.
    step(lib, state, config, make_inputs(now=200000))
    assert state.level == STANDBY
    inputs = make_inputs(now=250000, **{hold: True})
    decision = step(lib, state, config, inputs)
    assert decision.level == ACTIVE
    assert decision.changed
    assert state.last_activity_ms == 250000


def test_idle_progression(lib):
    config = make_config(lib)
    state = State()
    lib.power_state_init(ctypes.byref(state), 0)
    for now, expected in [(0, ACTIVE), (29999, ACTIVE), (30000, IDLE), (119999, IDLE),
                          (120000, STANDBY), (599999, STANDBY), (600000, DEEP),
                          (5000000, DEEP)]:
        decision = step(lib, state, config, make_inputs(now=now))
        assert decision.level == expected, now
    # No level change within a band: changed only when crossing a threshold.
    state2 = State()
    lib.power_state_init(ctypes.byref(state2), 0)
    assert not step(lib, state2, config, make_inputs(now=1000)).changed  # still ACTIVE
    assert step(lib, state2, config, make_inputs(now=30000)).changed     # ACTIVE -> IDLE
    assert not step(lib, state2, config, make_inputs(now=31000)).changed


def test_motion_returns_standby_to_idle(lib):
    config = make_config(lib)
    state = State()
    lib.power_state_init(ctypes.byref(state), 0)
    step(lib, state, config, make_inputs(now=200000))
    assert state.level == STANDBY
    decision = step(lib, state, config, make_inputs(now=200100, motion_detected=True))
    assert decision.level == IDLE  # activity, never forced back to ACTIVE
    assert decision.changed
    # Activity refreshed the timestamp: idle clock restarts from 200100.
    assert step(lib, state, config, make_inputs(now=220000)).level == ACTIVE  # t = 19.9 s
    assert step(lib, state, config, make_inputs(now=230100)).level == IDLE    # t = 30 s


def test_mavlink_peer_counts_as_activity(lib):
    config = make_config(lib)
    state = State()
    lib.power_state_init(ctypes.byref(state), 0)
    step(lib, state, config, make_inputs(now=200000))
    assert state.level == STANDBY
    decision = step(lib, state, config, make_inputs(now=200050, mavlink_peer=True))
    assert decision.level == IDLE
    assert state.last_activity_ms == 200050


def test_wifi_lost_for_five_minutes_goes_deep(lib):
    config = make_config(lib)
    state = State()
    lib.power_state_init(ctypes.byref(state), 0)
    # Active ground contact, then Wi-Fi drops.
    step(lib, state, config, make_inputs(now=1000, mavlink_peer=True))
    step(lib, state, config, make_inputs(now=2000, wifi_connected=False))
    assert state.wifi_lost_since_ms == 2000
    # Recently active, but Wi-Fi has been gone for 4:59 -> still not deep.
    assert step(lib, state, config, make_inputs(now=300000 - 1, wifi_connected=False,
                                                motion_detected=True)).level != DEEP
    # 5:00 of no Wi-Fi -> DEEP even though there was recent activity.
    decision = step(lib, state, config, make_inputs(now=302000, wifi_connected=False,
                                                    motion_detected=True))
    assert decision.level == DEEP
    assert decision.deep_sleep_s == 60
    # Reconnect resets the tracker.
    step(lib, state, config, make_inputs(now=303000, wifi_connected=True))
    assert state.wifi_lost_since_ms == 0


def test_wifi_deep_never_overrides_hard_hold(lib):
    config = make_config(lib)
    state = State()
    lib.power_state_init(ctypes.byref(state), 0)
    step(lib, state, config, make_inputs(now=1000, wifi_connected=False))
    for hold in HOLDS:
        decision = step(lib, state, config, make_inputs(now=1000000, wifi_connected=False,
                                                        **{hold: True}))
        assert decision.level == ACTIVE, hold


def test_deep_after_zero_disables_deep(lib):
    config = make_config(lib, deep_after_ms=0)
    state = State()
    lib.power_state_init(ctypes.byref(state), 0)
    assert step(lib, state, config, make_inputs(now=1000)).level == ACTIVE
    assert step(lib, state, config, make_inputs(now=200000)).level == STANDBY
    # Even hours of idleness and no Wi-Fi stay in STANDBY.
    assert step(lib, state, config, make_inputs(now=10_000_000,
                                                wifi_connected=False)).level == STANDBY


def test_low_battery_checkin_period(lib):
    config = make_config(lib)
    state = State()
    lib.power_state_init(ctypes.byref(state), 0)
    step(lib, state, config, make_inputs(now=600000))  # reach DEEP
    assert state.level == DEEP
    assert step(lib, state, config, make_inputs(now=600100, battery_percent=20)).deep_sleep_s == 60
    assert step(lib, state, config, make_inputs(now=600200, battery_percent=15)).deep_sleep_s == 60
    assert step(lib, state, config, make_inputs(now=600300, battery_percent=14)).deep_sleep_s == 600
    assert step(lib, state, config, make_inputs(now=600400, battery_percent=0)).deep_sleep_s == 600
    assert step(lib, state, config, make_inputs(now=600500, battery_percent=255)).deep_sleep_s == 60


def test_changed_flag_tracks_transitions(lib):
    config = make_config(lib)
    state = State()
    lib.power_state_init(ctypes.byref(state), 0)
    d = step(lib, state, config, make_inputs(now=1000))
    assert d.level == ACTIVE and not d.changed
    d = step(lib, state, config, make_inputs(now=30000))
    assert d.level == IDLE and d.changed
    d = step(lib, state, config, make_inputs(now=40000))
    assert d.level == IDLE and not d.changed
    d = step(lib, state, config, make_inputs(now=41000, armed=True))
    assert d.level == ACTIVE and d.changed
    d = step(lib, state, config, make_inputs(now=42000, armed=True))
    assert d.level == ACTIVE and not d.changed


def test_now_ms_wraparound(lib):
    config = make_config(lib)
    state = State()
    now1 = 0xFFFFFFFF - 10000  # 10 s before the uint32 wrap
    lib.power_state_init(ctypes.byref(state), now1)
    assert step(lib, state, config, make_inputs(now=now1)).level == ACTIVE
    # 31 s later the counter has wrapped: idle band -> IDLE.
    now2 = (now1 + 31000) & 0xFFFFFFFF
    assert now2 < now1
    assert step(lib, state, config, make_inputs(now=now2)).level == IDLE
    # Wrap across the deep threshold too.
    state2 = State()
    lib.power_state_init(ctypes.byref(state2), now1)
    now3 = (now1 + 600001) & 0xFFFFFFFF
    assert step(lib, state2, config, make_inputs(now=now3)).level == DEEP


def test_source_is_pure_c99_without_esp_idf():
    text = (CORE / "power_policy.c").read_text()
    assert "#include \"power_policy.h\"" in text
    forbidden = re.compile(r"\b(malloc|calloc|realloc|free|printf|malloc\w*|esp_\w+|ESP_LOG\w*|"
                           r"heap_caps_\w+|float|double)\b")
    body = re.sub(r"//[^\n]*", "", text)
    assert not forbidden.search(body)


def test_critical_battery_sleeps_through_every_hold_except_ota(lib):
    config = make_config(lib)
    assert config.critical_deep_after_ms == 30000 and config.charge_deep_after_ms == 300000
    state = State()
    lib.power_state_init(ctypes.byref(state), 0)
    assert step(lib, state, config, make_inputs(1000, armed=True, usb_link_active=True,
                                                battery_critical_ms=29_000)).level == ACTIVE  # warning period
    assert step(lib, state, config, make_inputs(2000, armed=True, usb_link_active=True,
                                                battery_critical_ms=30_000)).level == DEEP
    assert step(lib, state, config, make_inputs(3000, ota_in_progress=True, battery_critical_ms=60_000)).level == ACTIVE
    config.critical_deep_after_ms = 0  # disabled
    assert step(lib, state, config, make_inputs(4000, armed=True, battery_critical_ms=60_000)).level == ACTIVE


def test_charging_with_the_chassis_off_deep_sleeps_sooner(lib):
    config = make_config(lib)
    for chassis_off, expected in ((False, STANDBY), (True, DEEP)):
        state = State()
        lib.power_state_init(ctypes.byref(state), 0)
        decision = step(lib, state, config, make_inputs(400_000, chassis_off_usb=chassis_off))
        assert decision.level == expected
    # a hold still wins: a computer talking over USB keeps the robot awake while it charges
    state = State()
    lib.power_state_init(ctypes.byref(state), 0)
    assert step(lib, state, config, make_inputs(400_000, chassis_off_usb=True, usb_link_active=True)).level == ACTIVE
