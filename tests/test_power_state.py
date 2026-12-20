"""Power-state model (firmware/core/power_state_logic.c, power_state.c, motion gate) and its host decoding.

The pure derivation is host-compiled (tests/power_state_host.c). Fixtures A and B2 are the measurements from the real
robot (docs/POWER.md "Power state"): A = chassis off + USB (battery 4067 mV, GPIO33 1650 mV, getters 117/118 = 0,
119/120 = 2), B2 = chassis on + USB (4273 mV, GPIO33 3070 mV, getters 117/118 = 1, 119/120 = 1). The 119/120 mapping
is tentative, so tests that depend on it say so.
"""
import ctypes
import json
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from openmbot import power_state as host_power

ROOT = Path(__file__).resolve().parent.parent
CORE = ROOT / "firmware/core"
OPS = ("unknown", "usb_only_chassis_off", "on_battery", "on_usb_charging", "on_usb_full", "battery_low",
       "battery_critical", "shield_fault")
SUPPLY = ("unknown", "battery", "usb_charging", "usb_full")
CHASSIS = ("unknown", "on", "off")
USB = ("none", "power_only", "host_active", "unknown")
LEVEL = ("unknown", "full", "ok", "low", "critical")
EV = {name: 1 << bit for bit, name in enumerate(host_power.EVIDENCE_BITS)}
NEVER = -1


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        pytest.skip("no host C compiler")
    out = tmp_path_factory.mktemp("ps") / "ps.so"
    subprocess.run([cc, "-O1", "-std=gnu11", "-Wall", "-Wextra", "-shared", "-fPIC", "-I", str(CORE), "-o", str(out),
                    str(ROOT / "tests/power_state_host.c"), str(CORE / "power_state_logic.c")], check=True)
    dll = ctypes.CDLL(str(out))
    dll.t_charge_map.argtypes = [ctypes.c_int] * 4
    dll.t_op_name.restype = ctypes.c_char_p
    dll.t_transition.argtypes = [ctypes.c_int] * 5 + [ctypes.c_char_p, ctypes.c_int, ctypes.POINTER(ctypes.c_int)]
    return dll


class Model:
    def __init__(self, lib):
        self.lib = lib
        lib.t_reset()
        self.now = 100_000

    def step(self, dt_ms=250, *, mv=4000, mv_age=100, g117=None, g118=None, g119=None, g120=None, g121=None,
             chassis_mv=-1, high_is_on=True, modules_ever=False, modules=0, fault=False, usb_age=NEVER,
             g123=(0, 0, 0)):
        self.now += dt_ms
        fields = [self.now, mv, mv_age]
        for value in (g117, g118, g119, g120, g121):
            fields += [-1, NEVER] if value is None else [value, 100]
        fields += [chassis_mv, 2400, int(high_is_on), int(modules_ever), modules, int(fault), usb_age, *g123, 100]
        data = (ctypes.c_int32 * len(fields))(*fields)
        out = (ctypes.c_int32 * 16)()
        self.lib.t_step(data, out)
        keys = ("op", "supply", "chassis", "usb", "level", "battery_mv", "percent", "trend_valid", "trend",
                "evidence", "conflicts", "confidence", "chassis_conflict", "block", "severity", "sources")
        result = dict(zip(keys, out))
        return result


def named(result):
    return (OPS[result["op"]], SUPPLY[result["supply"]], CHASSIS[result["chassis"]], USB[result["usb"]],
            LEVEL[result["level"]])


A = dict(mv=4067, g117=0, g118=0, g119=2, g120=2, g121=48, chassis_mv=1650, modules_ever=True, modules=0)
B2 = dict(mv=4273, g117=1, g118=1, g119=1, g120=1, g121=48, chassis_mv=3070, modules_ever=True, modules=2)


def test_fixture_a_chassis_off_on_usb_charging(lib):
    r = Model(lib).step(**A)
    assert named(r) == ("usb_only_chassis_off", "usb_charging", "off", "power_only", "ok")
    assert r["battery_mv"] == 4067 and r["percent"] == 85
    assert r["block"] == 1  # motion refused: chassis off
    assert r["sources"] == 8  # only the battery is available; encoders, sonar and colour are unavailable
    for bit in ("gpio33", "g117", "g118", "modules", "g119", "g120", "battery_fresh", "running_on_usb"):
        assert r["evidence"] & EV[bit], bit
    assert r["conflicts"] == 0 and r["confidence"] >= 80


def test_fixture_b2_chassis_on_usb_charged(lib):
    # With the tentative table (1 = not charging) and 4.27 V (only a charger holds a cell above 4.2 V): on USB, full.
    r = Model(lib).step(**B2)
    assert named(r) == ("on_usb_full", "usb_full", "on", "power_only", "full")
    assert r["block"] == 0 and r["sources"] == 15
    assert r["evidence"] & EV["voltage_above_4v2"] and r["conflicts"] == 0


def test_on_battery_when_the_charger_says_not_charging_and_voltage_is_normal(lib):
    r = Model(lib).step(**{**B2, "mv": 3900})
    assert named(r) == ("on_battery", "battery", "on", "none", "ok")


def test_usb_link_traffic_means_a_computer_is_talking(lib):
    r = Model(lib).step(**B2, usb_age=2000)
    assert USB[r["usb"]] == "host_active" and r["evidence"] & EV["usb_link"]
    assert USB[Model(lib).step(**B2, usb_age=30_000)["usb"]] == "power_only"  # plugged in, no session: looks like a charger
    r = Model(lib).step(**{**B2, "mv": 3900}, usb_age=500)
    assert USB[r["usb"]] == "host_active" and named(r)[:3] == ("on_battery", "battery", "on")  # honest: link wins
    assert USB[Model(lib).step(**{**B2, "mv": 3900})["usb"]] == "none"


def test_usb_is_unknown_without_any_evidence(lib):
    r = Model(lib).step(mv=4000)
    assert named(r) == ("unknown", "unknown", "unknown", "unknown", "ok")
    assert r["confidence"] <= 20


@pytest.mark.parametrize("mv,level", [(4200, "full"), (3900, "ok"), (3599, "low"), (3399, "critical"), (3600, "ok")])
def test_battery_levels_on_battery(lib, mv, level):
    r = Model(lib).step(**{**B2, "mv": mv, "g119": 1, "g120": 1})
    assert LEVEL[r["level"]] == level or (mv == 4200 and LEVEL[r["level"]] == "full")


def test_low_and_critical_operating_states_and_arming_gate(lib):
    low = Model(lib).step(**{**B2, "mv": 3550})
    assert named(low)[:2] == ("battery_low", "battery") and low["block"] == 0
    critical = Model(lib).step(**{**B2, "mv": 3350})
    assert named(critical)[:2] == ("battery_critical", "battery") and critical["block"] == 2
    # on a charger the same cell voltage is not a critical state (the charger supplies the robot)
    charging = Model(lib).step(**{**B2, "mv": 3350, "g119": 2, "g120": 2})
    assert named(charging)[:2] == ("on_usb_charging", "usb_charging") and charging["block"] == 0


def test_level_hysteresis_prevents_flapping(lib):
    m = Model(lib)
    assert LEVEL[m.step(**{**B2, "mv": 3590})["level"]] == "low"
    assert LEVEL[m.step(**{**B2, "mv": 3610})["level"]] == "low"   # inside the 40 mV margin
    assert LEVEL[m.step(**{**B2, "mv": 3650})["level"]] == "ok"


def test_stale_or_implausible_battery_is_never_fresh(lib):
    assert Model(lib).step(**{**B2, "mv_age": 6000})["battery_mv"] == -1
    assert Model(lib).step(**{**B2, "mv": 2000})["battery_mv"] == -1
    assert Model(lib).step(**{**B2, "mv": 5200})["battery_mv"] == -1
    assert Model(lib).step(**{**B2, "mv": -1})["percent"] == -1
    r = Model(lib).step(**{**B2, "mv_age": 6000})
    assert r["evidence"] & EV["battery_fresh"] == 0 and LEVEL[r["level"]] == "unknown"


def test_stale_getters_do_not_vote(lib):
    m = Model(lib)
    fields = dict(**A)
    r = m.step(**{**fields, "g117": None, "g118": None, "g119": None, "g120": None, "modules_ever": False})
    # only GPIO33 left: one signal still says off, but there is no charge evidence
    assert named(r)[:3] == ("usb_only_chassis_off", "unknown", "off")
    assert r["evidence"] & EV["gpio33"] and not r["evidence"] & EV["g119"]


def test_chassis_conflict_is_reported(lib):
    # GPIO33 says on, getters 117/118 say off, modules gone: two against one is a verdict plus a conflict.
    r = Model(lib).step(**{**B2, "g117": 0, "g118": 0, "modules": 0})
    assert CHASSIS[r["chassis"]] == "off" and r["chassis_conflict"]
    assert r["conflicts"] & EV["gpio33"] and r["confidence"] < 80
    # a tie is no verdict at all
    tie = Model(lib).step(mv=4000, g117=1, chassis_mv=1650)
    assert CHASSIS[tie["chassis"]] == "unknown" and tie["chassis_conflict"] and tie["block"] == 0


def test_charge_getters_that_disagree_are_a_conflict_not_a_claim(lib):
    r = Model(lib).step(**{**B2, "mv": 3900, "g119": 2, "g120": 1})
    assert SUPPLY[r["supply"]] == "unknown" and r["conflicts"] & (1 << 16)


def test_charging_is_never_claimed_without_evidence(lib):
    # chassis on, no charge getters, a flat voltage: unknown, not charging
    assert SUPPLY[Model(lib).step(mv=4000, g117=1, g118=1, chassis_mv=3070)["supply"]] == "unknown"


def test_voltage_trend_confirms_and_contradicts_charging(lib):
    m = Model(lib)
    for step in range(10):  # +6 mV per 15 s = +24 mV/min while the charge getters say charging
        r = m.step(15_000, **{**B2, "mv": 3900 + 6 * step, "g119": 2, "g120": 2})
    assert r["trend_valid"] and r["trend"] > 20
    assert SUPPLY[r["supply"]] == "usb_charging" and r["evidence"] & EV["voltage_rising"]
    # trend only (getters silent): still evidence, flagged by the evidence mask
    m = Model(lib)
    for step in range(10):
        r = m.step(15_000, **{**B2, "mv": 3900 + 6 * step, "g119": None, "g120": None})
    assert SUPPLY[r["supply"]] == "usb_charging" and not r["evidence"] & EV["g119"]
    # a falling voltage contradicts "charging" when the chassis is on: no claim, conflict
    m = Model(lib)
    for step in range(10):
        r = m.step(15_000, **{**B2, "mv": 4000 - 6 * step, "g119": 2, "g120": 2})
    assert r["trend"] < -20 and SUPPLY[r["supply"]] == "unknown" and r["conflicts"] & (1 << 16)
    # and rising although the getter says "not charging" is reported as charging with a conflict
    m = Model(lib)
    for step in range(10):
        r = m.step(15_000, **{**B2, "mv": 3800 + 6 * step})
    assert SUPPLY[r["supply"]] == "usb_charging" and r["conflicts"] & (1 << 16)


def test_trend_needs_a_window_and_forgets_gaps(lib):
    m = Model(lib)
    assert not m.step(**B2)["trend_valid"]
    assert not m.step(20_000, **B2)["trend_valid"]  # fewer than 30 s of samples
    m = Model(lib)
    for _ in range(3):
        m.step(15_000, **{**B2, "mv": 3900})
    assert m.step(15_000, **{**B2, "mv": 3900})["trend_valid"]
    r = m.step(120_000, **{**B2, "mv": 3950})  # gap: the old samples are dropped
    assert not r["trend_valid"]


def test_the_119_120_mapping_is_a_table(lib):
    m = Model(lib)
    lib.t_charge_map(1, 2, 1, 2)  # the opposite reading of the same bytes
    r = m.step(**A)
    assert SUPPLY[r["supply"]] == "usb_full"  # A (2) now means "not charging"; chassis off proves USB
    lib.t_charge_map(2, 1, 2, 1)
    assert SUPPLY[Model(lib).step(**A)["supply"]] == "usb_charging"


def test_shield_fault_wins(lib):
    r = Model(lib).step(**A, fault=True)
    assert OPS[r["op"]] == "shield_fault" and r["evidence"] & EV["shield_fault"]


def test_stale_data_rules_by_chassis_state(lib):
    off = Model(lib).step(**A)
    on = Model(lib).step(**B2)
    unknown = Model(lib).step(mv=4000)
    assert off["sources"] == 8 and on["sources"] == 15 and unknown["sources"] == 15  # unknown keeps reply-age rules


def test_transition_texts(lib):
    buffer = ctypes.create_string_buffer(64)
    severity = ctypes.c_int()

    def text(prev_op, prev_chassis, op, chassis, mv=4210):
        lib.t_transition(prev_op, prev_chassis, op, chassis, mv, buffer, 64, ctypes.byref(severity))
        return buffer.value.decode(), severity.value

    assert text(0, 0, 2, 1) == ("power: chassis on, battery 4.21 V", 6)
    assert text(1, 2, 3, 1) == ("power: chassis on, battery 4.21 V", 6)
    assert text(3, 1, 4, 1) == ("power: charge complete", 6)
    assert text(2, 1, 3, 1) == ("power: charging", 6)
    assert text(2, 1, 5, 1, 3550) == ("power: battery low", 4)
    assert text(5, 1, 6, 1, 3350) == ("power: battery critical", 2)
    assert text(2, 1, 1, 2) == ("power: chassis off, USB power", 6)
    assert text(2, 1, 2, 1)[1] == -1


def test_scenarios_in_sequence(lib):
    """Plug in, switch the chassis on, unplug, drain: the operating state follows."""
    m = Model(lib)
    seen = []
    for steps in (
        dict(**A),                                           # chassis off, charging over USB
        dict(**B2),                                          # switched on, topped up
        dict(**{**B2, "mv": 3950, "g119": 1, "g120": 1}),    # unplugged: on battery
        dict(**{**B2, "mv": 3550}),                          # low
        dict(**{**B2, "mv": 3350}),                          # critical
    ):
        seen.append(OPS[m.step(**steps)["op"]])
    assert seen == ["usb_only_chassis_off", "on_usb_full", "on_battery", "battery_low", "battery_critical"]


# ---- firmware wiring (static guards) and the host decoding --------------------------------------------------------

def test_power_state_is_wired_into_the_firmware():
    cmake = (CORE / "micropython.cmake").read_text()
    assert "power_state.c" in cmake and "power_state_logic.c" in cmake
    core = (CORE / "native_core.c").read_text()
    assert "openmbot_power_state_step(" in core and "mbuild_set_power_polled(" in core
    assert "MP_QSTR_power_state" in core and 'dict_put(raw, "g113_mv"' in core
    # one chassis-aware freshness rule for encoders, sonar and colour; the battery needs a plausible voltage
    assert "openmbot_power_chassis_off()" in core and "PS_PLAUSIBLE_MIN_MV" in core
    mav = (CORE / "native_mavlink.c").read_text()
    assert "MAV_BATTERY_CHARGE_STATE_CHARGING" in mav and "send_power(" in mav and "openmbot_power_take_message" in mav
    assert "MAV_BATTERY_CHARGE_STATE_UNDEFINED" in mav  # still the answer without a fresh battery


def test_getter_polling_does_not_block_or_allocate():
    """Perf guard (acquisition path): the power getters ride the pipelined engine slot, never a blocking transfer."""
    source = (CORE / "drivers/mbuild.c").read_text()
    for name in ("power_select", "power_advance", "mbuild_power_raw"):
        body = source[source.index(f"{name}("):]
        body = body[:body.index("\n}\n")]
        for forbidden in ("malloc", "calloc", "vTaskDelay", "uart_wait", "uart_read_bytes", "ask_frame", "snprintf",
                          "printf", "heap_caps"):
            assert forbidden not in body, (name, forbidden)
    assert "mbuild_engine_next" in source and "POWER_SLOT" in source
    for name in ("openmbot_power_state_step",):
        logic = (CORE / "power_state.c").read_text()
        body = logic[logic.index(f"void {name}("):]
        body = body[:body.index("\n}\n")]
        for forbidden in ("malloc", "vTaskDelay", "printf", "heap_caps", "uart_", "i2c_", "adc_"):
            assert forbidden not in body, forbidden
    pure = (CORE / "power_state_logic.c").read_text()
    assert "malloc" not in pure and "float" not in pure and "double" not in pure  # integer math only


def test_logic_step_micro_benchmark(lib):
    """Pins the per-step cost of the pure derivation (one acquisition-task pass): well under 50 microseconds."""
    import time
    model = Model(lib)
    data = (ctypes.c_int32 * 24)(100_000, 4067, 100, 0, 100, 0, 100, 2, 100, 2, 100, 48, 100, 1650, 2400, 1, 1, 0, 0, -1,
                                 0, 2, 4, 100)
    out = (ctypes.c_int32 * 16)()
    lib.t_step(data, out)
    n = 20000
    t0 = time.perf_counter()
    for i in range(n):
        data[0] = 100_000 + i * 250
        lib.t_step(data, out)
    per_step_us = (time.perf_counter() - t0) / n * 1e6
    # ctypes call overhead dominates; the pure step is a few hundred instructions.
    assert per_step_us < 50, per_step_us


def test_core_logic_is_integer_only_and_has_no_esp_calls():
    for name in ("power_state_logic.c", "power_state_logic.h"):
        text = (CORE / name).read_text()
        assert "esp_" not in text and "freertos" not in text.lower()


class FakeMessage:
    def __init__(self, **kw):
        self.__dict__.update(dict(
            time_boot_ms=1000, evidence=0, conflicts=0, since_ms=500, battery_mv=4067, trend_mv_min=32767,
            chassis_mv=1650, usb_link_age_s=65535, operating_state=1, supply=2, chassis=2, usb=1, battery_level=2,
            battery_percent=85, confidence=100, flags=4, getter_mask=0xFF, getter_raw=[0, 0, 2, 2, 48, 0, 2, 4]))
        self.__dict__.update(kw)


def test_host_decode_of_the_power_message():
    power = host_power.decode(FakeMessage(evidence=EV["gpio33"] | EV["g119"], conflicts=1 << 16))
    assert power["operating_state"] == "usb_only_chassis_off" and power["chassis"] == "off" and power["usb"] == "power_only"
    assert power["charging"] and power["chassis_off"] and power["motion_block"] == "chassis_off"
    assert power["battery_v"] == pytest.approx(4.067) and power["battery_percent"] == 85
    assert power["trend_mv_min"] is None and power["usb_link_age_s"] is None
    assert power["evidence_names"] == ["gpio33", "g119"] and power["conflict_names"] == ["charge_conflict"]
    assert power["raw"]["g119"] == 2 and power["raw"]["g123_1"] == 2 and power["chassis_mv"] == 1650
    unknown = host_power.decode(FakeMessage(battery_mv=65535, battery_percent=255, getter_mask=0b00000001, flags=3,
                                            trend_mv_min=-12, usb_link_age_s=3, usb=2))
    assert unknown["battery_v"] is None and unknown["battery_percent"] is None and unknown["trend_mv_min"] == -12
    assert unknown["raw"]["g119"] is None and unknown["raw"]["g117"] == 0 and unknown["chassis_conflict"]
    assert unknown["usb"] == "host_active" and unknown["usb_link_age_s"] == 3
    assert "USB power (charger or idle computer)" == host_power.usb_label({"usb": "power_only"})
    assert "chassis off" in host_power.summary(power)


def test_dialect_pack_parse_roundtrip():
    from openmbot import mavlink_openmbot as om
    mav = om.MAVLink(None, srcSystem=1, srcComponent=1)
    message = mav.openmbot_power_encode(1234, 0x3F, 1 << 16, 99, 4067, -5, 1650, 7, 1, 2, 2, 1, 2, 85, 90, 4, 0xFF,
                                        [0, 0, 2, 2, 48, 0, 2, 4])
    packet = message.pack(mav)
    assert om.MAVLINK_MSG_ID_OPENMBOT_POWER == 42220 and 42220 in range(42220, 42240)
    parsed = om.MAVLink(None).parse_buffer(packet)[0]
    assert parsed.get_type() == "OPENMBOT_POWER" and parsed.battery_mv == 4067 and parsed.trend_mv_min == -5
    assert list(parsed.getter_raw) == [0, 0, 2, 2, 48, 0, 2, 4] and parsed.evidence == 0x3F
    assert host_power.decode(parsed)["supply"] == "usb_charging"


def test_c_header_matches_the_xml():
    header = (CORE / "mavlink/mavlink_msg_openmbot_power.h").read_text()
    assert "#define MAVLINK_MSG_ID_OPENMBOT_POWER 42220" in header
    dialect = ET.parse(CORE / "mavlink/openmbot.xml")
    message = dialect.find("./messages/message[@name='OPENMBOT_POWER']")
    assert message is not None
    for field in message.findall("field"):
        assert field.attrib["name"] in header



# ---- host consumers: telemetry, MavlinkRobot.status_flags, power_watch, the web view ----------------------------------

def _power_packet(**kw):
    from openmbot import mavlink_openmbot as om
    mav = om.MAVLink(None, srcSystem=1, srcComponent=1)
    values = dict(time_boot_ms=1000, evidence=EV["gpio33"] | EV["g119"], conflicts=0, since_ms=10, battery_mv=4067,
                  trend_mv_min=-5, chassis_mv=1650, usb_link_age_s=65535, operating_state=1, supply=2, chassis=2, usb=1,
                  battery_level=2, battery_percent=85, confidence=100, flags=6, getter_mask=0xFF,
                  getter_raw=[0, 0, 2, 2, 48, 0, 2, 4])
    values.update(kw)
    return mav.openmbot_power_encode(**values).pack(mav)


def test_telemetry_snapshot_carries_the_power_state():
    from openmbot import mavlink_telemetry as mt
    rx = mt.MavlinkTelemetry("127.0.0.1")
    assert rx.snapshot(now=1.0)["power"] is None
    rx.feed(_power_packet(), now=1.0)
    tel = rx.snapshot(now=1.1)
    assert tel["power"]["operating_state"] == "usb_only_chassis_off" and tel["power"]["usb"] == "power_only"
    assert tel["battery_v"] == pytest.approx(4.067)
    assert rx.snapshot(now=5.0)["power"] is None  # stale after the telemetry window
    assert "chassis_off" in mt.STOP_REASONS and "battery_critical" in mt.STOP_REASONS


def test_teleop_web_view_has_only_the_pill_fields():
    import sys
    sys.path.insert(0, str(ROOT / "scripts"))
    import teleop_web
    from openmbot import mavlink_telemetry as mt
    rx = mt.MavlinkTelemetry("127.0.0.1")
    rx.feed(_power_packet(), now=1.0)
    view = teleop_web._power_view(rx.snapshot(now=1.1)["power"])
    assert view["usb"] == "power_only" and view["chassis_off"] and view["charging"] and view["battery_percent"] == 85
    assert "raw" not in view and teleop_web._power_view(None) is None
    json.dumps(view)


def test_mavlink_robot_status_flags_include_power():
    from openmbot import mavlink_robot
    robot = mavlink_robot.MavlinkRobot.__new__(mavlink_robot.MavlinkRobot)
    robot._power = robot._power_mav = None
    robot._state = __import__("threading").Condition()
    robot._read_power(bytearray(_power_packet()), 5.0)
    assert robot._power[1]["chassis"] == "off" and robot._power[1]["usb"] == "power_only"
    robot._read_power(bytearray(b"\xfd\x00" + bytes(20)), 6.0)  # junk is ignored
    assert robot._power[0] == 5.0
    assert "chassis off" in mavlink_robot.STOP_REASONS and "chassis is switched off" in mavlink_robot.REASONS


def test_power_watch_prints_state_raw_getters_and_texts(capsys, tmp_path):
    import sys
    sys.path.insert(0, str(ROOT / "scripts"))
    import power_watch
    from openmbot import mavlink_openmbot as om
    from pymavlink.dialects.v20 import common
    private, plain = om.MAVLink(None), common.MAVLink(None)
    kinds = list(power_watch.decode_datagram(_power_packet(), private, plain))
    assert kinds[0][0] == "power"
    text = power_watch.format_power(kinds[0][1], raw=True)
    assert "usb_only_chassis_off" in text and "USB power (charger or idle computer)" in text
    assert "g119=2" in text and "g123_2=4" in text and "chassis_mv=1650" in text
    sender = common.MAVLink(None, srcSystem=1, srcComponent=1)
    status = sender.statustext_encode(common.MAV_SEVERITY_INFO, b"power: charging").pack(sender)
    assert list(power_watch.decode_datagram(status, private, plain)) == [("text", "power: charging")]
    other = sender.statustext_encode(common.MAV_SEVERITY_INFO, b"M3 refuse: busy").pack(sender)
    assert list(power_watch.decode_datagram(other, private, plain)) == []


def test_status_display_power_indicators():
    import importlib.util
    spec = importlib.util.spec_from_file_location("status_display_ps", CORE / "status_display.py")
    sd = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sd)
    charging_off = {"chassis": "off", "charging": True, "battery": 70, "level": "ok", "usbp": "power_only"}
    assert sd.guidance(charging_off) == ["CHASSIS", "OFF", "CHARGING", "BAT 70%"]
    # LED: a slow green pulse on LED 3 only, in 4 s; critical = red blink; low = amber on LED 5
    low_phase, high_phase = sd.led_frame(charging_off, None, 0), sd.led_frame(charging_off, None, 2000)
    assert low_phase[6:9] != high_phase[6:9] and high_phase[7] > low_phase[7] and high_phase[6] == 0
    assert low_phase[:6] == (0,) * 6 and low_phase[9:] == (0,) * 6
    critical = {"level": "critical", "battery": 5}
    assert sd.led_frame(critical, None, 0) == (255, 0, 0) * 5 and sd.led_frame(critical, None, 500) == (0,) * 15
    assert sd.guidance(critical) == ["BAT", "CRITICAL", "CHARGE", "NOW"]
    low = {"level": "low", "battery": 30, "tcp_open": True, "ip": "1.2.3.4"}
    assert sd.led_frame(low, None, 0)[12:15] == (255, 150, 0) and sd.led_frame(low, None, 500)[12:15] == (0, 0, 0)
    # charging when the chassis is on: no pulse, nothing else changes; critical while charging does not blink
    assert sd.led_frame({"level": "critical", "charging": True}, None, 500) == sd.led_frame({}, None, 500)
    # USB indicator colours and the bolt are drawn
    class Canvas:
        def __init__(self): self.calls = []
        def clear(self, *a): pass
        def rect(self, *a): self.calls.append(("rect",) + a)
        def text(self, *a): self.calls.append(("text",) + a)
    for usbp, colour in (("none", sd.GREY), ("power_only", sd.WHITE), ("host_active", sd.GREEN)):
        canvas = Canvas()
        sd.render(canvas, {"usbp": usbp, "battery": 50, "charging": True, "ip": "1.2.3.4"})
        assert ("text", "USB", 64, 70, 2, colour) in canvas.calls
        assert sum(1 for c in canvas.calls if c[0] == "rect" and c[2] >= 88) >= 5  # the bolt
    assert sd.mode_of({"stop": 10})[2] == "SW OFF" and sd.mode_of({"stop": 11})[2] == "BAT CRIT"


def test_power_policy_choice_is_documented_and_wired():
    policy = (CORE / "power_policy.c").read_text()
    assert "critical_deep_after_ms" in policy and "charge_deep_after_ms" in policy
    power = (CORE / "power.c").read_text()
    assert "battery_critical_ms" in power and "chassis_off_usb" in power
    docs = (ROOT / "docs/POWER.md").read_text()
    assert re.search(r"^## \d+\. Power state", docs, re.M) and "tentative" in docs.lower()
