"""Host-side tests for scripts/power_state_probe.py: output parsing, frame decoding, summary, diff,
a stubbed run of the device snippet, and static guards that keep the snippet read-only."""
import importlib.util
import json
import re
import sys
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("power_state_probe", ROOT / "scripts" / "power_state_probe.py")
probe = importlib.util.module_from_spec(spec)
sys.modules["power_state_probe"] = probe
spec.loader.exec_module(probe)

# f0 01 67 07 71 <4.067 V as 5 x 7-bit groups> cs f7 (battery reply, cs computed below)


def _groups(value):
    import struct
    bits = struct.unpack("<I", struct.pack("<f", value))[0]
    return bytes((bits >> (7 * i)) & 0x7F for i in range(5))


def _frame(body):
    body = bytes(body)
    return (body + bytes([sum(body) & 0x7F])).hex()


BATTERY = _frame(b"\x01\x67\x07\x71" + _groups(4.067))
VERSION_REPLY_B1 = _frame(b"\x01\x12\x1b\x01\x02\x00")
POWER_PUSH_115 = _frame(b"\x01\x67\x07\x73" + _groups(1.0))


def make_raw(chassis_on, up=5_000_000):
    """A synthetic probe record: chassis_on False = shield answers but encoders are constant."""
    enc = []
    for i in range(10):
        t = i * 50
        seq = i if chassis_on else 100 + i
        wheel = (i * 1.5) if chassis_on else 0.0
        row = [t, up + t * 1000]
        for _ in range(2):
            row += [wheel, up + t * 1000 - 5000, seq, "fresh"]
            row += [int(wheel * 57)]
        enc.append(row)
    probes = [[1, 0, 5, 12, [VERSION_REPLY_B1]], [0, 0, 5, 0, []]]
    if chassis_on:
        probes.append([1, 0, 400, 30, [POWER_PUSH_115]])
    return {
        "schema": 1, "power_level": 0, "duration_ms": 3000,
        "status": {"motion_owner": 0, "usb_frame_age_ms": 12 if chassis_on else 800},
        "modules": {"ultrasonic": 3} if chassis_on else {},
        "drivers0": {"bus": {"rx_bytes": 100, "tx_bytes": 50, "misses": 0, "late": 0, "malformed": 0, "rx_bps": 0}},
        "drivers1": {"bus": {"rx_bytes": 5100 if chassis_on else 1100, "tx_bytes": 3050, "misses": 0 if chassis_on else 90,
                             "late": 0, "malformed": 0, "rx_bps": 1000},
                     "battery": {"ok": True, "errors": 0, "last_ms": 400, "rate_hz": 1.0},
                     "imu": {"ok": True, "errors": 0, "last_ms": 5, "rate_hz": 200.0}},
        "battery": [[0, up, 4067, up - 1000, 7, "fresh"], [250, up + 250000, 4067, up + 100000, 8, "fresh"]],
        "enc": enc,
        "sonar": [[0, up, 0.5 if chassis_on else None, up - 1000 if chassis_on else None, 3, "fresh" if chassis_on else "unavailable", None]],
        "color": [[0, up, [1, 2, 3, 4], up, 5, "fresh"]],
        "expander": {"counts": {"ff00ff80" if chassis_on else "ff00ff00": 7}, "errors": 0},
        "gpio": {"enable": ["00000010", "00000000"], "in_and": ["00000020", "00000000"],
                 "in_or": ["00000030" if chassis_on else "00000020", "00000001"]},
        "adc": {"34": {"n": 5, "min": 100, "max": 102, "sum": 505, "uv_last": 1200000 if chassis_on else 300000}},
        "imu": {"row0": {"ok": True}, "row1": {"ok": True, "errors": 0, "last_ms": 5, "rate_hz": 200.0}},
        "health1": {"imu_ok": True, "imu_who_am_i": 46, "imu_rate_hz": 200.0},
        "shield": {"latency": {"1": 5, "0": None}, "probes": probes, "scan": {}},
    }


def test_parse_output_json_and_repr_and_missing():
    raw = {"a": 1, "b": [1, None, True]}
    assert probe.parse_output("noise\nPSP1 " + json.dumps(raw) + "\n") == raw
    assert probe.parse_output("PSP1 " + repr(raw)) == raw
    assert probe.parse_output("nothing here") is None
    assert probe.parse_output("PSP1 {broken") is None


def test_decode_frames():
    d = probe.decode_frame(BATTERY)
    assert d["kind"] == "shield_battery" and d["key"] == "b1/6707/c113" and d["checksum_ok"]
    assert abs(d["volts"] - 4.067) < 1e-4
    d = probe.decode_frame(POWER_PUSH_115)
    assert d["kind"] == "shield_power_cmd" and d["cmd"] == 115 and abs(d["value"] - 1.0) < 1e-6
    d = probe.decode_frame(VERSION_REPLY_B1)
    assert d["kind"] == "version_reply" and d["block"] == 1
    assert probe.decode_frame(_frame(b"\x01\x12"))["kind"] == "version_request"
    assert probe.decode_frame("zz")["kind"] == "bad"
    assert probe.decode_frame("0112")["kind"] == "short" or probe.decode_frame("0112")["kind"] == "version_request"


def test_summarise_detects_constant_fresh_encoders_and_power_frames():
    off = probe.summarise(make_raw(False))
    on = probe.summarise(make_raw(True))
    assert off["encoder.left.fresh_but_constant"] is True
    assert on["encoder.left.fresh_but_constant"] is False
    assert off["encoder.left.distinct_values"] == 1 and on["encoder.left.distinct_values"] == 10
    assert on["shield.power_cmd.115.count"] == 1 and "shield.power_cmd.115.count" not in off
    assert on["shield.version_replies.b1"] == 1 and off["shield.latency_le_ms.b1"] == 5
    assert off["bus.rx_bytes_delta"] == 1000 and on["bus.rx_bytes_delta"] == 5000
    assert on["gpio.04"] == "T(out)" and off["gpio.04"] == "L(out)"  # bit 4: output pad, toggles only when on
    assert on["gpio.05"] == "H" and off["gpio.05"] == "H"
    assert on["expander.0x5b.p1"] == "80" and off["expander.0x5b.p1"] == "00"
    assert on["adc.34.mv"] == 1200 and off["adc.34.mv"] == 300
    assert on["battery.value_last"] == 4067 and on["imu.rate_hz"] == 200.0


def test_save_load_and_diff(tmp_path):
    probe.save_record(tmp_path, "switch_on", make_raw(True), False)
    probe.save_record(tmp_path, "switch_off", make_raw(False), False)
    records = probe.load_records(tmp_path)
    assert {r["label"] for r in records} == {"switch_on", "switch_off"}
    signal, noise = probe.diff_summaries(records)
    fields = {f for f, _ in signal}
    assert "encoder.left.fresh_but_constant" in fields
    assert "adc.34.mv" in fields and "expander.0x5b.p1" in fields and "shield.power_cmd.115.count" in fields
    assert "battery.value_last" not in fields  # identical in both: not reported
    text = probe.format_diff(records)
    assert "switch_on" in text and "switch_off" in text and "encoder.left.fresh_but_constant" in text
    assert "== fields that differ" in text


def test_noise_split():
    a = {"label": "a", "time": "1", "summary": {"x": 1000, "y": 5, "z": "p"}}
    b = {"label": "b", "time": "2", "summary": {"x": 1010, "y": 90, "z": "q"}}
    signal, noise = probe.diff_summaries([a, b])
    assert [f for f, _ in noise] == ["x"] and {f for f, _ in signal} == {"y", "z"}


def test_main_diff_needs_two(tmp_path, capsys):
    probe.save_record(tmp_path, "only", make_raw(True), False)
    assert probe.main(["--diff", str(tmp_path)]) == 2


# --- snippet: static read-only guards and a stubbed execution -------------------------------------
FORBIDDEN = ("mbuild_enumerate", "mbuild_raw", "sonar_eyes", "color_light", "report_mode", "imu_reg",
             "imu_hold", "lcd_pins", "leds", "power_config", "power_keep_awake", "gamepad", "audio_",
             "link_tcp_start", "mavlink_start", "debug_gate(", "debug_gates(", "maint_baud", "machine.reset", "SoftI2C",
             "I2C(", "Pin.OUT", "Pin.OPEN_DRAIN", ".value(1", ".value(0", "motion", "arm(", "assign_id", "nc.drive(", "nc.drive_")


def test_snippet_is_read_only():
    code = probe.build_snippet(3000, True)
    compile(code, "snippet", "exec")
    for word in FORBIDDEN:
        assert word not in code, word
    assert not re.search(r"mem(32|16|8)?\[[^\]]+\]\s*[-+|&^]?=", code), "register write"
    assert not re.search(r"\bwrite\w*\(", code)
    assert "mbuild_probe" in code and "expander_inputs" in code
    # only the 0x12 query_version request and the 0x67 0x07 getter frame builders are sent
    assert code.count("nc.mbuild_probe(") == 1
    assert len(code) < 12000  # fits the raw REPL comfortably


def _run_snippet(scan, mem32_ok=True):
    sent = []
    state = {"t": 0}

    class FakeTime(types.ModuleType):
        def ticks_ms(self):
            return state["t"]

        def ticks_us(self):
            return state["t"] * 1000

        def ticks_diff(self, a, b):
            return a - b

        def sleep_ms(self, ms):
            state["t"] += ms

    fake_time = FakeTime("time")
    nc = types.ModuleType("native_core")
    nc.health = lambda: {"uptime_us": 9_000_000, "imu_ok": True, "imu_who_am_i": 46, "other": 1}
    nc.power_level = lambda: 0
    nc.status = lambda: {"motion_owner": 0}
    nc.modules = lambda: {"ultrasonic": 3}
    nc.drivers = lambda: {"bus": {"rx_bytes": 1, "tx_bytes": 1, "misses": 0, "late": 0, "malformed": 0},
                          "imu": {"ok": True, "last_ms": 3}, "battery": {"ok": True, "errors": 0, "last_ms": 100}}
    nc.odometry = lambda: None
    nc.encoders = lambda: ((0.0, 1000, 1, "fresh", 0), (0.0, 1000, 1, "fresh", 0))
    nc.battery = lambda: (4067, 1000, 1, "fresh")
    nc.sonar = lambda: (None, None, 0, "unavailable", None)
    nc.color_sensor = lambda: ((1, 2, 3, 4), 1000, 1, "fresh")
    nc.expander_inputs = lambda: (0xFF, 0x00, 0xFF, 0x80)

    def mbuild_probe(frame, window=60):
        sent.append(bytes(frame))
        if frame[1] == 1 and frame[2] == 0x12:
            return bytes([0xF0]) + bytes.fromhex(VERSION_REPLY_B1) + bytes([0xF7])
        if frame[2] == 0x67:
            return bytes([0xF0]) + bytes.fromhex(BATTERY) + bytes([0xF7, 0x99])
        return b""

    nc.mbuild_probe = mbuild_probe

    class Adc:
        ATTN_11DB = 3

        def __init__(self, pin):
            self.pin = pin

        def atten(self, a):
            pass

        def read_u16(self):
            return 1000 + self.pin

        def read_uv(self):
            return 500000

    class Mem:
        def __getitem__(self, addr):
            if not mem32_ok:
                raise OSError("no mem32")
            return {0x3FF4403C: 0x30, 0x3FF44040: 0x1, 0x3FF44020: 0x10, 0x3FF4402C: 0, 0x3FF44004: 0x10,
                    0x3FF44010: 0}[addr]

        def __setitem__(self, addr, value):
            raise AssertionError("register write")

    machine = types.ModuleType("machine")
    machine.mem32 = Mem()
    machine.Pin = type("Pin", (), {"IN": 1, "__init__": lambda self, n, mode=None: setattr(self, "n", n) or None,
                                   "value": lambda self: 1})
    machine.Pin.__int__ = lambda self: self.n
    machine.ADC = type("ADC", (Adc,), {"__init__": lambda self, pin: Adc.__init__(self, pin.n)})

    saved = {k: sys.modules.get(k) for k in ("time", "native_core", "machine")}
    sys.modules.update({"time": fake_time, "native_core": nc, "machine": machine})
    import io
    import contextlib
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            exec(compile(probe.build_snippet(400, scan), "snippet", "exec"), {"__name__": "snippet"})
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v
    return buf.getvalue(), sent


def test_snippet_runs_with_stubs_and_summarises():
    out, sent = _run_snippet(False)
    raw = probe.parse_output(out)
    assert raw is not None and raw["schema"] == 1 and raw["samples"] >= 5
    assert raw["gpio"]["in_and"] == ["00000030", "00000001"] and raw["gpio"]["enable"][0] == "00000010"
    assert "34" in raw["adc"] and raw["adc"]["34"]["n"] > 0 and raw["adc_skipped_output_enabled"] == []
    s = probe.summarise(raw)
    assert s["shield.version_replies.b1"] >= 1 and s["shield.latency_le_ms.b1"] == 5
    assert s["encoder.left.fresh_but_constant"] is False  # seq does not advance in the stub
    assert s["expander.0x5b.p1"] == "80"
    # without --scan-shield only query_version frames (f0 blk 12 cs f7) are sent
    assert sent and all(f[2] == 0x12 and f[0] == 0xF0 and f[-1] == 0xF7 and len(f) == 5 for f in sent)


def test_snippet_scan_sends_only_getter_frames_for_shield():
    out, sent = _run_snippet(True)
    getters = [f for f in sent if f[2] == 0x67]
    assert [f[4] for f in getters] == [0x71] + list(range(0x72, 0x7F))
    for f in getters:
        assert f[:4] == bytes([0xF0, 1, 0x67, 0x07]) and f[-1] == 0xF7 and len(f) == 7
        assert f[5] == (1 + 0x67 + 7 + f[4]) & 0x7F
    s = probe.summarise(probe.parse_output(out))
    assert s["shield.scan.113"] == BATTERY


def test_snippet_without_mem32_reports_error_and_still_prints():
    out, _ = _run_snippet(False, mem32_ok=False)
    raw = probe.parse_output(out)
    assert raw is not None and "error" in raw["gpio"]


def test_battery_checksum_fixture_matches_firmware_constant():
    # firmware/core/drivers/mbuild.c: power_get_battery_voltage request f0 01 67 07 71 60 f7
    assert (1 + 0x67 + 7 + 0x71) & 0x7F == 0x60
