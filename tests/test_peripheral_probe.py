"""scripts/peripheral_probe.py: host parsing, plans and snippet generation; no robot needed."""
import contextlib
import io
import json
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import peripheral_probe as pp  # noqa: E402

NEVER = {0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 21, 26, 34, 35, 36, 37, 38, 39}


def test_gpio_candidates_exclude_flash_strapping_and_used_pins():
    candidates = set(pp.gpio_candidates())
    assert candidates == {5, 22, 23, 25, 27, 32, 33}
    assert not candidates & NEVER
    assert not candidates & {6, 7, 8, 9, 10, 11, 0, 2, 12, 15}
    reasons = dict(pp.gpio_excluded())
    assert all(reasons[pin] for pin in NEVER)


def test_only_the_unused_expander_pin_is_a_candidate():
    assert pp.AW_CANDIDATES == ((0x5B, 15),)


def test_plan_lists_exactly_what_is_toggled():
    text = pp.plan_text(False, 300)
    assert "dry run" in text and "WILL TOGGLE" not in text
    toggled = [line for line in text.split("not toggled:")[0].splitlines()[1:]]
    assert len(toggled) == len(pp.gpio_candidates()) + 1
    assert any("0x5B channel 15" in line for line in toggled)
    assert "WILL TOGGLE" in pp.plan_text(True, 300)
    assert "high 300 ms" in text


def test_dry_run_is_the_default_and_never_connects(monkeypatch):
    def boom(*a, **k):
        raise AssertionError("dry run must not connect")

    monkeypatch.setattr(pp, "run_snippet", boom)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        assert pp.main(["find-power-switch"]) == 0
    assert "nothing was driven" in out.getvalue()
    with contextlib.redirect_stdout(io.StringIO()):
        assert pp.main(["plan"]) == 0


def test_execute_needs_confirmation(monkeypatch):
    monkeypatch.setattr(pp, "run_snippet", lambda *a, **k: (_ for _ in ()).throw(AssertionError("connected")))
    monkeypatch.setattr("builtins.input", lambda prompt="": "n")
    with contextlib.redirect_stdout(io.StringIO()):
        assert pp.main(["find-power-switch", "--execute"]) == 1


def test_find_snippet_refuses_non_candidates():
    with pytest.raises(ValueError):
        pp.build_find_snippet(300, gpios=[12])
    with pytest.raises(ValueError):
        pp.build_find_snippet(300, gpios=[6])
    with pytest.raises(ValueError):
        pp.build_find_snippet(300, aw=[(0x58, 13)])
    code = pp.build_find_snippet(300)
    compile(code, "find", "exec")
    assert "[5, 22, 23, 25, 27, 32, 33]" in code and "HOLD = 300" in code


def test_step_validation():
    assert pp.valid_step("reset:imu") and pp.valid_step("reset:full") and pp.valid_step("periph:sonar:off")
    assert not pp.valid_step("reset:restart") and not pp.valid_step("periph:sonar:maybe")
    assert not pp.valid_step("periph:nothing:on") and not pp.valid_step("garbage")
    with pytest.raises(ValueError):
        pp.build_step_snippet("reset:restart")
    for step in ["reset:%s" % s for s in pp.STEPS] + ["reset:full", "periph:wifi:auto"]:
        compile(pp.build_step_snippet(step), step, "exec")
    compile(pp.build_snapshot_snippet("x"), "snap", "exec")


def test_reset_steps_match_the_firmware_step_names():
    import re
    text = (ROOT / "firmware/core/hw_logic.c").read_text()
    names = re.search(r"step_names\[HW_STEP_COUNT\] = \{(.*?)\};", text, re.S).group(1)
    firmware = re.findall(r'"([a-z_0-9]+)"', names)
    assert firmware[:-1] == list(pp.STEPS) and firmware[-1] == "restart"
    peripherals = re.search(r"periph_names\[PERIPH_COUNT\] = \{(.*?)\};", text, re.S).group(1)
    assert re.findall(r'"([a-z_]+)"', peripherals) == list(pp.PERIPHERALS)


def test_parse_records_skips_noise():
    text = "boot noise\nPHP1 {\"a\": 1}\nPHP1 {'b': None}\nPHP1 not json\n>>> \nPHP1 {\"c\": [1, 2]}\n"
    assert pp.parse_records(text) == [{"a": 1}, {"b": None}, {"c": [1, 2]}]


def snap(**kw):
    base = {"label": "x", "shield": {"state": "ok", "needs_power_cycle": False},
            "battery_mv_series": [4067, 4068, 4066, 4067],
            "alive": {"shield_alive": True, "modules": ["quad_color", "ultrasonic"], "sonar_validity": "fresh",
                      "battery_validity": "fresh"},
            "gyro": {"who": 104, "std": [1.0, 1.2, 0.9]},
            "chassis": {"32": {"raw": 540, "mv": 409}, "33": {"raw": 3900, "mv": 2950}},
            "peripherals": {"sonar": {"mode": "auto", "actual": "on"}}}
    base.update(kw)
    return base


def test_summary_fields():
    s = pp.summarise(snap())
    assert s["shield.state"] == "ok" and s["shield.alive"] is True
    assert s["modules"] == "quad_color,ultrasonic" and s["imu.who_am_i"] == 104
    assert s["battery.mv_mean"] == 4067 and s["battery.mv_range"] == 2
    assert s["gyro.std_counts_max"] == 1.2
    assert s["chassis.gpio32.raw"] == 540 and s["chassis.gpio33.raw"] == 3900
    assert s["periph.sonar"] == "auto/on"


def test_compare_flags_power_loss():
    after = snap(alive={"shield_alive": False, "modules": [], "sonar_validity": "unavailable",
                        "battery_validity": "stale"}, battery_mv_series=[3900] * 4)
    changes, findings = pp.compare(snap(), after)
    assert any("shield stopped answering" in f for f in findings)
    assert any("modules changed" in f for f in findings)
    assert any("battery mV dropped" in f for f in findings)
    assert any(key == "shield.alive" for key, _, _ in changes)
    assert "no finding" in pp.format_changes(*pp.compare(snap(), snap()))


def test_compare_flags_gyro_noise_and_who_am_i():
    _, findings = pp.compare(snap(), snap(gyro={"who": 0, "std": [90.0, 3.0, 2.0]}))
    assert any("gyro noise rose" in f for f in findings) and any("WHO_AM_I" in f for f in findings)


def test_power_dropped_lists_the_toggles():
    records = [{"baseline": {}}, {"toggle": "gpio5", "phase": "high", "dropped": False},
               {"toggle": "gpio22", "phase": "low", "dropped": True}, {"toggle": "gpio23", "error": "x"}]
    assert pp.power_dropped(records) == [("gpio22", "low")]


def fake_device(alive=True):
    """A stub native_core + time module so the generated snippets run under CPython."""
    nc = types.SimpleNamespace()
    counter = {"n": 0}

    def encoders():
        counter["n"] += 1 if alive else 0
        return ((0.0, 1, counter["n"], "fresh", 1), (0.0, 1, counter["n"], "fresh", 1))

    nc.encoders = encoders
    nc.modules = lambda: {"ultrasonic": 3, "quad_color": 4}
    nc.sonar = lambda: (0.3, 1, 1, "fresh", 300)
    nc.color_sensor = lambda: (1, 2, 3, 4)
    nc.battery = lambda: (4067, 1, 1, "fresh")
    nc.shield_state = lambda: {"state": "ok", "needs_power_cycle": False}
    nc.imu_hold = lambda on: True
    nc.imu_reg = lambda reg, n=1: bytes([104]) if reg == 0x75 else bytes([0, 1, 255, 254, 0, 2])
    nc.chassis_sense = lambda *a: {"pin": 32, "raw": 540, "mv": 409, "errors": 0}
    nc.peripherals = lambda: {"sonar": {"mode": "auto", "actual": "on"}}
    nc.power_level = lambda: "active"
    nc.hw_step = lambda name: True
    nc.peripheral = lambda *a: {"mode": a[1]}
    nc.system_reset = lambda level: True
    nc.aw_probe = lambda level: True
    sent = []

    nc.modules = lambda: {"ultrasonic": 3, "quad_color": 4}
    nc.sonar = lambda: (0.3, 1, 1, "fresh", 300)
    nc.color_sensor = lambda: (1, 2, 3, 4)
    nc.battery = lambda: (4067, 1, 1, "fresh")
    nc.shield_state = lambda: {"state": "ok", "needs_power_cycle": False}
    nc.imu_hold = lambda on: True
    nc.imu_reg = lambda reg, n=1: bytes([104]) if reg == 0x75 else bytes([0, 1, 255, 254, 0, 2])
    nc.chassis_sense = lambda *a: {"pin": 32, "raw": 540, "mv": 409, "errors": 0}
    nc.peripherals = lambda: {"sonar": {"mode": "auto", "actual": "on"}}
    nc.power_level = lambda: "active"
    nc.hw_step = lambda name: True
    nc.peripheral = lambda *a: {"mode": a[1]}
    nc.system_reset = lambda level: True
    nc.aw_probe = lambda level: True
    sent = []

    def brightness(pct=None, auto=True):
        if pct is not None:
            sent.append((pct, auto))
        values = (127, 64, 0) if sent and sent[-1][0] == 100 else (0, 0, 0)
        return (sent[-1][0] if sent else 100, auto, values, bytes([0xF0, 4, 0x63, 0x20, 0x11, *values, 0x15, 0xF7]))

    nc.modules = lambda: {"quad_color": 4}
    nc.color_calls = sent
    nc.color_light = lambda *a: sent.append(("light",) + a) or True
    nc.report_mode = lambda *a: sent.append(("report",) + a) or True
    nc.color_sensor = lambda: ([1, 2, 3, 4], 0, 7, "fresh")
    fake_time = types.SimpleNamespace(ticks_ms=lambda: 0, ticks_diff=lambda a, b: a - b, sleep_ms=lambda ms: None)
    machine = types.SimpleNamespace(Pin=type("Pin", (), {"OUT": 1, "IN": 0, "__init__": lambda self, *a: None,
                                                          "value": lambda self, v: None}))
    return {"native_core": nc, "time": fake_time, "machine": machine}


def run_snippet_stub(code, alive=True):
    modules = fake_device(alive)
    saved = {k: sys.modules.get(k) for k in modules}
    sys.modules.update(modules)
    out = io.StringIO()
    try:
        with contextlib.redirect_stdout(out):
            exec(compile(code, "snippet", "exec"), {})
    finally:
        for key, value in saved.items():
            if value is None:
                sys.modules.pop(key, None)
            else:
                sys.modules[key] = value
    return out.getvalue()


def test_snapshot_snippet_runs_and_parses():
    records = pp.parse_records(run_snippet_stub(pp.build_snapshot_snippet("t")))
    assert len(records) == 1 and records[0]["label"] == "t"
    summary = pp.summarise(records[0])
    assert summary["shield.alive"] is True and summary["imu.who_am_i"] == 104
    assert summary["chassis.gpio32.raw"] == 540


def test_step_snippet_produces_before_action_after():
    records = pp.parse_records(run_snippet_stub(pp.build_step_snippet("reset:imu")))
    labels = [r.get("label") for r in records if "label" in r]
    assert labels == ["before", "after"]
    assert [r["action"]["ok"] for r in records if "action" in r] == [True]
    records = pp.parse_records(run_snippet_stub(pp.build_step_snippet("periph:imu:off")))
    assert [r["action"]["ok"] for r in records if "action" in r][0]["mode"] == "off"


def test_find_snippet_reports_every_candidate_and_detects_a_drop():
    records = pp.parse_records(run_snippet_stub(pp.build_find_snippet(1)))
    toggled = {r["toggle"] for r in records if "toggle" in r}
    assert toggled == {"gpio%d" % p for p in pp.gpio_candidates()} | {"aw5b_15"}
    assert records[-1] == {"done": True} and pp.power_dropped(records) == []
    dead = pp.parse_records(run_snippet_stub(pp.build_find_snippet(1), alive=False))
    assert len(pp.power_dropped(dead)) > 0


def test_saved_records_diff(tmp_path):
    (tmp_path / "a.json").write_text(json.dumps([snap(label="a")]))
    (tmp_path / "b.json").write_text(json.dumps([snap(label="b", gyro={"who": 104, "std": [60.0, 3.0, 2.0]})]))
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        assert pp.main(["diff", str(tmp_path)]) == 0
    assert "gyro.std_counts_max" in out.getvalue()


def test_boot_and_recover_snippets():
    for variant in pp.BOOT_VARIANTS:
        compile(pp.build_boot_snippet(variant), variant, "exec")
    assert "boot_options(1, 0, 0)" in pp.build_boot_snippet("hold")
    assert "boot_options(1, 1, 300)" in pp.build_boot_snippet("both", 300)
    with pytest.raises(ValueError):
        pp.build_boot_snippet("bogus")
    with pytest.raises(ValueError):
        pp.build_recover_snippet([9])
    compile(pp.build_recover_snippet([0, 1, 2]), "recover", "exec")


def test_snippets_run_against_the_stub():
    mods = fake_device()
    mods["native_core"].boot_options = lambda h, e, i: {"hold": bool(h), "early": bool(e), "idle_ms": i}
    mods["native_core"].mbuild_enumerate = lambda: None
    mods["native_core"].mbuild_recover = lambda v: {"variant": v, "rx": 0, "per_baud": (0,) * 7}
    saved = {k: sys.modules.get(k) for k in mods}
    sys.modules.update(mods)
    try:
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            exec(compile(pp.build_boot_snippet("both", 250), "b", "exec"), {})
            exec(compile(pp.build_recover_snippet([0, 1]), "r", "exec"), {})
        records = pp.parse_records(out.getvalue())
    finally:
        for k, v in saved.items():
            sys.modules.pop(k, None) if v is None else sys.modules.__setitem__(k, v)
    assert [r["boot_options"] for r in records if "boot_options" in r] == [{"hold": True, "early": True, "idle_ms": 250}]
    assert [r["recover"] for r in records if "recover" in r] == [0]  # the stub shield answers: stop at the first


def test_firmware_options_are_wired():
    core = ROOT / "firmware/core"
    hw = (core / "hw_reset.c").read_text()
    assert "esp_register_shutdown_handler(tx_hold_for_restart)" in hw and "gpio_hold_en(MBUILD_TX_GPIO)" in hw
    assert "MBUILD_TX_GPIO GPIO_NUM_15" in hw and "uart_set_pin(MBUILD_UART, 15, 21" in (core / "drivers/mbuild.c").read_text()
    native = (core / "native_core.c").read_text()
    assert native.index("openmbot_hw_early_init();") < native.index("acquisition_handle = xTaskCreate")
    assert "MP_QSTR_boot_options" in native and "MP_QSTR_mbuild_recover" in native


def run_color(step, sleeps=None):
    modules = fake_device()
    if sleeps is not None:
        modules["time"].sleep_ms = sleeps.append
    nc = modules["native_core"]
    saved = {k: sys.modules.get(k) for k in modules}
    sys.modules.update(modules)
    out = io.StringIO()
    try:
        with contextlib.redirect_stdout(out):
            exec(compile(pp.build_step_snippet(step), "snippet", "exec"), {})
    finally:
        for key, value in saved.items():
            if value is None:
                sys.modules.pop(key, None)
            else:
                sys.modules[key] = value
    return nc.color_calls, pp.parse_records(out.getvalue())


def test_color_probe_steps_validate():
    for ok in ("color_mode_scan:0-15", "color_mode_scan:3-3", "color_mode_scan:0-127", "color_rgb_scan:5-9", "color_sleep"):
        assert pp.valid_step(ok), ok
    for bad in ("color_mode_scan:0-128", "color_mode_scan:9-3", "color_rgb_scan:a-b", "color_rgb_scan:1-", "color_light:1,2,3",
                "color_brightness:20", "color_brightness:sweep"):
        assert not pp.valid_step(bad), bad
    assert pp.scan_range("") == (0, 15)
    assert pp.step_timeout("color_mode_scan:0-127", 180.0) > 200 and pp.step_timeout("color_sleep", 180.0) == 180.0


def test_color_mode_scan_sends_each_mode_with_pauses_and_restores_the_default_light():
    sleeps = []
    calls, records = run_color("color_mode_scan:2-4", sleeps)
    assert [c[1] for c in calls if c[0] == "light"] == [2, 3, 4, 8]            # the scan, then the restore (white)
    assert all(c[2:] == (4, 0x6320, False) for c in calls if c[0] == "light")
    assert sleeps == [1500] * 3
    assert [r["value"] for r in records if "sent" in r] == [2, 3, 4]
    assert all(r["cmd"] == "set_light_color" for r in records if "cmd" in r) and "restore" in records[-1]


def test_color_rgb_scan_uses_the_single_byte_set_rgb_color():
    calls, records = run_color("color_rgb_scan:0-1")
    assert [c[1:] for c in calls if c[0] == "light"] == [(0, 4, 0x6320, True), (1, 4, 0x6320, True), (8, 4, 0x6320, False)]
    assert [r["cmd"] for r in records if "cmd" in r] == ["set_rgb_color"] * 2


def test_color_sleep_stops_the_report_mode_then_restores_it_and_the_light():
    sleeps = []
    calls, records = run_color("color_sleep", sleeps)
    assert [c for c in calls if c[0] == "report"] == [("report", "quad_color", 0, 0), ("report", "quad_color", 1, 100)]
    assert 3000 in sleeps
    during = next(r["during"] for r in records if "during" in r)
    assert during["readings_stopped"] is True                                # the stub's sequence never advances
    assert calls[-1][:2] == ("light", 8)
