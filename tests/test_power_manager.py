"""Static guards for the power manager (firmware/core/power.c, docs/POWER.md).

The manager cannot run on the host (ESP-IDF), so these are source guards pinning the safety
rules: DEEP disarms before sleeping, hard holds are re-checked right before the chip sleeps,
RTC state uses RTC_DATA_ATTR, the task is low priority and allocation/float free, and the
MicroPython surface plus the micropython.cmake wiring exist.
"""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
SOURCE = CORE / "power.c"
NATIVE_CORE = CORE / "native_core.c"
CMAKE = CORE / "micropython.cmake"


def _text(path=SOURCE):
    text = path.read_text()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _functions(text):
    """Map function name -> body for top-level C definitions."""
    found = {}
    for match in re.finditer(r"^[A-Za-z_][^\n;{}]*?\b(\w+)\([^;{}]*\)\s*\{", text, re.M):
        depth, i = 1, match.end()
        while depth and i < len(text):
            depth += {"{": 1, "}": -1}.get(text[i], 0)
            i += 1
        found[match.group(1)] = text[match.end():i]
    return found


def _define(text, name):
    match = re.search(rf"#define\s+{name}\s+(\S+)", text)
    assert match, name
    return match.group(1)


def test_deep_disarms_and_waits_before_sleeping():
    body = _functions(_text())["power_enter_deep"]
    disarm = body.index("openmbot_motion_disarm(")
    settle = body.index("POWER_STOP_SETTLE_MS")
    sleep = body.index("esp_deep_sleep_start()")
    assert disarm < settle < sleep
    # The acquisition loop gets 200 ms to put the stop frames on the wire.
    assert _define(_text(), "POWER_STOP_SETTLE_MS") == "200"
    assert "vTaskDelay(pdMS_TO_TICKS(POWER_STOP_SETTLE_MS))" in body
    # The RTC timer wake period comes from the policy decision, in whole seconds.
    assert "esp_sleep_enable_timer_wakeup((uint64_t)deep_sleep_s * 1000000ULL)" in body
    assert body.index("esp_sleep_enable_timer_wakeup") < sleep


def test_hard_holds_rechecked_right_before_sleeping():
    body = _functions(_text())["power_enter_deep"]
    gather = body.index("power_gather(&inputs)")
    hold = body.index("power_hard_hold(&inputs)")
    sleep = body.index("esp_deep_sleep_start()")
    # The re-check reads fresh inputs and gates the sleep on both it and the OTA slot.
    goodbye = body.index('"goodbye deep-sleep %lu s"')
    assert gather < hold < goodbye < sleep
    assert "pending_verify" in body and "openmbot_ota_state(label, &pending_verify)" in body
    assert "if (power_hard_hold(&inputs) || pending_verify) {" in body
    # All eight hard holds of the policy are re-checked (same set as power_policy.c).
    hold_fn = _functions(_text())["power_hard_hold"]
    for field in ("armed", "driving", "teleop_client", "gamepad_mode", "maintenance",
                  "ota_in_progress", "usb_link_active", "host_keep_awake"):
        assert f"inputs->{field}" in hold_fn, field


def test_rtc_state_survives_deep_sleep():
    text = _text()
    for name in ("rtc_magic", "rtc_deep_sleep_count", "rtc_last_wake_cause", "rtc_checkin_host"):
        assert re.search(rf"RTC_DATA_ATTR static uint32_t {name};", text), name
    body = _functions(text)["power_enter_deep"]
    sleep = body.index("esp_deep_sleep_start()")
    for record in ("rtc_magic = POWER_RTC_MAGIC", "rtc_last_wake_cause = wake_cause",
                   "++rtc_deep_sleep_count"):
        assert record in body and body.index(record) < sleep, record


def test_task_is_static_low_priority_on_cpu0():
    text = _text()
    assert int(_define(text, "POWER_TASK_PRIORITY")) <= 2
    assert int(_define(text, "POWER_TASK_STACK_BYTES")) == 3072
    assert _define(text, "POWER_TASK_CORE") == "0"
    assert _define(text, "POWER_SAMPLE_PERIOD_MS") == "100"
    start = _functions(text)["openmbot_power_start"]
    assert "xTaskCreateStaticPinnedToCore" in start and "POWER_TASK_PRIORITY" in start
    assert "power_task_stack" in start and "power_task_block" in start
    loop = _functions(text)["power_task"]
    assert "vTaskDelay(pdMS_TO_TICKS(POWER_SAMPLE_PERIOD_MS))" in loop
    assert "power_policy_step(&state, &config, &inputs)" in loop


def test_no_allocation_no_float_and_no_hot_path_logging():
    text = _text()
    assert not re.search(r"\b(?:m|c|re)alloc\s*\(", text)
    body = re.sub(r"#\w+.*", "", text)  # preprocessor noise, e.g. float in comments of guards
    assert not re.search(r"\b(?:float|double)\b", body)
    assert "ESP_LOG" not in text and "printf" not in text
    # Battery percent uses integer math over 3300..4200 mV.
    battery = _functions(text)["power_battery_percent"]
    assert "POWER_BATTERY_EMPTY_MV" in battery and "POWER_BATTERY_FULL_MV" in battery
    assert "/" in battery and not re.search(r"\d+\.\d+", battery)


def test_pm_configuration_bounds():
    text = _text()
    body = _functions(text)["power_apply_pm"]
    assert "#ifdef CONFIG_PM_ENABLE" in body or "#ifdef CONFIG_PM_ENABLE" in text
    assert _define(text, "POWER_PM_MAX_MHZ") == "240"
    assert _define(text, "POWER_PM_MIN_MHZ") == "80"
    assert "esp_pm_configure(&pm)" in body
    assert "static volatile uint32_t cpu_max_mhz = POWER_PM_MAX_MHZ" in text
    assert ".max_freq_mhz = (int)cpu_max_mhz" in body  # the ceiling defaults to POWER_PM_MAX_MHZ, set by the peripheral API
    assert "POWER_PM_MIN_MHZ" in body and ".min_freq_mhz" in body
    assert ".light_sleep_enable = true" in body  # PM locks decide per level (power.c)


def test_boot_wake_cause_sets_checkin_and_idle_start():
    loop = _functions(_text())["power_task"]
    assert "esp_sleep_get_wakeup_cause()" in loop
    assert "wake_cause == ESP_SLEEP_WAKEUP_TIMER" in loop
    assert "checkin_pending = true" in loop
    assert "state.level = POWER_IDLE" in loop  # IDLE-equivalent start after a timer wake
    assert "openmbot_power_checkin_pending(void)" in _text()
    # The check-in itself is not this assignment: the flag is only exposed, never consumed here.
    assert "openmbot_power_checkin_done" in _text()


def test_keep_awake_expiry():
    text = _text()
    keep = _functions(text)["openmbot_power_keep_awake"]
    assert "keep_awake_deadline_ms = power_now_ms() + seconds * 1000" in keep
    active = _functions(text)["power_keep_awake_active"]
    # Wrap-safe until comparison: true while now < deadline, false once it expires.
    assert "(int32_t)(now - deadline) < 0" in active
    gather = _functions(text)["power_gather"]
    assert "inputs->host_keep_awake = power_keep_awake_active(now)" in gather


def test_inputs_use_existing_apis():
    gather = _functions(_text())["power_gather"]
    assert "wifi_ap_record_t access_point;" in gather
    assert "esp_wifi_sta_get_ap_info(&access_point) == ESP_OK" in gather
    assert "openmbot_link_usb_frame_age_ms()" in gather                  # USB link activity
    assert "openmbot_link_maintenance" in gather                         # maintenance REPL
    assert "openmbot_core_snapshot(MBUILD_BATTERY, 1, &sample)" in _text()
    assert "openmbot_core_sample_current(MBUILD_BATTERY" in _text()
    assert "openmbot_motion_status()" in gather                          # owner / driving
    assert "openmbot_link_tcp_session_open()" in gather                  # teleop client
    assert "openmbot_ota_fd()" in gather                                 # OTA in progress
    assert "openmbot_mavlink_health().peer" in gather                    # MAVLink peer
    assert "openmbot_gamepad_mode_get()" in gather                       # gamepad mode
    assert "imu.wom_last_us" in gather                                   # IMU wake-on-motion


def test_native_core_surface_and_health():
    core = _text(NATIVE_CORE)
    assert "openmbot_power_start();" in core
    for name in ("MP_QSTR_power_config", "MP_QSTR_power_level", "MP_QSTR_power_keep_awake",
                 "MP_QSTR_power_checkin_pending", "MP_QSTR_power_pm_enabled"):
        assert name in core, name
    # health(): power_level, power_last_change_ms, wake_cause, deep_sleep_count, power_pm_enabled.
    health = _functions(core)["core_health"]
    for key in ("MP_QSTR_power_level", "MP_QSTR_power_last_change_ms", "MP_QSTR_wake_cause",
                "MP_QSTR_deep_sleep_count", "MP_QSTR_power_pm_enabled"):
        assert key in health, key
    # deep_after_ms=0 disables deep sleep through the runtime config setter.
    assert "openmbot_power_config_set" in core


def test_cmake_adds_power_sources_only_under_openmbot_power():
    lines = CMAKE.read_text().splitlines()
    opens = [i for i, line in enumerate(lines) if "OPENMBOT_POWER" in line and line.strip().startswith("if(")]
    assert len(opens) == 1, "one OPENMBOT_POWER gate expected"
    start = opens[0]
    depth, end = 0, None
    for i in range(start, len(lines)):
        # "endif()" itself contains "if(": only count opens not preceded by "end".
        depth += len(re.findall(r"(?<!end)if\(", lines[i])) - lines[i].count("endif()")
        if depth == 0:
            end = i
            break
    block = "\n".join(lines[start:end + 1])
    # Default on: disabled only by OPENMBOT_POWER=0.
    assert 'NOT "$ENV{OPENMBOT_POWER}" STREQUAL "0"' in block
    assert "OPENMBOT_POWER=1" in block
    assert "power.c" in block and "power_policy.c" in block
    # power.c/power_policy.c appear nowhere else (never in the unconditional sources).
    outside = "\n".join(lines[:start] + lines[end + 1:])
    assert "power.c" not in outside and "power_policy.c" not in outside
    # The gate sits inside the hardware OPENMBOT_MOTION profile block.
    motion_if = next(i for i, line in enumerate(lines)
                     if 'OPENMBOT_MOTION}" STREQUAL "1"' in line and "SIM_MOTION" not in line)
    assert motion_if < start
