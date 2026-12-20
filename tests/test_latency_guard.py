"""Static guards for the event-driven estimator, the notified Link transport and the latency health keys."""
import pathlib
import re

CORE = pathlib.Path(__file__).resolve().parents[1] / "firmware/core"
FORBIDDEN = r"\b(malloc|calloc|realloc|free|printf|ESP_LOG\w|mp_printf|m_new\w*|heap_caps_\w+|pvPortMalloc)\s*\("


def _text(name):
    text = (CORE / name).read_text()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _func(text, pattern):
    match = re.search(pattern + r".*?\n}\n", text, re.S)
    assert match, pattern
    return match.group(0)


def test_estimator_waits_on_notification_with_timeout():
    task = _func(_text("estimation.c"), r"static void estimate\(")
    assert re.search(r"ulTaskNotifyTake\(pdTRUE, pdMS_TO_TICKS\(WAIT_MS\)\)", task)
    assert "xTaskDelayUntil" not in task and "vTaskDelay" not in task
    assert not re.search(FORBIDDEN, task)
    assert re.search(r"WAIT_MS = 15\b", _text("estimation.c"))


def test_estimator_notify_is_safe_before_task_exists():
    text = _text("estimation.c")
    notify = _func(text, r"void openmbot_estimation_notify\(")
    assert "!= NULL" in notify and "xTaskNotifyGive(" in notify and not re.search(FORBIDDEN, notify)
    assert "task_handle = xTaskCreateStaticPinnedToCore(" in text


def test_acquisition_notifies_after_encoder_publish():
    core = _text("native_core.c")
    acquire = _func(core, r"static void acquire\(")
    assert "openmbot_estimation_notify()" in acquire
    assert acquire.rindex("portEXIT_CRITICAL(&snapshot_lock)") < acquire.index("openmbot_estimation_notify()")
    assert not re.search(FORBIDDEN, acquire[acquire.index("openmbot_estimation_notify()") - 300:])


def test_link_transport_waits_on_notification():
    text = _text("native_link.c")
    transport = _func(text, r"static void transport\(")
    assert "ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(NOTIFY_TIMEOUT_MS))" in transport
    assert re.search(r"NOTIFY_TIMEOUT_MS = 20\b", text)
    assert transport.count("vTaskDelay(1)") == 1 and "drained" in transport  # only when the RX budget ran out
    assert not re.search(FORBIDDEN, transport)
    isr = _func(text, r"void IRAM_ATTR openmbot_link_receive_isr\(")
    assert "vTaskNotifyGiveFromISR(" in isr and not re.search(FORBIDDEN, isr)
    assert "transport_handle = xTaskCreateStaticPinnedToCore(" in text


def test_latency_health_keys_exist():
    core = _text("native_core.c")
    health = _func(core, r"static mp_obj_t core_health\(")
    for key in ("tick_rate_hz", "est_pair_age_us_max", "est_pair_age_us_mean", "est_imu_age_us_max",
                "est_wakeups", "link_wakeups", "task_cpu_us"):
        assert f"MP_QSTR_{key}" in health, key
    assert "configTICK_RATE_HZ" in health and "uxTaskGetSystemState(" in health
    assert "CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS" in health
    for name in ("core_est", "core_acquire", "core_imu", "board_io", "mavlink", "link_tcp", "core_link",
                 "core_control", "core_record", "mp_task", "IDLE0", "IDLE1"):
        assert f'"{name}"' in health, name
    est = _text("estimation.c")
    assert "stat_pair_age_max_us" in est and "stat_imu_age_max_us" in est and "stat_wakeups" in est
