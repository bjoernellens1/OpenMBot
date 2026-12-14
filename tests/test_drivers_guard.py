"""Static guards for the hardware driver layer (firmware/core/drivers, docs/DRIVERS.md): no
allocation, logging or printf in the acquisition loop and the driver tick/parse paths, wiring
in micropython.cmake, and the uniform MicroPython surface."""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
DRIVERS = CORE / "drivers"
FORBIDDEN = re.compile(
    r"\b(malloc|calloc|realloc|free|printf|snprintf|ESP_LOG\w*|heap_caps_\w+|pvPortMalloc|m_new\w*|"
    r"mp_obj_new_\w+|vTaskDelay|vTaskDelete)\s*\(")


def _strip(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _function(text, signature):
    start = text.index(signature)
    brace = text.index("{", start)
    depth, i = 1, brace + 1
    while depth:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return text[brace:i]


def test_driver_sources_have_no_allocation_or_printf():
    for name in ("drivers.c", "ultrasonic.c", "quad_color.c", "shield_motor.c", "mbuild_frames.c"):
        text = _strip((DRIVERS / name).read_text())
        assert not FORBIDDEN.search(text), name


def test_acquisition_paths_have_no_allocation_or_printf():
    core = _strip((CORE / "native_core.c").read_text())
    acquire = _function(core, "static void acquire(void *arg)")
    forbidden = re.compile(FORBIDDEN.pattern.replace(r"|vTaskDelay", ""))
    assert not forbidden.search(acquire)
    mbuild = _strip((DRIVERS / "mbuild.c").read_text())
    for signature in ("static void drain_pushes(void)", "static void ingest_body(",
                      "mbuild_result_t mbuild_read("):
        assert not FORBIDDEN.search(_function(mbuild, signature)), signature


def test_pushes_are_parsed_not_flushed_when_a_module_pushes():
    mbuild = _strip((DRIVERS / "mbuild.c").read_text())
    read = _function(mbuild, "mbuild_result_t mbuild_read(")
    assert "push_listening()" in read and "drain_pushes()" in read
    assert read.index("drain_pushes()") < read.index("uart_flush_input")


def test_motor_frames_go_through_the_change_policy():
    core = _strip((CORE / "native_core.c").read_text())
    acquire = _function(core, "static void acquire(void *arg)")
    assert "shield_motor_decide(" in acquire and "MOTOR_REPEAT_US" not in core
    assert "ultrasonic_push_active(" in acquire and "ultrasonic_config_frame(" in acquire


def test_build_wiring_and_surface():
    cmake = (CORE / "micropython.cmake").read_text()
    for name in ("drivers.c", "ultrasonic.c", "quad_color.c", "shield_motor.c", "mbuild.c", "mbuild_frames.c"):
        assert f"drivers/{name}" in cmake
    core = (CORE / "native_core.c").read_text()
    for qstr in ("MP_QSTR_drivers", "MP_QSTR_color_light_raw", "MP_QSTR_color_sensor", "MP_QSTR_report_mode"):
        assert qstr in core
    docs = (ROOT / "docs/DRIVERS.md").read_text()
    for name in ("shield_motor", "encoders", "ultrasonic", "quad_color", "battery", "chain", "leds",
                 "lcd_pins", "imu"):
        assert f"## {name}" in docs
