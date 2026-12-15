"""The quad colour module has no brightness control (a scaled set_rgb_color triple changed its colour on hardware):
the firmware never sends a light frame on its own, the brightness API only raises, and every surface says so."""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"


def code(path):
    return re.sub(r"//[^\n]*", "", (CORE / path).read_text())


def test_the_brightness_policy_is_gone():
    assert not (CORE / "drivers/color_light.h").exists()
    assert "mbuild_frame_color_rgb" not in code("drivers/mbuild_frames.h") + code("drivers/mbuild_frames.c")
    for name in ("peripherals.c", "peripherals.h", "native_core.c", "native_mavlink.c"):
        assert not re.search(r"color_light_(service|state|set_|note_consumer|last_frame|values|effective)|color_light\.h", code(name)), name


def test_peripheral_loop_sends_no_light_frame_in_the_background():
    periph = code("peripherals.c")
    assert "mbuild_frame_color" not in periph and "mbuild_frame_sonar_eyes" in periph   # only the sonar path still writes frames
    assert "light_frame" not in periph


def test_brightness_api_raises_and_rgb_helpers_are_removed():
    core = code("native_core.c")
    assert "MP_QSTR_color_light_brightness" in core
    assert "mp_raise_NotImplementedError" in core
    assert "the quad colour module has no brightness control; see docs/DRIVERS.md" in core
    assert "MP_QSTR_color_light_rgb" not in core and "MP_QSTR_color_light_off_value" not in core
    assert "MP_QSTR_color_light_raw" in core and "MP_QSTR_color_light)" in core        # the honest raw helpers stay


def test_peripheral_command_refuses_a_colour_value_and_hw_reports_unsupported():
    periph = code("peripherals.c")
    assert "id == PERIPH_COLOR && value != 0" in periph
    assert "actual[11] = 255;" in code("native_mavlink.c")
    assert "must be 0" in (CORE / "hw_command.h").read_text()


def test_docs_state_the_finding():
    text = (ROOT / "docs/DRIVERS.md").read_text()
    assert "LED brightness: there is none" in text and "color_mode_scan" in text
