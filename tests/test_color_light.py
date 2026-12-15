"""Colour sensor LED brightness: gamma scaling and the auto policy (firmware/core/drivers/color_light.h), the
frame bytes, and the wiring through the peripheral command, MAVLink state and the probe steps."""
import ctypes
import pathlib
import re
import shutil
import subprocess
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
DRIVERS = ROOT / "firmware/core/drivers"
S = 1_000_000


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    if not shutil.which("cc"):
        pytest.skip("needs a host C compiler")
    if sys.platform == "win32":
        pytest.skip("builds a POSIX shared library (-fPIC .so)")
    tmp = tmp_path_factory.mktemp("colorlight")
    (tmp / "shim.c").write_text(
        '#include "color_light.h"\n#include "mbuild_frames.h"\n'
        "static color_light_t c;\n"
        "void init(long long now) { color_light_init(&c, now); }\n"
        "void user(int pct, int autom) { c.user_pct = color_light_clamp_pct(pct); c.autom = autom; }\n"
        "void rgb(int r, int g, int b) { c.r = r; c.g = g; c.b = b; c.dirty = 1; }\n"
        "void off_value(int v) { c.off_value = v; c.dirty = 1; }\n"
        "void consumer(long long now) { color_light_note_consumer(&c, now); }\n"
        "int gamma_(int v, int pct) { return color_light_gamma(v, pct); }\n"
        "int eff(int sensor_on, int idle, int standby, long long now) { return color_light_effective_pct(&c, sensor_on, idle, standby, now); }\n"
        "int needs(int pct) { return color_light_needs_send(&c, pct); }\n"
        "void sent(int pct) { color_light_mark_sent(&c, pct); }\n"
        "void values(int pct, unsigned char *o) { color_light_values(&c, pct, o); }\n"
        "int frame(unsigned char *o, int pct) { unsigned char v[3]; color_light_values(&c, pct, v);\n"
        "  return mbuild_frame_color_rgb(o, 4, 0x6320, v[0], v[1], v[2]); }\n"
    )
    so = tmp / "c.so"
    subprocess.run(["cc", "-shared", "-fPIC", "-I", str(DRIVERS), "-o", str(so), str(tmp / "shim.c"),
                    str(DRIVERS / "mbuild_frames.c"), "-lm"], check=True)
    dll = ctypes.CDLL(str(so))
    dll.init.argtypes = [ctypes.c_longlong]
    dll.consumer.argtypes = [ctypes.c_longlong]
    dll.eff.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_longlong]
    dll.values.argtypes = [ctypes.c_int, ctypes.c_char_p]
    dll.frame.argtypes = [ctypes.c_char_p, ctypes.c_int]
    return dll


def values(lib, pct):
    out = ctypes.create_string_buffer(3)
    lib.values(pct, out)
    return tuple(out.raw)


def frame(lib, pct):
    out = ctypes.create_string_buffer(32)
    n = lib.frame(out, pct)
    return out.raw[:n].hex(" ")


def test_gamma_scaling_is_monotonic_and_perceptual(lib):
    scaled = [lib.gamma_(255, p) for p in (100, 50, 20, 5, 1, 0)]
    assert scaled == [255, 55, 7, 0, 0, 0]               # 255 * (p/100)^2.2
    assert all(a >= b for a, b in zip(scaled, scaled[1:]))
    assert lib.gamma_(200, 100) == 200 and lib.gamma_(0, 50) == 0


def test_values_are_seven_bit_channels_of_the_scaled_colour(lib):
    lib.init(0)
    lib.user(100, 1)
    lib.rgb(255, 255, 255)
    assert values(lib, 100) == (127, 127, 127)
    assert values(lib, 50) == (27, 27, 27)               # 55 >> 1
    lib.rgb(255, 128, 0)
    assert values(lib, 100) == (127, 64, 0)
    assert values(lib, 0) == (0, 0, 0)                   # off: 0,0,0
    lib.off_value(3)                                     # a module that does not accept 0,0,0: lowest value
    assert values(lib, 0) == (3, 3, 3)


def test_frame_bytes_for_the_probe(lib):
    lib.init(0)
    assert frame(lib, 100) == "f0 04 63 20 11 7f 7f 7f 15 f7"       # set_rgb_color at block 4, three BYTEs
    assert frame(lib, 0) == "f0 04 63 20 11 00 00 00 18 f7"


def test_auto_policy_off_idle_standby_and_idle_consumer(lib):
    lib.init(0)
    lib.user(100, 1)
    t = 5 * S
    assert lib.eff(1, 0, 0, t) == 100                      # active, sensor on, recently read (boot counts as a read)
    assert lib.eff(0, 0, 0, t) == 0                        # sensor off
    assert lib.eff(1, 1, 0, t) == 30                       # IDLE: dimmed
    assert lib.eff(1, 1, 1, t) == 0                        # STANDBY: off
    lib.user(20, 1)
    assert lib.eff(1, 1, 0, t) == 20                       # the dimming cap never raises the user's level
    lib.user(100, 1)
    assert lib.eff(1, 0, 0, 12 * S) == 0                   # nobody read the sensor for 10 s: off
    lib.consumer(12 * S)
    assert lib.eff(1, 0, 0, 13 * S) == 100                 # a consumer turns it back on
    assert lib.eff(1, 0, 0, 12 * S + 9 * S) == 100 and lib.eff(1, 0, 0, 12 * S + 10 * S) == 0


def test_fixed_mode_ignores_the_caps(lib):
    lib.init(0)
    lib.user(40, 0)
    assert lib.eff(0, 0, 1, 100 * S) == 40


def test_only_changes_are_sent(lib):
    lib.init(0)
    assert lib.needs(100) == 0                              # the module's power-on state is assumed full
    assert lib.needs(50) == 1
    lib.sent(50)
    assert lib.needs(50) == 0
    lib.rgb(10, 20, 30)
    assert lib.needs(50) == 1                               # a new colour is sent at the same percentage
    lib.sent(50)
    assert lib.needs(50) == 0


def test_wiring():
    core = (ROOT / "firmware/core/native_core.c").read_text()
    for qstr in ("MP_QSTR_color_light_brightness", "MP_QSTR_color_light_rgb", "MP_QSTR_color_light_off_value"):
        assert qstr in core
    assert "openmbot_color_light_note_consumer();" in core[core.index("static mp_obj_t core_color_sensor("):]
    periph = (ROOT / "firmware/core/peripherals.c").read_text()
    assert "color_light_service(esp_timer_get_time(), ctx.level);" in periph
    assert "value > 101" in periph and "(int)value - 1" in periph          # command value: 0 keep, 1..101 = 0..100 %
    mav = (ROOT / "firmware/core/native_mavlink.c").read_text()
    assert "actual[11] = light.effective_pct;" in mav
    assert "1..101" in (ROOT / "firmware/core/hw_command.h").read_text()
    text = re.sub(r"//[^\n]*", "", (DRIVERS / "color_light.h").read_text())
    assert not re.search(r"\b(malloc|printf|ESP_LOG\w*)\s*\(", text)
