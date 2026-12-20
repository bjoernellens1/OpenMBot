"""Wake-on-motion (firmware/core/drivers/imu.c, imu_wom.h): host-compiled helper and static guards."""
import ctypes
import pathlib
import re
import shutil
import sys
import subprocess

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
DRIVERS = CORE / "drivers"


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


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    if not shutil.which("cc"):
        pytest.skip("needs a host C compiler")
    if sys.platform == "win32":
        pytest.skip("builds a POSIX shared library (-fPIC .so)")
    tmp = tmp_path_factory.mktemp("wom")
    (tmp / "shim.c").write_text(
        '#include "imu_wom.h"\n'
        "unsigned char w_reg(unsigned mg) { return imu_wom_mg_to_reg(mg); }\n"
        "unsigned w_mg(unsigned char r) { return imu_wom_reg_to_mg(r); }\n"
        "unsigned char w_axes(unsigned char s) { return imu_wom_axes(s); }\n"
        "int w_accept(long long now, long long last) { return imu_wom_accept(now, last); }\n")
    so = tmp / "wom.so"
    subprocess.run(["cc", "-shared", "-fPIC", "-I", str(DRIVERS), "-o", str(so), str(tmp / "shim.c")], check=True)
    lib = ctypes.CDLL(str(so))
    lib.w_reg.restype = ctypes.c_ubyte
    lib.w_reg.argtypes = [ctypes.c_uint]
    lib.w_mg.argtypes = [ctypes.c_ubyte]
    lib.w_axes.restype = ctypes.c_ubyte
    lib.w_axes.argtypes = [ctypes.c_ubyte]
    lib.w_accept.argtypes = [ctypes.c_longlong, ctypes.c_longlong]
    return lib


def test_mg_to_register_lsb_and_clamps(lib):
    assert lib.w_reg(50) == 13  # 12.5 LSB rounds up
    assert lib.w_reg(4) == 1 and lib.w_reg(8) == 2 and lib.w_reg(0) == 1
    assert lib.w_reg(1020) == 255 and lib.w_reg(100000) == 255
    assert lib.w_mg(13) == 52 and lib.w_mg(255) == 1020


def test_axes_and_debounce(lib):
    assert lib.w_axes(0xE0) == 7 and lib.w_axes(0x20) == 1 and lib.w_axes(0x40) == 2 and lib.w_axes(0x80) == 4
    assert lib.w_axes(0x01) == 0  # data-ready bit is not motion
    assert lib.w_accept(1_000, 0) == 1
    assert lib.w_accept(1_000_000, 900_000) == 0
    assert lib.w_accept(1_100_000, 900_000) == 1


def test_configure_arms_wom_registers():
    imu = _strip((DRIVERS / "imu.c").read_text())
    apply = _function(imu, "static esp_err_t wom_apply(")
    for reg in ("IMU_WOM_THR_X", "IMU_WOM_THR_Y", "IMU_WOM_THR_Z", "IMU_WOM_INT_ENABLE", "IMU_WOM_INTEL_CTRL"):
        assert re.search(r"write_reg\(%s," % reg, apply), reg
    assert "imu_wom_mg_to_reg(" in apply
    assert "wom_apply(wom_mg_req)" in _function(imu, "static esp_err_t configure(")
    header = (DRIVERS / "imu_wom.h").read_text()
    for name, value in (("THR_X", "0x20"), ("THR_Z", "0x22"), ("INT_ENABLE", "0x38"), ("INT_STATUS", "0x3A"),
                        ("INTEL_CTRL", "0x69"), ("INTEL_ON", "0xC0"), ("BITS", "0xE0")):
        assert re.search(r"IMU_WOM_%s = %s" % (name, value), header), name


def test_task_polls_int_status_once_per_cycle_with_debounce_and_no_alloc():
    imu = _strip((DRIVERS / "imu.c").read_text())
    task = _function(imu, "static void imu_task(")
    assert task.count("IMU_WOM_INT_STATUS") == 1
    assert "imu_wom_accept(" in task and "++state.wom_count" in task and "state.wom_last_us = event_us" in task
    forbidden = re.compile(r"\b(malloc|calloc|realloc|free|printf|ESP_LOG\w*|heap_caps_\w+|m_new\w*|mp_obj_new_\w+)\s*\(")
    assert not forbidden.search(task) and not forbidden.search(_function(imu, "static esp_err_t wom_apply("))
    # The poll sits inside the sampling loop, not under the lock.
    assert task.index("IMU_WOM_INT_STATUS") < task.rindex("portENTER_CRITICAL(&lock)")


def test_native_surface_and_health():
    core = (CORE / "native_core.c").read_text()
    for qstr in ("MP_QSTR_motion_event", "MP_QSTR_wom_threshold", "MP_QSTR_expander_inputs",
                 "MP_QSTR_imu_wom_count", "MP_QSTR_imu_wom_last_ms_ago"):
        assert qstr in core, qstr
    assert "board_io_expander_inputs(" in core and "openmbot_imu_wom_threshold(" in core


def test_expander_inputs_goes_through_the_board_task_and_changes_no_pins():
    text = _strip((DRIVERS / "board_io.c").read_text())
    api = _function(text, "bool board_io_expander_inputs(")
    assert "xSemaphoreTake(inputs_done, pdMS_TO_TICKS(" in api and "inputs_request = true" in api
    assert "write_reg" not in api and "rmw(" not in api
    task = _function(text, "static void dim_task(")
    for reg in ("dev_rail, 0x00", "dev_rail, 0x01", "dev_sink, 0x00", "dev_sink, 0x01"):
        assert "read_reg(%s," % reg in task, reg
    assert "inputs_request" in task


def test_character_reacts_to_motion_events():
    lights = (CORE / "lights.py").read_text()
    assert "motion_event" in lights and "_CHAR_MOTION_S" in lights and '"alert"' in lights
