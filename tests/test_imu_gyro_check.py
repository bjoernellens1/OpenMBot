"""Gyro validity detector (firmware/core/drivers/imu_gyro_check.h) and the PWR_MGMT_2 wake fix."""
import ctypes
import pathlib
import re
import shutil
import subprocess
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
DRIVERS = ROOT / "firmware/core/drivers"


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    if not shutil.which("cc"):
        pytest.skip("needs a host C compiler")
    if sys.platform == "win32":
        pytest.skip("builds a POSIX shared library (-fPIC .so)")
    tmp = tmp_path_factory.mktemp("gyrochk")
    (tmp / "shim.c").write_text(
        '#include "imu_gyro_check.h"\n'
        "static imu_gyro_check_t c;\n"
        "void rst(void) { c = (imu_gyro_check_t){0}; }\n"
        "void feed(int a0, int a1, int a2, int g0, int g1, int g2) {\n"
        "  int16_t a[3] = {a0, a1, a2}, g[3] = {g0, g1, g2}; imu_gyro_check_feed(&c, a, g); }\n"
        "int valid(void) { return c.valid; }\n"
        "unsigned bad(void) { return c.bad_total; }\n"
    )
    so = tmp / "g.so"
    subprocess.run(["cc", "-shared", "-fPIC", "-I", str(DRIVERS), "-o", str(so), str(tmp / "shim.c")], check=True)
    lib = ctypes.CDLL(str(so))
    lib.valid.restype = ctypes.c_int
    lib.bad.restype = ctypes.c_uint
    lib.rst()
    return lib


def feed(lib, n, a, g):
    for i in range(n):
        lib.feed(a[0] + (i % 3), a[1], a[2], *g)


def noise(lib, n):
    for i in range(n):
        lib.feed(100 + i % 5, 0, 16384, -13 + i % 4, 5 - i % 3, 2 + i % 2)


def test_healthy_gyro_becomes_valid_after_recovery_window(lib):
    lib.rst()
    noise(lib, 19)
    assert not lib.valid()
    noise(lib, 2)
    assert lib.valid()


def test_observed_saturated_triple_is_rejected(lib):
    lib.rst()
    noise(lib, 40)
    assert lib.valid()
    lib.feed(0, 0, 16384, 32640, -32640, 32653)  # the hardware-observed +-498 dps at +-500 dps range
    assert not lib.valid()


def test_saturation_threshold_is_95_percent(lib):
    lib.rst()
    noise(lib, 40)
    lib.feed(0, 0, 16384, 31129, 0, 0)
    assert lib.valid()
    lib.feed(0, 0, 16384, 0, -31130, 0)
    assert not lib.valid()


def test_stuck_identical_triple_while_accel_varies_is_rejected(lib):
    lib.rst()
    noise(lib, 40)
    feed(lib, 49, (0, 0, 16384), (123, -45, 67))
    assert lib.valid()
    feed(lib, 2, (0, 0, 16384), (123, -45, 67))
    assert not lib.valid()


def test_identical_triple_with_frozen_accel_is_not_flagged(lib):
    lib.rst()
    noise(lib, 40)
    for _ in range(200):  # whole sensor frozen is not distinguishable here: only gyro-stuck-with-moving-accel counts
        lib.feed(0, 0, 16384, 5, 5, 5)
    assert lib.valid()


def test_recovers_after_good_samples_and_counts_bad(lib):
    lib.rst()
    noise(lib, 40)
    before = lib.bad()
    for _ in range(10):
        lib.feed(0, 0, 16384, 32640, -32640, 32640)
    noise(lib, 25)
    assert lib.valid()
    assert lib.bad() - before >= 10 + 19  # saturated samples plus the recovery window


def test_configure_clears_gyro_standby_and_guards_exist():
    text = re.sub(r"//[^\n]*", "", re.sub(r"/\*.*?\*/", "", (DRIVERS / "imu.c").read_text(), flags=re.S))
    start = text.index("static esp_err_t configure(")
    body = text[start:text.index("typedef struct", start)]
    assert "write_reg(REG_PWR_MGMT_2, 0x00)" in body
    assert body.index("REG_PWR_MGMT_1, 0x01") < body.index("REG_PWR_MGMT_2, 0x00") < body.index("REG_SMPLRT_DIV")
    assert "imu_gyro_check_feed(&gyro_chk" in text and "state.gyro_valid = gyro_chk.valid" in text
    assert "reset_req = true" in text
