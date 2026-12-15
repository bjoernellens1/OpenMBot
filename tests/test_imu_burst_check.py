"""IMU FIFO burst validation decision logic (firmware/core/drivers/imu_burst_check.h) and its wiring."""
import ctypes
import pathlib
import re
import shutil
import struct
import subprocess
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
DRIVERS = ROOT / "firmware/core/drivers"
LSB_G = 16384.0


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    if not shutil.which("cc"):
        pytest.skip("needs a host C compiler")
    if sys.platform == "win32":
        pytest.skip("builds a POSIX shared library (-fPIC .so)")
    tmp = tmp_path_factory.mktemp("burstchk")
    (tmp / "shim.c").write_text(
        '#include "imu_burst_check.h"\n'
        "static imu_burst_check_t c; static imu_burst_guard_t g;\n"
        "void rst(void) { imu_burst_check_init(&c); g = (imu_burst_guard_t){0}; }\n"
        "int pair(const uint8_t *a, const uint8_t *b, unsigned count, int accel_first) {\n"
        "  return imu_burst_check_pair(&c, a, b, (uint16_t)count, accel_first, 16384.0f); }\n"
        "int verdict(void) { return c.verdict; }\n"
        "int reason(void) { return c.reason; }\n"
        "int rung(void) { return c.rung_packets; }\n"
        "int max_ok(void) { return c.max_packets_ok; }\n"
        "int use(int mode) { return imu_burst_packets_to_use((imu_burst_mode_t)mode, &c); }\n"
        "int max_step(int which) { return which == 0 ? c.max_accel_step : which == 1 ? c.max_gyro_step : c.max_temp_step; }\n"
        "int guard(const uint8_t *p) { return imu_burst_guard_packet(&g, p); }\n"
        "int sane(const uint8_t *p, int af) { return imu_burst_packet_sane(p, af, 16384.0f); }\n"
    )
    so = tmp / "b.so"
    subprocess.run(["cc", "-shared", "-fPIC", "-I", str(DRIVERS), "-o", str(so), str(tmp / "shim.c")], check=True)
    dll = ctypes.CDLL(str(so))
    for name in ("pair", "verdict", "reason", "rung", "max_ok", "use", "max_step", "guard", "sane"):
        getattr(dll, name).restype = ctypes.c_int
    dll.pair.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_uint, ctypes.c_int]
    dll.use.argtypes = [ctypes.c_int]
    dll.max_step.argtypes = [ctypes.c_int]
    dll.guard.argtypes = [ctypes.c_char_p]
    dll.sane.argtypes = [ctypes.c_char_p, ctypes.c_int]
    dll.rst()
    return dll


def packet(i, accel_first=True, temp=1500, az=16384, noise=7):
    """One FIFO packet: accel xyz, temp, gyro xyz; slow drift plus a little noise so packets differ."""
    accel = [30 + (i * 13) % noise, -20 + (i * 7) % noise, az + (i * 5) % noise]
    gyro = [10 + (i * 3) % noise, -4 + i % noise, 2]
    a, g = struct.pack(">3h", *accel), struct.pack(">3h", *gyro)
    t = struct.pack(">h", temp)
    return a + t + g if accel_first else g + t + a


def stream(start, n, **kw):
    return b"".join(packet(start + i, **kw) for i in range(n))


def feed_all(lib, accel_first=True, burst_of=None, count=0):
    """Run the whole ladder with a healthy chip; burst_of(n, i) may corrupt the burst half of pair i."""
    lib.rst()
    pairs = 0
    while lib.verdict() == 0 and pairs < 40:
        n = lib.rung()
        base = pairs * 2 * n
        byte_half = stream(base, n, accel_first=accel_first)
        burst_half = stream(base + n, n, accel_first=accel_first)
        if burst_of:
            burst_half = burst_of(n, pairs, burst_half)
        lib.pair(byte_half, burst_half, count, int(accel_first))
        pairs += 1
    return pairs


def test_healthy_chip_validates_the_whole_ladder_and_uses_four_packets(lib):
    pairs = feed_all(lib)
    assert lib.verdict() == 1 and lib.max_ok() == 4 and pairs == 12      # 4 pairs each at 1, 2 and 4 packets
    assert lib.use(0) == 4                                               # auto: burst of four packets
    assert lib.use(1) == 0                                               # probe override: byte-wise
    assert lib.use(2) == 4                                               # probe override: burst, unvalidated


def test_swapped_gyro_first_order_validates_too(lib):
    feed_all(lib, accel_first=False)
    assert lib.verdict() == 1 and lib.max_ok() == 4


def test_garbled_burst_stays_byte_wise(lib):
    def garble(n, i, half):
        return bytes(b ^ 0x5A for b in half)                             # the measured failure: wrong data
    feed_all(lib, burst_of=garble)
    assert lib.verdict() == 2 and lib.max_ok() == 0 and lib.use(0) == 0
    assert lib.reason() in (1, 2)                                        # bad packet or not continuous


def test_burst_shifted_by_one_byte_is_not_continuous(lib):
    feed_all(lib, burst_of=lambda n, i, half: half[1:] + b"\x00")
    assert lib.verdict() == 2 and lib.use(0) == 0


def test_burst_from_a_different_moment_is_not_continuous(lib):
    # Content that is individually sane but jumps (accel step above the noise floor) breaks the stream.
    feed_all(lib, burst_of=lambda n, i, half: b"".join(packet(i + 1, az=16384 + 2500) for _ in range(n)))
    assert lib.verdict() == 2 and lib.reason() == 2


def test_large_bursts_failing_leave_the_smaller_validated_size(lib):
    def break_long(n, i, half):
        return bytes(b ^ 0x5A for b in half) if n >= 4 else half
    feed_all(lib, burst_of=break_long)
    assert lib.verdict() == 1 and lib.max_ok() == 2 and lib.use(0) == 2


def test_misaligned_fifo_count_after_a_pair_fails(lib):
    feed_all(lib, count=30)                                              # 30 is not a multiple of 14
    assert lib.verdict() == 2 and lib.reason() == 3


def test_a_sane_packet_needs_one_g_a_plausible_temperature_and_an_unsaturated_gyro(lib):
    assert lib.sane(packet(1), 1) == 1
    assert lib.sane(packet(1, az=0), 1) == 0                             # free fall / dead accel
    assert lib.sane(packet(1, az=30000), 1) == 0
    assert lib.sane(packet(1, temp=-32768), 1) == 0                      # bus read garbage
    assert lib.sane(packet(1, temp=30000), 1) == 0
    bad_gyro = bytearray(packet(1))
    bad_gyro[8:10] = struct.pack(">h", 32640)
    assert lib.sane(bytes(bad_gyro), 1) == 0


def test_pending_check_never_enables_bursts_in_auto(lib):
    lib.rst()
    assert lib.verdict() == 0 and lib.use(0) == 0


def test_runtime_guard_turns_bursts_off_after_three_suspect_packets_in_a_row(lib):
    lib.rst()
    assert [lib.guard(packet(i)) for i in range(5)] == [0] * 5
    jumps = [packet(i, temp=1500 + (400 if i % 2 else -400)) for i in range(4)]
    assert [lib.guard(p) for p in jumps] == [0, 0, 1, 1]                 # the third in a row trips
    lib.rst()
    assert lib.guard(packet(0)) == 0 and lib.guard(packet(1, temp=1900)) == 0 and lib.guard(packet(2)) == 0
    assert lib.guard(packet(3)) == 0                                     # isolated jumps reset the counter


def test_firmware_wiring():
    text = re.sub(r"//[^\n]*", "", (DRIVERS / "imu.c").read_text())
    assert "validate_burst();" in text and "imu_burst_packets_to_use" in text
    assert "static bool burst_ok" not in text and "burst_ok =" not in text      # no unvalidated burst flag left
    assert "esp_timer_get_time()" in text[text.index("static esp_err_t read_fifo("):text.index("static esp_err_t configure(")]
    core = (ROOT / "firmware/core/native_core.c").read_text()
    assert "MP_QSTR_imu_read_mode" in core and '"read_us"' in core and "STORE(MP_QSTR_imu, row)" in core
    # The hot read path allocates nothing and prints nothing.
    body = text[text.index("static esp_err_t read_fifo("):text.index("static esp_err_t configure(")]
    assert not re.search(r"\b(malloc|calloc|free|printf|ESP_LOG\w*|heap_caps_\w+|vTaskDelay)\s*\(", body)
