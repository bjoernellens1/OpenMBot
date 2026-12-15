"""IMU FIFO enable / retry / burst sizing decisions (firmware/core/drivers/imu_fifo_policy.h) and their wiring."""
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
    tmp = tmp_path_factory.mktemp("fifopolicy")
    (tmp / "shim.c").write_text(
        '#include "imu_fifo_policy.h"\n'
        "int wanted(int lp) { return imu_fifo_wanted(lp); }\n"
        "int resets(unsigned a, int r) { return imu_fifo_attempt_resets(a, r); }\n"
        "int another(unsigned d, int fifo, int lp) { return imu_fifo_another_attempt(d, fifo, lp); }\n"
        "long long interval(unsigned n) { return imu_fifo_retry_interval_us(n); }\n"
        "int due(int fifo, int lp, int held, long long now, long long last, unsigned n, long long not_before) {\n"
        "  return imu_fifo_background_retry_due(fifo, lp, held, now, last, n, not_before); }\n"
        "unsigned chunk(unsigned rem, unsigned bp) { return (unsigned)imu_fifo_chunk(rem, (uint8_t)bp); }\n"
        "unsigned txn(unsigned n, unsigned bp) { return imu_fifo_transactions(n, (uint8_t)bp, 14); }\n"
        "unsigned in_use(unsigned v, int tripped) { return imu_fifo_burst_in_use((uint8_t)v, tripped); }\n"
    )
    so = tmp / "p.so"
    subprocess.run(["cc", "-shared", "-fPIC", "-I", str(DRIVERS), "-o", str(so), str(tmp / "shim.c")], check=True)
    dll = ctypes.CDLL(str(so))
    dll.interval.restype = ctypes.c_longlong
    dll.interval.argtypes = [ctypes.c_uint]
    dll.due.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_longlong, ctypes.c_longlong, ctypes.c_uint, ctypes.c_longlong]
    for name in ("chunk", "txn", "in_use"):
        getattr(dll, name).restype = ctypes.c_uint
    return dll


def test_fifo_is_wanted_whenever_the_chip_is_not_in_low_power(lib):
    assert lib.wanted(0) == 1
    assert lib.wanted(1) == 0


def test_first_bring_up_resets_only_when_requested_and_every_retry_resets(lib):
    assert lib.resets(0, 0) == 0
    assert lib.resets(0, 1) == 1  # gyro recovery / hardware reset sequence
    assert lib.resets(1, 0) == 1  # the retry inside configure() clears a chip left in an odd state
    assert lib.resets(1, 1) == 1


def test_configure_retries_once_after_a_failed_bring_up_and_stops_when_fifo_is_active(lib):
    assert lib.another(1, 0, 0) == 1  # attempt 1 ended without FIFO: try again
    assert lib.another(2, 0, 0) == 0  # attempts exhausted: polling mode
    assert lib.another(1, 1, 0) == 0  # FIFO active: done
    assert lib.another(1, 0, 1) == 0  # low power: FIFO deliberately off, no retry


def test_every_configure_path_ends_in_fifo_when_the_chip_cooperates(lib):
    """configure() is the single entry for boot, probe hold release, low-power exit, DEVICE_RESET and gyro recovery."""
    for reset_requested in (0, 1):
        attempt, fifo = 0, False
        while True:
            fifo = lib.resets(attempt, reset_requested) == 1 or attempt == 0  # a chip that fills the FIFO after a reset
            fifo = fifo and (attempt > 0 or reset_requested)  # first plain attempt fails (stale WOM state), retry works
            if not lib.another(attempt + 1, int(fifo), 0):
                break
            attempt += 1
        assert fifo or reset_requested == 0 and attempt == 1


def test_polling_mode_retries_in_the_background_with_a_growing_interval(lib):
    assert [lib.interval(n) for n in range(4)] == [10 * S, 30 * S, 120 * S, 120 * S]
    assert lib.due(0, 0, 0, 9 * S, 0, 0, 0) == 0
    assert lib.due(0, 0, 0, 10 * S, 0, 0, 0) == 1
    assert lib.due(0, 0, 0, 29 * S, 0, 1, 0) == 0
    assert lib.due(0, 0, 0, 30 * S, 0, 1, 0) == 1
    assert lib.due(0, 0, 0, 119 * S, 0, 5, 0) == 0
    assert lib.due(0, 0, 0, 120 * S, 0, 5, 0) == 1


def test_background_retry_never_runs_with_fifo_active_in_low_power_or_under_a_probe_hold(lib):
    assert lib.due(1, 0, 0, 1000 * S, 0, 0, 0) == 0
    assert lib.due(0, 1, 0, 1000 * S, 0, 0, 0) == 0
    assert lib.due(0, 0, 1, 1000 * S, 0, 0, 0) == 0


def test_peer_deferral_preserves_an_overdue_retry(lib):
    assert lib.due(0, 0, 0, 120 * S, 0, 5, 121 * S) == 0
    assert lib.due(0, 0, 0, 121 * S, 0, 5, 121 * S) == 1


@pytest.mark.parametrize("remaining,bp,expected", [(8, 4, 4), (3, 4, 3), (1, 4, 1), (8, 2, 2), (8, 1, 1), (8, 0, 8)])
def test_chunk_is_the_validated_burst_size_capped_by_what_remains(lib, remaining, bp, expected):
    assert lib.chunk(remaining, bp) == expected


def test_bursts_cut_the_i2c_transactions_per_batch(lib):
    assert lib.txn(4, 0) == 56  # byte-wise: 14 per packet
    assert lib.txn(4, 4) == 1
    assert lib.txn(8, 4) == 2
    assert lib.txn(5, 4) == 2
    assert lib.txn(3, 2) == 2
    assert lib.txn(1, 4) == 1


def test_a_guard_trip_falls_back_to_byte_wise_and_otherwise_keeps_the_validated_size(lib):
    assert lib.in_use(4, 0) == 4
    assert lib.in_use(4, 1) == 0
    assert lib.in_use(0, 0) == 0


def test_driver_wiring():
    text = re.sub(r"//[^\n]*", "", (DRIVERS / "imu.c").read_text())
    assert '#include "imu_fifo_policy.h"' in text
    # configure(): attempts loop, FIFO retry after DEVICE_RESET, WOM disarmed before the probe
    cfg = text[text.index("static esp_err_t configure(void)"):]
    assert "imu_fifo_attempt_resets(" in cfg and "imu_fifo_another_attempt(" in cfg
    assert text.index("IMU_WOM_INTEL_CTRL, 0x00") < text.index("fifo_bring_up();")
    # background retry and burst chunking go through the policy
    assert "imu_fifo_background_retry_due(" in text and "imu_fifo_chunk(" in text
    assert "state.gyro_valid && openmbot_mavlink_health().peer" in text
    assert "retry_not_before_us = retry_now_us + IMU_FIFO_PEER_RECHECK_US" in text
    # read cost is measured for byte-wise and burst reads (inside read_fifo) and published
    assert "state.read_us = " in text and "state.read_us_max = " in text and "state.burst_guard_trips = " in text
    assert "state.fifo_count_max = " in text
    core = (ROOT / "firmware/core/native_core.c").read_text()
    for key in ('"fifo"', '"fifo_count"', '"fifo_stage"', '"fifo_attempts"'):
        assert key in core
