"""Device timestamps (docs/TIMING.md): stamping arithmetic and IMU FIFO reconstruction (host-compiled C),
the host clock estimator, Link payloads with stamps, and static guards on the stamping paths."""
import ctypes
import os
import pathlib
import random
import re
import shutil
import struct
import subprocess
import unittest
from unittest.mock import Mock, patch

import pytest

from openmbot import link
from openmbot.clock_sync import ClockSync
from openmbot.link_client import LinkClient
from openmbot.native_robot import NativeRobot

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"

pytestmark = pytest.mark.skipif(not shutil.which("cc"), reason="needs a host C compiler")


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    if os.name == "nt":
        pytest.skip("builds a POSIX shared library (-fPIC .so)")
    from scripts.timestamps_bench import build_library
    lib = build_library(tmp_path_factory.mktemp("ts"))
    for name in ("ts_first_byte", "ts_midpoint", "ts_echo", "ic_batch", "ic_sample"):
        getattr(lib, name).restype = ctypes.c_int64
    lib.ts_first_byte.argtypes = [ctypes.c_int64, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_int64]
    lib.ts_midpoint.argtypes = [ctypes.c_int64, ctypes.c_int64]
    lib.ts_echo.argtypes = [ctypes.c_int64, ctypes.c_int32]
    lib.ic_batch.argtypes = [ctypes.c_int64, ctypes.c_uint32, ctypes.c_uint32]
    lib.ic_sample.argtypes = [ctypes.c_uint32]
    lib.ic_init.argtypes = [ctypes.c_int32]
    lib.ts_i2c.restype = ctypes.c_uint32
    lib.ts_i2c.argtypes = [ctypes.c_uint32]
    return lib


def test_backdating_and_midpoint(lib):
    # 12-byte frame, 3 bytes after it in the chunk, 5 still buffered: 20 byte times of 10.851 us.
    assert lib.ts_first_byte(1_000_000, 12, 3, 5, 0) == 1_000_000 - 217
    assert lib.ts_first_byte(1_000_000, 12, 0, 0, 0) == 1_000_000 - 130
    assert lib.ts_first_byte(1_000_000, 12, 3, 5, 999_950) == 999_950  # never before the request
    assert lib.ts_midpoint(1000, 1600) == 1300 and lib.ts_midpoint(1000, 900) == 900
    assert lib.ts_rtt(1000, 1600) == 600 and lib.ts_rtt(1000, 900) == 0
    assert lib.ts_echo(5_000, 1000) == 5_000 - 2915  # 1 m: half the 5.8 ms flight time
    assert lib.ts_i2c(2) == 135  # 6 bytes * 9 bits at 400 kHz


def simulate_imu(lib, seconds=120, drift=1.015, seed=5):
    """A chip whose clock runs `drift` times slow (period 5 ms * drift) polled every ~20 ms with
    jitter and the real burst limit of 8 samples. Returns (batch time error in us) per batch."""
    rng = random.Random(seed)
    period = 5_000_000 * drift
    t0 = 123_456_789
    lib.ic_init(5_000_000)
    consumed, t_poll, errors = 0, 1_000_000_000, []
    while t_poll < seconds * 1e9:
        t_poll += 20_000_000 + rng.uniform(-6e6, 6e6)
        t_ref = t_poll + t0
        available = int((t_ref - t0) // period)  # samples produced up to t_ref (chip starts at t0)
        while available - consumed > 0:
            n = min(8, available - consumed)
            consumed += n
            remaining = available - consumed
            truth = t0 + consumed * period  # the batch's newest sample
            estimate = lib.ic_batch(int(t_ref), n, remaining)
            errors.append((t_poll / 1e9, (estimate - truth) / 1000))
    return errors


def test_imu_reconstruction_converges_with_clock_drift(lib):
    errors = simulate_imu(lib)
    late = [abs(e) for t, e in errors if t > 30]
    assert max(late) < 300, max(late)  # within 0.3 ms of truth after convergence
    assert abs(lib.ic_period() - 5_075_000) < 5_000  # tracked 1.5 % slow chip clock within 0.1 %
    assert lib.ic_sample(1) == lib.ic_sample(0) - lib.ic_period()


@pytest.mark.parametrize("drift", [0.985, 1.0, 1.02])
def test_imu_reconstruction_other_drifts(lib, drift):
    errors = simulate_imu(lib, seconds=150, drift=drift, seed=9)
    assert max(abs(e) for t, e in errors if t > 40) < 300


def test_imu_gap_reanchors(lib):
    lib.ic_init(5_000_000)
    lib.ic_batch(1_000_000_000, 4, 0)
    lib.ic_gap()
    assert lib.ic_batch(5_000_000_000, 4, 0) == 5_000_000_000  # anchored on the new read, not extrapolated


def test_dlpf_group_delay_table(lib):
    assert lib.ic_dlpf_delay(3) == 4800  # DLPF_CFG 3 (42 Hz) as configured in imu.c
    assert "DLPF_42HZ 3" in (CORE / "drivers/imu.c").read_text()


def test_clock_sync_recovers_offset_and_drift():
    rng = random.Random(2)
    offset0, drift = 7_000.123, 40e-6  # device is 7000 s ahead and 40 ppm fast
    sync = ClockSync()
    t = 100.0
    for _ in range(120):
        t += 0.5
        up, down = rng.expovariate(1 / 0.003) + 0.002, rng.expovariate(1 / 0.003) + 0.002  # jittery, asymmetric
        device = lambda host: (host + offset0 + drift * (host - 100.0)) * 1e6  # noqa: E731
        sync.add(t, t + up + down + 0.0002, device(t + up), device(t + up + 0.0002))
    assert abs(sync.drift_ppm - 40) < 8
    errors = [abs(sync.device_to_host(device(h)) - h) for h in (t - 30, t - 10, t)]
    assert max(errors) < 0.0015, errors  # ~1.5 ms: bounded by the asymmetry of the lowest-RTT samples
    assert sync.residual_s < 0.002
    assert abs(sync.host_to_device_us(sync.device_to_host(5e9)) - 5e9) < 1.0


def test_clock_sync_symmetric_quiet_link_is_sub_millisecond():
    sync = ClockSync()
    for i in range(20):
        t = 10.0 + i * 0.1
        sync.add(t, t + 0.004, (t + 0.002 + 500.0) * 1e6, (t + 0.002 + 500.0) * 1e6 + 100)
    assert abs(sync.offset_s - 500.0) < 1e-4 and abs(sync.drift_ppm) < 1


def test_clock_sync_discards_old_fit_after_reboot():
    sync = ClockSync()
    for i in range(5):
        assert sync.add(100.0 + i, 100.004 + i, (30.002 + i) * 1e6, (30.002 + i) * 1e6)
    assert sync.ready
    assert sync.add(106.0, 106.004, 200_000, 200_000)
    assert not sync.ready and sync.best_rtt_s is None
    assert not sync.add(105.0, 106.02, 35_002_000, 35_002_000)  # late old-boot response
    assert sync.add(107.0, 107.004, 1_200_000, 1_200_000)
    assert sync.add(108.0, 108.004, 2_200_000, 2_200_000)
    assert sync.device_to_host(2_200_000) == pytest.approx(108.002, abs=1e-6)


_SESSION = b"session1"
_VERSION = b"\x01\x1c\x00"


def _frame(encoded):
    decoder = link.Decoder()
    (frame,) = [d for v in encoded if (d := decoder.push(v)) is not None]
    return frame


@patch.object(link.os, "urandom", return_value=_SESSION)
class StampedLinkTests(unittest.TestCase):
    def device(self):
        return link.Device(
            _VERSION, Mock(), read_battery=lambda: (100, 55), read_encoders=lambda: (200, 90, -45),
            read_range=lambda: (300, 1234), read_clock=lambda: (111, 222),
            read_stamps=lambda selector: {1: (10,), 2: (20, 21), 4: (30,)}[selector])

    def hello(self, device):
        return _frame(device.reply((link.HELLO, link.NO_SESSION, 1, b"")))

    def test_capability_and_legacy_payloads_unchanged(self, _):
        device = self.device()
        reply = self.hello(device)
        self.assertEqual(reply[3][3], 0x07 | link.STAMPED_CAPABILITY)
        legacy = _frame(device.reply((link.READ_STATE, _SESSION, 1, bytes((link.ENCODER_STATE,)))))
        self.assertEqual(legacy[3], struct.pack("<IBii", 200, 3, 90, -45))

    def test_stamped_payloads_and_clock_roundtrip_through_the_client(self, _):
        device = self.device()
        self.hello(device)

        class Wire:
            def __init__(self):
                self.out = b""

            def settimeout(self, _):
                pass

            def sendall(self, data):
                decoder = link.Decoder()
                for value in data:
                    request = decoder.push(value)
                    if request is not None:
                        self.out = device.reply(request)

            def recv(self, _):
                return self.out

        client = LinkClient(Wire())
        client.session, client.sequence = _SESSION, 0
        self.assertEqual(client.clock(), (111, 222))
        self.assertEqual(client.encoder_state_stamped()["left_device_time_us"], 20)
        self.assertEqual(client.encoder_state_stamped()["right_device_time_us"], 21)
        self.assertEqual(client.range_state_stamped()["device_time_us"], 30)
        battery = client.battery_state_stamped()
        self.assertEqual((battery["battery_percent"], battery["device_time_us"]), (55, 10))
        self.assertEqual(client.encoder_state()["left_encoder_rad"], client.encoder_state_stamped()["left_encoder_rad"])

    def test_stamped_sizes_fit_the_link_payload_bound(self, _):
        for selector, size in ((1, 14), (2, 29), (4, 15)):
            device = self.device()
            self.hello(device)
            body = _frame(device.reply((link.READ_STATE, _SESSION, 1, bytes((selector | link.STAMPED,)))))[3]
            self.assertEqual(len(body), size)
            self.assertLessEqual(size, link.MAX_PAYLOAD)

    def test_old_peer_without_stamps_is_ignored_by_stamped_requests(self, _):
        device = link.Device(_VERSION, Mock(), read_encoders=lambda: (1, 0, 0))
        self.hello(device)
        self.assertIsNone(device.reply((link.READ_STATE, _SESSION, 1, bytes((2 | link.STAMPED,)))))


def test_native_robot_reports_device_synced_samples():
    class FakeClient:
        capabilities = 0x06 | link.STAMPED_CAPABILITY

        def __init__(self):
            self.t = 0

        def clock(self):
            self.t += 1
            return 5_000_000 + 1000 * self.t, 5_000_000 + 1000 * self.t

        def encoder_state_stamped(self):
            return {"left_encoder_rad": 1.0, "right_encoder_rad": 2.0,
                    "left_device_time_us": 5_000_000 + 8000, "right_device_time_us": 5_000_000 + 9000}

        def range_state_stamped(self):
            return {"range_m": 0.5, "device_time_us": 5_000_000 + 7000}

    now = [100.0]

    def clock():
        now[0] += 0.001  # each exchange takes 1 ms of host time
        return now[0]

    robot = NativeRobot(FakeClient(), clock=clock)
    sample = robot.read_sensors()
    assert sample.clock_domain == "device_synced"
    assert sample.device_time_us == 5_009_000 and sample.range_device_time_us == 5_007_000
    assert robot.clock_sync.ready and 99 < sample.timestamp_s < 101
    legacy = NativeRobot(Mock(capabilities=0x06, encoder_state=lambda: {"left_encoder_rad": 0, "right_encoder_rad": 0},
                              range_state=lambda: {"range_m": None}), clock=lambda: 3.0).read_sensors()
    assert legacy.clock_domain == "host_receipt" and legacy.device_time_us is None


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


FORBIDDEN = re.compile(r"\b(malloc|calloc|realloc|free|printf|snprintf|ESP_LOG\w*|heap_caps_\w+|pvPortMalloc|m_new\w*|"
                       r"mp_obj_new_\w+|vTaskDelay|sqrtf?|float|double)\b")


def test_stamping_headers_are_pure_integer_and_allocation_free():
    for name in ("stamp.h", "drivers/imu_clock.h"):
        text = _strip((CORE / name).read_text())
        assert not FORBIDDEN.search(text), name
        assert "esp_" not in text and "#include <" in text


def test_stamping_paths_in_firmware_have_no_alloc_printf_or_float():
    mbuild = _strip((CORE / "drivers/mbuild.c").read_text())
    pump = _function(mbuild, "static void pump(")
    assert "stamp_first_byte_us(" in pump and "uart_get_buffered_data_len(" in pump
    assert pump.index("esp_timer_get_time()") < pump.index("uart_get_buffered_data_len(")
    assert not FORBIDDEN.search(pump.replace("float angle_rad", "").replace("angle_rad", ""))
    assert "uart_set_rx_full_threshold(" in mbuild and "uart_set_rx_timeout(" in mbuild
    imu = _strip((CORE / "drivers/imu.c").read_text())
    task = _function(imu, "static void imu_task(")
    assert "imu_clock_batch(" in task and "imu_clock_gap(" in task
    assert not re.search(r"\b(malloc|printf|ESP_LOG\w*)\b", task)
    link_c = _strip((CORE / "native_link.c").read_text())
    clock = link_c[link_c.index("operation == LINK_CLOCK"):][:400]
    assert "esp_timer_get_time()" in clock and not FORBIDDEN.search(clock)


def test_critical_sections_contain_no_clock_reads():
    for name in ("native_core.c", "drivers/imu.c", "native_link.c"):
        text = _strip((CORE / name).read_text())
        for section in re.findall(r"portENTER_CRITICAL\w*\([^)]*\);(.*?)portEXIT_CRITICAL", text, flags=re.S):
            assert "esp_timer_get_time" not in section, name


def test_every_sensor_path_publishes_a_stamp():
    core = _strip((CORE / "native_core.c").read_text())
    assert core.count("sample->stamp_us =") >= 2  # polled completions and pushed sonar
    mav = _strip((CORE / "native_mavlink.c").read_text())
    assert "stamp_us" in mav and "imu.sample_us" in mav
