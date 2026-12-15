"""UART0 light-sleep protection: hold-window logic, static TX-path checks, host connect retries."""
import ctypes
import pathlib
import re
import shutil
import subprocess
from unittest.mock import patch

import pytest

from openmbot import link
from openmbot.link_client import LinkClient, WAKE_PREAMBLE
from openmbot.native_robot import NativeRobot, _SerialLinkWire

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
NEVER = 0xFFFFFFFF
BOOT, RX, TX = 30000, 30000, 50


class Inputs(ctypes.Structure):
    _fields_ = [("uptime_ms", ctypes.c_uint32), ("rx_age_ms", ctypes.c_uint32), ("tx_age_ms", ctypes.c_uint32),
                ("maintenance", ctypes.c_bool), ("usb_frame_age_ms", ctypes.c_uint32)]


@pytest.fixture(scope="module")
def hold(tmp_path_factory):
    if not shutil.which("cc"):
        pytest.skip("needs a host C compiler")
    so = tmp_path_factory.mktemp("uart0pm") / "uart0_pm_logic.so"
    proc = subprocess.run(["cc", "-std=c99", "-shared", "-fPIC", "-I", str(CORE), "-o", str(so),
                           str(CORE / "uart0_pm_logic.c")], capture_output=True, text=True)
    if proc.returncode != 0:
        pytest.fail(proc.stderr)
    lib = ctypes.CDLL(str(so))
    lib.uart0_pm_hold.restype = ctypes.c_bool
    lib.uart0_pm_hold.argtypes = [ctypes.POINTER(Inputs)]

    def call(uptime_ms=10 ** 6, rx=NEVER, tx=NEVER, maintenance=False, usb=NEVER):
        return lib.uart0_pm_hold(ctypes.byref(Inputs(uptime_ms, rx, tx, maintenance, usb)))
    return call


def test_idle_robot_may_sleep(hold):
    assert not hold()


def test_boot_window(hold):
    assert hold(uptime_ms=0) and hold(uptime_ms=BOOT - 1)
    assert not hold(uptime_ms=BOOT)


def test_rx_window_is_renewed_by_age(hold):
    assert hold(rx=0) and hold(rx=RX - 1)
    assert not hold(rx=RX)


def test_tx_drain_window(hold):
    assert hold(tx=0) and hold(tx=TX - 1)
    assert not hold(tx=TX)


def test_maintenance_holds_for_the_whole_session(hold):
    assert hold(maintenance=True, rx=10 ** 9, tx=10 ** 9)


def test_usb_host_evidence_holds(hold):
    assert hold(usb=1000) and hold(usb=RX - 1)
    assert not hold(usb=RX)


# ---- static checks ---------------------------------------------------------------------------------------

def _strip(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _body(text, signature):
    start = text.index(signature)
    start = text.index("{", start) + 1
    depth, i = 1, start
    while depth:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return text[start:i]


def test_every_link_uart0_write_goes_through_the_locked_wrapper():
    text = _strip((CORE / "native_link.c").read_text())
    wrapper = _body(text, "static bool link_uart_write(")
    assert wrapper.index("openmbot_uart0_pm_tx()") < wrapper.index("openmbot_link_uart_write(")
    assert wrapper.rindex("openmbot_uart0_pm_tx()") > wrapper.index("openmbot_link_uart_write(")
    assert text.replace(wrapper, "").count("openmbot_link_uart_write(") == 0


def test_no_other_uart0_tx_in_core_sources():
    for path in CORE.rglob("*.c"):
        if path.name == "native_link.c" or "third_party" in path.parts or "gamepad" in path.parts:
            continue
        text = _strip(path.read_text())
        assert "uart_hal_write_txfifo" not in text, path
        assert not re.search(r"uart_write_bytes\(\s*(UART_NUM_0|0)\b", text), path


def test_repl_stdout_reaches_uart0_only_in_maintenance_which_holds_the_lock():
    patch_text = (CORE / "micropython-v1.29.0-native-link.patch").read_text()
    assert re.search(r"\+\s+if \(openmbot_link_maintenance\)\n\+\s+#endif\n\+\s+\{\n(\+\s+#if[^\n]*\n\+\s+openmbot_link_note_tx[^\n]*\n\+\s+#endif\n)?\+\s+uart_stdout_tx_strn", patch_text)
    link_c = _strip((CORE / "native_link.c").read_text())
    dispatch = _body(link_c, "static void dispatch(")
    assert re.search(r"openmbot_link_maintenance = true;\s*openmbot_uart0_pm_service\(\);", dispatch)
    logic = _strip((CORE / "uart0_pm_logic.c").read_text())
    assert "in->maintenance" in logic


def test_lock_wake_source_and_wiring():
    glue = _strip((CORE / "uart0_pm.c").read_text())
    assert "ESP_PM_NO_LIGHT_SLEEP" in glue
    assert "esp_sleep_enable_uart_wakeup(UART_NUM_0)" in glue and "uart_set_wakeup_threshold(UART_NUM_0" in glue
    link_c = _strip((CORE / "native_link.c").read_text())
    assert "openmbot_uart0_pm_init();" in _body(link_c, "void openmbot_link_start(")
    assert "openmbot_uart0_pm_service();" in _body(link_c, "static void transport(")
    cmake = (CORE / "micropython.cmake").read_text()
    assert "uart0_pm.c" in cmake and "uart0_pm_logic.c" in cmake


def test_push_mode_holds_the_uart2_lock():
    power = _strip((CORE / "power.c").read_text())
    assert "mbuild_set_push_active(sonar || color)" in power
    assert "power_update_push_hold();" in _body(power, "static void power_task(")


# ---- host connect retries --------------------------------------------------------------------------------

class SleepingPort:
    """pySerial stand-in whose robot loses the first `drop` bytes written (it was light-sleeping)."""

    def __init__(self, drop):
        self.drop = drop
        self.written = bytearray()
        self.out = bytearray()
        self.decoder = link.Decoder()
        self.timeout = self.write_timeout = None
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.out)

    def write(self, data):
        lost = min(self.drop, len(data))
        self.drop -= lost
        self.written += data
        for value in data[lost:]:
            frame = self.decoder.push(value)
            if frame is not None and frame[0] == link.HELLO:
                self.out += link.encode(link.HELLO | link.REPLY, b"S" * 8, frame[2], b"\x01\x1c\x00")
        return len(data)

    def read(self, size):
        data, self.out = bytes(self.out[:size]), self.out[size:]
        return data

    def close(self):
        self.closed = True


def _client(port, timeout_s=4.0):
    return LinkClient(_SerialLinkWire(port, timeout_s), timeout_s=timeout_s)


def test_hello_survives_lost_first_bytes():
    port = SleepingPort(drop=len(WAKE_PREAMBLE) + 7)  # preamble plus part of the first HELLO
    with patch("openmbot.link_client.sleep") as nap:
        assert _client(port).open_usb_session() == "1.28.0"
    assert port.written.startswith(WAKE_PREAMBLE)
    assert port.written.count(WAKE_PREAMBLE) >= 2  # the preamble is repeated on the retry
    assert nap.call_count == 1


def test_backoff_grows_and_gives_up():
    port = SleepingPort(drop=10 ** 9)
    with patch("openmbot.link_client.sleep") as nap:
        with pytest.raises(TimeoutError):
            _client(port).open_usb_session(attempts=3, backoff_s=0.25)
    assert [c.args[0] for c in nap.call_args_list] == [0.25, 0.5]


def test_connect_usb_wakes_and_retries_even_when_startup_delimiters_were_missed(monkeypatch):
    port = SleepingPort(drop=len(WAKE_PREAMBLE) + 3)
    monkeypatch.setattr("openmbot.native_robot.validate_device", lambda device: None)
    monkeypatch.setattr("openmbot.native_robot.open_port", lambda device, timeout: port)
    with patch("openmbot.link_client.sleep"):
        robot = NativeRobot.connect_usb("/dev/ttyUSB0", timeout_s=2.0, wait_for_startup=True)
    assert isinstance(robot, NativeRobot)
