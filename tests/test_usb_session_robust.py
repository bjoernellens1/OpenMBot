"""Robust USB maintenance sessions: inactivity timer, not-ready MAINTENANCE, host retry loop."""
import ctypes
import pathlib
import re
import shutil
import subprocess
from unittest.mock import patch

import pytest

from openmbot import link, link_client
from openmbot.link_client import LinkClient

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
LIMIT = 60
US = 1_000_000


@pytest.fixture(scope="module")
def remaining(tmp_path_factory):
    if not shutil.which("cc"):
        pytest.skip("needs a host C compiler")
    so = tmp_path_factory.mktemp("maint") / "logic.so"
    proc = subprocess.run(["cc", "-std=c99", "-shared", "-fPIC", "-I", str(CORE), "-o", str(so),
                           str(CORE / "uart0_pm_logic.c")], capture_output=True, text=True)
    if proc.returncode != 0:
        pytest.fail(proc.stderr)
    lib = ctypes.CDLL(str(so))
    lib.uart0_pm_maint_remaining_s.restype = ctypes.c_uint32
    lib.uart0_pm_maint_remaining_s.argtypes = [ctypes.c_uint32] * 4
    return lib.uart0_pm_maint_remaining_s


def test_idle_counts_down_and_expires(remaining):
    assert remaining(0, 0, 0, LIMIT) == LIMIT
    assert remaining(10 * US, 0, 0, LIMIT) == 50
    assert remaining(59 * US, 0, 0, LIMIT) == 1
    assert remaining(60 * US, 0, 0, LIMIT) == 0


def test_rx_or_tx_activity_renews(remaining):
    assert remaining(70 * US, 65 * US, 0, LIMIT) == 55  # RX byte 5 s ago
    assert remaining(70 * US, 0, 65 * US, LIMIT) == 55  # REPL output 5 s ago
    assert remaining(70 * US, 0, 0, LIMIT) == 0


def test_wraparound_is_safe(remaining):
    last = 0xFFFFFFFF - 5 * US
    assert remaining((last + 10 * US) & 0xFFFFFFFF, last, last, LIMIT) == 50


def test_ninety_second_snippet_with_periodic_output_survives(remaining):
    last_tx = 0
    for second in range(0, 91):
        if second % 10 == 0:
            last_tx = second * US
        assert remaining(second * US, 0, last_tx, LIMIT) > 0
    # the same snippet without output is cut off at 60 s
    assert remaining(60 * US, 0, 0, LIMIT) == 0


def test_firmware_wiring():
    source = (CORE / "native_link.c").read_text()
    patch_text = (CORE / "micropython-v1.29.0-native-link.patch").read_text()
    assert source.count("uart0_pm_maint_remaining_s(") == 2  # idle callback and the countdown share one rule
    assert "maintenance = openmbot_link_repl_ready" in source
    assert "openmbot_link_repl_ready && reserve_usb_maintenance()" in source
    assert "payload[0] = 0;" in re.search(r"LINK_MAINTENANCE && payload_length == 0.*?link->sequence = sequence", source, re.S).group(0)
    assert "openmbot_link_note_tx(len);" in patch_text
    assert "openmbot_link_repl_ready = true;" in patch_text


class FakeClock:
    def __init__(self):
        self.now = 1000.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class FakeRobot:
    """Serial wire to a robot that ignores the first MAINTENANCE, says not-ready to the second and
    enters maintenance on the third; the REPL prompt then appears after `ctrl_c_needed` Ctrl-C bytes."""

    def __init__(self, clock, ctrl_c_needed=0):
        self.clock = clock
        self.decoder = link.Decoder()
        self.session = bytes(range(1, 9))
        self.out = bytearray()
        self.maintenance_requests = 0
        self.ctrl_c = 0
        self.ctrl_c_needed = ctrl_c_needed
        self.in_maintenance = False
        self.sent = []

    def settimeout(self, seconds):
        self.timeout = seconds

    def sendall(self, data):
        self.sent.append(bytes(data))
        for byte in data:
            if self.in_maintenance:
                if byte == 3:
                    self.ctrl_c += 1
                    if self.ctrl_c >= self.ctrl_c_needed:
                        self.out += b"KeyboardInterrupt\r\n>>> "
                continue
            frame = self.decoder.push(byte)
            if frame is None:
                continue
            operation, session, sequence, _ = frame
            if operation == link.HELLO:
                self.out += link.encode(link.HELLO | link.REPLY, self.session, sequence, bytes((1, 29, 0, 0)))
            elif operation == link.MAINTENANCE:
                self.maintenance_requests += 1
                if self.maintenance_requests == 1:
                    continue  # lost
                if self.maintenance_requests == 2:
                    self.out += link.encode(operation | link.REPLY, session, sequence, b"\x00")
                    continue
                self.out += link.encode(operation | link.REPLY, session, sequence, b"")
                self.in_maintenance = True
                if self.ctrl_c_needed == 0:
                    self.out += b">>> "

    def recv(self, size):
        if not self.out:
            self.clock.now += self.timeout
            raise TimeoutError("fake deadline")
        data, self.out = bytes(self.out[:size]), self.out[size:]
        return data

    def close(self):
        pass


@pytest.fixture
def clock():
    fake = FakeClock()
    with patch.object(link_client, "monotonic", fake.monotonic), patch.object(link_client, "sleep", fake.sleep):
        yield fake


def connect(robot):
    client = LinkClient(robot, timeout_s=10.0)
    client.hello()
    return client


def test_maintenance_retries_until_third_request(clock):
    robot = FakeRobot(clock)
    client = connect(robot)
    out = client.enter_maintenance()
    assert out.endswith(b">>> ")
    assert robot.maintenance_requests == 3
    assert clock.now - 1000.0 < 20.0


def test_running_main_py_is_interrupted_with_ctrl_c(clock):
    robot = FakeRobot(clock, ctrl_c_needed=2)
    client = connect(robot)
    assert b"KeyboardInterrupt" in client.enter_maintenance()
    assert robot.ctrl_c == 2


def test_gives_up_after_total_budget(clock):
    class Deaf(FakeRobot):
        def sendall(self, data):
            self.sent.append(bytes(data))

    client = connect_deaf(Deaf(clock))
    with pytest.raises(TimeoutError):
        client.enter_maintenance(total_s=20.0)
    assert clock.now - 1000.0 <= 25.0


def connect_deaf(robot):
    client = LinkClient(robot, timeout_s=10.0)
    client.session, client.sequence = robot.session, 1
    return client


def test_robot_repl_uses_the_retrying_entry():
    for name in ("robot_repl", "usb_install", "provision_wifi"):
        text = (ROOT / "scripts" / f"{name}.py").read_text()
        assert "enter_maintenance()" in text, name
        assert "request(link.MAINTENANCE)" not in text, name
