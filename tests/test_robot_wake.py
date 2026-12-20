"""robot_wake.py against a pymavlink loopback robot, plus static guards for the firmware check-in."""
import io
import pathlib
import re
import socket
import sys
import threading
import time

import pytest

pytest.importorskip("pymavlink")
ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from pymavlink.dialects.v20 import common as mavlink2

import robot_wake


def _free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class FakeRobot(threading.Thread):
    def __init__(self, port, ack=True):
        super().__init__(daemon=True)
        self.port, self.ack = port, ack
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.2)
        self.mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
        self.received = None
        self.stop = False

    def _send(self, msg):
        self.sock.sendto(msg.pack(self.mav), ("127.0.0.1", self.port))

    def run(self):
        last = 0.0
        parser = mavlink2.MAVLink(None)
        while not self.stop:
            if time.monotonic() - last > 0.1 and self.received is None:
                last = time.monotonic()
                self._send(self.mav.heartbeat_encode(mavlink2.MAV_TYPE_GROUND_ROVER, mavlink2.MAV_AUTOPILOT_GENERIC,
                                                     0, 0, mavlink2.MAV_STATE_STANDBY))
                self._send(self.mav.statustext_encode(mavlink2.MAV_SEVERITY_INFO, b"checkin 7 3912"))
            try:
                data, addr = self.sock.recvfrom(512)
            except (socket.timeout, ConnectionResetError):
                continue
            for msg in parser.parse_buffer(data) or []:
                if msg.get_type() == "COMMAND_LONG":
                    self.received = msg
                    if self.ack:
                        self.sock.sendto(self.mav.command_ack_encode(
                            msg.command, mavlink2.MAV_RESULT_ACCEPTED, 100, int(msg.param1), 255, 190).pack(self.mav), addr)


def _args(*argv):
    return robot_wake.build_parser().parse_args(list(argv))


def test_parse_checkin():
    assert robot_wake.parse_checkin("checkin 12 3987") == (12, 3987)
    assert robot_wake.parse_checkin("hello") is None


def test_wake_roundtrip():
    port = _free_port()
    out = io.StringIO()
    # Robot needs the tool's address: it sends to the bound port on loopback.
    robot = FakeRobot(port)
    robot.start()
    try:
        code = robot_wake.run(_args("--wake", "120", "--bind", "127.0.0.1", "--port", str(port), "--timeout", "10"), out)
    finally:
        robot.stop = True
    assert code == 0, out.getvalue()
    assert robot.received.command == robot_wake.STAY_AWAKE == 31010
    assert robot.received.param1 == 120.0
    assert "check-in boot=7 battery=3912 mV" in out.getvalue()
    assert "ack ACCEPTED" in out.getvalue()


def test_wake_without_ack_fails():
    port = _free_port()
    out = io.StringIO()
    robot = FakeRobot(port, ack=False)
    robot.start()
    try:
        code = robot_wake.run(_args("--wake", "--bind", "127.0.0.1", "--port", str(port), "--timeout", "10"), out)
    finally:
        robot.stop = True
    assert code == 1 and robot.received.param1 == 600.0


def test_watch_prints_checkin_and_times_out():
    port = _free_port()
    out = io.StringIO()
    robot = FakeRobot(port)
    robot.start()
    try:
        code = robot_wake.run(_args("--watch", "--bind", "127.0.0.1", "--port", str(port), "--timeout", "1"), out)
    finally:
        robot.stop = True
    assert code == 2 and "check-in boot=7 battery=3912 mV" in out.getvalue()
    assert robot.received is None


# --- firmware static guards -------------------------------------------------

def _firmware():
    text = (ROOT / "firmware/core/native_mavlink.c").read_text()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def test_firmware_checkin_only_when_pending():
    text = _firmware()
    assert re.search(r"if \(openmbot_power_checkin_pending\(\) && wifi_has_ip\(\)\) \{\s*run_checkin\(\);", text)
    assert len(re.findall(r"\brun_checkin\(", text)) == 2  # definition + the guarded call
    assert "MAV_STATE_STANDBY" in text.split("static void run_checkin")[1]


def test_firmware_listen_window_bounded_and_done():
    body = _firmware().split("static void run_checkin")[1].split("\nstatic ")[0]
    assert "OPENMBOT_CHECKIN_LISTEN_MS" in body and "while (esp_timer_get_time() < end_us)" in body
    assert "openmbot_power_checkin_done();" in body
    assert "3000" in (ROOT / "firmware/core/checkin.h").read_text()
    assert not re.search(r"for \(;;\)|while \(1\)|while \(true\)", body)


def test_firmware_keep_awake_on_command():
    text = _firmware()
    cmd = (ROOT / "firmware/core/native_mavlink_cmd.c").read_text()
    handler = cmd.split("if (command.command == OPENMBOT_CMD_STAY_AWAKE)")[1].split("MAV_CMD_COMPONENT_ARM_DISARM")[0]
    assert "openmbot_mavlink_cmd_stay_awake(seconds)" in handler and "ack(" in handler and "return;" in handler
    hook = text.split("void openmbot_mavlink_cmd_stay_awake")[1].split("\n}")[0]
    assert "openmbot_power_keep_awake(seconds)" in hook
    assert "openmbot_mavlink_cmd_handle(" in text.split("static bool receive")[1]
    assert re.search(r"OPENMBOT_CMD_STAY_AWAKE\s+31010", (ROOT / "firmware/core/checkin.h").read_text())
    assert "openmbot_checkin_remember(" in text and "openmbot_checkin_recall(" in text
    assert "checkin.c" in (ROOT / "firmware/core/micropython.cmake").read_text()
