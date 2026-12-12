"""Stock USB configuration checks with a synthetic serial port."""

import math
import os
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from openmbot.f3 import _encode
from openmbot.stock_robot import StockRobot
from openmbot.virtual_serial import VirtualSerial


class _USBPort(VirtualSerial):
    def __init__(self, peer, *, fail_open=False):
        super().__init__(peer)
        self._open = False
        self.port = None
        self.rts = self.dtr = True
        self.open_settings = None
        self.close_calls = 0
        self._fail_open = fail_open

    def open(self):
        self.open_settings = (self.port, self.rts, self.dtr)
        self._open = True
        if self._fail_open:
            raise OSError("USB open failed after acquiring a handle")

    def close(self):
        self.close_calls += 1
        super().close()


class StockUSBTests(unittest.TestCase):
    def fake_serial(self, port):
        return SimpleNamespace(
            Serial=Mock(return_value=port), EIGHTBITS=8, PARITY_NONE="N", STOPBITS_ONE=1,
        )

    def test_explicit_settings_before_open_and_shared_request_ids(self):
        requests = []
        replies = iter((b"1", b"'44.01.011'", b"(90, -180, 42)", b"'44.01.011'"))

        def peer(request, port):
            requests.append(request)
            if request == _encode(b"\x0d\x00\x01"):
                return
            body = b"\x28\x00" + request[6:8] + b"\x00\x00{'ret': " + next(replies) + b"}"
            port.queue_rx(_encode(body))

        port = _USBPort(peer)
        serial = self.fake_serial(port)
        with patch.dict("sys.modules", {"serial": serial}):
            with StockRobot.connect_usb("/dev/ttyUSB0", request_id=0xFFFE, timeout_s=0.2) as robot:
                self.assertEqual(robot.read_firmware_version(), "44.01.011")
                sample = robot.read_sensors()
                self.assertEqual((sample.left_encoder_rad, sample.range_m), (math.pi / 2, 0.42))
                self.assertEqual(robot.read_firmware_version(), "44.01.011")

        serial.Serial.assert_called_once_with(
            port=None, baudrate=115200, bytesize=8, parity="N", stopbits=1,
            timeout=0.05, write_timeout=0.2, xonxoff=False, rtscts=False, dsrdtr=False,
            exclusive=True if os.name == "posix" else None,
        )
        self.assertEqual(port.open_settings, ("/dev/ttyUSB0", False, False))
        self.assertEqual(requests[0], _encode(b"\x0d\x00\x01"))
        self.assertEqual(
            [int.from_bytes(request[6:8], "little") for request in requests[1:]], [0xFFFE, 0xFFFF, 0, 1],
        )
        self.assertFalse(port.is_open)
        self.assertEqual(port.close_calls, 1)

    def test_random_probe_id_and_failed_handshake_close_once(self):
        def peer(request, port):
            if request[4] == 0x28:
                self.assertEqual(int.from_bytes(request[6:8], "little"), 444)
                port.queue_rx(_encode(b"\x28\x00" + request[6:8] + b"\x00\x00{'ret': 0}"))

        port = _USBPort(peer)
        serial = self.fake_serial(port)
        with patch.dict("sys.modules", {"serial": serial}), patch(
            "openmbot.stock_robot.randbits", return_value=444
        ) as randbits:
            with self.assertRaisesRegex(ValueError, "readiness probe"):
                StockRobot.connect_usb("COM3")
        randbits.assert_called_once_with(16)
        self.assertFalse(port.is_open)
        self.assertEqual(port.close_calls, 1)

    def test_waits_with_the_port_open_before_sending_the_first_frame(self):
        frames = []
        booted = False

        def peer(request, port):
            self.assertTrue(booted)
            frames.append(request)
            if len(frames) == 2:
                port.queue_rx(_encode(b"\x28\x00\x01\x00\x00\x00{'ret': 1}"))

        def finish_boot(seconds):
            nonlocal booted
            self.assertEqual(seconds, 9.0)
            self.assertTrue(port.is_open)
            self.assertEqual(frames, [])
            booted = True

        port = _USBPort(peer)
        with patch.dict("sys.modules", {"serial": self.fake_serial(port)}), patch(
            "openmbot.stock_robot.sleep", side_effect=finish_boot,
        ) as wait:
            with StockRobot.connect_usb("COM3", request_id=1, boot_wait_s=9.0):
                self.assertEqual(len(frames), 2)
        wait.assert_called_once_with(9.0)
        self.assertEqual(port.close_calls, 1)

    def test_connect_closes_handle_acquired_before_failed_open(self):
        peer = Mock()
        port = _USBPort(peer, fail_open=True)
        with patch.dict("sys.modules", {"serial": self.fake_serial(port)}):
            with self.assertRaisesRegex(OSError, "USB open failed"):
                StockRobot.connect_usb("COM3", request_id=1)
        self.assertFalse(port.is_open)
        self.assertEqual(port.close_calls, 1)
        peer.assert_not_called()

    def test_validates_before_opening(self):
        serial = self.fake_serial(None)
        with patch.dict("sys.modules", {"serial": serial}):
            for device, kwargs in (
                ("", {}), ("socket://127.0.0.1:1234", {}), ("\0", {}),
                ("/dev/ttyUSB0", {"request_id": -1}), ("COM3", {"request_id": True}),
                ("/dev/ttyUSB0", {"timeout_s": math.inf}), ("COM3", {"timeout_s": 0.0}),
                ("COM3", {"boot_wait_s": -1}), ("COM3", {"boot_wait_s": math.nan}),
                ("COM3", {"startup_timeout_s": 0}), ("COM3", {"startup_timeout_s": math.inf}),
            ):
                with self.subTest(device=device, kwargs=kwargs), self.assertRaises(ValueError):
                    StockRobot.connect_usb(device, **kwargs)
        serial.Serial.assert_not_called()

    def test_missing_optional_dependency_names_install_command(self):
        with patch.dict("sys.modules", {"serial": None}):
            with self.assertRaisesRegex(ImportError, r"python -m pip install '\.\[stock-usb\]'"):
                StockRobot.connect_usb("/dev/ttyUSB0")
