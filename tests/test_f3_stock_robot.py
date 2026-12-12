"""Synthetic stock SDK sessions. No physical or emulated firmware I/O."""

import math
import unittest

from openmbot import SensorSample, StockRobot
from openmbot.f3 import _encode
from openmbot.virtual_serial import VirtualSerial


_ONLINE = _encode(b"\x0d\x00\x01")


def _reply(index, result):
    return _encode(b"\x28\x00" + index.to_bytes(2, "little") + b"\x00\x00{'ret': " + result + b"}")


class StockRobotTests(unittest.TestCase):
    def test_silent_boot_retries_with_fresh_ids_then_reads_on_the_same_port(self):
        frames = []

        def peer(request, port):
            frames.append(request)
            if request == _ONLINE:
                return
            index = int.from_bytes(request[6:8], "little")
            if index == 0:
                port.queue_rx(_reply(0xFFFF, b"0"))
                port.queue_rx(_reply(index, b"1"), delay_s=0.01)
            elif index == 1:
                port.queue_rx(_reply(index, b"(1, -2, 25)"))

        port = VirtualSerial(peer)
        with StockRobot.connect(
            port, request_id=0xFFFF, timeout_s=0.1, startup_timeout_s=0.25, clock=port.monotonic,
        ) as robot:
            self.assertAlmostEqual(port.monotonic(), 0.11)
            self.assertEqual(robot.read_sensors().range_m, 0.25)
            with self.assertRaises(TimeoutError):
                robot.read_firmware_version()

        self.assertEqual([i for i, frame in enumerate(frames) if frame == _ONLINE], [0, 2])
        self.assertEqual(
            [int.from_bytes(frame[6:8], "little") for frame in frames if frame != _ONLINE],
            [0xFFFF, 0, 1, 2],
        )
        self.assertFalse(port.is_open)

    def test_silent_port_closes_at_the_total_startup_deadline(self):
        frames = []
        port = VirtualSerial(lambda frame, _: frames.append(frame))
        with self.assertRaisesRegex(TimeoutError, "startup deadline"):
            StockRobot.connect(
                port, request_id=1, timeout_s=0.1, startup_timeout_s=0.25, clock=port.monotonic,
            )
        self.assertAlmostEqual(port.monotonic(), 0.25)
        self.assertFalse(port.is_open)
        self.assertEqual(frames[::2], [_ONLINE] * 3)
        self.assertEqual([int.from_bytes(frame[6:8], "little") for frame in frames[1::2]], [1, 2, 3])

    def test_reads_common_samples_across_id_wrap_and_ignores_stale_replies(self):
        seen = []

        def peer(request, port):
            if request == _ONLINE:
                return
            index = int.from_bytes(request[6:8], "little")
            seen.append(index)
            if index == 0xFFFE:
                port.queue_rx(_reply(index, b"1"))
                return
            port.queue_rx(_reply((index - 1) & 0xFFFF, b"(0, 0, 100)"))
            port.queue_rx(_reply(index, b"(90, -180, 300)"), delay_s=0.01)

        port = VirtualSerial(peer)
        with StockRobot.connect(port, request_id=0xFFFE, clock=port.monotonic) as robot:
            first = robot.read_sensors()
            second = robot.read_sensors()
            self.assertEqual(seen, [0xFFFE, 0xFFFF, 0])
            self.assertEqual(first, SensorSample(math.pi / 2, math.pi, None, 0.01, "host_receipt"))
            self.assertEqual(second.timestamp_s, 0.02)

        self.assertFalse(port.is_open)
        robot.close()
        with self.assertRaises(ConnectionError):
            robot.read_sensors()
        self.assertEqual(seen, [0xFFFE, 0xFFFF, 0])

    def test_session_retires_on_timeout_or_disconnect_without_replay(self):
        for disconnect, error in ((False, TimeoutError), (True, OSError)):
            with self.subTest(disconnect=disconnect):
                writes = []

                def peer(request, port):
                    writes.append(request)
                    if len(writes) == 2:
                        port.queue_rx(_reply(1, b"1"))
                    if len(writes) == 3 and disconnect:
                        port.disconnect(delay_s=0.01)

                port = VirtualSerial(peer)
                robot = StockRobot.connect(port, request_id=1, timeout_s=0.05, clock=port.monotonic)
                with self.assertRaises(error):
                    robot.read_sensors()
                self.assertFalse(port.is_open)
                with self.assertRaises(ConnectionError):
                    robot.read_sensors()
                self.assertEqual(len(writes), 3)

    def test_all_request_ids_can_be_used_once_before_retirement(self):
        seen = set()

        def peer(request, port):
            if request == _ONLINE:
                return
            index = int.from_bytes(request[6:8], "little")
            self.assertNotIn(index, seen)
            seen.add(index)
            port.queue_rx(_reply(index, b"1" if index == 123 else b"(1, 2, 3)"))

        port = VirtualSerial(peer)
        robot = StockRobot.connect(port, request_id=123, clock=port.monotonic)
        for _ in range(0xFFFF):
            robot.read_sensors()

        self.assertEqual(len(seen), 0x10000)
        with self.assertRaisesRegex(ConnectionError, "exhausted"):
            robot.read_sensors()
        self.assertFalse(port.is_open)
