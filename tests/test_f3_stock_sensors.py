"""Synthetic stock telemetry fixtures, with no captured frames or hardware I/O."""

import math
import unittest

from openmbot.f3 import F3Session, _encode
from openmbot.stock_sensors import read_stock_sensors
from openmbot.virtual_serial import VirtualSerial


class StockSensorTests(unittest.TestCase):
    def session_with_result(self, result):
        self.requests = []
        reply = _encode(b"\x28\x00\x34\x12\x00\x00{'ret': " + result + b"}")

        def peer(request, port):
            self.requests.append(request)
            port.queue_rx(reply[:8], delay_s=0.01)
            port.queue_rx(reply[8:], delay_s=0.02)

        self.port = VirtualSerial(peer)
        return F3Session(self.port, clock=self.port.monotonic)

    def test_reads_fixed_script_and_converts_units(self):
        session = self.session_with_result(b"(90, -180, 42.5)")
        sample = read_stock_sensors(session, request_id=0x1234, clock=self.port.monotonic)

        script = b"(mbot2.EM_get_angle(1),mbot2.EM_get_angle(2),mbuild.ultrasonic2.get(1))"
        request = b"\x28\x01\x34\x12" + len(script).to_bytes(2, "little") + script
        self.assertEqual(self.requests, [_encode(request)])
        self.assertAlmostEqual(sample.left_encoder_rad, math.pi / 2)
        self.assertAlmostEqual(sample.right_encoder_rad, math.pi)
        self.assertAlmostEqual(sample.range_m, 0.425)
        self.assertEqual(sample.received_at_s, 0.02)

    def test_applies_documented_range_bounds(self):
        for result, expected in (
            (b"[0, 0, -1]", None),
            (b"[0, 0, 2.99]", None),
            (b"[0, 0, 3]", 0.03),
            (b"[0, 0, 299]", 2.99),
            (b"[0, 0, 300]", None),
            (b"[0, 0, 301]", None),
        ):
            with self.subTest(result=result):
                session = self.session_with_result(result)
                sample = read_stock_sensors(session, request_id=0x1234)
                self.assertEqual(sample.range_m, expected)

    def test_rejects_malformed_and_non_finite_samples(self):
        for result in (
            b"None", b"(1, 2)", b"(1, 2, 3, 4)", b"(True, 2, 3)",
            b"(1, 2, '42')", b"(1, 2, nan)", b"(1e999, 2, 3)",
        ):
            with self.subTest(result=result):
                session = self.session_with_result(result)
                with self.assertRaises(ValueError):
                    read_stock_sensors(session, request_id=0x1234)

    def test_retires_session_after_oversized_reply(self):
        session = self.session_with_result(b"(1, 2, " + b"9" * 192 + b")")
        with self.assertRaisesRegex(ValueError, "limit is 192"):
            read_stock_sensors(session, request_id=0x1234)
        self.assertFalse(self.port.is_open)
