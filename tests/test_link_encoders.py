"""Synthetic OpenMBot Link encoder requests and responses."""

import struct
import unittest
from unittest.mock import Mock, patch

from openmbot import link


_SESSION = b"session1"
_VERSION = b"\x01\x1c\x00"
_SELECTOR = b"\x02"


def _frame(encoded):
    decoder = link.Decoder()
    frames = [decoded for value in encoded if (decoded := decoder.push(value)) is not None]
    (frame,) = frames
    return frame


@patch.object(link.os, "urandom", return_value=_SESSION)
class LinkEncoderTests(unittest.TestCase):
    def hello(self, device):
        return _frame(device.reply((link.HELLO, link.NO_SESSION, 17, b"")))

    def test_preserves_hello_and_battery_for_legacy_and_combined_devices(self, _random):
        battery = Mock(return_value=(100, 0))
        encoders = Mock(return_value=(100, 0, 0))
        for read_battery, read_encoders, capability in (
            (None, None, b""),
            (battery, None, b"\x01"),
            (None, encoders, b"\x02"),
            (battery, encoders, b"\x03"),
        ):
            with self.subTest(capability=capability):
                device = link.Device(_VERSION, Mock(), read_battery, read_encoders)
                self.assertEqual(self.hello(device), (link.HELLO | link.REPLY, _SESSION, 17, _VERSION + capability))
                response = device.reply((link.READ_STATE, _SESSION, 1, b""))
                if read_battery is None:
                    self.assertIsNone(response)
                else:
                    self.assertEqual(_frame(response), (
                        link.READ_STATE | link.REPLY, _SESSION, 1, struct.pack("<IBB", 100, 1, 0),
                    ))
        encoders.assert_not_called()

    def test_encodes_partial_valid_zero_and_signed_limits(self, _random):
        samples = (
            ((10, 0, None), (10, 1, 0, 0)),
            ((20, None, 0), (20, 2, 0, 0)),
            ((30, -(1 << 31), (1 << 31) - 1), (30, 3, -(1 << 31), (1 << 31) - 1)),
            ((40, -(1 << 31) - 1, 1 << 31), (40, 0, 0, 0)),
            ((50, True, 15.0), (50, 0, 0, 0)),
        )
        reader = Mock(side_effect=[sample for sample, _ in samples])
        device = link.Device(_VERSION, Mock(), read_encoders=reader)
        self.hello(device)
        for sequence, (_, expected) in enumerate(samples, 1):
            with self.subTest(sequence=sequence):
                response = device.reply((link.READ_STATE, _SESSION, sequence, _SELECTOR))
                self.assertEqual(_frame(response), (
                    link.READ_STATE | link.REPLY, _SESSION, sequence, struct.pack("<IBii", *expected),
                ))

    def test_rejects_unsupported_malformed_and_stale_requests_before_sampling(self, _random):
        battery = Mock(return_value=(100, 48))
        battery_only = link.Device(_VERSION, Mock(), read_battery=battery)
        self.hello(battery_only)
        self.assertIsNone(battery_only.reply((link.READ_STATE, _SESSION, 1, _SELECTOR)))
        battery.assert_not_called()

        reader = Mock(return_value=(200, -30, 45))
        device = link.Device(_VERSION, Mock(), read_encoders=reader)
        self.hello(device)
        for payload in (b"", b"\x01", b"\x03", b"\x02\x00"):
            self.assertIsNone(device.reply((link.READ_STATE, _SESSION, 1, payload)))
        self.assertIsNone(device.reply((link.READ_STATE, b"session2", 1, _SELECTOR)))
        reader.assert_not_called()
        self.assertIsNotNone(device.reply((link.READ_STATE, _SESSION, 1, _SELECTOR)))
        self.assertIsNone(device.reply((link.READ_STATE, _SESSION, 1, _SELECTOR)))
        self.assertIsNone(device.reply((link.READ_STATE, _SESSION, 0, _SELECTOR)))
        reader.assert_called_once_with()
