"""Synthetic OpenMBot Link range requests and responses."""

import struct
import unittest
from unittest.mock import Mock, patch

from openmbot import link


_SESSION = b"session1"
_VERSION = b"\x01\x1c\x00"
_SELECTOR = b"\x04"


def _frame(encoded):
    decoder = link.Decoder()
    frames = [decoded for value in encoded if (decoded := decoder.push(value)) is not None]
    (frame,) = frames
    return frame


@patch.object(link.os, "urandom", return_value=_SESSION)
class LinkRangeTests(unittest.TestCase):
    def hello(self, device):
        return _frame(device.reply((link.HELLO, link.NO_SESSION, 17, b"")))

    def test_advertises_range_without_changing_battery_or_encoder_payload(self, _random):
        reader = Mock()
        self.assertEqual(self.hello(link.Device(_VERSION, Mock(), read_range=reader))[3], _VERSION + b"\x04")
        device = link.Device(
            _VERSION, Mock(), read_battery=lambda: (1, 48),
            read_encoders=lambda: (2, -60, 60), read_range=reader,
        )
        self.assertEqual(self.hello(device), (link.HELLO | link.REPLY, _SESSION, 17, _VERSION + b"\x07"))
        battery = device.reply((link.READ_STATE, _SESSION, 1, b""))
        self.assertEqual(_frame(battery), (link.READ_STATE | link.REPLY, _SESSION, 1, b"\x01\0\0\0\x01\x30"))
        encoders = device.reply((link.READ_STATE, _SESSION, 2, b"\x02"))
        self.assertEqual(_frame(encoders)[3], struct.pack("<IBii", 2, 3, -60, 60))
        reader.assert_not_called()

    def test_encodes_two_distances_limits_and_unavailable_range(self, _random):
        readings = (
            (1500, 1, 1500), (900, 1, 900), (30, 1, 30), (2999, 1, 2999),
            (29, 0, 0), (3000, 0, 0), (3001, 0, 0), (None, 0, 0),
            (-1, 0, 0), (True, 0, 0), (30.0, 0, 0),
        )
        reader = Mock(side_effect=[(0xFFFFFFFF, reading) for reading, _, _ in readings])
        device = link.Device(_VERSION, Mock(), read_range=reader)
        self.hello(device)
        for sequence, (reading, valid, millimetres) in enumerate(readings, 1):
            with self.subTest(reading=reading):
                response = device.reply((link.READ_STATE, _SESSION, sequence, _SELECTOR))
                self.assertEqual(_frame(response), (
                    link.READ_STATE | link.REPLY, _SESSION, sequence,
                    struct.pack("<IBH", 0xFFFFFFFF, valid, millimetres),
                ))

    def test_rejects_bad_requests_without_consuming_sequence_or_sampling(self, _random):
        without_range = link.Device(_VERSION, Mock())
        self.assertEqual(self.hello(without_range)[3], _VERSION)
        self.assertIsNone(without_range.reply((link.READ_STATE, _SESSION, 1, _SELECTOR)))

        reader = Mock(return_value=(123, 900))
        device = link.Device(_VERSION, Mock(), read_range=reader)
        self.hello(device)
        for payload in (b"", b"\x01", b"\x02", b"\x07", b"\x04\x00"):
            self.assertIsNone(device.reply((link.READ_STATE, _SESSION, 1, payload)))
        self.assertIsNone(device.reply((link.READ_STATE, b"session2", 1, _SELECTOR)))
        reader.assert_not_called()
        self.assertIsNotNone(device.reply((link.READ_STATE, _SESSION, 1, _SELECTOR)))
        self.assertIsNone(device.reply((link.READ_STATE, _SESSION, 1, _SELECTOR)))
        self.assertIsNone(device.reply((link.READ_STATE, _SESSION, 0, _SELECTOR)))
        reader.assert_called_once_with()
