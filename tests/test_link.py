import struct
import unittest
from unittest.mock import Mock, patch

from openmbot import link
from scripts.probe_link_qemu import Probe


HELLO_FRAME = bytes.fromhex("0003010101010101010101020101010551269e2900")


def frames(decoder, data):
    results = []
    for value in data:
        frame = decoder.push(value)
        if frame is not None:
            results.append(frame)
    return results


class LinkFramingTests(unittest.TestCase):
    def test_wire_fixture(self):
        self.assertEqual(link.encode(link.HELLO, link.NO_SESSION, 1), HELLO_FRAME)
        decoder = link.Decoder()
        self.assertEqual(frames(decoder, HELLO_FRAME[:5]), [])
        self.assertEqual(frames(decoder, HELLO_FRAME[5:]), [(link.HELLO, link.NO_SESSION, 1, b"")])

    def test_bad_packets_recover_at_next_delimiter(self):
        corrupt = HELLO_FRAME[:-2] + b"\x28\x00"
        for damaged in (corrupt, b"\x05\x09", b"\xff" * 100, HELLO_FRAME[:-4]):
            with self.subTest(damaged=damaged):
                decoder = link.Decoder()
                self.assertEqual(frames(decoder, damaged + HELLO_FRAME),
                                 [(link.HELLO, link.NO_SESSION, 1, b"")])

    def test_all_byte_values_and_payload_limit(self):
        session = b"session!"
        decoder = link.Decoder()
        for offset in range(0, 256, link.MAX_PAYLOAD):
            payload = bytes(range(offset, offset + link.MAX_PAYLOAD))
            packet = link.encode(link.PING, session, offset, payload)
            self.assertNotIn(0, packet[1:-1])
            self.assertEqual(frames(decoder, packet), [(link.PING, session, offset, payload)])
        with self.assertRaises(ValueError):
            link.encode(link.PING, session, 1, bytes(link.MAX_PAYLOAD + 1))


class LinkDeviceTests(unittest.TestCase):
    @patch.object(link.os, "urandom", side_effect=[b"session1", b"session2"])
    def test_session_rotation_and_maintenance(self, _random):
        read_status = Mock(return_value=(12345, 65432))
        device = link.Device((1, 28, 0), read_status)
        decoder = link.Decoder()
        first, second = b"session1", b"session2"
        self.assertIsNone(device.reply((link.STATUS, link.NO_SESSION, 1, b"")))
        hello = device.reply((link.HELLO, link.NO_SESSION, 17, b""))
        self.assertEqual(frames(decoder, hello), [(link.HELLO | link.REPLY, first, 17, b"\x01\x1c\x00")])
        status = device.reply((link.STATUS, first, 1, b""))
        self.assertEqual(frames(decoder, status),
                         [(link.STATUS | link.REPLY, first, 1, struct.pack("<II", 12345, 65432))])
        self.assertIsNone(device.reply((link.STATUS, first, 1, b"")))
        self.assertIsNone(device.reply((link.STATUS, second, 2, b"")))
        read_status.assert_called_once_with()
        self.assertIsNone(device.reply((127, first, 2, b"")))

        device.reply((link.HELLO, link.NO_SESSION, 18, b""))
        self.assertIsNone(device.reply((link.PING, first, 2, b"old")))
        ping = device.reply((link.PING, second, 1, b"new"))
        self.assertEqual(frames(decoder, ping), [(link.PING | link.REPLY, second, 1, b"new")])
        maintenance = device.reply((link.MAINTENANCE, second, 2, b""))
        self.assertEqual(frames(decoder, maintenance), [(link.MAINTENANCE | link.REPLY, second, 2, b"")])
        self.assertIsNone(device.reply((link.PING, second, 3, b"old")))


class LinkProbeTests(unittest.TestCase):
    @patch("scripts.probe_link_qemu.secrets.randbits", return_value=17)
    def test_reconnect_hello_discards_replies_from_previous_connection(self, _randbits):
        wire = Mock()
        old_session, new_session = b"session1", b"session2"
        wire.recv.return_value = (
            link.encode(link.PING | link.REPLY, old_session, 42, b"old")
            + link.encode(link.HELLO | link.REPLY, old_session, 16, b"\x01\x1c\x00")
            + link.encode(link.HELLO | link.REPLY, new_session, 17, b"\x01\x1c\x00")
        )
        probe = Probe(wire)
        probe.session = old_session
        self.assertEqual(probe.hello(resync=True), "1.28.0")
        self.assertEqual(probe.session, new_session)
        self.assertEqual(probe.discarded_before_hello, 2)
        wire.sendall.assert_called_once_with(link.encode(link.HELLO, link.NO_SESSION, 17))
