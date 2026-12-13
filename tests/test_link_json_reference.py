import unittest

from scripts import link_json_reference


def decode(decoder, wire):
    return [frame for value in wire if (frame := decoder.push(value)) is not None]


class LinkJsonReferenceTests(unittest.TestCase):
    def test_round_trip_binary_payloads_at_maximum_sequence(self):
        decoder = link_json_reference.Decoder()
        token = b"\0\xff123456"
        for offset in range(0, 256, 32):
            payload = bytes(range(offset, offset + 32))
            packet = link_json_reference.encode(130, token, 0xFFFFFFFF, payload)
            self.assertEqual(decode(decoder, packet[:5]), [])
            self.assertEqual(decode(decoder, packet[5:]), [(130, token, 0xFFFFFFFF, payload)])

    def test_bad_checksum_and_oversize_recover_at_next_line(self):
        decoder = link_json_reference.Decoder()
        token = b"session!"
        packet = link_json_reference.encode(2, token, 42, b"")
        corrupt = bytearray(packet)
        corrupt[-3] ^= 1
        self.assertEqual(decode(decoder, corrupt + b"x" * 100 + b"\n" + packet),
                         [(2, token, 42, b"")])
