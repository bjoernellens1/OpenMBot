import json
from pathlib import Path
import unittest


FIXTURE = Path(__file__).with_name("fixtures") / "mbuild-battery-level.json"


def payload_from_capture(packet, payload_size):
    if len(packet) != payload_size + 3 or packet[0] != 0xF0 or packet[-1] != 0xF7:
        raise ValueError("unexpected frame length or delimiters")
    payload = packet[1:-2]
    if any(value & 0x80 for value in payload) or packet[-2] != sum(payload) & 0x7F:
        raise ValueError("invalid frame checksum or payload bytes")
    return payload


def decode_battery_reply(packet):
    block, high_type, low_type, command, percent = payload_from_capture(packet, 5)
    if (high_type, low_type, command) != (0x67, 0x07, 0x79) or percent > 100:
        raise ValueError("unexpected starter-shield battery reply")
    return {
        "block": block,
        "device_type": (high_type << 8) | low_type,
        "command": command,
        "battery_percent": percent,
    }


class MBuildFixtureTests(unittest.TestCase):
    def setUp(self):
        fixture = json.loads(FIXTURE.read_text(encoding="utf-8"))
        self.request = bytes.fromhex(fixture["request_hex"])
        self.reply = bytes.fromhex(fixture["reply_hex"])
        self.expected = fixture["expected"]

    def test_decodes_captured_battery_percentage(self):
        self.assertEqual(decode_battery_reply(self.reply), self.expected)
        self.assertEqual(payload_from_capture(self.request, 4), self.reply[1:5])

    def test_rejects_malformed_capture(self):
        wrong_checksum = self.reply[:-2] + bytes([self.reply[-2] ^ 1]) + self.reply[-1:]
        wrong_command = bytearray(self.reply)
        wrong_command[4] ^= 1
        wrong_command[-2] = sum(wrong_command[1:-2]) & 0x7F
        for packet in (self.reply[:-1], self.reply[:-1] + b"\x00", wrong_checksum, wrong_command):
            with self.subTest(packet=packet.hex()), self.assertRaises(ValueError):
                decode_battery_reply(packet)
