import json
import math
import struct
from pathlib import Path
import unittest

from openmbot.sim import Robot, Room
from openmbot.virtual_mbuild import Mbot2Peer, StarterShield


FIXTURE = Path(__file__).with_name("fixtures") / "mbuild-battery-voltage.json"


def payload_from_capture(packet, payload_size):
    if len(packet) != payload_size + 3 or packet[0] != 0xF0 or packet[-1] != 0xF7:
        raise ValueError("unexpected frame length or delimiters")
    payload = packet[1:-2]
    if any(value & 0x80 for value in payload) or packet[-2] != sum(payload) & 0x7F:
        raise ValueError("invalid frame checksum or payload bytes")
    return payload


def decode_battery_reply(packet):
    payload = payload_from_capture(packet, 9)
    block, high_type, low_type, command = payload[:4]
    groups = payload[4:]
    if (high_type, low_type, command) != (0x67, 0x07, 0x71) or groups[4] > 0x0F:
        raise ValueError("unexpected starter-shield battery reply")
    bits = sum(group << (7 * index) for index, group in enumerate(groups))
    volts, = struct.unpack("<f", struct.pack("<I", bits))
    if not 2.0 <= volts <= 5.5:
        raise ValueError("implausible battery voltage")
    millivolts = round(volts * 1000)
    return {
        "block": block,
        "device_type": (high_type << 8) | low_type,
        "command": command,
        "battery_volts": volts,
        "battery_millivolts": millivolts,
        "battery_percent": max(0, min(100, (millivolts - 3300 + 4) // 9)),
    }


class MBuildFixtureTests(unittest.TestCase):
    def setUp(self):
        fixture = json.loads(FIXTURE.read_text(encoding="utf-8"))
        self.request = bytes.fromhex(fixture["request_hex"])
        self.reply = bytes.fromhex(fixture["reply_hex"])
        self.expected = fixture["expected"]

    def test_decodes_captured_battery_voltage(self):
        self.assertEqual(decode_battery_reply(self.reply), self.expected)
        self.assertEqual(payload_from_capture(self.request, 4), self.reply[1:5])

    def test_captured_voltage_is_a_plausible_full_cell(self):
        self.assertAlmostEqual(decode_battery_reply(self.reply)["battery_volts"], 4.2277, places=4)
        self.assertEqual(self.request, bytes.fromhex("f0 01 67 07 71 60 f7"))

    def test_rejects_malformed_capture(self):
        wrong_checksum = self.reply[:-2] + bytes([self.reply[-2] ^ 1]) + self.reply[-1:]
        wrong_command = bytearray(self.reply)
        wrong_command[4] ^= 1
        wrong_command[-2] = sum(wrong_command[1:-2]) & 0x7F
        for packet in (self.reply[:-1], self.reply[:-1] + b"\x00", wrong_checksum, wrong_command):
            with self.subTest(packet=packet.hex()), self.assertRaises(ValueError):
                decode_battery_reply(packet)


class VirtualShieldTests(unittest.TestCase):
    def setUp(self):
        self.robot = Robot()
        self.shield = StarterShield(self.robot)
        self.battery_request = bytes.fromhex("f00167077160f7")
        self.battery_reply = bytes.fromhex("f00167077117323b03046bf7")  # 48% = 3.732 V

    def test_battery_serves_voltage_requests(self):
        captured = json.loads(FIXTURE.read_text(encoding="utf-8"))
        request = bytes.fromhex(captured["request_hex"])
        self.assertEqual(self.shield.feed(request), self.battery_reply)
        for percent in (0, 48, 100):
            reply = decode_battery_reply(StarterShield(self.robot, battery_percent=percent).feed(request))
            self.assertEqual(reply["battery_percent"], percent)
        self.assertEqual(decode_battery_reply(
            StarterShield(self.robot, battery_percent=0).feed(request))["battery_millivolts"], 3300)

    def test_encoders_read_shared_model_with_split_and_coalesced_requests(self):
        left = bytes.fromhex("f00167071a010af7")
        right = bytes.fromhex("f00167071a020bf7")
        self.assertEqual(self.shield.feed(left), bytes.fromhex("f00167071a00000000000009f7"))
        self.robot.drive(0.0, math.pi / 6, 1.0)
        state = self.robot.read()
        self.assertEqual(self.shield.feed(left[:3]), b"")
        self.assertEqual(
            self.shield.feed(left[3:] + right),
            bytes.fromhex("f00167071a00447f7f7f0f59f7 f00167071a013c0000000046f7"),
        )
        self.assertEqual(self.robot.read(), state)

    def test_invalid_requests_are_discarded_and_next_frame_recovers(self):
        for packet in (
            bytes.fromhex("f00267077161f7"),  # Wrong block address.
            bytes.fromhex("f00167077161f7"),  # Wrong checksum.
            bytes.fromhex("f00167071a030cf7"),  # Unknown encoder port.
            bytes.fromhex("f00167077a69f7"),  # Unsupported command.
            bytes.fromhex("f0016707710060f7"),  # Unexpected battery argument.
            bytes.fromhex("f001670771000060f7"),  # Too long.
            bytes.fromhex("f0016707f87160f7"),  # High bit inside body.
            bytes.fromhex("f0016707"),  # Incomplete.
        ):
            with self.subTest(packet=packet.hex()):
                self.assertEqual(self.shield.feed(packet + self.battery_request), self.battery_reply)


class VirtualMbot2Tests(unittest.TestCase):
    range_request = bytes.fromhex("f0 01 63 0f 01 74 f7")
    battery_request = bytes.fromhex("f0 01 67 07 71 60 f7")
    battery_reply = bytes.fromhex("f0 01 67 07 71 17 32 3b 03 04 6b f7")

    def test_sonar_reports_fresh_centimeters_from_the_shared_room(self):
        robot = Robot(room=Room(max_x_m=1.71875))
        peer = Mbot2Peer(robot)
        near_wall_at_start = bytes.fromhex("f0 01 63 0f 01 00 40 2f 19 04 00 f7")  # 171.875 cm
        self.assertEqual(peer.feed(self.range_request[:3]), b"")
        self.assertEqual(
            peer.feed(self.range_request[3:] + self.battery_request),
            near_wall_at_start + self.battery_reply,
        )

        robot.drive(0.4375, 0.0, 1.0)
        state = robot.read()
        near_wall_after_drive = bytes.fromhex("f0 01 63 0f 01 00 40 00 18 04 50 f7")  # 128.125 cm
        self.assertEqual(peer.feed(self.range_request), near_wall_after_drive)
        self.assertEqual(robot.read(), state)

    def test_sonar_saturates_at_300_centimeters(self):
        for wall_m, simulated_range_m in ((3.0, 3.0), (3.5, None)):
            with self.subTest(wall_m=wall_m):
                robot = Robot(room=Room(max_x_m=wall_m))
                self.assertEqual(robot.read().range_m, simulated_range_m)
                self.assertEqual(
                    Mbot2Peer(robot).feed(self.range_request),
                    bytes.fromhex("f0 01 63 0f 01 00 00 58 1c 04 6c f7"),
                )

    def test_only_the_observed_sonar_query_answers_and_shield_still_replies(self):
        robot = Robot()
        self.assertEqual(StarterShield(robot).feed(self.range_request), b"")
        peer = Mbot2Peer(robot)
        for packet in (
            bytes.fromhex("f0 02 63 0f 01 75 f7"),  # Wrong block address.
            bytes.fromhex("f0 01 63 16 01 7b f7"),  # Unobserved subtype.
            bytes.fromhex("f0 01 63 0f 02 75 f7"),  # Wrong command.
            bytes.fromhex("f0 01 63 0f 01 00 74 f7"),  # Unexpected argument.
            bytes.fromhex("f0 01 63 0f 01 75 f7"),  # Wrong checksum.
            self.range_request[:-1],  # Incomplete.
        ):
            with self.subTest(packet=packet.hex()):
                self.assertEqual(peer.feed(packet + self.battery_request), self.battery_reply)
