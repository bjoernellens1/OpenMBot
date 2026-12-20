import json
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from openmbot.sim import Robot
from openmbot.virtual_mbuild import Mbot2Peer


_FIXTURE = Path(__file__).parent / "fixtures" / "mbuild-battery-voltage.json"
_BATTERY = bytes.fromhex("f00167077160f7")
_ENCODERS = (bytes.fromhex("f00167071a010af7"), bytes.fromhex("f00167071a020bf7"))
_RANGE = bytes.fromhex("f001630f0174f7")


def frame(payload):
    return b"\xf0" + payload + bytes((sum(payload) & 0x7F, 0xF7))


class FixtureUART:
    def __init__(self):
        self.pending = bytearray()
        self.writes = []
        self.clock = 0
        self.read_bytes = 0
        self.persistent_input = False
        self.reply = lambda _: b""

    def any(self):
        return len(self.pending) or int(self.persistent_input)

    def write(self, data):
        self.writes.append(data)
        self.pending.extend(self.reply(data))
        return len(data)

    def read(self, size):
        self.clock += 1
        if self.persistent_input:
            self.read_bytes += size
            return bytes(size)
        data = bytes(self.pending[:min(size, 3)])
        del self.pending[:len(data)]
        return data


class LinkShieldTests(unittest.TestCase):
    def setUp(self):
        self.uart = FixtureUART()
        machine = SimpleNamespace(UART=lambda *args, **kwargs: self.uart)
        script = Path(__file__).parents[1] / "firmware" / "usb_link" / "link_shield.py"
        self.shield = {}
        with patch.dict(sys.modules, {"machine": machine}):
            exec(compile(script.read_text(), str(script), "exec"), self.shield)
        self.shield["time"] = SimpleNamespace(
            ticks_ms=lambda: self.uart.clock, ticks_diff=lambda then, start: then - start,
        )

    def test_battery_ignores_stale_data_bad_frames_and_other_addresses(self):
        captured = json.loads(_FIXTURE.read_text())
        reply = bytes.fromhex(captured["reply_hex"])
        unrelated = frame(b"\x02\x67\x07\x71\x01\x13\x1d\x04\x04")
        # Add 128 to one payload byte, which does not affect a seven-bit checksum.
        bad_data = reply[:5] + bytes((reply[5] | 0x80,)) + reply[6:]
        bad_sum = reply[:-2] + bytes((reply[-2] ^ 1, 0xF7))
        self.uart.pending.extend(frame(b"\x01\x67\x07\x71\x17\x32\x3b\x03\x04"))
        self.uart.reply = lambda _: b"noise" + bad_data + bad_sum + unrelated + reply
        ticks, percentage = self.shield["read_battery"]()
        self.assertGreater(ticks, 0)
        self.assertEqual(percentage, captured["expected"]["battery_percent"])
        self.assertEqual(self.uart.writes, [bytes.fromhex(captured["request_hex"])])

    def test_fragmented_virtual_peer_round_trips_signed_angles_and_range(self):
        robot = Robot()
        robot.drive(0.0, 0.1, 1.0)
        peer = Mbot2Peer(robot)

        def replies(request):
            if request == _ENCODERS[0]:
                return peer.feed(_ENCODERS[1]) + peer.feed(request)
            return peer.feed(request)

        self.uart.reply = replies
        _, left, right = self.shield["read_encoders"]()
        self.assertLess(left, 0)
        self.assertEqual(left, -right)
        self.assertIsNotNone(self.shield["read_range"]()[1])
        self.assertEqual(self.uart.writes, [*_ENCODERS, _RANGE])

    def test_invalid_sensor_values_are_unavailable(self):
        for value in (float("nan"), 2.0, 300.0):
            with self.subTest(value=value):
                bits, = struct.unpack("<I", struct.pack("<f", value))
                payload = bytes((bits >> shift) & 0x7F for shift in range(0, 32, 7))
                self.uart.reply = lambda _: frame(_RANGE[1:5] + payload)
                self.assertIsNone(self.shield["read_range"]()[1])
        for value in (float("nan"), 1.0, 9.0):
            with self.subTest(battery=value):
                bits, = struct.unpack("<I", struct.pack("<f", value))
                payload = bytes((bits >> shift) & 0x7F for shift in range(0, 32, 7))
                self.uart.reply = lambda _: frame(_BATTERY[1:5] + payload)
                self.assertIsNone(self.shield["read_battery"]()[1])

    def test_truncated_reply_and_continuously_busy_bus_are_bounded(self):
        self.uart.reply = lambda _: frame(_BATTERY[1:5] + b"\x01\x13\x1d\x04\x04")[:-1]
        self.assertEqual(self.shield["read_battery"](), (80, None))
        self.uart.persistent_input = True
        self.assertIsNone(self.shield["read_battery"]()[1])
        self.assertEqual(self.uart.writes, [_BATTERY])
        self.assertEqual(self.uart.read_bytes, 256)
