import math
from pathlib import Path
import struct
import unittest
from unittest.mock import patch

from openmbot import NativeRobot, SensorSample, link
from openmbot import _motion_wire as motion


class _FixtureWire:
    def __init__(self, *, capability=motion.CAPABILITY, motion_replies=()):
        self.capabilities = capability | link.RANGE_STATE
        self.motion_replies = iter(motion_replies)
        self.decoder = link.Decoder()
        self.pending = b""
        self.exchanges = []
        self.close_calls = 0

    def settimeout(self, _):
        pass

    def connect(self, path):
        self.path = path

    def sendall(self, data):
        if not any(data):
            return  # USB wake preamble (empty Link frames)
        (request,) = [frame for value in data if (frame := self.decoder.push(value)) is not None]
        operation, session, sequence, payload = request
        self.exchanges.append((operation, payload))
        if operation == link.HELLO:
            session = b"fixture!"
            reply = bytes((1, 28, 0, self.capabilities))
        elif operation == link.READ_STATE:
            reply = struct.pack("<IBH", 4, 1, 1250)
        else:
            reply = next(self.motion_replies, motion.ACK)
        if reply is not None:
            self.pending = link.encode(operation | link.REPLY, session, sequence, reply)

    def recv(self, size):
        result, self.pending = self.pending[:size], self.pending[size:]
        return result

    @property
    def in_waiting(self):
        return len(self.pending)

    read = recv

    def write(self, data):
        self.sendall(data)
        return len(data)

    def close(self):
        self.close_calls += 1


def _connect(wire, **kwargs):
    with (
        patch("openmbot.native_robot.socket.AF_UNIX", create=True),
        patch("openmbot.native_robot.socket.socket", return_value=wire),
    ):
        return NativeRobot.connect_emulated(Path("guest.sock"), **kwargs)


class EmulatedMotionTests(unittest.TestCase):
    def test_reads_sensors_and_sends_bounded_commands_on_one_session(self):
        wire = _FixtureWire()
        with _connect(wire, clock=lambda: 4.0) as robot:
            self.assertEqual(wire.path, "guest.sock")
            robot.arm()
            self.assertEqual(robot.read_sensors(), SensorSample(None, None, 1.25, 4.0, "host_receipt"))
            for params in (
                (math.nan, 0.0, 0.1), (0.0, math.inf, 0.1),
                (0.851, 0.0, 0.1), (0.0, -4.001, 0.1),
                (0.0, 0.0, 0.0009), (0.0, 0.0, 0.5001),
            ):
                with self.subTest(params=params), self.assertRaises(ValueError):
                    robot.command_velocity(*params)
            robot.command_velocity(-0.2, 1.25, 0.1259)
            robot.command_velocity(0.0, 0.0, 0.25)
            robot.stop()
        self.assertEqual(wire.exchanges, [
            (link.HELLO, b""), (motion.ARM, b""), (link.READ_STATE, bytes((link.RANGE_STATE,))),
            (motion.DRIVE, struct.pack("<hhH", -200, 1250, 125)), (motion.STOP, b""), (motion.STOP, b""),
        ])
        self.assertEqual(wire.close_calls, 1)

    def test_ordinary_and_usb_sessions_cannot_send_motion(self):
        for usb in (False, True):
            wire = _FixtureWire()
            with self.subTest(usb=usb), patch("openmbot.native_robot.open_port", return_value=wire):
                context = NativeRobot.connect_usb("robot") if usb else NativeRobot.connect(wire)
                with context as robot:
                    with self.assertRaises(NotImplementedError):
                        robot.arm()
                    with self.assertRaises(NotImplementedError):
                        robot.command_velocity(0.1, 0.0, 0.1)
                    with self.assertRaises(NotImplementedError):
                        robot.stop()
            self.assertEqual(wire.exchanges, [(link.HELLO, b"")])

    def test_emulated_connect_requires_unix_socket_support(self):
        with patch("openmbot.native_robot.socket", spec=("socket", "SOCK_STREAM")) as transport:
            with self.assertRaisesRegex(NotImplementedError, "Unix-domain socket support"):
                NativeRobot.connect_emulated("guest.sock")
            transport.socket.assert_not_called()

    def test_emulated_connect_requires_motion_capability(self):
        wire = _FixtureWire(capability=0)
        with self.assertRaisesRegex(NotImplementedError, "lacks emulated motion"):
            _connect(wire)
        self.assertEqual(wire.exchanges, [(link.HELLO, b"")])
        self.assertEqual(wire.close_calls, 1)

    def test_refused_command_can_be_followed_by_explicit_arm(self):
        wire = _FixtureWire(motion_replies=(motion.REFUSED, motion.ACK, motion.ACK))
        with _connect(wire) as robot:
            with self.assertRaisesRegex(RuntimeError, "Native emulated command refused"):
                robot.command_velocity(0.1, 0.0, 0.1)
            self.assertEqual(wire.close_calls, 0)
            robot.arm()
            robot.command_velocity(0.1, 0.0, 0.1)
        self.assertEqual(
            [operation for operation, _ in wire.exchanges],
            [link.HELLO, motion.DRIVE, motion.ARM, motion.DRIVE],
        )

    def test_invalid_reply_and_transport_loss_retire_the_motion_session(self):
        for reply, error in ((b"invalid", ValueError), (None, ConnectionError)):
            wire = _FixtureWire(motion_replies=(motion.ACK, reply))
            with self.subTest(reply=reply), _connect(wire) as robot:
                robot.arm()
                with self.assertRaises(error):
                    robot.command_velocity(0.1, 0.0, 0.1)
                with self.assertRaises(ConnectionError):
                    robot.stop()
            self.assertEqual(
                [operation for operation, _ in wire.exchanges],
                [link.HELLO, motion.ARM, motion.DRIVE],
            )
            self.assertEqual(wire.close_calls, 1)
