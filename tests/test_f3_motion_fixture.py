import struct
import unittest
from dataclasses import replace
from itertools import count

from openmbot import Robot
from openmbot.f3 import F3Session, _encode, _FrameDecoder
from openmbot.virtual_serial import VirtualSerial


# The payloads and admission rules are synthetic and used only with VirtualSerial.
HEADER = struct.Struct("<8sHc")
VELOCITY = struct.Struct("<ddd")
DRIVE, READ, STOP = b"D", b"R", b"S"


def request_body(frame):
    body, = _FrameDecoder(max_body_bytes=HEADER.size + VELOCITY.size).feed(frame)
    return body


def exchange(session, body):
    reply = session.exchange(body, reply_prefix=body[:HEADER.size], max_reply_body_bytes=32)
    return reply[HEADER.size:]


class LoopbackClient:
    def __init__(self, session, *, first_id):
        self._session = session
        self._ids = count(first_id)

    def _request(self, operation, payload=b""):
        return exchange(self._session, HEADER.pack(b"fixture:", next(self._ids), operation) + payload)

    def _command(self, operation, payload=b""):
        result = self._request(operation, payload)
        if result != b"ack":
            raise RuntimeError(result.decode("ascii"))

    def command_velocity(self, linear_mps, angular_rps, duration_s):
        self._command(DRIVE, VELOCITY.pack(linear_mps, angular_rps, duration_s))

    def stop(self):
        self._command(STOP)


class MotionFixtureTests(unittest.TestCase):
    def setUp(self):
        self.robot = Robot()
        self.writes = []
        self.accepted_drives = []
        self.armed_port = None
        self.latest_motion_id = -1

    def _peer(self, frame, port, *, reply_delay_s=0.0):
        self.writes.append(frame)
        body = request_body(frame)
        domain, request_id, operation = HEADER.unpack_from(body)
        self.assertEqual(domain, b"fixture:")
        self.assertIn(operation, (DRIVE, READ, STOP))
        payload = body[HEADER.size:]
        if operation != DRIVE:
            self.assertEqual(payload, b"")
        if operation == READ:
            result = f"{self.robot.read().x_m:.3f}".encode("ascii")
        elif operation == STOP:
            self.robot.stop()
            if port is self.armed_port:
                self.latest_motion_id = max(self.latest_motion_id, request_id)
            result = b"ack"
        elif port is not self.armed_port:
            result = b"disarmed"
        elif request_id <= self.latest_motion_id:
            result = b"stale"
        else:
            self.robot.command_velocity(*VELOCITY.unpack(payload))
            self.latest_motion_id = request_id
            self.accepted_drives.append(request_id)
            result = b"ack"
        port.queue_rx(_encode(body[:HEADER.size] + result), delay_s=reply_delay_s)

    def _connect(self, peer=None, *, first_id=1):
        port = VirtualSerial(self._peer if peer is None else peer)
        session = F3Session(port, clock=port.monotonic)
        self.addCleanup(session.close)
        return port, session, LoopbackClient(session, first_id=first_id)

    def test_motion_expires_after_lost_ack_and_reconnect_starts_disarmed(self):
        def detach_before_ack(frame, port):
            self._peer(frame, port, reply_delay_s=0.02)
            port.disconnect(delay_s=0.01)

        old_port, _, old_client = self._connect(detach_before_ack)
        self.armed_port = old_port
        with self.assertRaisesRegex(OSError, "peer detached"):
            old_client.command_velocity(0.2, 0.0, 0.25)
        self.assertFalse(old_port.is_open)
        robot = self.robot
        self.assertEqual(robot.read().time_s, 0.0)
        self.assertEqual(robot.read().linear_mps, 0.2)

        robot.advance(0.125)
        self.assertAlmostEqual(robot.read().x_m, 0.025)
        robot.advance(0.125)
        stopped = robot.read()
        self.assertAlmostEqual(stopped.x_m, 0.05)
        self.assertGreater(stopped.left_encoder_rad, 0.0)
        self.assertEqual(stopped.left_encoder_rad, stopped.right_encoder_rad)
        self.assertEqual((stopped.left_wheel_rad_s, stopped.right_wheel_rad_s), (0.0, 0.0))
        robot.advance(0.25)
        self.assertEqual(robot.read(), replace(stopped, time_s=0.5))

        fresh_port, _, fresh_client = self._connect(first_id=2)
        fresh_port.queue_rx(_encode(request_body(self.writes[0])[:HEADER.size] + b"ack"))
        self.assertEqual(fresh_client._request(READ), b"0.050")
        with self.assertRaisesRegex(RuntimeError, "disarmed"):
            fresh_client.command_velocity(-0.1, 0.5, 0.125)
        robot.advance(0.25)
        self.assertEqual(robot.read(), replace(stopped, time_s=0.75))
        observed = [HEADER.unpack_from(request_body(frame))[1:] for frame in self.writes]
        self.assertEqual(observed, [(1, DRIVE), (2, READ), (3, DRIVE)])
        self.assertEqual(self.accepted_drives, [1])

    def test_duplicate_drive_does_not_extend_expiry_during_attached_host_stall(self):
        port, session, client = self._connect()
        self.armed_port = port
        client.command_velocity(0.2, 0.0, 0.25)
        original_write, = self.writes
        self.robot.advance(0.125)
        self.assertAlmostEqual(self.robot.read().x_m, 0.025)
        self.assertEqual(exchange(session, request_body(original_write)), b"stale")

        host_time = port.monotonic()
        self.robot.advance(0.125)
        expired = self.robot.read()
        self.assertAlmostEqual(expired.x_m, 0.05)
        self.assertEqual((expired.left_wheel_rad_s, expired.right_wheel_rad_s), (0.0, 0.0))
        self.robot.advance(0.25)
        self.assertEqual(self.robot.read(), replace(expired, time_s=0.5))
        self.assertTrue(port.is_open)
        self.assertEqual(port.monotonic(), host_time)
        self.assertEqual(self.writes, [original_write, original_write])
        self.assertEqual(self.accepted_drives, [1])

    def test_unseen_older_drive_cannot_restart_expired_motion(self):
        port, session, client = self._connect(first_id=2)
        self.armed_port = port
        client.command_velocity(0.2, 0.0, 0.25)
        self.robot.advance(0.25)
        expired = self.robot.read()
        delayed = HEADER.pack(b"fixture:", 1, DRIVE) + VELOCITY.pack(0.1, 0.0, 0.25)
        self.assertEqual(exchange(session, delayed), b"stale")
        self.robot.advance(0.25)
        self.assertEqual(self.robot.read(), replace(expired, time_s=0.5))

    def test_unseen_older_drive_cannot_restart_after_stop(self):
        port, session, client = self._connect(first_id=3)
        self.armed_port = port
        drive = HEADER.pack(b"fixture:", 1, DRIVE) + VELOCITY.pack(0.2, 0.0, 0.25)
        self.assertEqual(exchange(session, drive), b"ack")
        client.stop()
        stopped = self.robot.read()
        delayed = HEADER.pack(b"fixture:", 2, DRIVE) + VELOCITY.pack(0.1, 0.0, 0.25)
        self.assertEqual(exchange(session, delayed), b"stale")
        self.assertEqual(self.robot.read(), stopped)

        client.command_velocity(0.2, 0.0, 0.25)
        self.assertEqual(self.robot.read().linear_mps, 0.2)

    def test_motion_api_matches_direct_and_loopback(self):
        def exercise(sdk, model):
            sdk.command_velocity(-0.3, 1.25, 0.375)
            model.advance(0.25)
            turning = model.read()
            model.advance(0.25)
            expired = model.read()

            sdk.command_velocity(0.1, -2.0, 0.75)
            model.advance(0.125)
            moving = model.read()
            sdk.stop()
            stopped = model.read()
            model.advance(0.75)
            return turning, expired, moving, stopped, model.read()

        direct = Robot.connect("sim")
        expected = exercise(direct, direct)
        port, _, client = self._connect()
        self.armed_port = port
        actual = exercise(client, self.robot)
        self.assertEqual(actual, expected)
        turning, expired, moving, stopped, after = actual
        self.assertEqual((turning.time_s, expired.time_s, stopped.time_s), (0.25, 0.5, 0.625))
        self.assertLess(turning.x_m, 0.0)
        self.assertAlmostEqual(expired.yaw_rad, 1.25 * 0.375)
        self.assertEqual((expired.left_wheel_rad_s, expired.right_wheel_rad_s), (0.0, 0.0))
        self.assertEqual(stopped, replace(
            moving, linear_mps=0.0, angular_rps=0.0, left_wheel_rad_s=0.0,
            right_wheel_rad_s=0.0, lateral_accel_mps2=0.0,
        ))
        self.assertEqual(after, replace(stopped, time_s=1.375))
