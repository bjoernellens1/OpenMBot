import unittest
from dataclasses import replace

from openmbot import Robot
from openmbot.f3 import F3Session, _encode
from openmbot.virtual_serial import VirtualSerial


# These opaque request bodies and their admission rules belong to the fixture.
DRIVE = b"fixture:1:drive"
READ = b"fixture:2:read"
FRESH_DRIVE = b"fixture:3:drive"
STOP = b"fixture:4:stop"
REQUESTS = {_encode(body): body for body in (DRIVE, READ, FRESH_DRIVE, STOP)}


class MotionFixtureTests(unittest.TestCase):
    def setUp(self):
        self.robot = Robot()
        self.writes = []
        self.accepted_drives = []
        self.armed_port = None

    def _peer(self, frame, port, *, reply_delay_s=0.0):
        self.writes.append(frame)
        request = REQUESTS[frame]
        if request == READ:
            result = f"{self.robot.read().x_m:.3f}".encode("ascii")
        elif request == STOP:
            self.robot.stop()
            result = b"ack"
        elif port is not self.armed_port:
            result = b"disarmed"
        elif request in self.accepted_drives:
            result = b"stale"
        else:
            self.robot.command_velocity(0.2, 0.0, duration_s=0.25)
            self.accepted_drives.append(request)
            result = b"ack"
        port.queue_rx(_encode(request + b":" + result), delay_s=reply_delay_s)

    def _connect(self, peer=None):
        port = VirtualSerial(self._peer if peer is None else peer)
        session = F3Session(port, clock=port.monotonic)
        self.addCleanup(session.close)
        return port, session

    def _exchange(self, session, request):
        return session.exchange(request, reply_prefix=request, max_reply_body_bytes=32)

    def test_motion_expires_after_lost_ack_and_reconnect_starts_disarmed(self):
        def detach_before_ack(frame, port):
            self._peer(frame, port, reply_delay_s=0.02)
            port.disconnect(delay_s=0.01)

        old_port, old_session = self._connect(detach_before_ack)
        self.armed_port = old_port
        with self.assertRaisesRegex(OSError, "peer detached"):
            self._exchange(old_session, DRIVE)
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

        fresh_port, fresh_session = self._connect()
        fresh_port.queue_rx(_encode(DRIVE + b":ack"))
        self.assertEqual(self._exchange(fresh_session, READ), READ + b":0.050")
        self.assertEqual(self._exchange(fresh_session, FRESH_DRIVE), FRESH_DRIVE + b":disarmed")
        robot.advance(0.25)
        self.assertEqual(robot.read(), replace(stopped, time_s=0.75))
        self.assertEqual(self.writes, [_encode(body) for body in (DRIVE, READ, FRESH_DRIVE)])
        self.assertEqual(self.accepted_drives, [DRIVE])

    def test_duplicate_drive_does_not_extend_expiry_during_attached_host_stall(self):
        port, session = self._connect()
        self.armed_port = port
        self.assertEqual(self._exchange(session, DRIVE), DRIVE + b":ack")
        self.robot.advance(0.125)
        self.assertAlmostEqual(self.robot.read().x_m, 0.025)
        self.assertEqual(self._exchange(session, DRIVE), DRIVE + b":stale")

        host_time = port.monotonic()
        self.robot.advance(0.125)
        expired = self.robot.read()
        self.assertAlmostEqual(expired.x_m, 0.05)
        self.assertEqual((expired.left_wheel_rad_s, expired.right_wheel_rad_s), (0.0, 0.0))
        self.robot.advance(0.25)
        self.assertEqual(self.robot.read(), replace(expired, time_s=0.5))
        self.assertTrue(port.is_open)
        self.assertEqual(port.monotonic(), host_time)
        self.assertEqual(self.writes, [_encode(DRIVE), _encode(DRIVE)])
        self.assertEqual(self.accepted_drives, [DRIVE])

    def test_explicit_stop_freezes_motion_before_expiry(self):
        port, session = self._connect()
        self.armed_port = port
        self.assertEqual(self._exchange(session, DRIVE), DRIVE + b":ack")
        self.robot.advance(0.125)
        moving = self.robot.read()
        self.assertAlmostEqual(moving.x_m, 0.025)
        self.assertEqual(self._exchange(session, STOP), STOP + b":ack")
        stopped = self.robot.read()
        self.assertEqual(stopped, replace(
            moving, linear_mps=0.0, left_wheel_rad_s=0.0, right_wheel_rad_s=0.0,
        ))
        self.robot.advance(0.375)
        self.assertEqual(self.robot.read(), replace(stopped, time_s=0.5))
