import math
import struct
import unittest
from unittest.mock import Mock, call, patch

from openmbot import NativeRobot, link
from openmbot.link_client import LinkClient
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
        self.assertIsNone(device.reply((link.READ_STATE, first, 2, b"")))

        device.reply((link.HELLO, link.NO_SESSION, 18, b""))
        self.assertIsNone(device.reply((link.PING, first, 2, b"old")))
        ping = device.reply((link.PING, second, 1, b"new"))
        self.assertEqual(frames(decoder, ping), [(link.PING | link.REPLY, second, 1, b"new")])
        maintenance = device.reply((link.MAINTENANCE, second, 2, b""))
        self.assertEqual(frames(decoder, maintenance), [(link.MAINTENANCE | link.REPLY, second, 2, b"")])
        self.assertIsNone(device.reply((link.PING, second, 3, b"old")))

    @patch.object(link.os, "urandom", return_value=b"session1")
    def test_battery_capability_distinguishes_valid_zero_from_no_sample(self, _random):
        samples = Mock(side_effect=[(100, 48), (200, 0), (300, None), (400, 101)])
        device = link.Device((1, 28, 0), Mock(), samples)
        decoder = link.Decoder()
        hello = device.reply((link.HELLO, link.NO_SESSION, 17, b""))
        _, session, _, info = frames(decoder, hello)[0]
        self.assertEqual(info, bytes((1, 28, 0, link.BATTERY_STATE)))
        self.assertIsNone(device.reply((link.READ_STATE, b"session2", 1, b"")))
        self.assertIsNone(device.reply((link.READ_STATE, session, 1, b"unexpected payload")))
        samples.assert_not_called()
        for sequence, expected in enumerate(((100, 1, 48), (200, 1, 0), (300, 0, 0), (400, 0, 0)), 1):
            response = device.reply((link.READ_STATE, session, sequence, b""))
            self.assertEqual(frames(decoder, response), [
                (link.READ_STATE | link.REPLY, session, sequence, struct.pack("<IBB", *expected)),
            ])


class LinkProbeTests(unittest.TestCase):
    @patch("openmbot.link_client.secrets.randbits", return_value=17)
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

    def test_request_deadline_covers_write_and_read_and_rejects_late_reply(self):
        wire = Mock()
        client = LinkClient(wire, timeout_s=1.0)
        client.session = b"session1"
        clock = Mock(return_value=100.0)

        def sendall(_frame):
            clock.return_value += 0.75

        def recv(_size):
            clock.return_value += 0.25
            return link.encode(link.PING | link.REPLY, client.session, 1, b"echo")

        wire.sendall.side_effect = sendall
        wire.recv.side_effect = recv
        with patch("openmbot.link_client.monotonic", clock):
            with self.assertRaisesRegex(TimeoutError, "Link deadline expired"):
                client.ping(b"echo")
        self.assertEqual(wire.settimeout.call_args_list, [call(1.0), call(0.25)])
        wire.sendall.assert_called_once_with(link.encode(link.PING, client.session, 1, b"echo"))
        wire.recv.assert_called_once_with(256)

    def test_host_preserves_battery_validity(self):
        wire = Mock()
        probe = Probe(wire)
        probe.session = b"session1"
        wire.recv.side_effect = [
            link.encode(link.READ_STATE | link.REPLY, probe.session, 1, struct.pack("<IBB", 50, 1, 0)),
            link.encode(link.READ_STATE | link.REPLY, probe.session, 2, struct.pack("<IBB", 60, 0, 0)),
            link.encode(link.READ_STATE | link.REPLY, probe.session, 3, struct.pack("<IBB", 70, 0, 48)),
        ]
        self.assertEqual(probe.battery_state(), {"ticks_ms": 50, "battery_percent": 0})
        self.assertEqual(probe.battery_state(), {"ticks_ms": 60, "battery_percent": None})
        with self.assertRaisesRegex(ValueError, "invalid battery state"):
            probe.battery_state()

    def test_host_reports_signed_encoder_angles_in_radians_and_missing_data(self):
        wire = Mock()
        probe = Probe(wire)
        probe.session = b"session1"
        wire.recv.side_effect = [
            link.encode(link.READ_STATE | link.REPLY, probe.session, 1, struct.pack("<IBii", 50, 3, -180, 90)),
            link.encode(link.READ_STATE | link.REPLY, probe.session, 2, struct.pack("<IBii", 60, 1, 0, 0)),
            link.encode(link.READ_STATE | link.REPLY, probe.session, 3, struct.pack("<IBii", 70, 1, 0, 1)),
            link.encode(link.READ_STATE | link.REPLY, probe.session, 4, b"\x01"),
        ]
        self.assertEqual(probe.encoder_state(), {
            "ticks_ms": 50, "left_encoder_rad": -math.pi, "right_encoder_rad": math.pi / 2,
        })
        self.assertEqual(probe.encoder_state(), {
            "ticks_ms": 60, "left_encoder_rad": 0.0, "right_encoder_rad": None,
        })
        with self.assertRaisesRegex(ValueError, "invalid encoder state"):
            probe.encoder_state()
        with self.assertRaisesRegex(ValueError, "invalid encoder state length"):
            probe.encoder_state()
        wire.sendall.assert_any_call(link.encode(link.READ_STATE, probe.session, 1, bytes((link.ENCODER_STATE,))))

    def test_host_reports_range_in_metres_and_rejects_invalid_values(self):
        wire = Mock()
        probe = Probe(wire)
        probe.session = b"session1"
        payloads = [struct.pack("<IBH", 50, 1, 1500), struct.pack("<IBH", 60, 0, 0)]
        payloads.extend(struct.pack("<IBH", 70, valid, value) for valid, value in ((1, 3000), (0, 500), (2, 500)))
        payloads.append(b"\x01")
        wire.recv.side_effect = [
            link.encode(link.READ_STATE | link.REPLY, probe.session, index, payload)
            for index, payload in enumerate(payloads, start=1)
        ]
        self.assertEqual(probe.range_state(), {"ticks_ms": 50, "range_m": 1.5})
        self.assertEqual(probe.range_state(), {"ticks_ms": 60, "range_m": None})
        for _ in range(3):
            with self.assertRaisesRegex(ValueError, "invalid range state payload"):
                probe.range_state()
        with self.assertRaisesRegex(ValueError, "invalid range state length"):
            probe.range_state()
        wire.sendall.assert_any_call(link.encode(link.READ_STATE, probe.session, 1, bytes((link.RANGE_STATE,))))

    @patch("openmbot.link_client.secrets.randbits", return_value=17)
    def test_native_robot_reads_coherent_imu_states(self, _randbits):
        wire = Mock()
        session = b"session1"
        timestamp = (1 << 32) + 37501
        vectors = b"".join(value.to_bytes(3, "little", signed=True)
                           for value in (0, -245166, 980665, 174533, -87266, 0))
        samples = [struct.pack("<BBQI", 1, 0, 0, 0) + bytes(18),
                   struct.pack("<BBQI", 1, 1, timestamp, 23) + vectors,
                   struct.pack("<BBQI", 1, 2, timestamp, 23) + bytes(18),
                   struct.pack("<BBQI", 1, 1, timestamp + 10000, 24) + bytes(18)]
        hello = link.encode(link.HELLO | link.REPLY, session, 17, b"\x01\x1d\x00\x10")
        wire.recv.side_effect = [hello] + [
            link.encode(link.READ_STATE | link.REPLY, session, i, sample)
            for i, sample in enumerate(samples, 1)
        ]
        with NativeRobot.connect(wire) as robot:
            unavailable, fresh, stale, zero = [robot.read_imu() for _ in samples]
        self.assertEqual(fresh, {"source": "mpu6887", "frame": "sensor", "calibration": "emulated_nominal",
                                 "acceleration_mps2": (0.0, -2.45166, 9.80665), "gyro_rad_s": (1.74533, -0.87266, 0.0),
                                 "receipt_us": timestamp, "sequence": 23, "status": "fresh"})
        self.assertEqual(stale, {**fresh, "acceleration_mps2": None, "gyro_rad_s": None, "status": "stale"})
        self.assertEqual(unavailable, {**stale, "receipt_us": 0, "sequence": 0, "status": "unavailable"})
        self.assertEqual(zero, {**fresh, "acceleration_mps2": (0.0, 0.0, 0.0), "gyro_rad_s": (0.0, 0.0, 0.0),
                                "receipt_us": timestamp + 10000, "sequence": 24})
        wire.sendall.assert_any_call(link.encode(link.READ_STATE, session, 1, b"\x10"))
        wire.close.assert_called_once_with()

    def test_imu_read_refuses_unadvertised_and_invalid_snapshots(self):
        wire = Mock()
        client = LinkClient(wire)
        client.session = b"session1"
        with self.assertRaises(NotImplementedError):
            client.imu_state()
        wire.sendall.assert_not_called()
        client.capabilities = link.IMU_STATE
        frames = [b"\x01", struct.pack("<BBQI", 2, 1, 500, 1) + bytes(18),
                  struct.pack("<BBQI", 1, 3, 500, 1) + bytes(18),
                  struct.pack("<BBQI", 1, 1, 0, 0) + bytes(18),
                  struct.pack("<BBQI", 1, 0, 0, 1) + bytes(18),
                  struct.pack("<BBQI", 1, 2, 500, 1) + bytes(17) + b"\x01"]
        wire.recv.side_effect = [link.encode(link.READ_STATE | link.REPLY, client.session, i, payload)
                                 for i, payload in enumerate(frames, 1)]
        for frame in frames:
            with self.subTest(payload=frame), self.assertRaisesRegex(ValueError, "invalid IMU"):
                client.imu_state()
