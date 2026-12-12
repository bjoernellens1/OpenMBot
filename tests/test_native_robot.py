import math
import unittest

from openmbot import NativeRobot, Robot, SensorSample, StockRobot, link
from openmbot.f3 import _encode
from openmbot.sim import Room
from openmbot.virtual_serial import VirtualSerial


ENCODERS = bytes((link.ENCODER_STATE,))
RANGE = bytes((link.RANGE_STATE,))


class DeviceWire:
    def __init__(self, *, battery=None, encoders=None, range_value=None, initial=b"", override=None):
        self._device = link.Device((1, 28, 0), lambda: (1, 0), battery, encoders, range_value)
        self._decoder = link.Decoder()
        self._override = override
        self._pending = bytearray(initial)
        self.exchanges = []
        self.events = []
        self.close_calls = 0

    def settimeout(self, _):
        pass

    def sendall(self, data):
        self.events.append("send")
        request, = [frame for value in data if (frame := self._decoder.push(value)) is not None]
        operation, _, _, payload = request
        self.exchanges.append((operation, payload))
        reply = self._device.reply(request)
        if self._override is not None:
            reply = self._override(request, reply)
        if reply is not None:
            self._pending.extend(reply)

    def recv(self, size):
        self.events.append("recv")
        reply = bytes(self._pending[:size])
        del self._pending[:size]
        return reply

    def close(self):
        self.close_calls += 1


class NativeRobotTests(unittest.TestCase):
    def test_sim_stock_and_native_share_read_sensors_units_and_validity(self):
        model = Robot.connect("sim", room=Room(max_x_m=1.5))

        def wheel_degrees():
            state = model.read()
            return round(math.degrees(state.left_encoder_rad)), round(math.degrees(state.right_encoder_rad))

        def native_range():
            distance = model.read().range_m
            return 101, None if distance is None else round(distance * 1000)

        def stock_peer(request, port):
            if request == _encode(b"\x0d\x00\x01"):
                return
            script = request[10:-2]
            if script == b"1":
                value = b"1"
            else:
                self.assertEqual(script, b"(mbot2.EM_get_angle(1),mbot2.EM_get_angle(2),mbuild.ultrasonic2.get(1))")
                left, right = wheel_degrees()
                distance = model.read().range_m
                centimetres = 300 if distance is None else round(distance * 100)
                value = repr((left, -right, centimetres)).encode("ascii")
            body = b"\x28\x00" + request[6:8] + b"\x00\x00{'ret': " + value + b"}"
            port.queue_rx(_encode(body), delay_s=0.02)

        port = VirtualSerial(stock_peer)
        wire = DeviceWire(encoders=lambda: (100, *wheel_degrees()), range_value=native_range)
        native_receipts = iter((17.0, 18.0))
        with (
            StockRobot.connect(port, request_id=1, clock=port.monotonic) as stock,
            NativeRobot.connect(wire, clock=lambda: next(native_receipts)) as native,
        ):
            for turn, angle, distance, sim_time, stock_time, native_time in (
                (math.pi / 12, math.pi / 6, 1.5, 1.0, 0.04, 17.0),
                (11 * math.pi / 12, math.tau, None, 2.0, 0.06, 18.0),
            ):
                with self.subTest(distance=distance):
                    model.drive(0.0, turn, 1.0)
                    for backend, timestamp, domain in (
                        (model, sim_time, "simulation"),
                        (stock, stock_time, "host_receipt"),
                        (native, native_time, "host_receipt"),
                    ):
                        sample = backend.read_sensors()
                        self.assertIsInstance(sample, SensorSample)
                        self.assertAlmostEqual(sample.left_encoder_rad, -angle)
                        self.assertAlmostEqual(sample.right_encoder_rad, angle)
                        self.assertEqual(sample.range_m, distance)
                        self.assertAlmostEqual(sample.timestamp_s, timestamp)
                        self.assertEqual(sample.clock_domain, domain)

    def test_reads_shared_sample_after_startup_and_ignores_old_reply(self):
        stale = link.encode(link.STATUS | link.REPLY, b"old-link", 1)
        wire = DeviceWire(
            encoders=lambda: (900, -90, None), range_value=lambda: (901, 425),
            initial=b"boot output\r\n" + link.STARTUP_DELIMITERS + stale,
        )

        def clock():
            self.assertEqual(wire.events[-1], "recv")
            self.assertEqual(wire.exchanges, [
                (link.HELLO, b""), (link.READ_STATE, ENCODERS), (link.READ_STATE, RANGE),
            ])
            return 17.25

        expected = SensorSample(-math.pi / 2, None, 0.425, 17.25, "host_receipt")
        with NativeRobot.connect(wire, wait_for_startup=True, clock=clock) as robot:
            self.assertEqual(wire.events[0], "recv")
            self.assertEqual(robot.read_sensors(), expected)

        with self.assertRaises(ConnectionError):
            robot.read_sensors()
        robot.close()
        self.assertEqual(wire.close_calls, 1)

    def test_reads_only_advertised_topics_and_preserves_zero(self):
        for kwargs, selector, expected in (
            ({"encoders": lambda: (1, 0, 180)}, ENCODERS, (0.0, math.pi, None)),
            ({"range_value": lambda: (1, None)}, RANGE, (None, None, None)),
        ):
            with self.subTest(selector=selector):
                wire = DeviceWire(**kwargs)
                with NativeRobot.connect(wire, clock=lambda: 2.0) as robot:
                    self.assertEqual(robot.read_sensors(), SensorSample(*expected, 2.0, "host_receipt"))
                self.assertEqual(wire.exchanges, [(link.HELLO, b""), (link.READ_STATE, selector)])

    def test_reports_absent_sensor_capabilities_without_sending_a_read(self):
        for battery in (None, lambda: (1, 50)):
            with self.subTest(battery_advertised=battery is not None):
                wire = DeviceWire(battery=battery)
                with NativeRobot.connect(wire) as robot:
                    with self.assertRaisesRegex(NotImplementedError, "no supported sensors"):
                        robot.read_sensors()
                    self.assertEqual(wire.close_calls, 0)
                self.assertEqual(wire.exchanges, [(link.HELLO, b"")])
                self.assertEqual(wire.close_calls, 1)

    def test_retires_wire_after_invalid_sensor_reply_or_eof(self):
        for invalid, error in ((True, ValueError), (False, ConnectionError)):
            with self.subTest(invalid=invalid):
                def override(request, reply):
                    operation, token, sequence, payload = request
                    if payload == RANGE:
                        if invalid:
                            return link.encode(operation | link.REPLY, token, sequence, b"\x01")
                        return None
                    return reply

                wire = DeviceWire(encoders=lambda: (1, 1, 2), range_value=lambda: (2, 100), override=override)
                robot = NativeRobot.connect(wire, clock=lambda: self.fail("invalid sample has no timestamp"))
                with self.assertRaises(error):
                    robot.read_sensors()
                with self.assertRaises(ConnectionError):
                    robot.read_sensors()
                self.assertEqual(wire.exchanges, [
                    (link.HELLO, b""), (link.READ_STATE, ENCODERS), (link.READ_STATE, RANGE),
                ])
                self.assertEqual(wire.close_calls, 1)

    def test_closes_wire_when_startup_marker_or_hello_reply_is_missing(self):
        for wait, exchanges in ((True, []), (False, [(link.HELLO, b"")])):
            with self.subTest(wait_for_startup=wait):
                wire = DeviceWire(override=lambda *_: None)
                with self.assertRaises(ConnectionError):
                    NativeRobot.connect(wire, wait_for_startup=wait)
                self.assertEqual(wire.exchanges, exchanges)
                self.assertEqual(wire.close_calls, 1)
