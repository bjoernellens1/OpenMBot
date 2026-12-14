import contextlib
import io
import unittest
from unittest.mock import patch

from openmbot.f3 import _encode
from openmbot.stock_robot import StockRobot
from openmbot.virtual_serial import VirtualSerial
from scripts import stock_motor_smoke as smoke


class StockMotorSmokeTests(unittest.TestCase):
    def run_peer(self, states, pulse_reply):
        requests = []
        readings = iter(states)

        def peer(frame, port):
            body = frame[4:-2]
            if body[0] != 0x28:
                return
            script = body[6:]
            requests.append(script)
            if script == b"1":
                value = 1
            elif script == b"cyberpi.get_firmware_version()":
                value = "44.01.011"
            elif script == smoke._STATE:
                value = next(readings)
            elif script == smoke._PULSE:
                if pulse_reply is None:
                    return
                value = pulse_reply
            elif script == smoke._STOP:
                value = 1
            else:
                raise AssertionError(f"unexpected script: {script!r}")
            payload = repr({"ret": value}).encode("ascii")
            port.queue_rx(_encode(body[:4] + b"\x00\x00" + payload))

        virtual = VirtualSerial(peer)
        robot = StockRobot.connect(virtual, request_id=1, clock=virtual.monotonic)
        self.addCleanup(robot.close)
        return robot, requests

    @patch.object(smoke, "sleep")
    def test_sends_one_pulse_and_observes_stop_without_a_host_stop(self, _sleep):
        robot, requests = self.run_peer([(0, 0, 0, 0)] * 3 + [(23, -23, 0, 0)] * 3, 1)
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            smoke.run_pulse(robot)
        self.assertEqual(requests.count(smoke._PULSE), 1)
        self.assertNotIn(smoke._STOP, requests)
        self.assertIn('"forward_degrees": [23, 23]', output.getvalue())

    def test_moving_baseline_refuses_to_pulse(self):
        robot, requests = self.run_peer([(0, 0, 2, 0)] * 3, 1)
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(RuntimeError):
            smoke.run_pulse(robot)
        self.assertNotIn(smoke._PULSE, requests)

    def test_lost_pulse_reply_never_reissues_the_command(self):
        robot, requests = self.run_peer([(0, 0, 0, 0)] * 3, None)
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(TimeoutError):
            smoke.run_pulse(robot)
        self.assertEqual(requests.count(smoke._PULSE), 1)


if __name__ == "__main__":
    unittest.main()
