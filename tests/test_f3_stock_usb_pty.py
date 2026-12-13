"""Exercise the stock USB entry points on a synthetic POSIX serial peer."""

from concurrent.futures import ThreadPoolExecutor
import importlib.util
import json
import math
import os
from pathlib import Path
import select
import subprocess
import sys
from time import monotonic
import unittest

from openmbot import Robot, StockRobot
from openmbot.f3 import _encode


ONLINE = bytes.fromhex("f3 f6 03 00 0d 00 01 0e f4")
VERSION_SCRIPT = b"cyberpi.get_firmware_version()"
SENSOR_SCRIPT = b"(mbot2.EM_get_angle(1),mbot2.EM_get_angle(2),mbuild.ultrasonic2.get(1))"
QUAD_GRAY_SCRIPT = (
    b'(mbuild.quad_rgb_sensor.get_gray("L2",1),mbuild.quad_rgb_sensor.get_gray("L1",1),'
    b'mbuild.quad_rgb_sensor.get_gray("R1",1),mbuild.quad_rgb_sensor.get_gray("R2",1))'
)


def reply(index, literal):
    return _encode(b"\x28\x00" + index + b"\x00\x00{'ret': " + literal + b"}")


@unittest.skipUnless(os.name == "posix", "requires a POSIX pseudoterminal")
class StockUsbPtyTests(unittest.TestCase):
    def test_cli_reads_version_and_sensors_through_pyserial(self):
        self._read_version_and_sensors()

    def test_cli_retries_readiness_after_an_unanswered_probe(self):
        self._read_version_and_sensors(retry_startup=True)

    def test_quad_rgb_cli_checks_all_four_channels(self):
        cases = (
            (b"(0, 12.5, 65, 100)", None),
            (b"None", "F3 Quad RGB reply must contain four gray values"),
            (b"(0, 12.5, 101, 100)", "F3 Quad RGB gray values must be numeric and within 0 to 100"),
            (b"(0, True, 65, 100)", "F3 Quad RGB gray values must be numeric and within 0 to 100"),
        )
        for literal, error in cases:
            with self.subTest(literal=literal):
                master, device = self._open_terminal()
                with self._launch_cli(device, "--stock-quad-rgb") as process:
                    deadline = monotonic() + 4.0
                    try:
                        self.assertEqual(self._receive(master, len(ONLINE), deadline), ONLINE)
                        ready = self._request(master, b"1", deadline)
                        master.write(reply(ready, b"1"))
                        version = self._request(master, VERSION_SCRIPT, deadline)
                        master.write(reply(version, b"'44.01.013'"))
                        gray = self._request(master, QUAD_GRAY_SCRIPT, deadline)
                        self.assertEqual(len({ready, version, gray}), 3)
                        master.write(reply(version, b"None") + reply(gray, literal))
                        stdout, stderr = process.communicate(timeout=max(0.0, deadline - monotonic()))
                    finally:
                        if process.poll() is None:
                            process.kill()

                if error is None:
                    self.assertEqual(process.returncode, 0, stderr)
                    self.assertEqual(json.loads(stdout), {
                        "firmware_version": "44.01.013",
                        "quad_rgb_gray": {"L2": 0, "L1": 12.5, "R1": 65, "R2": 100},
                    })
                else:
                    self.assertEqual(process.returncode, 1, stderr)
                    self.assertEqual(stdout, "")
                    self.assertEqual(stderr, f"Stock USB read failed: {error}\n")
                readable, _, _ = select.select([master], [], [], 0)
                self.assertFalse(readable, "host sent an unexpected serial write before exiting")

    def test_cli_rejects_an_unexpected_readiness_value(self):
        master, device = self._open_terminal()
        with self._launch_cli(device) as process:
            deadline = monotonic() + 4.0
            try:
                self.assertEqual(self._receive(master, len(ONLINE), deadline), ONLINE)
                ready_index = self._request(master, b"1", deadline)
                master.write(reply(ready_index, b"0"))

                stdout, stderr = process.communicate(timeout=max(0.0, deadline - monotonic()))
                self.assertEqual(process.returncode, 1, stderr)
                self.assertEqual(stdout, "")
                self.assertEqual(
                    stderr, "Stock USB read failed: F3 readiness probe returned an unexpected value\n",
                )
                readable, _, _ = select.select([master], [], [], 0)
                self.assertFalse(readable, "host sent an unexpected serial write after rejecting readiness")
            finally:
                if process.poll() is None:
                    process.kill()

    def test_sdk_pty_hangup_during_read_and_explicit_reconnect(self):
        first, first_device = self._open_terminal()
        second, second_device = self._open_terminal()
        sim = Robot()
        sim.command_velocity(0.2, 0.0, 0.25)
        sim.advance(0.125)
        deadline = monotonic() + 4.0

        with ThreadPoolExecutor(max_workers=1) as pool:
            connected = pool.submit(
                StockRobot.connect_usb, first_device, request_id=1, timeout_s=1.0, startup_timeout_s=1.0,
            )
            self.assertEqual(self._receive(first, len(ONLINE), deadline), ONLINE)
            first_ready = self._request(first, b"1", deadline)
            first.write(reply(first_ready, b"1"))
            with connected.result(timeout=2.0) as disconnected:
                reading = pool.submit(disconnected.read_sensors)
                old_index = self._request(first, SENSOR_SCRIPT, deadline)
                old_reply = reply(old_index, b"(1, -2, 25)")
                first.close()
                with self.assertRaises(OSError) as error:
                    reading.result(timeout=2.0)
                self.assertNotIsInstance(error.exception, TimeoutError)
                with self.assertRaises(ConnectionError):
                    disconnected.read_sensors()

            sim.advance(0.375)
            stopped = sim.read()
            self.assertAlmostEqual(stopped.x_m, 0.05)
            self.assertEqual((stopped.left_wheel_rad_s, stopped.right_wheel_rad_s), (0.0, 0.0))
            sample = sim.read_sensors()

            connected = pool.submit(
                StockRobot.connect_usb, second_device, request_id=10, timeout_s=1.0, startup_timeout_s=1.0,
            )
            self.assertEqual(self._receive(second, len(ONLINE), deadline), ONLINE)
            second_ready = self._request(second, b"1", deadline)
            second.write(reply(second_ready, b"1"))
            with connected.result(timeout=2.0) as reconnected:
                reading = pool.submit(reconnected.read_sensors)
                index = self._request(second, SENSOR_SCRIPT, deadline)
                self.assertNotEqual(index, old_index)
                modeled_values = (
                    math.degrees(sample.left_encoder_rad),
                    -math.degrees(sample.right_encoder_rad),
                    sample.range_m * 100,
                )
                second.write(old_reply + reply(index, repr(modeled_values).encode("ascii")))
                recovered = reading.result(timeout=2.0)

        self.assertAlmostEqual(recovered.left_encoder_rad, sample.left_encoder_rad)
        self.assertAlmostEqual(recovered.right_encoder_rad, sample.right_encoder_rad)
        self.assertAlmostEqual(recovered.range_m, sample.range_m)
        self.assertEqual(recovered.clock_domain, "host_receipt")
        readable, _, _ = select.select([second], [], [], 0)
        self.assertFalse(readable, "host replayed a request after reconnecting")

    def _open_terminal(self):
        if importlib.util.find_spec("serial") is None:
            self.skipTest("optional pySerial package is unavailable")
        try:
            import pty

            master, slave = pty.openpty()
        except (ImportError, OSError) as exc:
            self.skipTest(f"could not allocate a POSIX pseudoterminal ({exc})")
        self.addCleanup(os.close, slave)
        peer = os.fdopen(master, "r+b", buffering=0)
        self.addCleanup(peer.close)
        return peer, os.ttyname(slave)

    def _receive(self, peer, count, deadline):
        data = bytearray()
        while len(data) < count:
            readable, _, _ = select.select([peer], [], [], max(0.0, deadline - monotonic()))
            self.assertTrue(readable, f"received only {data.hex()} while waiting for {count} bytes")
            chunk = peer.read(count - len(data))
            self.assertTrue(chunk, "serial peer reached end of stream")
            data.extend(chunk)
        return bytes(data)

    def _request(self, peer, script, deadline):
        header = self._receive(peer, 4, deadline)
        body_length = len(script) + 6
        self.assertEqual(header[2:4], body_length.to_bytes(2, "little"))
        tail = self._receive(peer, body_length + 2, deadline)
        index = tail[2:4]
        body = b"\x28\x01" + index + len(script).to_bytes(2, "little") + script
        self.assertEqual(header + tail, _encode(body))
        return index

    def _launch_cli(self, device, *options):
        command = [sys.executable, "-m", "openmbot", "--stock-port", device, *options]
        return subprocess.Popen(
            command, cwd=Path(__file__).resolve().parents[1],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        )

    def _read_version_and_sensors(self, *, retry_startup=False):
        master, device = self._open_terminal()
        options = ["--boot-wait", "0.01"]
        if retry_startup:
            options.extend(["--timeout", "0.20", "--startup-timeout", "1.5"])
        with self._launch_cli(device, *options) as process:
            deadline = monotonic() + 4.0
            try:
                self.assertEqual(self._receive(master, len(ONLINE), deadline), ONLINE)
                ready_index = self._request(master, b"1", deadline)
                indices = [ready_index]
                if retry_startup:
                    self.assertEqual(self._receive(master, len(ONLINE), deadline), ONLINE)
                    retry_index = self._request(master, b"1", deadline)
                    master.write(reply(ready_index, b"0") + reply(retry_index, b"1"))
                    indices.append(retry_index)
                    ready_index = retry_index
                else:
                    master.write(reply(ready_index, b"1"))

                version_index = self._request(master, VERSION_SCRIPT, deadline)
                version_reply = reply(version_index, b"'44.01.011'")
                master.write(reply(ready_index, b"'00.00.000'") + version_reply[:10])
                readable, _, _ = select.select([master], [], [], 0.02)
                self.assertFalse(readable, "host wrote before receiving the complete version reply")
                master.write(version_reply[10:])

                sensor_index = self._request(master, SENSOR_SCRIPT, deadline)
                indices.extend((version_index, sensor_index))
                self.assertEqual(len(indices), len(set(indices)))
                master.write(reply(sensor_index, b"(90, -180, 42.5)"))

                stdout, stderr = process.communicate(timeout=max(0.0, deadline - monotonic()))
                self.assertEqual(process.returncode, 0, stderr)
                readable, _, _ = select.select([master], [], [], 0)
                self.assertFalse(readable, "host sent an unexpected serial write before exiting")
            finally:
                if process.poll() is None:
                    process.kill()

        report = json.loads(stdout)
        self.assertEqual(report["firmware_version"], "44.01.011")
        sample = report["sensors"]
        self.assertAlmostEqual(sample["left_encoder_rad"], math.pi / 2)
        self.assertAlmostEqual(sample["right_encoder_rad"], math.pi)
        self.assertAlmostEqual(sample["range_m"], 0.425)
        self.assertTrue(math.isfinite(sample["timestamp_s"]))
        self.assertEqual(sample["clock_domain"], "host_receipt")
