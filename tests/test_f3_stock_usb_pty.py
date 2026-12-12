"""Exercise the stock USB CLI on a synthetic POSIX serial peer."""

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

from openmbot.f3 import _encode


ONLINE = bytes.fromhex("f3 f6 03 00 0d 00 01 0e f4")
VERSION_SCRIPT = b"cyberpi.get_firmware_version()"
SENSOR_SCRIPT = b"(mbot2.EM_get_angle(1),mbot2.EM_get_angle(2),mbuild.ultrasonic2.get(1))"


def reply(index, literal):
    return _encode(b"\x28\x00" + index + b"\x00\x00{'ret': " + literal + b"}")


@unittest.skipUnless(os.name == "posix", "requires a POSIX pseudoterminal")
class StockUsbPtyTests(unittest.TestCase):
    def test_cli_reads_version_and_sensors_through_pyserial(self):
        self._read_version_and_sensors()

    def test_cli_retries_readiness_after_an_unanswered_probe(self):
        self._read_version_and_sensors(retry_startup=True)

    def _read_version_and_sensors(self, *, retry_startup=False):
        if importlib.util.find_spec("serial") is None:
            self.skipTest("optional pySerial package is unavailable")
        try:
            import pty

            master, slave = pty.openpty()
        except (ImportError, OSError) as exc:
            self.skipTest(f"could not allocate a POSIX pseudoterminal ({exc})")
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)

        def receive(count):
            data = bytearray()
            while len(data) < count:
                readable, _, _ = select.select([master], [], [], max(0.0, deadline - monotonic()))
                self.assertTrue(readable, f"received only {data.hex()} while waiting for {count} bytes")
                chunk = os.read(master, count - len(data))
                self.assertTrue(chunk, "serial peer reached end of stream")
                data.extend(chunk)
            return bytes(data)

        def request(script):
            header = receive(4)
            body_length = len(script) + 6
            self.assertEqual(header[2:4], body_length.to_bytes(2, "little"))
            tail = receive(body_length + 2)
            index = tail[2:4]
            body = b"\x28\x01" + index + len(script).to_bytes(2, "little") + script
            self.assertEqual(header + tail, _encode(body))
            return index

        command = [sys.executable, "-m", "openmbot", "--stock-port", os.ttyname(slave), "--boot-wait", "0.01"]
        if retry_startup:
            command.extend(["--timeout", "0.20", "--startup-timeout", "1.5"])
        with subprocess.Popen(
            command, cwd=Path(__file__).resolve().parents[1],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        ) as process:
            deadline = monotonic() + 4.0
            try:
                self.assertEqual(receive(len(ONLINE)), ONLINE)
                ready_index = request(b"1")
                indices = [ready_index]
                if retry_startup:
                    self.assertEqual(receive(len(ONLINE)), ONLINE)
                    retry_index = request(b"1")
                    os.write(master, reply(ready_index, b"0") + reply(retry_index, b"1"))
                    indices.append(retry_index)
                    ready_index = retry_index
                else:
                    os.write(master, reply(ready_index, b"1"))

                version_index = request(VERSION_SCRIPT)
                version_reply = reply(version_index, b"'44.01.011'")
                os.write(master, reply(ready_index, b"'00.00.000'") + version_reply[:10])
                readable, _, _ = select.select([master], [], [], 0.02)
                self.assertFalse(readable, "host wrote before receiving the complete version reply")
                os.write(master, version_reply[10:])

                sensor_index = request(SENSOR_SCRIPT)
                indices.extend((version_index, sensor_index))
                self.assertEqual(len(indices), len(set(indices)))
                os.write(master, reply(sensor_index, b"(90, -180, 42.5)"))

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
