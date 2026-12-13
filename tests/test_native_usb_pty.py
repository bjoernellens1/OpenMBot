"""Verify the native SDK over a synthetic peer using real pySerial I/O."""

from concurrent.futures import ThreadPoolExecutor
import importlib.util
import os
import select
from threading import Event
from time import monotonic
import unittest
from unittest.mock import patch

from openmbot import NativeRobot, link


@unittest.skipUnless(os.name == "posix", "requires a POSIX pseudoterminal")
class NativeUsbPtyTests(unittest.TestCase):
    def test_reads_after_boot_and_reconnects_after_an_unanswered_request(self):
        if importlib.util.find_spec("serial") is None:
            self.skipTest("optional pySerial package is unavailable")
        import serial

        try:
            import pty

            master, slave = pty.openpty()
        except (ImportError, OSError) as exc:
            self.skipTest(f"could not allocate a POSIX pseudoterminal ({exc})")
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)

        opened = Event()
        ports = []
        original_open = serial.Serial.open

        def observe_open(port):
            original_open(port)
            ports.append(port)
            opened.set()

        decoder = link.Decoder()
        selector = bytes((link.RANGE_STATE,))
        ranges = iter(((100, 425), (101, 800)))
        device = link.Device((1, 28, 0), lambda: (1, 0), read_range=lambda: next(ranges))

        def receive(operation, payload):
            deadline = monotonic() + 3.0
            while monotonic() < deadline:
                readable, _, _ = select.select([master], [], [], max(0, deadline - monotonic()))
                self.assertTrue(readable, "native SDK request did not reach the peer")
                data = os.read(master, 256)
                self.assertTrue(data, "the native SDK closed the serial stream")
                requests = [frame for value in data if (frame := decoder.push(value)) is not None]
                if requests:
                    request, = requests
                    self.assertEqual((request[0], request[3]), (operation, payload))
                    return request
            self.fail("native SDK did not send a valid request before the deadline")

        def serve():
            self.assertTrue(opened.wait(timeout=3.0), "native SDK did not open the port")
            os.write(master, b"MicroPython startup noise\r\n")
            readable, _, _ = select.select([master], [], [], 0.02)
            self.assertFalse(readable, "native SDK sent HELLO before the boot marker")
            os.write(master, link.STARTUP_DELIMITERS)

            hello = receive(link.HELLO, b"")
            old_reply = device.reply(hello)
            os.write(master, old_reply)
            first = receive(link.READ_STATE, selector)
            self.assertEqual(first[2], 1)
            os.write(master, device.reply(first))
            lost = receive(link.READ_STATE, selector)
            self.assertEqual(lost[1:3], (first[1], 2))
            # Retire the host session with silence while the device is still running.

            reconnect = receive(link.HELLO, b"")
            self.assertNotEqual(reconnect[2], hello[2])
            new_reply = device.reply(reconnect)
            os.write(master, old_reply + new_reply[:5])
            readable, _, _ = select.select([master], [], [], 0.02)
            self.assertFalse(readable, "native SDK accepted an old or incomplete HELLO reply")
            os.write(master, new_reply[5:])
            recovered = receive(link.READ_STATE, selector)
            self.assertEqual(recovered[2], 1)
            self.assertNotEqual(recovered[1], first[1])
            os.write(master, device.reply(recovered))

        port_name = os.ttyname(slave)
        with (
            ThreadPoolExecutor(max_workers=1) as pool,
            patch.object(serial.Serial, "open", observe_open),
            patch("openmbot.link_client.secrets.randbits", side_effect=(1, 2)),
        ):
            peer = pool.submit(serve)
            with NativeRobot.connect_usb(port_name, timeout_s=1.0, wait_for_startup=True) as robot:
                sample = robot.read_sensors()
                self.assertEqual(sample.range_m, 0.425)
                self.assertEqual(sample.clock_domain, "host_receipt")
                with self.assertRaises(TimeoutError):
                    robot.read_sensors()
                self.assertFalse(ports[0].is_open)
                with self.assertRaises(ConnectionError):
                    robot.read_sensors()
            with NativeRobot.connect_usb(port_name, timeout_s=1.0) as robot:
                self.assertEqual(robot.read_sensors().range_m, 0.8)
            peer.result(timeout=3.0)
        self.assertEqual(len(ports), 2)
        self.assertFalse(ports[1].is_open)
