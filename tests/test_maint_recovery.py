import importlib.util
import pathlib
import re
import unittest

from openmbot import NativeRobot, link
from scripts import render_status_preview as preview
from test_native_robot import DeviceWire

ROOT = pathlib.Path(__file__).resolve().parents[1]
SOURCE = (ROOT / "firmware/core/native_link.c").read_text()


def wire_with(reply_body):
    wire = DeviceWire()

    def additional(operation, sequence, payload):
        if operation == link.REBOOT and not payload:
            return reply_body
        if operation == link.READ_STATE and payload == bytes((link.FLAGS_STATE,)):
            return b"\x01\x2a\x00"
        return None

    wire._device._additional_reply = additional
    return wire


def load_recover():
    spec = importlib.util.spec_from_file_location("robot_recover", ROOT / "scripts/robot_recover.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class RebootWireTests(unittest.TestCase):
    def test_encode_decode_reboot_request(self):
        frame = link.encode(link.REBOOT, bytes(range(1, 9)), 5)
        decoder = link.Decoder()
        decoded = [f for b in frame if (f := decoder.push(b)) is not None]
        self.assertEqual(decoded, [(link.REBOOT, bytes(range(1, 9)), 5, b"")])

    def test_reboot_ack_closes_session(self):
        wire = wire_with(b"\x01")
        robot = NativeRobot.connect(wire)
        robot.reboot()
        self.assertEqual(wire.exchanges[-1], (link.REBOOT, b""))
        self.assertEqual(wire.close_calls, 1)
        with self.assertRaises(ConnectionError):
            robot.reboot()

    def test_reboot_refused_while_armed(self):
        wire = wire_with(b"\x00")
        robot = NativeRobot.connect(wire)
        with self.assertRaisesRegex(RuntimeError, "refused"):
            robot.reboot()
        self.assertEqual(wire.close_calls, 1)

    def test_bad_reply_raises_and_closes(self):
        wire = wire_with(b"\x07")
        robot = NativeRobot.connect(wire)
        with self.assertRaises(ValueError):
            robot.reboot()
        self.assertEqual(wire.close_calls, 1)

    def test_status_flags(self):
        robot = NativeRobot.connect(wire_with(b"\x01"))
        self.assertEqual(robot.status_flags(), {
            "maintenance": True, "armed": False, "driving": False, "maintenance_idle_s": 42})


class RecoverScriptTests(unittest.TestCase):
    def test_usb_reset_pulses_rts_with_dtr_low(self):
        events = []

        class Port:
            def __init__(self, device, baud):
                events.append(("open", device, baud))

            def __setattr__(self, name, value):
                events.append((name, value))

            def close(self):
                events.append("close")

        load_recover().usb_hard_reset("/dev/x", serial_factory=Port, pause_s=0)
        self.assertEqual(events, [("open", "/dev/x", 115200), ("dtr", False), ("rts", True),
                                  ("rts", False), "close"])

    def test_wait_for_hello_retries_then_succeeds(self):
        module = load_recover()
        attempts = []

        def connect():
            attempts.append(1)
            if len(attempts) < 3:
                raise ConnectionRefusedError()
            return "robot"

        self.assertEqual(module.wait_for_hello(connect, pause=lambda _: None), "robot")
        self.assertEqual(len(attempts), 3)

    def test_wait_for_hello_times_out(self):
        module = load_recover()
        ticks = iter(range(0, 1000, 10))
        with self.assertRaises(TimeoutError):
            module.wait_for_hello(lambda: (_ for _ in ()).throw(OSError()), timeout_s=30,
                                  clock=lambda: next(ticks), pause=lambda _: None)


class MaintenanceDisplayTests(unittest.TestCase):
    def test_banner_shows_countdown(self):
        module = preview.load_status_display()
        self.assertEqual(module.mode_of({"maintenance": True, "maint_s": 42})[::2], ("MAINT", "EXIT 42s"))
        self.assertEqual(module.mode_of({"maintenance": True})[::2], ("MAINT", ""))


class AutoExitGuardTests(unittest.TestCase):
    @staticmethod
    def body(name):
        match = re.search(r"static void %s\(void\) \{(.*?)\n\}" % name, SOURCE, re.S)
        assert match, name
        return match.group(1)

    def test_restart_disarms_motion_first(self):
        body = self.body("restart_disarmed")
        self.assertIn("openmbot_motion_disarm(", body)
        self.assertLess(body.index("openmbot_motion_disarm("), body.index("esp_restart()"))
        self.assertEqual(SOURCE.count("esp_restart()"), 1)

    def test_idle_exit_and_reboot_use_the_disarming_restart(self):
        self.assertIn("restart_disarmed();", re.search(r"static void maintenance_idle_cb.*?\n\}", SOURCE, re.S).group(0))
        self.assertIn("restart_disarmed();", re.search(r"static void restart_timer_cb.*?\n\}", SOURCE, re.S).group(0))
        self.assertIn("MAINT_IDLE_S = 60", SOURCE)

    def test_reboot_is_tcp_only_and_needs_disarmed(self):
        match = re.search(r"operation == LINK_REBOOT.*?reboot = disarmed;", SOURCE, re.S)
        self.assertIsNotNone(match)
        self.assertIn("link->remote", match.group(0))
        self.assertIn("motion.owner == 0 && !motion.driving", match.group(0))

    def test_isr_tracks_rx_in_patch(self):
        patch = (ROOT / "firmware/core/micropython-v1.29.0-native-link.patch").read_text()
        self.assertIn("openmbot_link_note_rx(len);", patch)


if __name__ == "__main__":
    unittest.main()
