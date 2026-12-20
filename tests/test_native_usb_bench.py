import unittest
from unittest.mock import Mock, patch

from scripts import native_usb_bench as bench


class NativeUsbBenchTests(unittest.TestCase):
    @patch.object(bench, "enter_maintenance", return_value=b">>> ")
    @patch.object(bench.secrets, "token_hex", side_effect=["first", "second", "third"])
    @patch.object(bench, "read_console")
    def test_only_exact_fresh_reply_counts(self, read_console, _token, _enter):
        port = Mock()
        read_console.side_effect = [
            b"print('openmbot_first')\r\n>>> ",
            b"openmbot_first\r\n>>> ",
            b"openmbot_third\r\n>>> ",
        ]
        result = bench.probe(port, 3)
        self.assertEqual((result["valid"], result["unexpected"], result["timeouts"]), (1, 2, 0))
        self.assertEqual(port.write.call_count, 3)

    @patch.object(bench, "enter_maintenance", return_value=b">>> ")
    @patch.object(bench, "read_console", return_value=b"partial reply")
    def test_timeout_stops_sending_until_the_next_reset(self, _read, _enter):
        port = Mock()
        result = bench.probe(port, 3)
        self.assertEqual((result["attempted"], result["valid"], result["timeouts"]), (1, 0, 1))
        self.assertEqual(port.write.call_count, 1)

    @patch.object(bench, "probe", side_effect=OSError)
    @patch.object(bench, "reboot")
    @patch.object(bench, "read_console", return_value=b"SoftAP up\r\n")
    def test_cleanup_reboots_after_a_probe_fails(self, _read, reboot, _probe):
        port = Mock()
        report = {"cycles": []}
        with self.assertRaises(OSError):
            bench.run_bench(port, 3, 100, report)
        reboot.assert_called_once_with(port)
        self.assertTrue(report["normal_boot"]["hotspot_reported"])
