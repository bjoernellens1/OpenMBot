import unittest
from unittest.mock import Mock, call

from openmbot import _motion_wire as motion, link
from scripts.espemu_link_standby import _utilization_window, _wake_session


class SleepProfileTests(unittest.TestCase):
    def test_idle_accumulators_wrap_on_an_awake_interval(self):
        start = {"uptime_us": 500, "light_sleep_call_us": 0, "light_sleep_calls": 0,
                 "idle_sample_overlaps_sleep": False, "idle0_us": (1 << 32) - 25, "idle1_us": 100}
        end = {**start, "uptime_us": 600, "idle0_us": 50, "idle1_us": 150}
        self.assertEqual(_utilization_window(start, end)["awake_busy_percent"], [25.0, 50.0])

    def test_idle_accumulators_retain_high_bits_on_a_long_awake_interval(self):
        start = {"uptime_us": 500, "light_sleep_call_us": 0, "light_sleep_calls": 0,
                 "idle_sample_overlaps_sleep": False, "idle0_us": 20, "idle1_us": 30,
                 "task_runtime_counter_bits": 64}
        end = {**start, "uptime_us": 500 + (1 << 33), "idle0_us": 20 + 3 * (1 << 31),
               "idle1_us": 30 + (1 << 32)}
        self.assertEqual(_utilization_window(start, end)["awake_busy_percent"], [25.0, 50.0])

    def test_never_uses_idle_readings_from_around_sleep(self):
        start = {"uptime_us": 500, "light_sleep_call_us": 110, "light_sleep_calls": 3,
                 "idle_sample_overlaps_sleep": False, "idle0_us": 100, "idle1_us": 120}
        end = {**start, "uptime_us": 600}
        for before, after in (
            (start, {**end, "light_sleep_call_us": 200, "light_sleep_calls": 4}),
            (start, {**end, "idle_sample_overlaps_sleep": True}),
            ({**start, "idle_sample_overlaps_sleep": True}, end),
        ):
            with self.subTest(before=before, after=after):
                report = _utilization_window(before, after)
                self.assertTrue(report["mixed_with_sleep_call"])
                self.assertIsNone(report["awake_busy_percent"])

    def test_idle_accumulator_can_credit_time_from_outside_the_window(self):
        start = {"uptime_us": 500, "light_sleep_call_us": 0, "light_sleep_calls": 0,
                 "idle_sample_overlaps_sleep": False, "idle0_us": 100, "idle1_us": 120}
        end = {**start, "uptime_us": 600, "idle0_us": 201, "idle1_us": 170}
        report = _utilization_window(start, end)
        self.assertEqual(report["idle_counter_delta_us"], [101, 50])
        self.assertEqual(report["awake_busy_percent"], [None, 50.0])

    def test_rejects_nonadvancing_uptime(self):
        start = {"uptime_us": 500, "light_sleep_call_us": 0, "light_sleep_calls": 0}
        end = {**start, "uptime_us": 100}
        with self.assertRaisesRegex(RuntimeError, "invalid sleep profiling interval"):
            _utilization_window(start, end)


class StandbySessionTests(unittest.TestCase):
    def test_wake_checks_retired_ping_and_arm_before_and_after_hello(self):
        client = Mock(session=b"previous", sequence=7, capabilities=motion.CAPABILITY)
        client.hello.return_value = "1.29.0"
        client._receive_frame.side_effect = [TimeoutError(), TimeoutError()]

        _wake_session(client, "1.29.0")

        expected = [call(link.encode(link.PING, b"previous", 8, b"retired")),
                    call(link.encode(motion.ARM, b"previous", 9))]
        self.assertEqual(client.wire.sendall.call_args_list, expected * 2)
        self.assertEqual(client._receive_frame.call_count, 2)
        client.ping.assert_called_once_with(b"fresh wake session")

    def test_wake_fails_on_a_reply_to_the_retired_session(self):
        stale = motion.ARM | link.REPLY, b"previous", 9, motion.ACK
        for stage, replies in (("before", [stale]), ("after", [TimeoutError(), stale])):
            with self.subTest(stage=stage):
                client = Mock(session=b"previous", sequence=7, capabilities=motion.CAPABILITY)
                client.hello.return_value = "1.29.0"
                client._receive_frame.side_effect = replies

                with self.assertRaisesRegex(RuntimeError, f"retired session received a reply {stage} HELLO"):
                    _wake_session(client, "1.29.0")

                client.ping.assert_not_called()
