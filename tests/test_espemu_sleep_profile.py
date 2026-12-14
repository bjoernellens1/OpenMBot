import unittest

from scripts.espemu_link_standby import _utilization_window


class SleepProfileTests(unittest.TestCase):
    def test_idle_accumulators_wrap_on_an_awake_interval(self):
        start = {"uptime_us": 500, "light_sleep_call_us": 0, "light_sleep_calls": 0,
                 "idle_sample_overlaps_sleep": False, "idle0_us": (1 << 32) - 25, "idle1_us": 100}
        end = {**start, "uptime_us": 600, "idle0_us": 50, "idle1_us": 150}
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
