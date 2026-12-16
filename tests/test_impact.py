import unittest

from openmbot.impact import ATTITUDE_VALID, IMU_CLIPPED, WHEEL_FRESH, ImpactDetector


class TestImpactDetector(unittest.TestCase):
    def feed(self, detector, pulse, *, dt_us=11_000, scale=16384, fresh=True):
        flags = ATTITUDE_VALID | (WHEEL_FRESH if fresh else 0)
        events = []
        for i in range(24):
            x, z = pulse.get(i, (0, scale))
            event = detector.update(i * dt_us, (x, 0, z), up=(0, 0, 16384),
                                    flags=flags | (IMU_CLIPPED if x == -32768 else 0), wheel_mm_s=150)
            if event is not None:
                events.append(event)
        return events

    def test_clipped_impact_temporarily_suppresses_wheel_data(self):
        detector = ImpactDetector(16384)
        event, = self.feed(detector, {10: (-32768, 16384), 11: (7000, 16384)})
        self.assertTrue(event.clipped)
        self.assertEqual(event.onset_us, 110_000)
        self.assertEqual(event.detected_us, 132_000)
        self.assertTrue(detector.wheel_trusted(event.detected_us - 1))
        self.assertFalse(detector.wheel_trusted(event.detected_us))
        self.assertFalse(detector.wheel_trusted(event.wheel_hold_until_us - 1))
        self.assertTrue(detector.wheel_trusted(event.wheel_hold_until_us))
        detector.reset()
        self.assertTrue(detector.wheel_trusted(event.detected_us))

    def test_q14_attitude_scale_is_independent_of_accelerometer_range(self):
        peaks = []
        for scale in (4096, 16384):
            event, = self.feed(ImpactDetector(scale),
                               {10: (int(1.5 * scale), scale), 11: (-scale, scale)}, scale=scale)
            self.assertAlmostEqual(event.vertical_g, 0)
            peaks.append(event.peak_g)
        self.assertEqual(peaks[0], peaks[1])

    def test_stale_wheels_do_not_trigger_wheel_suppression(self):
        detector = ImpactDetector(8192)
        detector.update(-500_000, (0, 0, 8192), flags=WHEEL_FRESH, wheel_mm_s=150)
        event, = self.feed(detector, {10: (26_000, 8192), 11: (7000, 8192)}, scale=8192, fresh=False)
        self.assertIsNone(event.wheel_hold_until_us)
        self.assertTrue(detector.wheel_trusted(event.detected_us))

    def test_single_sample_and_vertical_shocks_are_rejected(self):
        self.assertEqual(self.feed(ImpactDetector(16384), {10: (26000, 16384)}), [])
        self.assertEqual(self.feed(ImpactDetector(4096),
                                   {10: (9000, 14000), 11: (7000, 17000)}, scale=4096), [])

    def test_gaps_and_out_of_order_samples_do_not_confirm_a_pulse(self):
        detector = ImpactDetector(16384)
        base = {"up": (0, 0, 16384), "flags": ATTITUDE_VALID | WHEEL_FRESH, "wheel_mm_s": 150}
        for t, x in ((0, 0), (12_000, 27000), (10_000, 12000), (400_000, 12000), (415_000, 0)):
            self.assertIsNone(detector.update(t, (x, 0, 16384), **base))

    def test_aligned_audio_corroborates_only_an_imu_impact(self):
        for onset_us, uncertainty_us, expected in (
                (116_000, 8000, True), (152_000, 0, False), (35_000, 20_000, False)):
            with self.subTest(onset=onset_us):
                detector = ImpactDetector(16384)
                detector.observe_audio(onset_us, uncertainty_us)
                event, = self.feed(detector, {10: (26000, 16384), 11: (7500, 16384)})
                self.assertEqual(event.audio_confirmed, expected)
        detector = ImpactDetector(16384)
        with self.assertRaises(ValueError):
            detector.observe_audio(110_000, 21_000)
        detector.observe_audio(110_000, 3000)
        self.assertEqual(self.feed(detector, {}), [])
