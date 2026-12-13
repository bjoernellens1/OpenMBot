import unittest

from scripts.motion_example import software_examples


class MotionExampleTests(unittest.TestCase):
    def test_simulator_and_stock_fixture_read_turn_and_stop(self):
        results = software_examples()
        for backend, clock_domain in (("simulator", "simulation"), ("stock_f3_fixture", "host_receipt")):
            with self.subTest(backend=backend):
                result = results[backend]
                before = result["before"]
                after = result["after"]
                self.assertEqual((before["left_encoder_rad"], before["right_encoder_rad"]), (0.0, 0.0))
                self.assertAlmostEqual(after["left_encoder_rad"], -0.12)
                self.assertAlmostEqual(after["right_encoder_rad"], 0.12)
                self.assertAlmostEqual(before["range_m"], 1.5)
                self.assertAlmostEqual(after["range_m"], 1.503, delta=0.005)
                self.assertEqual(before["clock_domain"], clock_domain)
                self.assertEqual(after["clock_domain"], clock_domain)
                self.assertGreater(after["timestamp_s"], before["timestamp_s"])
                self.assertEqual(result["wheel_rates_at_stop_rad_s"], [0.0, 0.0])
