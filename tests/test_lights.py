import importlib.util
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class FakeCore:
    def __init__(self):
        self.calls = []

    def sonar_eyes(self, levels, block=1):
        self.calls.append(("eyes", levels, block))
        return True

    def color_light(self, mode, block=1, model=0x6320, rgb=False):
        self.calls.append(("color", mode, block, model))
        return True


def load():
    spec = importlib.util.spec_from_file_location("lights_under_test", ROOT / "firmware/core/lights.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    core = FakeCore()
    module._native = core
    return module, core


class LightsTests(unittest.TestCase):
    def setUp(self):
        self.lights, self.core = load()

    def test_eyes_level_and_levels(self):
        self.assertTrue(self.lights.eyes(50))
        self.lights.eyes([1, 2, 3, 4, 5, 6, 7, 8], block=2)
        self.lights.eyes_off()
        self.assertEqual(self.core.calls, [
            ("eyes", 50, 1), ("eyes", (1, 2, 3, 4, 5, 6, 7, 8), 2), ("eyes", 0, 1)])

    def test_eyes_rejects_bad_input(self):
        for bad in (-1, 101, 1.5, True, "5", None, (1, 2), [0] * 9, [0] * 7 + [101]):
            with self.assertRaises(ValueError, msg=repr(bad)):
                self.lights.eyes(bad)
        with self.assertRaises(ValueError):
            self.lights.eyes(5, block=0)
        self.assertEqual(self.core.calls, [])

    def test_color_light(self):
        self.lights.color_light("Red")
        self.lights.color_light(8, block=3, dual=True)
        self.lights.color_light_off(block=2)
        self.assertEqual(self.core.calls, [
            ("color", 1, 1, 0x6320), ("color", 8, 3, 0x6311), ("color", 0, 2, 0x6320)])

    def test_color_light_rejects_bad_input(self):
        for bad in ("pink", 9, -1, True, (255, 0, 0), None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                self.lights.color_light(bad)
        self.assertEqual(self.core.calls, [])


if __name__ == "__main__":
    unittest.main()
