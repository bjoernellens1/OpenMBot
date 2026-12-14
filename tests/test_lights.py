import importlib.util
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class FakeCore:
    def __init__(self, modules=None):
        self.calls = []
        self._modules = {} if modules is None else modules

    def modules(self):
        return dict(self._modules)

    def sonar_eyes(self, levels, block=1):
        self.calls.append(("eyes", levels, block))
        return True

    def color_light(self, mode, block=1, model=0x6320, rgb=False):
        self.calls.append(("color", mode, block, model))
        return True


class FakeThread:
    """Stands in for _thread: records what eyes_play would spawn."""

    def __init__(self):
        self.spawned = []

    def start_new_thread(self, function, args):
        self.spawned.append((function, args))
        return len(self.spawned)


def load(modules=None):
    spec = importlib.util.spec_from_file_location("lights_under_test", ROOT / "firmware/core/lights.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    core = FakeCore(modules)
    module._native = core
    thread = FakeThread()
    module._thread = thread
    return module, core, thread


def first_levels(module, preset):
    """Run one preset generator to its first yielded frame."""
    delay, levels = next(module._PRESETS[preset]())
    return delay, list(levels)


class LightsTests(unittest.TestCase):
    def setUp(self):
        # The robot's measured chain: ultrasonic on block 3, quad colour on block 4.
        self.lights, self.core, self.thread = load({"ultrasonic": 3, "quad_color": 4})

    def test_eyes_level_and_levels(self):
        self.assertTrue(self.lights.eyes(50))
        self.lights.eyes([1, 2, 3, 4, 5, 6, 7, 8], block=2)
        self.lights.eyes_off()
        self.assertEqual(self.core.calls, [
            ("eyes", 50, 3), ("eyes", (1, 2, 3, 4, 5, 6, 7, 8), 2), ("eyes", 0, 3)])

    def test_default_block_falls_back_to_one_without_modules(self):
        lights, core, _ = load()
        lights.eyes(10)
        lights.color_light("red")
        self.assertEqual(core.calls, [("eyes", 10, 1), ("color", 1, 1, 0x6320)])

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
            ("color", 1, 4, 0x6320), ("color", 8, 3, 0x6311), ("color", 0, 2, 0x6320)])

    def test_color_light_rejects_bad_input(self):
        for bad in ("pink", 9, -1, True, (255, 0, 0), None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                self.lights.color_light(bad)
        self.assertEqual(self.core.calls, [])


class EyesPresetTests(unittest.TestCase):
    def setUp(self):
        self.lights, self.core, self.thread = load({"ultrasonic": 3, "quad_color": 4})

    def test_blink_first_frame(self):
        delay, levels = first_levels(self.lights, "blink")
        self.assertEqual(levels, [100] * 8)
        self.assertLessEqual(delay, 3000)

    def test_look_presets_are_mirror_images(self):
        _, left = first_levels(self.lights, "look_left")
        _, right = first_levels(self.lights, "look_right")
        self.assertEqual(left, [100, 100, 100, 100, 10, 10, 10, 10])
        self.assertEqual(right, [10, 10, 10, 10, 100, 100, 100, 100])

    def test_breathe_ramps_from_five(self):
        _, first = first_levels(self.lights, "breathe")
        self.assertEqual(first, [5] * 8)
        preset = self.lights._gen_breathe()
        next(preset)
        _, second = next(preset)
        self.assertEqual(second, [6] * 8)

    def test_scan_moves_one_bright_led(self):
        _, first = first_levels(self.lights, "scan")
        self.assertEqual(first, [100, 10, 10, 10, 10, 10, 10, 10])
        preset = self.lights._gen_scan()
        next(preset)
        _, second = next(preset)
        self.assertEqual(second, [10, 100, 10, 10, 10, 10, 10, 10])

    def test_eyes_play_spawns_the_preset_thread(self):
        self.assertTrue(self.lights.eyes_play("scan"))
        self.assertEqual(len(self.thread.spawned), 1)
        function, args = self.thread.spawned[0]
        self.assertIs(function, self.lights._run_preset)
        self.assertEqual(args[0], "scan")
        self.assertIsNone(args[1])
        self.assertEqual(self.lights._player, args[2])

    def test_eyes_play_seconds_and_unknown_name(self):
        self.lights.eyes_play("blink", seconds=2)
        self.assertEqual(self.thread.spawned[0][1][1], 2)
        for bad in ("flash", "", None, 3):
            with self.assertRaises(ValueError, msg=repr(bad)):
                self.lights.eyes_play(bad)
        for bad_seconds in (0, -1, "2"):
            with self.assertRaises(ValueError, msg=repr(bad_seconds)):
                self.lights.eyes_play("blink", seconds=bad_seconds)
        self.assertEqual(len(self.thread.spawned), 1)

    def test_eyes_stop_sets_the_flag_and_blanks(self):
        self.lights.eyes_play("breathe")
        stop = self.thread.spawned[0][1][2]
        self.lights.eyes_stop()
        self.assertTrue(stop[0])
        self.assertIsNone(self.lights._player)
        self.assertEqual(self.core.calls[-1], ("eyes", 0, 3))

    def test_eyes_stop_without_player_still_blanks(self):
        self.lights.eyes_stop()
        self.assertEqual(self.core.calls, [("eyes", 0, 3)])


if __name__ == "__main__":
    unittest.main()