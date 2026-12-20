import importlib.util
import sys
import time
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class FakeCore:
    def __init__(self):
        self.owner = "status"
        self.bri = 100
        self.frames = []

    def leds(self, colours, app=False):
        if (self.owner == "app") != bool(app):
            return False
        assert len(colours) == 15
        self.frames.append(tuple(colours))
        return True

    def leds_owner(self, who=None):
        if who is not None:
            self.owner = who
        return self.owner

    def leds_brightness(self, value=None):
        if value is not None:
            self.bri = value
        return self.bri


def load():
    spec = importlib.util.spec_from_file_location("led_under_test", ROOT / "firmware/core/led.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    core = FakeCore()
    module._native = core
    return module, core


class LedTests(unittest.TestCase):
    def setUp(self):
        self.led, self.core = load()

    def last(self):
        return self.core.frames[-1]

    def test_on_all_and_single_claim_the_leds(self):
        self.led.on(1, 2, 3)
        self.assertEqual(self.core.owner, "app")
        self.assertEqual(self.last(), (1, 2, 3) * 5)
        self.led.on(9, 8, 7, id=2)
        self.assertEqual(self.last()[3:6], (9, 8, 7))
        self.assertEqual(self.last()[:3], (1, 2, 3))
        self.led.off(id=2)
        self.assertEqual(self.last()[3:6], (0, 0, 0))
        self.led.off()
        self.assertEqual(self.last(), (0,) * 15)

    def test_show_names_and_tuples(self):
        self.led.show("red Green  BLUE")
        self.assertEqual(self.last(), (255, 0, 0, 0, 255, 0, 0, 0, 255, 0, 0, 0, 0, 0, 0))
        self.led.show([(1, 2, 3), "white"])
        self.assertEqual(self.last()[:6], (1, 2, 3, 255, 255, 255))
        self.assertEqual(self.last()[6:], (0,) * 9)

    def test_move_rotates(self):
        self.led.show("red green blue black black")
        self.led.move()
        self.assertEqual(self.last()[3:6], (255, 0, 0))
        self.assertEqual(self.last()[:3], (0, 0, 0))
        self.led.move(-1)
        self.assertEqual(self.last()[:3], (255, 0, 0))
        self.led.move(5)
        self.assertEqual(self.last()[:3], (255, 0, 0))
        self.led.move(0)
        self.assertEqual(self.last()[:3], (255, 0, 0))

    def test_validation(self):
        bad = [
            lambda: self.led.on(256, 0, 0), lambda: self.led.on(-1, 0, 0), lambda: self.led.on(1.5, 0, 0),
            lambda: self.led.on(True, 0, 0), lambda: self.led.on(0, 0, 0, id=0),
            lambda: self.led.on(0, 0, 0, id=6), lambda: self.led.on(0, 0, 0, id="x"),
            lambda: self.led.off(id=9), lambda: self.led.show(""), lambda: self.led.show("red nope"),
            lambda: self.led.show("red " * 6), lambda: self.led.show([(1, 2)]),
            lambda: self.led.show([(1, 2, 300)]), lambda: self.led.show(5),
            lambda: self.led.set_bri(101), lambda: self.led.set_bri(-1), lambda: self.led.set_bri("5"),
            lambda: self.led.move("1"),
        ]
        for call in bad:
            with self.assertRaises(ValueError):
                call()
        self.assertEqual(self.core.frames, [])

    def test_brightness_goes_to_native(self):
        self.assertEqual(self.led.get_bri(), 100)
        self.led.set_bri(40)
        self.assertEqual(self.led.get_bri(), 40)
        self.assertEqual(self.core.bri, 40)

    def test_claim_release_handoff(self):
        self.led.claim()
        self.assertEqual(self.core.owner, "app")
        self.assertFalse(self.core.leds((9,) * 15, False))  # status display refused
        self.led.release()
        self.assertEqual(self.core.owner, "status")
        self.assertEqual(self.last(), (0,) * 15)
        self.assertTrue(self.core.leds((9,) * 15, False))

    def test_missing_native_driver(self):
        led, _ = load()
        led._native = None
        sys.modules["native_core"] = types.ModuleType("native_core")
        try:
            with self.assertRaises(OSError):
                led.on(0, 0, 0)
        finally:
            del sys.modules["native_core"]


class PresetTests(unittest.TestCase):
    def setUp(self):
        self.led, self.core = load()

    def _wait_until_idle(self, timeout=5.0):
        deadline = time.monotonic() + timeout
        while self.led.playing() is not None:
            if time.monotonic() > deadline:
                self.fail("preset did not stop in time")
            time.sleep(0.005)

    def test_preset_frame_ranges_for_every_preset(self):
        for name in self.led.PRESETS:
            for t in (0.0, 0.137, 0.5, 1.25, 2.7, 7.9, 8.5):
                frame = self.led.preset_frame(name, t)
                self.assertEqual(len(frame), 15, (name, t))
                for value in frame:
                    self.assertTrue(type(value) is int and 0 <= value <= 255, (name, t))

    def test_preset_frame_unknown_name(self):
        with self.assertRaises(ValueError):
            self.led.preset_frame("disco", 0.0)

    def test_breathe_lights_only_led3(self):
        for t in (0.0, 0.3, 1.1, 2.9):
            frame = self.led.preset_frame("breathe", t)
            for i in range(5):
                part = frame[i * 3:i * 3 + 3]
                if i == 2:
                    self.assertEqual(part[0], part[1])
                    self.assertEqual(part[1], part[2])  # white
                    self.assertTrue(20 <= part[0] <= 220)
                else:
                    self.assertEqual(part, [0, 0, 0])

    def test_police_alternates(self):
        early = self.led.preset_frame("police", 0.0)
        late = self.led.preset_frame("police", 0.2)  # past the 1/6 s half-cycle
        # t=0: LEDs 1-2 red, LEDs 4-5 blue, LED 3 off
        self.assertEqual(early[0:6], [255, 0, 0, 255, 0, 0])
        self.assertEqual(early[6:9], [0, 0, 0])
        self.assertEqual(early[9:15], [0, 0, 255, 0, 0, 255])
        # t=0.2: swapped
        self.assertEqual(late[0:6], [0, 0, 255, 0, 0, 255])
        self.assertEqual(late[6:9], [0, 0, 0])
        self.assertEqual(late[9:15], [255, 0, 0, 255, 0, 0])

    def test_play_runs_frames_and_releases(self):
        self.led.play("breathe", seconds=0.1)
        self.assertEqual(self.led.playing(), "breathe")
        self.assertEqual(self.core.owner, "app")
        self._wait_until_idle()
        self.assertIsNone(self.led.playing())
        self.assertGreater(len(self.core.frames), 0)  # native leds() was called
        self.assertEqual(self.core.owner, "status")
        self.assertEqual(self.core.frames[-1], (0,) * 15)  # release() blanked

    def test_play_replaces_previous_preset(self):
        self.led.play("rainbow")
        self.led.play("police", seconds=0.1)
        self.assertEqual(self.led.playing(), "police")
        self._wait_until_idle()
        self.assertEqual(self.core.owner, "status")

    def test_play_unknown_preset_raises(self):
        with self.assertRaises(ValueError):
            self.led.play("nope")
        self.assertIsNone(self.led.playing())
        self.assertEqual(self.core.owner, "status")

    def test_stop_releases_ownership(self):
        self.led.play("scanner", seconds=10)
        self.assertEqual(self.core.owner, "app")
        self.led.stop()
        self.assertIsNone(self.led.playing())
        self.assertEqual(self.core.owner, "status")
        self.assertEqual(self.core.frames[-1], (0,) * 15)
        self.led.stop()  # no-op when nothing runs
        self.assertIsNone(self.led.playing())


if __name__ == "__main__":
    unittest.main()
