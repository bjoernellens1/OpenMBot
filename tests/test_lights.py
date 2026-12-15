import importlib.util
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class FakeCore:
    def __init__(self, modules=None):
        self.calls = []
        self._modules = {} if modules is None else modules
        # Robot-state reads used by the character layer (defaults: everything calm).
        self.driving = False
        self.yaw = 0.0
        self.rng = None
        self.battery_mv = None

    def modules(self):
        return dict(self._modules)

    def status(self):
        return {"driving": self.driving}

    def odometry(self):
        estimate = (0.0, 0.0, 0.0, 0.0, self.yaw)  # (x, y, yaw, v, w)
        return {"fused": estimate, "wheel_only": estimate}

    def sonar(self):
        validity = "fresh" if self.rng is not None else "no_echo"
        return (self.rng, 0, 0, validity, None)

    def battery(self):
        return (self.battery_mv, 0, 0, "fresh")

    def sonar_eyes(self, levels, block=1):
        self.calls.append(("eyes", levels, block))
        return True

    def color_light(self, mode, block=1, model=0x6320, rgb=False):
        self.calls.append(("color", mode, block, model))
        return True


def robot_core(modules=None, **attrs):
    """A FakeCore with the given robot-state attributes set."""
    core = FakeCore(modules)
    for key, value in attrs.items():
        setattr(core, key, value)
    return core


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


EXPRESSION_NAMES = (
    "idle", "blink", "happy", "sleepy", "curious", "alert",
    "look_left", "look_right", "sad", "wink",
)


def char_state(lights):
    """A fresh behaviour state, with the lights module's fake core attached."""
    return {"stop": [False], "paused": False, "levels": None,
            "last_sent": None, "t": 0.0, "idle_since": 0.0}


class ExpressionTests(unittest.TestCase):
    def setUp(self):
        self.lights, self.core, self.thread = load({"ultrasonic": 3, "quad_color": 4})

    def test_every_expression_returns_eight_ints_0_100(self):
        times = (0.0, 0.07, 0.5, 1.6, 2.9, 4.0, 4.95, 7.0, 11.3, 30.0, 61.0)
        for name in EXPRESSION_NAMES:
            for t in times:
                frame = self.lights.expression_frame(name, t)
                self.assertEqual(len(frame), 8, (name, t))
                for value in frame:
                    self.assertIs(type(value), int, (name, t))
                    self.assertGreaterEqual(value, 0)
                    self.assertLessEqual(value, 100)

    def test_expression_names_match_the_table(self):
        self.assertEqual(sorted(self.lights._EXPRESSIONS), sorted(EXPRESSION_NAMES))
        with self.assertRaises(ValueError):
            self.lights.expression_frame("anger", 1.0)

    def test_idle_blinks_within_seven_seconds(self):
        frames = [self.lights.expression_frame("idle", t)[0]
                  for t in (i * 0.02 for i in range(int(7.0 / 0.02)))]
        self.assertLessEqual(min(frames), 5)  # a blink really closes the eyes
        self.assertLessEqual(max(frames), 35)  # calm breathing stays <= 35

    def test_idle_blink_lands_in_each_five_second_slot(self):
        # Blink windows are seeded but always inside [slot*5, slot*5+0.7].
        for slot in range(5):
            dip = min(self.lights.expression_frame("idle", slot * 5.0 + i * 0.01)[0]
                      for i in range(71))
            self.assertLessEqual(dip, 5, slot)

    def test_look_expressions_use_the_segment_table(self):
        bright_right = set(self.lights.EYE_SEGMENTS["right"])
        bright_left = set(self.lights.EYE_SEGMENTS["left"])
        frame = self.lights.expression_frame("look_left", 0.0)
        self.assertTrue(all(frame[i] > frame[j]
                            for i in bright_left for j in bright_right))
        frame = self.lights.expression_frame("look_right", 0.0)
        self.assertTrue(all(frame[i] > frame[j]
                            for i in bright_right for j in bright_left))


class CharacterBehaviourTests(unittest.TestCase):
    def setUp(self):
        self.lights, self.core, self.thread = load({"ultrasonic": 3, "quad_color": 4})

    def pick(self, core, t=10.0, idle_since=0.0):
        state = {"t": t, "idle_since": idle_since}
        return self.lights._pick_expression(core, state)

    def test_picks_expression_from_robot_state(self):
        self.assertEqual(
            self.pick(robot_core({"ultrasonic": 3}, driving=True, yaw=1.0)), "look_left")
        self.assertEqual(
            self.pick(robot_core({"ultrasonic": 3}, driving=True, yaw=-1.0)), "look_right")
        self.assertEqual(
            self.pick(robot_core({"ultrasonic": 3}, driving=True, yaw=0.0)), "happy")
        self.assertEqual(
            self.pick(robot_core({"ultrasonic": 3}, rng=0.1)), "alert")
        self.assertEqual(
            self.pick(robot_core({"ultrasonic": 3}, battery_mv=3400)), "sad")
        self.assertEqual(self.pick(robot_core({"ultrasonic": 3}), t=10.0), "idle")
        self.assertEqual(
            self.pick(robot_core({"ultrasonic": 3}), t=70.0), "sleepy")
        # Driving resets the idle timer.
        state = {"t": 70.0, "idle_since": 0.0}
        self.assertEqual(self.lights._pick_expression(
            robot_core({"ultrasonic": 3}, driving=True, yaw=0.0), state), "happy")
        self.assertEqual(state["idle_since"], 70.0)

    def test_turn_lights_the_chassis_eye_on_that_side(self):
        self.core.driving = True
        # Wire indices 0-3 are chassis right, an especially easy side to confuse from the front.
        for yaw, levels in ((1.0, (15,) * 4 + (90,) * 4), (-1.0, (90,) * 4 + (15,) * 4)):
            with self.subTest(yaw=yaw):
                self.core.yaw = yaw
                state = char_state(self.lights)
                for _ in range(25):
                    self.lights._character_tick(state, 0.05)
                self.assertEqual(self.core.calls[-1], ("eyes", levels, 3))

    def test_picks_survive_missing_sensors(self):
        class PartialCore(FakeCore):
            pass  # no status/odometry/sonar/battery at all
        self.assertEqual(self.pick(PartialCore({"ultrasonic": 3})), "idle")

    def test_smoothing_converges_to_the_target(self):
        self.core.rng = 0.1  # 'alert' = 100
        state = char_state(self.lights)
        frame = None
        for _ in range(50):  # 2.5 s at 20 Hz; well past the last double-blink dip
            frame = self.lights._character_tick(state, 0.05)
        self.assertEqual(len(frame), 8)
        for value in frame:
            self.assertGreaterEqual(value, 95)

    def test_unchanged_frames_are_not_resent(self):
        self.core.rng = 0.1
        state = char_state(self.lights)
        self.lights._character_tick(state, 0.05)
        sent = len(self.core.calls)
        self.assertEqual(sent, 1)
        self.assertEqual(self.core.calls[0][2], 3)  # discovered ultrasonic block
        # Same time and state: identical quantised frame, nothing re-sent.
        self.lights._character_tick(state, 0.0)
        self.assertEqual(len(self.core.calls), sent)
        # Change the world: the frame moves and new ones go out.
        self.core.rng = None
        for _ in range(5):
            self.lights._character_tick(state, 0.05)
        self.assertGreater(len(self.core.calls), sent)

    def test_character_on_spawns_the_loop_and_off_blanks(self):
        self.assertTrue(self.lights.character(True))
        self.assertEqual(len(self.thread.spawned), 1)
        function, args = self.thread.spawned[0]
        self.assertIs(function, self.lights._character_loop)
        state = args[0]
        self.assertFalse(state["stop"][0])
        self.assertTrue(self.lights.character(False))
        self.assertTrue(state["stop"][0])
        self.assertIsNone(self.lights._char)
        self.assertEqual(self.core.calls, [("eyes", 0, 3)])

    def test_manual_eyes_pause_until_character_true_again(self):
        self.lights.character(True)
        state = self.thread.spawned[0][1][0]
        self.lights.eyes(50)
        self.assertTrue(state["paused"])
        self.lights.eyes_play("scan")
        self.assertTrue(state["paused"])
        self.assertTrue(self.lights.character(True))
        self.assertFalse(state["paused"])
        self.assertEqual(len(self.thread.spawned), 2)  # character loop not respawned

    def test_character_off_without_running_is_safe(self):
        self.assertTrue(self.lights.character(False))
        self.assertEqual(self.core.calls, [("eyes", 0, 3)])


if __name__ == "__main__":
    unittest.main()