import tempfile
import unittest
from pathlib import Path

from scripts import render_status_preview as preview


class StatusDisplayLayoutTests(unittest.TestCase):
    def test_every_state_renders_to_a_png(self):
        with tempfile.TemporaryDirectory() as out:
            paths = preview.render_all(out, scale=1)
            self.assertEqual(len(paths), len(preview.STATES))
            for path in paths:
                self.assertTrue(Path(path).read_bytes().startswith(b"\x89PNG"))

    def test_mode_precedence_and_banner_colours(self):
        module = preview.load_status_display()
        cases = [
            ({"maintenance": True, "driving": True}, "MAINT", module.BLUE),
            ({"driving": True, "owner": 3}, "DRIVE", module.GREEN),
            ({"owner": 1}, "ARMED", module.AMBER),
            ({"stop": 4}, "FAULT", module.RED),
            ({"stop": 2}, "STOP", module.GREY),
            ({}, "IDLE", module.GREY),
        ]
        for state, word, colour in cases:
            with self.subTest(state=state):
                self.assertEqual(module.mode_of(state)[:2], (word, colour))
        self.assertEqual(module.mode_of({"stop": 4})[2], "STALLED")

    def test_banner_pixels_use_the_state_colour(self):
        module = preview.load_status_display()
        canvas = module.Canvas()
        module.render(canvas, {"driving": True, "owner": 3})
        # corner pixel of the banner, stored little-endian
        self.assertEqual((canvas.buffer[1] << 8) | canvas.buffer[0], module.GREEN)

    def test_missing_sources_do_not_raise(self):
        module = preview.load_status_display()
        self.assertIsInstance(module.collect(), dict)  # no native_core on the host


class FakeI2c:
    def __init__(self):
        self.regs = {}
        self.writes = []

    def readfrom_mem(self, addr, reg, n):
        return bytes([self.regs.get((addr, reg), 0xFF if reg in (0x12, 0x13, 0x04, 0x05) else 0)])

    def writeto_mem(self, addr, reg, data):
        self.regs[(addr, reg)] = data[0]
        self.writes.append((addr, reg, data[0]))


class StatusLedTests(unittest.TestCase):
    LCD = (1 << 4) | (1 << 5) | (1 << 7)  # P1_4, P1_5, P1_7

    def setUp(self):
        self.m = preview.load_status_display()
        self.i2c = FakeI2c()
        # LCD already configured: GPIO mode (LED-mode bit set), outputs, backlight/reset high.
        self.i2c.regs[(0x58, 0x13)] = 0xFF
        self.i2c.regs[(0x58, 0x05)] = 0xFF & ~self.LCD
        self.i2c.regs[(0x58, 0x03)] = self.LCD

    def test_init_never_touches_lcd_pins(self):
        self.m.Leds(self.i2c)
        self.assertEqual(self.i2c.regs[(0x58, 0x13)] & self.LCD, self.LCD)  # still GPIO mode
        self.assertEqual(self.i2c.regs[(0x58, 0x05)] & self.LCD, 0)         # still outputs
        self.assertEqual(self.i2c.regs[(0x58, 0x13)], 0xFF & ~0x4F)         # rail LED mode, ch 8-11, 14
        self.assertEqual(self.i2c.regs[(0x58, 0x12)], 0x00)
        for addr, reg, _ in self.i2c.writes:
            if addr == 0x58:
                self.assertNotIn(reg, (0x03, 0x2C, 0x2D, 0x2F))
        self.assertEqual(self.i2c.regs[(0x58, 0x03)], self.LCD)
        self.assertEqual((self.i2c.regs[(0x5B, 0x02)], self.i2c.regs[(0x5B, 0x03)]), (0xFF, 0xFF))

    def lit(self):
        out = self.i2c.regs[(0x5B, 0x02)] | (self.i2c.regs[(0x5B, 0x03)] << 8)
        return {c for c in range(16) if not out & (1 << c)}

    def test_colours_per_mode(self):
        leds = self.m.Leds(self.i2c)
        r = {i: d[0] for i, d in self.m._DIE.items()}
        g = {i: d[1] for i, d in self.m._DIE.items()}
        b = {i: d[2] for i, d in self.m._DIE.items()}
        for word, want in (
            ("DRIVE", set(g.values())), ("ARMED", set(r.values()) | set(g.values())),
            ("FAULT", set(r.values())), ("MAINT", set(b.values())),
            ("STOP", {2, 3, 4}), ("IDLE", {2, 3, 4}),
        ):
            with self.subTest(word=word):
                leds.show(word)
                self.assertEqual(self.lit(), want)

    def test_no_writes_when_unchanged_and_off(self):
        leds = self.m.Leds(self.i2c)
        leds.show("DRIVE")
        n = len(self.i2c.writes)
        leds.show("DRIVE")
        self.assertEqual(len(self.i2c.writes), n)
        leds.off()
        self.assertEqual(self.lit(), set())
        leds.show("FAULT")  # ignored after off
        self.assertEqual(self.lit(), set())


if __name__ == "__main__":
    unittest.main()


class CarLightTests(unittest.TestCase):
    def test_cruise_brake_reverse(self):
        m = preview.load_status_display()
        lights, t, pos, seen = m.CarLights(), [0], [0.0], []
        for rate, driving in [(3, True)] * 4 + [(0, False)] * 12 + [(-3, True)] * 3:
            t[0] += 100000
            pos[0] += rate * 0.1
            sample = (pos[0], t[0], 0, "fresh")
            seen.append(lights.update((sample, sample), driving, 100))
        self.assertEqual(seen[2], "CRUISE")
        self.assertEqual(seen[4], "BRAKE")
        self.assertIsNone(seen[14])
        self.assertEqual(seen[-1], "REVERSE")
        self.assertEqual(m.led_sink_channels("BRAKE"), m.led_sink_channels("FAULT"))


class NativeLedPathTests(unittest.TestCase):
    class Native:
        def __init__(self, owner_app=False):
            self.calls = []
            self.owner_app = owner_app

        def leds(self, colours, app=False):
            self.calls.append(("leds", colours, app))
            return app == self.owner_app

        def leds_off(self, app=False):
            self.calls.append(("off", app))
            return True

        def lcd_pins(self, set_mask, clear_mask):
            self.calls.append(("pins", set_mask, clear_mask))
            return True

    def test_mode_rgb_mapping(self):
        m = preview.load_status_display()
        self.assertEqual(m.led_rgb("ARMED"), (255, 150, 0) * 5)
        self.assertEqual(m.led_rgb("BRAKE"), (255, 0, 0) * 5)
        self.assertEqual(m.led_rgb("CRUISE"), (96, 0, 0) * 5)
        self.assertEqual(m.led_rgb("REVERSE"),
                         (96, 0, 0) + (0, 0, 0) + (255, 255, 255) + (0, 0, 0) + (96, 0, 0))
        self.assertEqual(m.led_rgb("IDLE")[6:9], (255, 255, 255))
        self.assertEqual(sum(m.led_rgb("IDLE")), 765)
        self.assertEqual(m.led_rgb("nonsense"), (0,) * 15)

    def test_native_path_selected_only_with_both_functions(self):
        import sys
        import types
        m = preview.load_status_display()
        saved = sys.modules.pop("native_core", None)
        try:
            self.assertIsNone(m.native_board_io())  # no native_core (host/QEMU)
            core = types.ModuleType("native_core")
            sys.modules["native_core"] = core
            self.assertIsNone(m.native_board_io())  # older image
            core.leds = lambda *a: True
            self.assertIsNone(m.native_board_io())  # still lacks lcd_pins
            core.lcd_pins = lambda *a: True
            self.assertIs(m.native_board_io(), core)
            self.assertIsInstance(m.make_leds(None), m.NativeLeds)
            del core.leds
            self.assertRaises(AttributeError, m.make_leds, None)  # fallback needs an Lcd bus
        finally:
            sys.modules.pop("native_core", None)
            if saved is not None:
                sys.modules["native_core"] = saved

    def test_native_leds_yield_to_app_and_repaint(self):
        m = preview.load_status_display()
        native = self.Native(owner_app=True)
        leds = m.NativeLeds(native)
        leds.show("DRIVE")  # refused while the app owns them
        native.owner_app = False
        leds.show("DRIVE")  # same word is re-sent so the bar repaints after release
        self.assertEqual([c[0] for c in native.calls], ["leds", "leds"])
        self.assertTrue(all(c[2] is False for c in native.calls))
        leds.off()
        leds.show("FAULT")
        self.assertEqual(native.calls[-1], ("off", False))


class LedFrameTests(unittest.TestCase):
    """led_frame(): one test per table row, plus the battery overlay. No hardware."""

    def setUp(self):
        self.m = preview.load_status_display()
        self.net = {"ip": "10.0.0.5"}  # Wi-Fi up: skips the no-wifi rows

    def lit(self, n, colour):
        """Expected flat frame: all dark except LED `n` (1-based) in `colour`."""
        out = []
        for index in range(1, 6):
            out.extend(colour if index == n else (0, 0, 0))
        return tuple(out)

    def frame(self, st, car=None, t=0, booting=False):
        return self.m.led_frame(st, car, t, booting)

    def test_booting_white_sweep(self):
        white = (255, 255, 255)
        for t, led in ((0, 1), (150, 2), (300, 3), (450, 4), (600, 5), (900, 1), (1050, 2)):
            with self.subTest(t=t):
                self.assertEqual(self.frame({}, booting=True, t=t), self.lit(led, white))
        # sweep step 5 lights nothing, then it wraps
        self.assertEqual(self.frame({}, booting=True, t=750), (0,) * 15)
        # without booting there is no sweep (t=900, no Wi-Fi: 1 Hz blue in the off-phase)
        self.assertEqual(self.frame({}, t=900), (0,) * 15)
        self.assertEqual(self.frame({"maintenance": True}, booting=True, t=0),
                         self.lit(1, (255, 255, 255)))  # booting wins over everything

    def test_maintenance_purple_chase(self):
        purple = (160, 0, 255)
        for t, led in ((0, 1), (120, 2), (240, 3), (360, 4), (480, 5), (600, 4), (720, 3), (840, 2), (960, 1)):
            with self.subTest(t=t):
                self.assertEqual(self.frame({"maintenance": True}, t=t), self.lit(led, purple))

    def test_fault_red_blink_with_white_reason_led(self):
        red, white = (255, 0, 0), (255, 255, 255)
        for stop, led in ((3, 3), (4, 2), (8, 5)):  # encoder / stalled / watchdog(other)
            on = [red] * 5
            on[led - 1] = white
            want = tuple(c for colour in on for c in colour)
            with self.subTest(stop=stop, on=True):
                self.assertEqual(self.frame({"stop": stop}, t=0), want)
                self.assertEqual(self.frame({"stop": stop}, t=250), want)  # 4 Hz: (t//125) % 2 == 0
            with self.subTest(stop=stop, off=True):
                self.assertEqual(self.frame({"stop": stop}, t=125), (0,) * 15)
                self.assertEqual(self.frame({"stop": stop}, t=375), (0,) * 15)
        # fault outranks car lights and maintenance
        self.assertNotEqual(self.frame({"stop": 4}, car="BRAKE", t=0), red * 15)
        self.assertNotEqual(self.frame({"stop": 4, "maintenance": True}, t=0), red * 15)
        frame = self.frame({"stop": 4}, t=0)
        self.assertEqual(frame[3:6], white)  # WHEEL_STALLED=4 -> LED 2 is the white reason LED

    def test_brake_row(self):
        self.assertEqual(self.frame(dict(self.net), car="BRAKE", t=5000), (255, 0, 0) * 5)

    def test_reverse_row(self):
        dim = (60, 0, 0)
        self.assertEqual(self.frame(dict(self.net), car="REVERSE", t=0),
                         dim + (0, 0, 0) + (255, 255, 255) + (0, 0, 0) + dim)

    def test_cruise_row(self):
        self.assertEqual(self.frame(dict(self.net), car="CRUISE", t=0), (60, 0, 0) * 5)

    def test_armed_row(self):
        for st in ({"tcp_armed": True}, {"owner": 2}, {"owner": 2, "tcp_open": True}):
            st = dict(self.net, **st)
            with self.subTest(st=st):
                self.assertEqual(self.frame(st, t=0), (90, 55, 0) * 5)
        self.assertEqual(self.frame({"owner": 1}, t=0), (90, 55, 0) * 5)  # armed beats no-wifi rows

    def test_no_wifi_grace_blue_blink(self):
        blue = (0, 0, 255)
        for t in (0, 500 * 2, 19000):
            self.assertEqual(self.frame({}, t=t), self.lit(3, blue))  # 1 Hz on-phase
        for t in (500, 1500, 19500):
            self.assertEqual(self.frame({}, t=t), (0,) * 15)  # off-phase

    def test_no_wifi_long_red_blink(self):
        red = (255, 0, 0)
        for t in (20000, 22000, 40000):
            self.assertEqual(self.frame({}, t=t), self.lit(3, red))  # 0.5 Hz on-phase
        for t in (21000, 23000):
            self.assertEqual(self.frame({}, t=t), (0,) * 15)  # off-phase

    def test_client_connected_cyan(self):
        self.assertEqual(self.frame(dict(self.net, tcp_open=True), t=0), self.lit(3, (0, 200, 200)))

    def test_ready_white_breathing(self):
        st = dict(self.net)
        for t, level in ((0, 20), (750, 60), (1500, 100), (2250, 60), (3000, 20), (3750, 60)):
            with self.subTest(t=t):
                self.assertEqual(self.frame(st, t=t), self.lit(3, (level, level, level)))

    def test_low_battery_overlay(self):
        orange, off = (255, 90, 0), (0, 0, 0)

        def with_overlay(frame, on):
            leds = [tuple(frame[i:i + 3]) for i in range(0, 15, 3)]
            leds[4] = orange if on else off
            return tuple(c for colour in leds for c in colour)

        # last four rows: ready, connected, no-wifi (both) get the overlay
        self.assertEqual(self.frame(dict(self.net, battery=10), t=0),
                         with_overlay(self.frame(dict(self.net, battery=99), t=0), True))
        self.assertEqual(self.frame(dict(self.net, tcp_open=True, battery=10), t=0),
                         with_overlay(self.frame(dict(self.net, tcp_open=True, battery=99), t=0), True))
        self.assertEqual(self.frame({"battery": 10}, t=0), with_overlay(self.frame({}, t=0), True))
        self.assertEqual(self.frame({"battery": 10}, t=20000), with_overlay(self.frame({}, t=20000), True))
        # 1 Hz: dark on the off-phase
        self.assertEqual(self.frame(dict(self.net, battery=10), t=500),
                         with_overlay(self.frame(dict(self.net, battery=99), t=500), False))
        # thresholds and non-overlay rows
        self.assertEqual(self.frame(dict(self.net, battery=20), t=0), self.frame(dict(self.net, battery=99), t=0))
        self.assertEqual(self.frame(dict(self.net, battery=None), t=0), self.frame(dict(self.net), t=0))
        for car in ("BRAKE", "REVERSE", "CRUISE"):
            self.assertEqual(self.frame(dict(self.net, battery=10), car=car, t=0),
                             self.frame(dict(self.net, battery=99), car=car, t=0))
        self.assertEqual(self.frame({"tcp_armed": True, "battery": 10}, t=0), (90, 55, 0) * 5)

    def test_frame_shape(self):
        frame = self.frame(dict(self.net))
        self.assertIsInstance(frame, tuple)
        self.assertEqual(len(frame), 15)
        self.assertTrue(all(isinstance(v, int) and 0 <= v <= 255 for v in frame))


class RunLedPathTests(unittest.TestCase):
    """_run() drives the native path with led_frame() frames; the fallback keeps mode words."""

    def setUp(self):
        self.m = preview.load_status_display()

    def run_ticks(self, leds, state, stop_after):
        """Runs _run() against fake time/native_core/LCD for `stop_after` LED ticks."""
        import sys
        import types

        m, clock, slept = self.m, [0], [0]

        def sleep_ms(ms):
            clock[0] += ms
            slept[0] += 1
            if slept[0] >= stop_after:
                m._running = False

        fake_time = types.ModuleType("time")
        fake_time.ticks_ms = lambda: clock[0]
        fake_time.ticks_diff = lambda a, b: a - b
        fake_time.sleep_ms = sleep_ms
        native = types.ModuleType("native_core")
        sample = (0, 0, 0.0, "fresh")
        native.encoders = lambda: (sample, sample)
        native.status = lambda: {"driving": False}
        m.Canvas = type("FakeCanvas", (), {
            "buffer": bytearray(4),
            "clear": lambda self, *a, **k: None,
            "rect": lambda self, *a, **k: None,
            "text": lambda self, *a, **k: None,
        })
        m.Lcd = type("FakeLcd", (), {"init": lambda self: None, "flush": lambda self, buf: None})
        m.collect = lambda speed=None, wlan=None: dict(state)
        m.make_leds = lambda lcd: leds
        m._running = True
        saved = {name: sys.modules.get(name) for name in ("time", "native_core")}
        sys.modules["time"], sys.modules["native_core"] = fake_time, native
        try:
            m._run()
        finally:
            for name, module in saved.items():
                if module is not None:
                    sys.modules[name] = module
                else:
                    sys.modules.pop(name, None)

    def test_native_path_sends_led_frames(self):
        m = self.m
        import types as _types
        seen = []
        # instance attributes: plain callables, not bound methods
        native = _types.SimpleNamespace(
            leds=lambda colours, app=False: seen.append((colours, app)) or False,
            lcd_pins=lambda s, c: True,
        )
        # 20 ticks = 2000 ms: booting sweep for the first 1500 ms, then the ready breathing
        self.run_ticks(m.NativeLeds(native), {"ip": "10.0.0.5"}, stop_after=20)
        frames = [colours for colours, app in seen]
        self.assertTrue(all(app is False for _colours, app in seen))
        self.assertEqual(len(frames), 20)
        self.assertTrue(all(len(f) == 15 for f in frames))
        # booting sweep: LED 1 at t=0/100, LED 2 from t=200, sweep wraps every 6 steps
        self.assertEqual(frames[0], (255, 255, 255) + (0,) * 12)
        self.assertEqual(frames[1], frames[0])
        self.assertEqual(frames[2], (0, 0, 0) + (255, 255, 255) + (0,) * 9)
        self.assertEqual(frames[9], frames[0])  # (900 // 150) % 6 == 0 again
        # t=1400: sweep step 9 % 6 == 3 -> LED 4; t=1500: booting ends, ready breathing at level 100
        self.assertEqual(frames[14], (0,) * 9 + (255, 255, 255) + (0,) * 3)
        self.assertEqual(frames[15], (0, 0, 0) + (0, 0, 0) + (100, 100, 100) + (0,) * 6)

    def test_fallback_path_uses_mode_words(self):
        m = self.m
        words = []

        class FallbackLeds:
            def show(self, word):
                words.append(word)

            def off(self):
                pass

        # stop=2 (EXPIRED) is not a fault: the SoftI2C path still receives the mode word
        self.run_ticks(FallbackLeds(), {"ip": "10.0.0.5", "stop": 2}, stop_after=2)
        self.assertEqual(words, ["STOP", "STOP"])
