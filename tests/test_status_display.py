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
