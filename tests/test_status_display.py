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


if __name__ == "__main__":
    unittest.main()
