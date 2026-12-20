"""Render the CyberPi status display layout on the host to PNG files (no device, no new dependencies).

Runs firmware/core/status_display.py unchanged against a small `framebuf` stand-in. For real glyphs
it reads MicroPython's 8x8 font from a MicroPython source tree (--mpy-source, or the
OPENMBOT_MICROPYTHON_SOURCE environment variable); without one, text is drawn as solid blocks.
"""

import argparse
import importlib.util
import os
import re
import struct
import sys
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT = "/tmp/claude-1000/s/936340378727/scratchpad/display-preview"
FONT_HEADER = "extmod/font_petme128_8x8.h"
DEFAULT_SOURCES = ("/tmp/claude-1000/s/936340378727/scratchpad/hw-build/source",)

RGB565 = 1
MONO_HLSB = 3


def load_font(source=None):
    candidates = [source or os.environ.get("OPENMBOT_MICROPYTHON_SOURCE"), *DEFAULT_SOURCES]
    for base in candidates:
        if base and (Path(base) / FONT_HEADER).is_file():
            text = (Path(base) / FONT_HEADER).read_text()
            body = text[text.index("{"):text.rindex("}")]
            values = [int(v, 16) for v in re.findall(r"0x[0-9a-fA-F]{2}", body)]
            return [values[i:i + 8] for i in range(0, len(values) - 7, 8)]
    return None


class FrameBuffer:
    """The subset of MicroPython's framebuf.FrameBuffer that status_display uses."""

    font = None

    def __init__(self, buffer, width, height, fmt):
        self.buffer, self.width, self.height, self.fmt = buffer, width, height, fmt
        self.stride = (width + 7) // 8

    def _set(self, x, y, color):
        if not (0 <= x < self.width and 0 <= y < self.height):
            return
        if self.fmt == RGB565:
            i = 2 * (y * self.width + x)
            self.buffer[i], self.buffer[i + 1] = color & 0xFF, color >> 8
        else:
            i = y * self.stride + x // 8
            mask = 0x80 >> (x % 8)
            self.buffer[i] = (self.buffer[i] | mask) if color else (self.buffer[i] & ~mask)

    def fill(self, color):
        self.fill_rect(0, 0, self.width, self.height, color)

    def fill_rect(self, x, y, w, h, color):
        for yy in range(max(y, 0), min(y + h, self.height)):
            for xx in range(max(x, 0), min(x + w, self.width)):
                self._set(xx, yy, color)

    def text(self, s, x, y, color=1):
        for ch in s:
            code = ord(ch)
            glyph = self.font[code - 32] if self.font and 32 <= code < 32 + len(self.font) else None
            for col in range(8):
                for row in range(8):
                    lit = bool(glyph[col] >> row & 1) if glyph else (ch != " " and 1 <= col <= 6 and row <= 6)
                    if lit:
                        self._set(x + col, y + row, color)
            x += 8


class FakeFramebufModule:
    RGB565 = RGB565
    MONO_HLSB = MONO_HLSB
    FrameBuffer = FrameBuffer


def load_status_display(font_source=None):
    FrameBuffer.font = load_font(font_source)
    spec = importlib.util.spec_from_file_location("status_display", ROOT / "firmware/core/status_display.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.framebuf = FakeFramebufModule
    return module


def write_png(path, width, height, rgb_rows):
    def chunk(tag, data):
        body = tag + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body))

    raw = b"".join(b"\x00" + bytes(row) for row in rgb_rows)
    Path(path).write_bytes(b"\x89PNG\r\n\x1a\n"
                           + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
                           + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


def frame_rgb(buffer, width, height, scale=1):
    rows = []
    for y in range(height):
        row = bytearray()
        for x in range(width):
            i = 2 * (y * width + x)
            c = (buffer[i] << 8) | buffer[i + 1]  # the buffer holds big-endian panel order
            r, g, b = (c >> 11) & 31, (c >> 5) & 63, c & 31
            row += bytes((r << 3 | r >> 2, g << 2 | g >> 4, b << 3 | b >> 2)) * scale
        rows.extend([row] * scale)
    return rows


STATES = {
    "idle": {"ip": "10.42.0.230", "battery": 87, "enc": "ok"},
    "armed": {"ip": "10.42.0.230", "owner": 3, "tcp_open": True, "tcp_armed": True, "battery": 87, "enc": "ok"},
    "driving": {"ip": "10.42.0.230", "owner": 3, "driving": True, "tcp_open": True, "tcp_armed": True,
                "battery": 64, "speed": 2.3, "enc": "ok"},
    "stopped_expired": {"ip": "10.42.0.230", "stop": 2, "tcp_open": True, "usb": True, "battery": 35,
                        "enc": "ok"},
    "maintenance": {"maintenance": True, "stop": 7, "usb": True, "battery": 87},
    "fault_stalled": {"ip": "10.42.0.230", "stop": 4, "tcp_open": True, "battery": 12, "enc": "old"},
    "fault_startup": {"startup_error": 263, "battery": None},
    "no_wifi": {"usb": True, "battery": 55, "enc": "none"},
}


def load_device_menu():
    spec = importlib.util.spec_from_file_location("device_menu", ROOT / "firmware/core/device_menu.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def render_menu_previews(out_dir, font_source=None, scale=3):
    """Render PNG previews of the Mistral-inspired retro on-device menus, steer HUD, diagnostics & event toast."""
    sd = load_status_display(font_source)
    dm = load_device_menu()
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    class _DemoHw(dm.DeviceBackend):
        def read_sonar_m(self):
            return 1.18

        def read_imu_and_bumper(self):
            return {"roll_deg": 1.4, "pitch_deg": -0.8, "bump_seq": 3, "bump_kind": "STATIC", "bump_region": "FRONT_L"}

        def mem_info_kb(self):
            return (94, 3840)

        def read_mic_level(self):
            return 38.5

    st = {"ip": "10.42.0.230", "battery": 84, "enc": "ok", "tcp_open": True, "pad_mode": True, "pad_connected": False}
    scenes = []

    # 1. Main menu
    m = dm.DeviceMenu(_DemoHw())
    m._open_menu(None)
    scenes.append(("menu_main", m, st, 1000))

    # 2. Live steer HUD (armed, pushing UP + RIGHT)
    m2 = dm.DeviceMenu(_DemoHw())
    m2.screen = "steer"
    m2.steer_armed = True
    m2.speed_cap = 50
    m2.steer_dir = dm.BTN_UP | dm.BTN_RIGHT
    m2.steer_v = 0.11
    m2.steer_w = -0.90
    scenes.append(("steer_live", m2, st, 1000))

    # 3. Gamepad menu
    m3 = dm.DeviceMenu(_DemoHw())
    m3._open_menu("gamepad")
    scenes.append(("menu_gamepad", m3, st, 1000))

    # 4. Sonar live test
    m4 = dm.DeviceMenu(_DemoHw())
    m4.screen = "view"
    m4.view_name = "sonar"
    scenes.append(("view_sonar", m4, st, 1000))

    # 5. Factory confirm (holding A halfway)
    m5 = dm.DeviceMenu(_DemoHw())
    m5._open_confirm("factory", "FACTORY CFG", ("RESET PREFS/BT", "KEEPS WIFI/KEY"), hold_ms=1500)
    m5._confirm_a_start = 250
    scenes.append(("confirm_factory", m5, st, 1000))

    # 6. Status screen with live virtual-bumper event toast overlay
    m6 = dm.DeviceMenu(_DemoHw())
    m6.events.push(900, "coral", "BUMP STATIC", "FRONT_LEFT", "bump")
    scenes.append(("status_event_toast", m6, st, 1000))

    paths = []
    for name, menu_obj, state, t_ms in scenes:
        canvas = sd.Canvas()
        menu_obj.render(canvas, sd, state, t_ms)
        path = out_dir / ("%s.png" % name)
        write_png(path, sd.WIDTH * scale, sd.HEIGHT * scale,
                  frame_rgb(canvas.buffer, sd.WIDTH, sd.HEIGHT, scale))
        paths.append(path)
    return paths


def render_all(out_dir, font_source=None, scale=3):
    module = load_status_display(font_source)
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for name, state in STATES.items():
        canvas = module.Canvas()
        module.render(canvas, state)
        path = out_dir / ("%s.png" % name)
        write_png(path, module.WIDTH * scale, module.HEIGHT * scale,
                  frame_rgb(canvas.buffer, module.WIDTH, module.HEIGHT, scale))
        paths.append(path)
    return paths


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=DEFAULT_OUT)
    parser.add_argument("--mpy-source", help="MicroPython source tree providing the 8x8 font")
    parser.add_argument("--scale", type=int, default=3)
    args = parser.parse_args(argv)
    for path in render_all(args.out, args.mpy_source, args.scale):
        print(path)


if __name__ == "__main__":
    sys.exit(main())
