"""Mirror of the robot's own LED and display logic, evaluated on the host from live state.

firmware/core/status_display.py (led_frame, mode_of, guidance, render) runs unchanged against a
framebuf stand-in. The state dict `st` is built from what the teleop server really knows (link,
motion state, battery). Fields the Link does not expose (stop reason code, Wi-Fi address,
gamepad, modules) stay unset: the mirror never invents a state. This is not a framebuffer readback.
"""

import os
import struct
import sys
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FONT_DIRS = (os.environ.get("OPENMBOT_MICROPYTHON_SOURCE"),
             "/tmp/claude-1000/s/936340378727/scratchpad/hw-build/source")


def load_module():
    sys.path.insert(0, str(ROOT))
    from scripts import render_status_preview as preview
    source = next((d for d in FONT_DIRS if d and (Path(d) / preview.FONT_HEADER).is_file()), None)
    return preview.load_status_display(source), preview, source is not None


def png_bytes(buffer, width=128, height=128):
    rows = b"".join(b"\x00" + bytes(r) for r in _rgb_rows(buffer, width, height))
    chunk = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(rows, 6)) + chunk(b"IEND", b""))


def _rgb_rows(buffer, width, height):
    for y in range(height):
        row = bytearray()
        for x in range(width):
            c = (buffer[2 * (y * width + x)] << 8) | buffer[2 * (y * width + x) + 1]
            r, g, b = (c >> 11) & 31, (c >> 5) & 63, c & 31
            row += bytes((r << 3 | r >> 2, g << 2 | g >> 4, b << 3 | b >> 2))
        yield row


def state_from(teleop, diag, device=None):
    """`st` for the robot's display/LED code from live teleop + link diagnostics (no guessing)."""
    status, error = teleop.status or "", teleop.error or ""
    st = {"driving": status.startswith("DRIV"), "tcp_armed": bool(teleop.armed)}
    if teleop.armed:
        st["owner"] = 3
    if "maintenance" in (error + status).lower():
        st["maintenance"] = True
    if diag.get("state") in ("connected", "sim"):
        st["tcp_open"] = True
        st["ip"] = diag.get("host") or "link"
    if diag.get("battery_percent") is not None:
        st["battery"] = diag["battery_percent"]
    if device and device.get("stop_code") is not None:
        st["stop"] = device["stop_code"]  # the robot's own motion stop reason (MAVLink OPENMBOT_STATE)
    return st


class Mirror:
    """LED frame (15 ints) and screen PNG, each re-evaluated only when its input changed."""

    def __init__(self):
        self.module, _, self.font = load_module()
        self.canvas = self.module.Canvas()
        self.led = None
        self.png, self.version, self._st_key, self._png_t = b"", 0, None, -1e9
        self._counter = None  # device screen redraw counter last rendered

    def step(self, st, now_s, device=None):
        """Returns (led_or_None_if_unchanged, screen_version).

        `device` is the real robot's MAVLink presentation (openmbot.mavlink_telemetry): its LED frame
        replaces the host-evaluated one, and the screen is re-rendered (still on the host, from `st`)
        only when the robot's redraw counter changed. Without it everything is evaluated on the host."""
        device = device or {}
        shown = device.get("led")
        led = tuple(shown) if shown is not None else self.module.led_frame(st, None, int(now_s * 1000))
        changed = led != self.led
        self.led = led
        counter = device.get("screen_counter")
        key = tuple(sorted(st.items()))
        if counter is not None:
            due = counter != self._counter or (key != self._st_key and self._counter is None)
        else:
            due = key != self._st_key
        if due and now_s - self._png_t >= 0.25:      # screen: at most 4 Hz
            self._st_key, self._png_t, self._counter = key, now_s, counter
            self.module.render(self.canvas, st)
            png = png_bytes(self.canvas.buffer)
            if png != self.png:
                self.png, self.version = png, self.version + 1
        return (list(led) if changed else None), self.version
