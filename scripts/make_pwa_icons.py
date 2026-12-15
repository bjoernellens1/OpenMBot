#!/usr/bin/env python3
"""Generate the PWA icons (original robot glyph) deterministically with the standard library only.

    python scripts/make_pwa_icons.py     # writes scripts/web_static/icons/*.png
"""
import math
import struct
import sys
import zlib
from pathlib import Path

OUT = Path(__file__).resolve().parent / "web_static" / "icons"
BG, BODY, SCREEN, EYE, TYRE = (11, 15, 20), (31, 111, 208), (76, 201, 240), (230, 240, 250), (24, 26, 30)


def rrect(x, y, cx, cy, hw, hh, r):
    dx, dy = abs(x - cx) - (hw - r), abs(y - cy) - (hh - r)
    return math.hypot(max(dx, 0), max(dy, 0)) + min(max(dx, dy), 0) <= r


def pixel(u, v, maskable):
    """Colour at unit coordinates (0..1); the glyph is scaled into the maskable safe zone."""
    s = 0.62 if maskable else 0.8
    x, y = (u - 0.5) / s + 0.5, (v - 0.5) / s + 0.5
    bg = BG
    if not maskable and not rrect(u, v, 0.5, 0.5, 0.5, 0.5, 0.2):
        return None
    glow = max(0.0, 1 - math.hypot(u - 0.5, v - 0.45) / 0.6)
    bg = tuple(int(c + 40 * glow * k) for c, k in zip(BG, (0.3, 0.6, 1.0)))
    if rrect(x, y, 0.12, 0.62, 0.07, 0.17, 0.03) or rrect(x, y, 0.88, 0.62, 0.07, 0.17, 0.03):
        return TYRE
    if rrect(x, y, 0.5, 0.55, 0.33, 0.27, 0.08):
        if rrect(x, y, 0.5, 0.5, 0.23, 0.14, 0.04):
            return SCREEN if not (math.hypot(x - 0.4, y - 0.5) < 0.045 or math.hypot(x - 0.6, y - 0.5) < 0.045) else EYE
        return BODY
    if math.hypot(x - 0.38, y - 0.24) < 0.055 or math.hypot(x - 0.62, y - 0.24) < 0.055:
        return EYE
    return bg


def png(size, maskable):
    rows, ss = [], 3
    for j in range(size):
        row = bytearray([0])
        for i in range(size):
            acc, a = [0, 0, 0], 0
            for sj in range(ss):
                for si in range(ss):
                    p = pixel((i + (si + 0.5) / ss) / size, (j + (sj + 0.5) / ss) / size, maskable)
                    if p is not None:
                        a += 1
                        acc = [acc[k] + p[k] for k in range(3)]
            n = max(a, 1)
            row += bytes([acc[0] // n, acc[1] // n, acc[2] // n, 255 * a // (ss * ss)])
        rows.append(bytes(row))
    raw = zlib.compress(b"".join(rows), 9)
    chunk = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", size, size, 8, 6, 0, 0, 0)) + chunk(b"IDAT", raw) + chunk(b"IEND", b"")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    for name, size, maskable in (("icon-192.png", 192, False), ("icon-512.png", 512, False),
                                 ("icon-maskable-512.png", 512, True), ("apple-touch-icon.png", 180, True)):
        (OUT / name).write_bytes(png(size, maskable))
        print("wrote", OUT / name)


if __name__ == "__main__":
    sys.exit(main())
