# OpenMBot status display for the CyberPi 128x128 LCD (ST7789, RGB565).
# Install as /status_display.py; main_wifi.py starts it. Never raises into the caller.
#
# Hardware (facts only, verified on a physical CyberPi by the project owner, see
# docs/status-display.md): SPI MOSI GPIO2, SCLK GPIO4, CS GPIO12; D/C, RESET and
# backlight are outputs P1_4, P1_5, P1_7 of the AW9523B expander at I2C 0x58
# (SDA GPIO19, SCL GPIO18). Core uses UART0 (GPIO1/3) and UART2 (GPIO15/21): no overlap.
#
# Scheduling: one short-lived `_thread` that wakes at 2 Hz, reads read-only native state
# (native_core.status/battery/encoders) and flushes the frame only when what it shows
# changed. It touches no motion or Link object, so Core's maintenance handover and the
# REPL are unaffected; a soft reset ends the thread. stop() ends it on request.

try:
    import framebuf
except ImportError:  # host preview injects its own implementation
    framebuf = None

WIDTH = 128
HEIGHT = 128

# Verified panel configuration: BGR | MV | MY, inversion off, window offset (3, 2).
_MADCTL = 0xA8
_XSTART = 3
_YSTART = 2

_EXPANDER = 0x58
_DC = 1 << 4
_RESET = 1 << 5
_BACKLIGHT = 1 << 7
_OUTPUT_MASK = _DC | _RESET | _BACKLIGHT


def rgb(r, g, b):
    """RGB565 in the byte order the panel expects when framebuf stores it little-endian."""
    c = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
    return ((c & 0xFF) << 8) | (c >> 8)


BLACK = rgb(0, 0, 0)
WHITE = rgb(255, 255, 255)
GREEN = rgb(0, 150, 60)
AMBER = rgb(240, 170, 0)
GREY = rgb(90, 90, 90)
BLUE = rgb(30, 90, 220)
RED = rgb(210, 30, 30)
DIM = rgb(130, 130, 130)

# motion_owner_t values and motion_stop_t values from motion.h
OWNER_NONE = 0
STOP_IDLE = 0
_FAULT_STOPS = (3, 4, 8)  # ENCODER_STALE, WHEEL_STALLED, WATCHDOG_FAILURE
_STOP_TEXT = (
    "", "REQUEST", "EXPIRED", "ENC OLD", "STALLED", "SESSION",
    "VM RESET", "MAINT", "WATCHDOG", "LINKLOST",
)  # index = motion_stop_t


class Canvas:
    """RGB565 framebuffer with integer-scaled 8x8 text and a minimal flush to the panel."""

    def __init__(self, framebuf_module=None):
        fb = framebuf_module or framebuf
        self.buffer = bytearray(WIDTH * HEIGHT * 2)
        self._fb = fb.FrameBuffer(self.buffer, WIDTH, HEIGHT, fb.RGB565)
        self._glyph_buf = bytearray(8)
        self._glyph = fb.FrameBuffer(self._glyph_buf, 8, 8, fb.MONO_HLSB)

    def clear(self, color=BLACK):
        self._fb.fill(color)

    def rect(self, x, y, w, h, color):
        self._fb.fill_rect(x, y, w, h, color)

    def text(self, s, x, y, scale, color):
        glyph = self._glyph
        rows = self._glyph_buf
        fill_rect = self._fb.fill_rect
        for ch in s:
            glyph.fill(0)
            glyph.text(ch, 0, 0, 1)
            for row in range(8):
                bits = rows[row]
                col = 0
                while col < 8:
                    if bits & (0x80 >> col):
                        start = col
                        while col < 8 and bits & (0x80 >> col):
                            col += 1
                        fill_rect(x + start * scale, y + row * scale,
                                  (col - start) * scale, scale, color)
                    else:
                        col += 1
            x += 8 * scale


def mode_of(st):
    """Returns (word, background, reason text)."""
    stop = st.get("stop", STOP_IDLE)
    reason = _STOP_TEXT[stop] if 0 <= stop < len(_STOP_TEXT) else "?"
    if st.get("maintenance"):
        return "MAINT", BLUE, ""
    if st.get("driving"):
        return "DRIVE", GREEN, ""
    if st.get("owner", OWNER_NONE) != OWNER_NONE:
        return "ARMED", AMBER, ""
    if st.get("startup_error") or stop in _FAULT_STOPS:
        return "FAULT", RED, reason if stop in _FAULT_STOPS else "STARTUP"
    if stop != STOP_IDLE:
        return "STOP", GREY, reason
    return "IDLE", GREY, ""


def render(canvas, st):
    """Draws one frame for state dict `st` (see collect()). Pure layout; no hardware."""
    canvas.clear()
    word, bg, reason = mode_of(st)
    fg = BLACK if bg == AMBER else WHITE
    canvas.rect(0, 0, WIDTH, 48, bg)
    canvas.text(word, (WIDTH - 24 * len(word)) // 2, 4, 3, fg)
    if reason:
        canvas.text(reason, (WIDTH - 16 * len(reason)) // 2, 30, 2, fg)

    ip = st.get("ip")
    if ip:
        canvas.text("WIFI", 0, 52, 2, GREEN)
        tail = "." + ip.split(".")[-1]
        canvas.text(tail, WIDTH - 16 * len(tail), 52, 2, WHITE)
    else:
        canvas.text("NO WIFI", 0, 52, 2, RED)

    tcp_color = (AMBER if st.get("tcp_armed") else GREEN) if st.get("tcp_open") else GREY
    canvas.text("TCP", 0, 70, 2, tcp_color)
    canvas.text("USB", 64, 70, 2, GREEN if st.get("usb") else GREY)

    battery = st.get("battery")
    if battery is None:
        canvas.text("BAT --", 0, 88, 2, GREY)
    else:
        color = RED if battery < 20 else AMBER if battery < 40 else GREEN
        canvas.text("BAT %d%%" % battery, 0, 88, 2, color)

    speed = st.get("speed")
    enc = st.get("enc")
    if speed is not None:
        canvas.text("SPD %.1f" % speed, 0, 106, 2, WHITE)
    elif enc == "old":
        canvas.text("ENC OLD", 0, 106, 2, AMBER)
    else:
        canvas.text("ENC --", 0, 106, 2, GREY)


class _Speed:
    def __init__(self):
        self.last = None

    def update(self, encoders):
        """Mean absolute wheel speed in rad/s from two fresh encoder samples, else None."""
        left, right = encoders
        if left[3] != "fresh" or right[3] != "fresh":
            self.last = None
            return None, "old" if left[1] is not None else "none"
        now = (left[0], right[0], left[1], left[2])
        last, self.last = self.last, now
        if last is None or now[3] == last[3] or now[2] <= last[2]:
            return None, "ok"
        dt = (now[2] - last[2]) / 1e6
        rate = (abs(now[0] - last[0]) + abs(now[1] - last[1])) / 2 / dt
        return (rate if rate < 100 else None), "ok"


def collect(speed=None, wlan=None):
    """Reads the live robot state. Every source is optional; failures leave fields unset."""
    st = {}
    try:
        import native_core
        info = native_core.status()
        st["owner"] = info.get("motion_owner", 0)
        st["driving"] = info.get("driving", False)
        st["maintenance"] = info.get("maintenance", False)
        st["stop"] = info.get("stop_reason", 0)
        age = info.get("usb_frame_age_ms")
        st["usb"] = age is not None and age < 3000
        st["tcp_open"] = info.get("tcp_open", False)
        st["tcp_armed"] = info.get("tcp_armed", False)
        st["startup_error"] = native_core.health().get("startup_error", 0)
        battery = native_core.battery()
        if battery[3] == "fresh":
            # Millivolts to percent: 3.3 V = 0 %, 4.2 V = 100 %.
            st["battery"] = max(0, min(100, (battery[0] - 3300) // 9))
        if speed is not None:
            st["speed"], st["enc"] = speed.update(native_core.encoders())
    except Exception:
        pass
    try:
        if wlan is not None and wlan.isconnected():
            st["ip"] = wlan.ifconfig()[0]
    except Exception:
        pass
    return st


class Lcd:
    """ST7789 CyberPi panel: SPI for pixels, AW9523B (I2C) for D/C, RESET and backlight."""

    def __init__(self):
        from machine import Pin, SPI, SoftI2C

        self._i2c = SoftI2C(scl=Pin(18), sda=Pin(19), freq=100000)
        # miso is pinned to GPIO26: the SPI default (GPIO19) is the I2C SDA line.
        self._spi = SPI(2, baudrate=20000000, polarity=0, phase=0,
                        sck=Pin(4), mosi=Pin(2), miso=Pin(26))
        self._cs = Pin(12, Pin.OUT, value=1)
        i2c = self._i2c
        # P1 pins as outputs in GPIO (not LED) mode; keep the other pins as they are.
        i2c.writeto_mem(_EXPANDER, 0x05, bytes([i2c.readfrom_mem(_EXPANDER, 0x05, 1)[0] & ~_OUTPUT_MASK]))
        i2c.writeto_mem(_EXPANDER, 0x13, bytes([i2c.readfrom_mem(_EXPANDER, 0x13, 1)[0] | _OUTPUT_MASK]))
        self._out = i2c.readfrom_mem(_EXPANDER, 0x03, 1)[0]

    def _pins(self, set_bits=0, clear_bits=0):
        out = (self._out | set_bits) & ~clear_bits
        if out != self._out:
            self._out = out
            self._i2c.writeto_mem(_EXPANDER, 0x03, bytes([out]))

    def _command(self, cmd, data=None):
        self._cs(0)
        self._pins(clear_bits=_DC)
        self._spi.write(bytes([cmd]))
        if data is not None:
            self._pins(set_bits=_DC)
            self._spi.write(data)
        self._cs(1)

    def init(self):
        import time

        self._pins(set_bits=_RESET)
        time.sleep_ms(20)
        self._pins(clear_bits=_RESET)
        time.sleep_ms(20)
        self._pins(set_bits=_RESET)
        time.sleep_ms(150)
        self._command(0x01)  # SWRESET
        time.sleep_ms(150)
        self._command(0x11)  # SLPOUT
        time.sleep_ms(120)
        self._command(0x3A, b"\x05")  # COLMOD 16 bpp
        self._command(0x36, bytes([_MADCTL]))
        self._command(0x20)  # INVOFF
        self._command(0x29)  # DISPON
        time.sleep_ms(50)
        self._pins(set_bits=_BACKLIGHT)

    def flush(self, buffer):
        self._command(0x2A, bytes([0, _XSTART, 0, _XSTART + WIDTH - 1]))
        self._command(0x2B, bytes([0, _YSTART, 0, _YSTART + HEIGHT - 1]))
        self._cs(0)
        self._pins(clear_bits=_DC)
        self._spi.write(b"\x2C")
        self._pins(set_bits=_DC)
        self._spi.write(buffer)
        self._cs(1)


_running = False
_wlan = None


def set_wlan(wlan):
    """Hands over the STA interface; the display never constructs it (avoids a driver-init race)."""
    global _wlan
    _wlan = wlan


def _run():
    global _running
    import time

    canvas = Canvas()
    lcd = Lcd()
    lcd.init()
    speed = _Speed()
    shown = None
    while _running:
        try:
            st = collect(speed, _wlan)
            if "speed" in st and st["speed"] is not None:
                st["speed"] = round(st["speed"], 1)
            if st != shown:
                render(canvas, st)
                lcd.flush(canvas.buffer)
                shown = st
        except Exception:
            shown = None
        time.sleep_ms(500)


def start():
    """Starts the 2 Hz display thread. Returns False instead of raising."""
    global _running
    if _running:
        return True
    try:
        import _thread

        _thread.stack_size(8192)
        _running = True
        _thread.start_new_thread(_guarded, ())
        return True
    except Exception:
        _running = False
        return False


def _guarded():
    global _running
    try:
        _run()
    except Exception:
        pass
    _running = False


def stop():
    global _running
    _running = False
