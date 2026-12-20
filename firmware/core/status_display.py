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

# CyberPi LED bar (facts only, from the owner's hardware notes; docs/status-display.md):
# the bar is two AW9523B chips. 0x5B selects the die (GPIO push-pull, channel LOW lights
# it); 0x58 is the constant-current rail (LED mode). Channel n is P0_n for n < 8, else
# P1_(n-8). The rail's channels 12, 13, 15 are the LCD's D/C, RESET and backlight and are
# never reconfigured here.
_SINK = 0x5B
# (R, G, B) sink channels, verified with a camera on the robot 2026-12-14 (the notes were off by one on P1).
_DIE = {1: (8, 9, 10), 2: (11, 0, 1), 3: (2, 3, 4), 4: (5, 6, 7), 5: (12, 13, 14)}  # camera-verified 2026-12-14; channel 15 unused
_SINK_MASK = 0xFFFF & ~(1 << 15)  # channel 15 is unused (channel 8 is LED1 red)
_ALL_HIGH = 0xFFFF
_RAIL_MASK = 0xFFFF & ~((1 << 12) | (1 << 13) | (1 << 15))  # everything but the LCD pins
_RAIL_DIM = (0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B, 0x2E)
# DIM registers of the non-LCD channels (datasheet: P1_4/5/7 are 0x2C/0x2D/0x2F, skipped).
_LED_RED, _LED_GREEN, _LED_BLUE = (1, 0, 0), (0, 1, 0), (0, 0, 1)
_LED_AMBER, _LED_WHITE = (1, 1, 0), (1, 1, 1)
_MODE_LEDS = {
    "DRIVE": {i: _LED_GREEN for i in _DIE},
    "ARMED": {i: _LED_AMBER for i in _DIE},
    "FAULT": {i: _LED_RED for i in _DIE},
    "MAINT": {i: _LED_BLUE for i in _DIE},
    "STOP": {3: _LED_WHITE},
    "IDLE": {3: _LED_WHITE},
    # Car-style lights while moving (no dimming hardware: "a little red" = the two outer LEDs).
    "CRUISE": {1: _LED_RED, 5: _LED_RED},
    "BRAKE": {i: _LED_RED for i in _DIE},
    "REVERSE": {1: _LED_RED, 3: _LED_WHITE, 5: _LED_RED},
}


# Real colours for the native PWM driver (native_core.leds, 8-bit, gamma applied natively).
_RED, _GREEN, _BLUE, _AMBER, _WHITE = (255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 150, 0), (255, 255, 255)
_DIM_RED = (96, 0, 0)  # about a quarter perceived brightness after gamma
_MODE_RGB = {
    "DRIVE": {i: _GREEN for i in _DIE},
    "ARMED": {i: _AMBER for i in _DIE},
    "FAULT": {i: _RED for i in _DIE},
    "MAINT": {i: _BLUE for i in _DIE},
    "STOP": {3: _WHITE},
    "IDLE": {3: _WHITE},
    "CRUISE": {i: _DIM_RED for i in _DIE},
    "BRAKE": {i: _RED for i in _DIE},
    "REVERSE": {1: _DIM_RED, 3: _WHITE, 5: _DIM_RED},
}


def led_rgb(word):
    """Flat 15-tuple (R, G, B for LEDs 1..5) for mode `word`; pure."""
    colours = _MODE_RGB.get(word, {})
    out = []
    for index in range(1, 6):
        out.extend(colours.get(index, (0, 0, 0)))
    return tuple(out)


# Robot-state LED colours for led_frame (native PWM driver, 8-bit channels).
_PURPLE, _CYAN, _ORANGE = (160, 0, 255), (0, 200, 200), (255, 90, 0)
_ARMED_RGB, _TAIL_RED = (90, 55, 0), (60, 0, 0)
# motion_stop_t -> fault LED index (expired, encoder-stale, wheel-stalled, link-lost); others -> 5.
_FAULT_LED = {2: 1, 3: 3, 4: 2, 9: 4}


_CHARGE_PERIOD_MS = 4000
_CHARGE_PEAK = (0, 120, 30)


def _charge_pulse(t_ms):
    """Slow green pulse (4 s triangle, 10..100 %) for 'charging with the chassis off'; pure."""
    phase = (t_ms % _CHARGE_PERIOD_MS) / _CHARGE_PERIOD_MS
    tri = 2 * phase if phase < 0.5 else 2 * (1 - phase)
    frac = 0.1 + 0.9 * tri
    return tuple(int(c * frac) for c in _CHARGE_PEAK)


def led_frame(st, car, t_ms, booting=False):
    """One LED-bar frame: 15 ints (R, G, B for LEDs 1..5, 0..255) at time `t_ms`; pure.

    `st` is a collect() dict, `car` the CarLights word ("BRAKE"/"REVERSE"/"CRUISE") or None.
    Rows are checked in order and the first match wins.
    """
    st = st or {}
    leds = [(0, 0, 0)] * 5
    low_battery_row = False  # the orange low-battery overlay applies to the last four rows only
    show_pad = True
    if booting:
        show_pad = False
        lit = (t_ms // 150) % 6
        if lit < 5:
            leds[lit] = _WHITE  # white sweep across the bar
    elif st.get("maintenance"):
        show_pad = False
        pos = (t_ms // 120) % 8  # chases 1..5..1..2, one step every 120 ms
        leds[pos if pos < 5 else 8 - pos] = _PURPLE
    elif st.get("level") == "critical" and not st.get("charging"):
        show_pad = False
        if (t_ms // 500) % 2 == 0:  # 1 Hz red blink on the whole bar: critical battery, not charging
            leds = [_RED] * 5
    elif st.get("chassis") == "off" and st.get("charging") and not st.get("owner", OWNER_NONE):
        show_pad = False
        leds[2] = _charge_pulse(t_ms)  # chassis off on USB, charging: slow green pulse on LED 3
    elif st.get("stop", STOP_IDLE) in _FAULT_STOPS:
        show_pad = False
        if (t_ms // 125) % 2 == 0:  # 4 Hz blink; the reason LED is white while lit
            leds = [_RED] * 5
            leds[_FAULT_LED.get(st.get("stop", STOP_IDLE), 5) - 1] = _WHITE
    elif car == "BRAKE":
        leds = [_RED] * 5
    elif car == "REVERSE":
        leds[0] = leds[4] = _TAIL_RED
        leds[2] = _WHITE
    elif car == "CRUISE":
        leds = [_TAIL_RED] * 5
    elif st.get("tcp_armed") or st.get("owner", OWNER_NONE) != OWNER_NONE:
        leds = [_ARMED_RGB] * 5
    elif not st.get("ip"):
        low_battery_row = True
        if st.get("ap_active"):  # maintenance setup hotspot active: slow cyan blink on LED 3
            if (t_ms // 600) % 2 == 0:
                leds[2] = _CYAN
        elif t_ms < 20000:  # 1 Hz blue while Wi-Fi is still coming up
            if (t_ms // 500) % 2 == 0:
                leds[2] = _BLUE
        elif (t_ms // 1000) % 2 == 0:  # 0.5 Hz red, no Wi-Fi
            leds[2] = _RED
    elif st.get("tcp_open"):
        low_battery_row = True
        leds[2] = _CYAN  # client connected
    else:  # ready: white breathing on LED 3
        low_battery_row = True
        phase = (t_ms % 3000) / 3000.0
        tri = 2 * phase if phase < 0.5 else 2 * (1 - phase)  # triangle 0..1..0 over 3000 ms
        level = 20 + int(80 * tri)
        leds[2] = (level, level, level)
    if low_battery_row:
        battery = st.get("battery")
        if st.get("level") == "low" and not st.get("charging"):
            if (t_ms // 500) % 2 == 0:
                leds[4] = _AMBER  # low battery (power-state model, below 3.6 V): amber
        elif battery is not None and battery < 20 and (t_ms // 500) % 2 == 0:
            leds[4] = _ORANGE  # 1 Hz low-battery warning
    if show_pad and st.get("pad_rgb") is not None:
        leds[2] = st["pad_rgb"]
    return tuple(channel for colour in leds for channel in colour)


# Standby: LED 3 alone, one slow breathe per 8 s (see standby_led_frame).
_STANDBY_PERIOD_MS = 8000
_STANDBY_FADE_MS = 1000  # 0 -> peak over 1 s, peak -> 0 over 1 s, then dark for the remaining 6 s
_STANDBY_PEAK = (0, 38, 10)  # ~15 % brightness peak (38/255), soft green


def standby_led_frame(t_ms):
    """LED frame for 'standby': all off except LED 3 breathing; 15 ints, pure.

    One breathe per 8 s: brightness rises 0 -> peak over 1 s, falls back over 1 s,
    then stays off for the remaining 6 s. Returns a tuple of 15 ints (R, G, B for LEDs 1..5).
    """
    leds = [(0, 0, 0)] * 5
    phase = t_ms % _STANDBY_PERIOD_MS
    if phase < _STANDBY_FADE_MS:  # fade in: 0 -> peak
        frac = phase / _STANDBY_FADE_MS
    elif phase < 2 * _STANDBY_FADE_MS:  # fade out: peak -> 0
        frac = 1 - (phase - _STANDBY_FADE_MS) / _STANDBY_FADE_MS
    else:  # dark for the remaining 6 s of the 8 s cycle
        frac = 0.0
    leds[2] = tuple(int(c * frac) for c in _STANDBY_PEAK)
    return tuple(channel for colour in leds for channel in colour)


def _power_level():
    """native_core.power_level() -> 'active'|'idle'|'standby'|'deep'; 'active' when missing."""
    try:
        import native_core
        if hasattr(native_core, "power_level"):
            return native_core.power_level()
    except Exception:
        pass
    return "active"


def native_board_io():
    """The native_core module when it owns the I2C bus and LED PWM, else None."""
    try:
        import native_core
        if hasattr(native_core, "leds") and hasattr(native_core, "lcd_pins"):
            return native_core
    except ImportError:
        pass
    return None


class CarLights:
    """Derives CRUISE / BRAKE / REVERSE from signed mean wheel speed; pure apart from inputs."""

    MOVING = 0.3        # rad/s, about 1 cm/s
    BRAKE_HOLD_MS = 300

    def __init__(self):
        self.last = None
        self.rate = 0.0
        self.brake_left_ms = 0

    def update(self, encoders, driving, dt_ms):
        left, right = encoders
        rate = None
        if left[3] == "fresh" and right[3] == "fresh":
            cur = (left[0], right[0], left[1])
            if self.last is not None and cur[2] > self.last[2]:
                dt = (cur[2] - self.last[2]) / 1e6
                rate = ((cur[0] - self.last[0]) + (cur[1] - self.last[1])) / 2 / dt
            self.last = cur
        else:
            self.last = None
            self.rate = 0.0
        self.brake_left_ms = max(0, self.brake_left_ms - dt_ms)
        if rate is not None and abs(rate) < 100:
            prev, self.rate = self.rate, rate
            if driving and abs(rate) > self.MOVING and (prev * rate < 0 or abs(rate) > abs(prev) + self.MOVING):
                self.brake_left_ms = 0
            elif abs(prev) > 2 * self.MOVING and (abs(rate) < 0.6 * abs(prev) or not driving):
                self.brake_left_ms = self.BRAKE_HOLD_MS
        if self.brake_left_ms:
            return "BRAKE"
        if self.rate > self.MOVING:
            return "CRUISE"
        if self.rate < -self.MOVING:
            return "REVERSE"
        return None


def led_sink_channels(word):
    """Sink channels (set of 0..15) that are lit for mode `word`; pure."""
    lit = set()
    for index, colour in _MODE_LEDS.get(word, {}).items():
        for channel, on in zip(_DIE[index], colour):
            if on:
                lit.add(channel)
    return lit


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
# Mistral-inspired warm retro pixel-art accents for on-device menus, symbols & event toasts
CORAL = rgb(255, 112, 0)
GOLD = rgb(255, 200, 32)
CYAN = rgb(0, 210, 220)
CARD = rgb(22, 24, 34)
BORDER = rgb(64, 68, 86)

# motion_owner_t values and motion_stop_t values from motion.h
OWNER_NONE = 0
STOP_IDLE = 0
_FAULT_STOPS = (3, 4, 8)  # ENCODER_STALE, WHEEL_STALLED, WATCHDOG_FAILURE
_STOP_TEXT = (
    "", "REQUEST", "EXPIRED", "ENC OLD", "STALLED", "SESSION",
    "VM RESET", "MAINT", "WATCHDOG", "LINKLOST", "SW OFF", "BAT CRIT",
)  # index = motion_stop_t


class Canvas:
    """RGB565 framebuffer with dirty-band tracking, fast 1x C text, scaled text & retro pixel sprites."""

    def __init__(self, framebuf_module=None):
        fb = framebuf_module or framebuf
        self.buffer = bytearray(WIDTH * HEIGHT * 2)
        self._mv = memoryview(self.buffer)
        self._fb = fb.FrameBuffer(self.buffer, WIDTH, HEIGHT, fb.RGB565)
        self._glyph_buf = bytearray(8)
        self._glyph = fb.FrameBuffer(self._glyph_buf, 8, 8, fb.MONO_HLSB)
        self._dirty_y0 = HEIGHT
        self._dirty_y1 = 0

    def reset_dirty(self):
        self._dirty_y0 = HEIGHT
        self._dirty_y1 = 0

    def dirty_band(self):
        """Return (y0, y1) changed vertical strip (clamped to [0, HEIGHT]), or None if clean."""
        if self._dirty_y0 >= self._dirty_y1:
            return None
        return self._dirty_y0, self._dirty_y1

    def _mark_dirty(self, y, h):
        if h <= 0:
            return
        y0 = 0 if y < 0 else y
        y1 = HEIGHT if y + h > HEIGHT else y + h
        if y0 < y1:
            if y0 < self._dirty_y0:
                self._dirty_y0 = y0
            if y1 > self._dirty_y1:
                self._dirty_y1 = y1

    def clear(self, color=BLACK):
        self._fb.fill(color)
        self._dirty_y0 = 0
        self._dirty_y1 = HEIGHT

    def rect(self, x, y, w, h, color):
        self._fb.fill_rect(x, y, w, h, color)
        self._mark_dirty(y, h)

    def frame(self, x, y, w, h, color):
        """1 px rectangular border."""
        if w <= 0 or h <= 0:
            return
        self._fb.fill_rect(x, y, w, 1, color)
        self._fb.fill_rect(x, y + h - 1, w, 1, color)
        self._fb.fill_rect(x, y, 1, h, color)
        self._fb.fill_rect(x + w - 1, y, 1, h, color)
        self._mark_dirty(y, h)

    def sprite(self, x, y, rows, palette, scale=1):
        """Draw a compact multi-color retro pixel sprite using horizontal run-length fills."""
        fill_rect = self._fb.fill_rect
        n_rows = len(rows)
        for ry in range(n_rows):
            line = rows[ry]
            n_cols = len(line)
            cx = 0
            while cx < n_cols:
                ch = line[cx]
                color = palette.get(ch)
                if color is not None:
                    start = cx
                    while cx < n_cols and line[cx] == ch:
                        cx += 1
                    fill_rect(x + start * scale, y + ry * scale, (cx - start) * scale, scale, color)
                else:
                    cx += 1
        self._mark_dirty(y, n_rows * scale)

    def text(self, s, x, y, scale, color):
        if not s:
            return
        if scale == 1:
            # Direct C framebuf.text path (~20x faster than Python 8x8 bit unrolling on ESP32)
            self._fb.text(s, x, y, color)
            self._mark_dirty(y, 8)
            return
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
        self._mark_dirty(y, 8 * scale)


def mode_of(st):
    """Returns (word, background, reason text)."""
    stop = st.get("stop", STOP_IDLE)
    reason = _STOP_TEXT[stop] if 0 <= stop < len(_STOP_TEXT) else "?"
    if st.get("maintenance"):
        return "MAINT", BLUE, ("EXIT %ds" % st["maint_s"]) if st.get("maint_s") else ""
    if st.get("driving"):
        return "DRIVE", GREEN, ""
    if st.get("owner", OWNER_NONE) != OWNER_NONE:
        return "ARMED", AMBER, ""
    if st.get("startup_error") or stop in _FAULT_STOPS:
        return "FAULT", RED, reason if stop in _FAULT_STOPS else "STARTUP"
    if stop != STOP_IDLE:
        return "STOP", GREY, reason
    return "IDLE", GREY, ""


def guidance(st):
    """Short on-screen instructions for the current trigger/action; pure, None when idle.

    Returns up to 4 lines of at most 8 characters each so every line fits the 128 px panel
    at the 2x text scale (8 chars * 16 px = 128 px). Rows are checked in order, first match
    wins; see the owner's requirement list. render() draws the lines as a full-screen card
    that replaces the normal status rows while the banner keeps the mode colour.
    """
    st = st or {}
    if st.get("shield") == "needs_power_cycle":
        # Shield stuck half-powered (USB 5 V back-feeds it): only a real power cycle recovers it.
        return ["UNPLUG", "USB, OFF", "10 S, ON"]
    if st.get("chassis") == "off":
        # Chassis switch off: motors, sonar and colour are unpowered; USB (or nothing) keeps the CyberPi alive.
        battery = st.get("battery")
        return ["CHASSIS", "OFF", "CHARGING" if st.get("charging") else "USB PWR",
                ("BAT %d%%" % battery) if battery is not None else ""]
    if st.get("level") == "critical" and not st.get("charging"):
        return ["BAT", "CRITICAL", "CHARGE", "NOW"]
    if st.get("gamepad_pairing"):
        left = st.get("pair_s")
        return ["PAIR PAD", "SHR/CRT", "+ PS", ("%ds" % left) if left else ""]
    if st.get("pad_connected"):
        pad_owner = st.get("pad_owner")
        armed = st.get("pad_armed")
        if armed is None:
            armed = (st.get("owner") == pad_owner) if pad_owner else st.get("driving")
        limit = st.get("pad_speed")
        sticks = st.get("pad_sticks")
        if sticks:
            return ["O=STOP", "PS=STOP"] if armed else ["HOLD", "L1+R1", "TO ARM"]
        if armed:
            lines = ["DRIVE", "O=STOP"]
            if limit:
                lines.append("LIM %d%%" % limit)
            return lines
        return ["PAD %d%%" % limit if limit else "PAD OK", "HOLD", "L1+R1", "TO ARM"]
    if st.get("maintenance"):
        left = st.get("maint_s")
        return ["MAINT", "USB REPL", "EXIT IN", ("%ds" % left) if left else ""]
    if st.get("ota_pending"):
        return ["NEW FW", "CONFIRM", "PENDING"]
    modules = st.get("modules")
    if modules is not None and "ultrasonic" not in modules and (st.get("boot_s") or 0) > 10:
        return ["SONAR?", "CHECK", "CABLE"]
    battery = st.get("battery")
    if battery is not None and battery < 15:
        return ["LOW BAT", "CHARGE"]
    return None


def _bolt(canvas, x, y, color):
    """Charging bolt, 12 x 16 px, drawn from four rectangles (no font glyph needed)."""
    canvas.rect(x + 6, y, 4, 4, color)
    canvas.rect(x + 4, y + 4, 4, 4, color)
    canvas.rect(x + 2, y + 8, 8, 2, color)
    canvas.rect(x + 4, y + 10, 4, 3, color)
    canvas.rect(x + 2, y + 13, 4, 3, color)


def _report(where, exc):
    """A failure of the display itself: console and event ring, never silent."""
    try:
        print("status_display:", where, repr(exc))
        import native_core

        native_core.event(3, ("display %s: %r" % (where, exc))[:50])
    except Exception:
        pass


_FOOTER_Y = 119


def _footer(canvas, st):
    """Bottom line (1x text): the last unacknowledged error in red, else the compact services line
    (W wifi, L link, M mavlink, S shield, P post: green ok, amber warn, red failed, grey not up yet)."""
    err = st.get("err")
    svc = st.get("svc")
    if err is None and not svc:
        return
    colours = {"green": GREEN, "amber": AMBER, "red": RED, "blue": BLUE, "grey": GREY}
    canvas.rect(0, _FOOTER_Y, WIDTH, HEIGHT - _FOOTER_Y, BLACK)
    if err:
        canvas.text(err[:16], 0, _FOOTER_Y + 1, 1, RED)
        return
    for index, (letter, key) in enumerate(svc):
        canvas.text(letter, 4 + 24 * index, _FOOTER_Y + 1, 1, colours.get(key, GREY))


def render_boot(canvas, model):
    """The boot list (visibility.boot_model): banner, then label, mark and detail of every service."""
    colours = {"blue": BLUE, "green": GREEN, "amber": AMBER, "red": RED, "grey": GREY}
    canvas.clear()
    word, key = model["banner"]
    bg = colours[key]
    canvas.rect(0, 0, WIDTH, 18, bg)
    canvas.text(word, (WIDTH - 16 * len(word)) // 2, 1, 2, WHITE)
    for index, (label, mark, key, detail) in enumerate(model["rows"]):
        y = 22 + 20 * index
        canvas.text(label, 0, y, 1, WHITE)
        canvas.text(mark, 104, y, 1, colours[key])
        if detail:
            canvas.text(detail[:15], 8, y + 10, 1, GREY if key == "grey" else colours[key])


def render(canvas, st):
    """Draws one frame for state dict `st` (see collect()). Pure layout; no hardware."""
    _render_status(canvas, st)
    _footer(canvas, st)


def _render_status(canvas, st):
    canvas.clear()
    word, bg, reason = mode_of(st)
    fg = BLACK if bg == AMBER else WHITE
    canvas.rect(0, 0, WIDTH, 48, bg)
    canvas.text(word, (WIDTH - 24 * len(word)) // 2, 4, 3, fg)
    compact_pad = st.get("pad_sticks") and st.get("pad_connected") and not st.get("gamepad_pairing")
    if reason and word != "STOP":
        canvas.text(reason, (WIDTH - 16 * len(reason)) // 2, 30, 2, fg)
    elif compact_pad:
        armed = st.get("pad_armed")
        label = "PAD ARMED" if armed else "PAD DISARMED"
        canvas.text(label, (WIDTH - 8 * len(label)) // 2, 28, 1, fg)
        sticks, limit = st["pad_sticks"], st.get("pad_speed")
        settings = "%d STICK%s" % (sticks, "S" if sticks == 2 else "")
        if limit:
            settings += "  %d%%" % limit
        canvas.text(settings, (WIDTH - 8 * len(settings)) // 2, 39, 1, fg)
    elif reason:
        canvas.text(reason, (WIDTH - 16 * len(reason)) // 2, 30, 2, fg)
    elif st.get("pad_mode") is not None and not st.get("pad_connected") and not st.get("gamepad_pairing"):
        text = "BT READY" if st["pad_mode"] else "BT OFF"
        canvas.text(text, (WIDTH - 8 * len(text)) // 2, 32, 1, fg)

    lines = guidance(st)
    if lines is not None:
        # Guidance card: 2x text (16 px tall lines, 19 px pitch) centred under the banner.
        y = 52
        for line in lines:
            if line:
                canvas.text(line, (WIDTH - 16 * len(line)) // 2, y, 2, WHITE)
            y += 19
        cue = st.get("pad_cue")
        if compact_pad and cue in (1, 2, 3) and y <= 110:
            label = ("", "HORN", "HELLO", "SONAR")[cue]
            canvas.text(label, (WIDTH - 8 * len(label)) // 2, 110, 1, WHITE)
        return

    ip = st.get("ip")
    if ip:
        canvas.text("WIFI", 0, 52, 2, GREEN)
        tail = "." + ip.split(".")[-1]
        canvas.text(tail, WIDTH - 16 * len(tail), 52, 2, WHITE)
    elif st.get("ap_active"):
        canvas.text("AP", 0, 52, 2, AMBER)
        ap_ip = st.get("ap_ip") or "192.168.4.1"
        tail = "." + ap_ip.split(".")[-1]
        label = ("AP" + tail) if len(tail) <= 3 else "SETUP"
        canvas.text(label, WIDTH - 16 * len(label), 52, 2, CYAN)
    else:
        canvas.text("NO WIFI", 0, 52, 2, RED)

    tcp_color = (AMBER if st.get("tcp_armed") else GREEN) if st.get("tcp_open") else GREY
    canvas.text("TCP", 0, 70, 2, tcp_color)
    # USB: grey = nothing, white = USB power only (a charger or an idle computer), green = a computer talking
    # over the Link (no VBUS sense exists, docs/POWER.md "USB").
    usbp = st.get("usbp")
    canvas.text("USB", 64, 70, 2, GREEN if usbp == "host_active" or (usbp is None and st.get("usb"))
                else WHITE if usbp == "power_only" else GREY)

    battery = st.get("battery")
    if battery is None:
        canvas.text("BAT --", 0, 88, 2, GREY)
    else:
        color = RED if battery < 20 else AMBER if battery < 40 else GREEN
        canvas.text("BAT %d%%" % battery, 0, 88, 2, color)
        if st.get("charging"):
            _bolt(canvas, 114, 88, AMBER)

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


def _call(fn, *args):
    """Calls fn(*args); returns None when the callable is missing or raises (older images)."""
    if fn is None:
        return None
    try:
        return fn(*args)
    except Exception:
        return None


def collect(speed=None, wlan=None):
    """Reads the live robot state. Every source is optional; failures leave fields unset."""
    st = {}
    try:
        import native_core
        info = native_core.status()
        st["owner"] = info.get("motion_owner", 0)
        st["driving"] = info.get("driving", False)
        st["maintenance"] = info.get("maintenance", False)
        st["maint_s"] = info.get("maintenance_idle_s", 0)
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
    try:  # power-state model (docs/POWER.md "Power state"); absent on older images
        import native_core
        power = native_core.power_state()
        if power.get("valid"):
            st["chassis"] = power.get("chassis")
            st["charging"] = power.get("supply") == "usb_charging"
            st["level"] = power.get("battery_level")
            st["usbp"] = power.get("usb")
            if power.get("battery_percent") is not None:
                st["battery"] = power["battery_percent"]
            elif "battery" in st:
                del st["battery"]  # a value the model does not trust is not shown
    except Exception:
        pass
    try:  # guidance inputs (see guidance()): every hook is optional on older images
        import native_core
        pairing = _call(getattr(native_core, "gamepad_pairing", None))
        if pairing is None:  # no function: a newer status() may expose the flag instead
            pairing = (_call(getattr(native_core, "status", None)) or {}).get("gamepad_pairing", False)
        st["gamepad_pairing"] = bool(pairing)
        if isinstance(pairing, int) and not isinstance(pairing, bool) and pairing > 0:
            st["pair_s"] = pairing  # seconds left in the pairing window, if the native returns one
        pad = _call(getattr(native_core, "gamepad", None))
        if isinstance(pad, dict):
            st["pad_connected"] = True
            st["pad_owner"] = pad.get("owner") or None
            st["pad_speed"] = pad.get("speed_percent")
            st["pad_sticks"] = pad.get("steering_sticks")
            st["pad_cue"] = pad.get("cue")
            if pad.get("mode") in ("armed", "disarmed"):
                st["pad_armed"] = pad["mode"] == "armed"
            color = pad.get("lightbar_rgb")
            if color and any(color):
                st["pad_rgb"] = color
        st["pad_mode"] = _call(getattr(native_core, "gamepad_mode", None))
        health = _call(getattr(native_core, "health", None)) or {}
        if health.get("gamepad_connected"):
            st["pad_connected"] = True
        if health.get("gamepad_reboot_needed"):
            st["bt_reboot"] = True
        if isinstance(health.get("mem"), dict) and health["mem"].get("bt_released"):
            st["bt_released"] = True
        if health.get("gamepad_idle_s"):
            st["pad_idle_s"] = int(health["gamepad_idle_s"])
        if health.get("gamepad_auto_wake"):
            st["bt_auto_wake"] = True
        if health.get("gamepad_poll_cycles"):
            st["bt_poll_cycles"] = int(health["gamepad_poll_cycles"])
        ota = _call(getattr(native_core, "ota_state", None))
        if ota is not None and len(ota) > 1:
            st["ota_pending"] = bool(ota[1])
        shield = _call(getattr(native_core, "shield_state", None))
        if isinstance(shield, dict):
            st["shield"] = "needs_power_cycle" if shield.get("needs_power_cycle") else shield.get("state")
        mods = _call(getattr(native_core, "modules", None))
        if mods is not None:
            st["modules"] = list(mods)
            if "ultrasonic" not in st["modules"] and _boot_ms is not None:
                # only age the check while the card condition can fire, so the 2 Hz redraw
                # stays change-driven otherwise (the countdown then ticks once per second)
                import time
                st["boot_s"] = time.ticks_diff(time.ticks_ms(), _boot_ms) // 1000
        vb = _call(getattr(native_core, "virtual_bumper", None))
        if isinstance(vb, dict):
            st["bump_seq"] = int(vb.get("events", 0))
            st["bump_kind"] = str(vb.get("last_kind", "")).upper()
            st["bump_region"] = str(vb.get("last_region", "")).upper()
    except Exception:
        pass
    try:
        if wlan is not None and wlan.isconnected():
            st["ip"] = wlan.ifconfig()[0]
    except Exception:
        pass
    try:
        portal = _portal
        if portal is not None and getattr(portal, "active", False):
            pinfo = portal.info()
            st["ap_active"] = True
            st["ap_ssid"] = pinfo.get("ssid", "")
            st["ap_ip"] = pinfo.get("ip", "")
    except Exception:
        pass
    try:  # services line and the last error (visibility.py)
        import visibility

        st.update(visibility.screen_fields())
    except ImportError:
        pass
    except Exception as e:
        _report("visibility", e)
    return st


def _update_led_motion(st, info):
    """Refresh motion fields on the LED tick, independently of the slower LCD scan."""
    for key, native_key in (("owner", "motion_owner"), ("driving", "driving"), ("maintenance", "maintenance"),
                            ("stop", "stop_reason"), ("tcp_open", "tcp_open"), ("tcp_armed", "tcp_armed")):
        if native_key in info:
            st[key] = info[native_key]


class Lcd:
    """ST7789 CyberPi panel: SPI for pixels, AW9523B (I2C) for D/C, RESET and backlight."""

    def __init__(self):
        from machine import Pin, SPI

        self._native = native_board_io()
        self._i2c = None
        # miso is pinned to GPIO26: the SPI default (GPIO19) is the I2C SDA line.
        self._spi = SPI(2, baudrate=20000000, polarity=0, phase=0,
                        sck=Pin(4), mosi=Pin(2), miso=Pin(26))
        self._cs = Pin(12, Pin.OUT, value=1)
        if self._native is not None:
            # The native task owns the bus and has configured the LCD pins as outputs.
            import time
            for _ in range(100):
                if self._native.lcd_pins(0, 0):
                    break
                time.sleep_ms(20)
            return
        from machine import SoftI2C
        self._i2c = i2c = SoftI2C(scl=Pin(18), sda=Pin(19), freq=100000)
        # P1 pins as outputs in GPIO (not LED) mode; keep the other pins as they are.
        i2c.writeto_mem(_EXPANDER, 0x05, bytes([i2c.readfrom_mem(_EXPANDER, 0x05, 1)[0] & ~_OUTPUT_MASK]))
        i2c.writeto_mem(_EXPANDER, 0x13, bytes([i2c.readfrom_mem(_EXPANDER, 0x13, 1)[0] | _OUTPUT_MASK]))
        self._out = i2c.readfrom_mem(_EXPANDER, 0x03, 1)[0]

    def _pins(self, set_bits=0, clear_bits=0):
        if self._native is not None:
            self._native.lcd_pins(set_bits, clear_bits)
            return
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

    def sleep(self, asleep):
        """Panel sleep for the peripheral power API: SLPIN (0x10) / SLPOUT (0x11) + DISPON. The RAM is kept."""
        import time

        if asleep:
            self._command(0x28)  # DISPOFF
            self._command(0x10)  # SLPIN
            time.sleep_ms(5)
        else:
            self._command(0x11)  # SLPOUT
            time.sleep_ms(120)
            self._command(0x29)  # DISPON
            time.sleep_ms(20)

    def flush_band(self, buffer, y0=0, y1=HEIGHT):
        """Zero-copy partial horizontal strip SPI flush [y0, y1) for low-latency, low-CPU updates."""
        y0 = 0 if y0 < 0 else y0
        y1 = HEIGHT if y1 > HEIGHT else y1
        if y0 >= y1:
            return
        self._command(0x2A, bytes([0, _XSTART, 0, _XSTART + WIDTH - 1]))
        self._command(0x2B, bytes([0, _YSTART + y0, 0, _YSTART + y1 - 1]))
        self._cs(0)
        self._pins(clear_bits=_DC)
        self._spi.write(b"\x2C")
        self._pins(set_bits=_DC)
        mv = buffer if isinstance(buffer, memoryview) else memoryview(buffer)
        self._spi.write(mv[y0 * WIDTH * 2:y1 * WIDTH * 2])
        self._cs(1)

    def flush(self, buffer):
        self.flush_band(buffer, 0, HEIGHT)


class NativeLeds:
    """LED bar through native_core.leds (PWM task, real colours). Yields while an app owns it."""

    def __init__(self, native):
        self._native = native
        self._closed = False

    def show(self, word):
        if self._closed:
            return
        # Re-sent every tick: cheap (the task writes only changed words), refuses while an
        # app owns the LEDs or the bus task is not ready, and repaints after led.release().
        self._native.leds(led_rgb(word), False)

    def show_frame(self, frame):
        """Sends a ready-made led_frame() 15-tuple; same ownership semantics as show()."""
        if self._closed:
            return
        self._native.leds(frame, False)

    def off(self):
        self._closed = True
        try:
            self._native.leds_off(False)
        except Exception:
            pass


def make_leds(lcd):
    """NativeLeds when native_core owns the bus, else the SoftI2C Leds on the Lcd's bus."""
    native = native_board_io()
    if native is not None:
        return NativeLeds(native)
    return Leds(lcd._i2c)


class Leds:
    """SoftI2C fallback (QEMU/older images). CyberPi LED bar mirroring the display mode. Shares the Lcd's I2C bus.

    Read-modify-write only: the LCD pins (0x58 channels 12, 13, 15) are never touched.
    Writes happen only when the derived output changes. No brightness control exists on
    this arrangement (full rail current); colours are on/off per R/G/B channel.
    """

    def __init__(self, i2c):
        self._i2c = i2c
        self._closed = False
        self._out = None
        self._rmw(_SINK, 0x12, _SINK_MASK & 0xFF, True)   # sink pins: GPIO mode
        self._rmw(_SINK, 0x13, _SINK_MASK >> 8, True)
        i2c.writeto_mem(_SINK, 0x11, b"\x10")            # push-pull outputs
        self._rmw(_SINK, 0x04, _SINK_MASK & 0xFF, False)  # outputs
        self._rmw(_SINK, 0x05, _SINK_MASK >> 8, False)
        self._write_sink(_ALL_HIGH)                       # all high = dark
        self._rmw(_EXPANDER, 0x11, 0x03, False)           # GCR range bits only
        self._rmw(_EXPANDER, 0x12, _RAIL_MASK & 0xFF, False)  # LED mode (bit 0 = LED)
        self._rmw(_EXPANDER, 0x13, _RAIL_MASK >> 8, False)
        for reg in _RAIL_DIM:
            i2c.writeto_mem(_EXPANDER, reg, b"\xff")

    def _rmw(self, addr, reg, mask, set_bits):
        old = self._i2c.readfrom_mem(addr, reg, 1)[0]
        new = (old | mask) if set_bits else (old & ~mask)
        self._i2c.writeto_mem(addr, reg, bytes([new & 0xFF]))

    def _write_sink(self, out):
        """Writes the sink outputs (bit set = pin high = die dark)."""
        self._i2c.writeto_mem(_SINK, 0x02, bytes([out & 0xFF]))
        self._i2c.writeto_mem(_SINK, 0x03, bytes([(out >> 8) & 0xFF]))
        self._out = out

    def show(self, word):
        if self._closed:
            return
        out = _ALL_HIGH
        for channel in led_sink_channels(word):
            out &= ~(1 << channel)
        if out != self._out:
            self._write_sink(out)

    def off(self):
        self._closed = True
        try:
            if self._out != _ALL_HIGH:
                self._write_sink(_ALL_HIGH)
        except Exception:
            pass


_running = False
_wlan = None
_portal = None
_leds = None
_boot_ms = None  # display-thread start (set by _run), ages the "modules missing" guidance check


_post = None  # power-on self-test state while selftest.run() is active (selftest.py)
_lcd_ok = False


def post_set(state):
    """Hands the display and LEDs to the power-on self-test (selftest.screen_model / led_frame)."""
    global _post
    _post = state


def post_clear():
    global _post
    _post = None


def lcd_ok():
    """True once the LCD init sequence completed (self-test check)."""
    return _lcd_ok


def render_post(canvas, model):
    """Draws the self-test screen: banner, 14 checks in two columns with their marks, then up to 3 lines."""
    colours = {"blue": BLUE, "green": GREEN, "amber": AMBER, "red": RED, "grey": GREY}
    canvas.clear()
    word, key = model["banner"]
    bg = colours[key]
    canvas.rect(0, 0, WIDTH, 18, bg)
    canvas.text(word, (WIDTH - 16 * len(word)) // 2, 1, 2, BLACK if bg == AMBER else WHITE)
    for index, (label, mark, key) in enumerate(model["cells"]):
        x = 4 + 64 * (index // 7)
        y = 22 + 10 * (index % 7)
        canvas.text(label, x, y, 1, WHITE)
        canvas.text(mark, x + 40, y, 1, colours[key])
    y = 96
    for line in model["lines"][:3]:
        canvas.text(line[:16], 0, y, 1, WHITE)
        y += 10


def set_wlan(wlan):
    """Hands over the STA interface; the display never constructs it (avoids a driver-init race)."""
    global _wlan
    _wlan = wlan


def set_portal(portal):
    """Registers the cooperative setup_portal.SetupPortal (polled here; zero extra _thread stack)."""
    global _portal
    _portal = portal


def _service_panel(lcd, asleep):
    """Applies native_core.lcd_panel_request() (peripheral power API) and reports the real state back.
    Returns the new asleep flag; the panel stays in SLPIN only while the firmware asks for it."""
    import native_core

    want = native_core.lcd_panel_request()  # True = awake wanted
    if want is None or bool(want) == (not asleep):
        return asleep
    lcd.sleep(not want)
    native_core.peripheral_report("lcd_panel", 1 if want else 0)
    return not want


def _display_open():
    """False while the debug gate 'display' is closed (native_core.debug_gates)."""
    try:
        import native_core
        return bool(native_core.debug_gates().get("display", True))
    except Exception:
        return True


def _poll_selftest():
    """Serves a MAV_CMD_USER_3 rerun request: selftest.poll() starts a one-shot thread for it (the display thread
    itself must keep drawing the self-test screen)."""
    try:
        import selftest

        poll = getattr(selftest, "poll", None)
        if poll is not None:
            poll()
    except ImportError:
        pass
    except Exception as e:
        _report("selftest poll", e)


def _present_screen(mode):
    """Tell native_core a redraw happened (counter + 16-bit content tag in the MAVLink presentation)."""
    try:
        import native_core
        tag = 0
        for ch in str(mode):
            tag = (tag * 31 + ord(ch)) & 0xFFFF
        native_core.present_screen(tag)
    except Exception:
        pass


def _reset_dirty(canvas):
    reset = getattr(canvas, "reset_dirty", None)
    if reset is not None:
        reset()


def _flush_canvas(canvas, lcd):
    """Flushes only the dirty vertical strip when supported, else falls back to full flush."""
    dirty_band = getattr(canvas, "dirty_band", None)
    flush_band = getattr(lcd, "flush_band", None)
    if dirty_band is not None and flush_band is not None:
        band = dirty_band()
        if band is not None:
            flush_band(canvas.buffer, band[0], band[1])
        return
    lcd.flush(canvas.buffer)


def _run():
    global _running, _leds, _boot_ms
    import time

    global _lcd_ok
    canvas = Canvas()
    lcd = Lcd()
    lcd.init()
    _lcd_ok = True
    leds = None
    try:
        leds = _leds = make_leds(lcd)
    except Exception:
        pass
    speed = _Speed()
    car = CarLights()
    shown = None
    st = {}
    start_ms = time.ticks_ms()
    last_led_ms = None
    last_collect_ms = None
    last_post_ms = None
    _boot_ms = start_ms
    panel_asleep = False
    try:
        import native_core
        native_core.peripheral_report("lcd_panel", 1)  # init() left the panel awake
    except Exception:
        pass
    frame_leds = isinstance(leds, NativeLeds)
    last_led = None
    post_shown = None
    boot_shown = None
    menu = None
    try:
        import device_menu
        menu = device_menu.DeviceMenu()
    except ImportError:
        pass
    except Exception as e:
        _report("device_menu", e)
    while _running:
        post = _post
        if post is not None:  # power-on self-test owns the screen and the LEDs (selftest.py)
            try:
                import selftest

                t_ms = time.ticks_diff(time.ticks_ms(), post["t0"])
                key = (post.get("phase"), tuple(post["results"]), post.get("needs_power_cycle"))
                if key != post_shown and not panel_asleep:
                    _reset_dirty(canvas)
                    render_post(canvas, selftest.screen_model(post))
                    _flush_canvas(canvas, lcd)
                    _present_screen("POST")
                    post_shown = key
                if leds is not None and frame_leds:
                    leds.show_frame(selftest.led_frame(post, t_ms))
                    last_led = None
            except Exception:
                post_shown = None
            time.sleep_ms(100)
            continue
        if post_shown is not None:  # self-test finished: redraw the normal status at once
            post_shown = None
            shown = None
        try:
            import visibility

            if visibility.boot_active() and not panel_asleep:  # boot list: what has started, what failed
                model = visibility.boot_model()
                if model != boot_shown:
                    _reset_dirty(canvas)
                    render_boot(canvas, model)
                    _flush_canvas(canvas, lcd)
                    _present_screen("BOOT")
                    boot_shown = model
                time.sleep_ms(100)
                continue
            if boot_shown is not None:
                boot_shown = None
                shown = None
        except ImportError:
            pass
        except Exception as e:
            _report("boot screen", e)
        if not _display_open():  # debug mode (docs/DEBUG.md): display and LED bar off the bus
            time.sleep_ms(100)
            continue
        sleep_step = 100
        try:
            level = _power_level()
            if level == "deep":  # the firmware drives the LEDs itself; touch neither LCD nor LEDs
                last_led = None
                shown = None
                time.sleep_ms(100)
                continue
            standby = level == "standby"
            try:
                was_asleep = panel_asleep
                panel_asleep = _service_panel(lcd, panel_asleep)
                if was_asleep and not panel_asleep:
                    shown = None  # redraw after SLPOUT
            except Exception:
                pass
            now_ms = time.ticks_ms()
            t_rel_ms = time.ticks_diff(now_ms, start_ms)
            if last_post_ms is None or time.ticks_diff(now_ms, last_post_ms) >= 500:
                _poll_selftest()
                last_post_ms = now_ms

            # Cooperative maintenance webserver poll (zero extra _thread stack; docs/MEMORY.md).
            portal = _portal
            if portal is not None and getattr(portal, "active", False):
                try:
                    if portal.poll():
                        sleep_step = 20
                    else:
                        sleep_step = min(sleep_step, 40)
                except Exception as e:
                    _report("portal", e)

            # Adaptive button poll: 10 Hz idle (low CPU), 20 Hz when menu/steer active (low latency).
            # Hardware CPU1 task latches sticky pressed bits at 25 Hz so no tap is missed while idle.
            ui_changed = False
            if menu is not None and not standby:
                ui_changed = menu.step(t_rel_ms, st)
                if menu.active or ui_changed:
                    sleep_step = 50

            collect_period = 200 if (menu is not None and menu.screen == "view") else 500
            due_collect = last_collect_ms is None or time.ticks_diff(now_ms, last_collect_ms) >= collect_period
            sample_now = (due_collect or ui_changed) and not standby and not panel_asleep
            if sample_now:
                st = collect(speed, _wlan)
                if "speed" in st and st["speed"] is not None:
                    st["speed"] = round(st["speed"], 1)
                last_collect_ms = now_ms
                if menu is not None:
                    menu.events.update(st, t_rel_ms)

            if leds is not None and (last_led_ms is None or time.ticks_diff(now_ms, last_led_ms) >= 100):
                elapsed = 0 if last_led_ms is None else max(0, time.ticks_diff(now_ms, last_led_ms))
                last_led_ms = now_ms
                if standby and frame_leds:  # one slow breathe on LED 3 only
                    frame = standby_led_frame(t_rel_ms)
                    if frame != last_led:
                        leds.show_frame(frame)
                        last_led = frame
                else:
                    import native_core
                    info = native_core.status()
                    # Keep the LCD snapshot separate. Mutating shown would hide changes on its next redraw.
                    led_state = dict(st)
                    _update_led_motion(led_state, info)
                    lights = car.update(native_core.encoders(), led_state.get("driving", False), elapsed)
                    if frame_leds:
                        leds.show_frame(led_frame(led_state, lights, t_rel_ms, booting=t_rel_ms < 1500))
                        last_led = None
                    else:  # SoftI2C fallback keeps the mode words
                        word = mode_of(led_state)[0]
                        if lights and word not in ("FAULT", "MAINT"):
                            word = lights
                        leds.show(word)
                        last_led = None

            can_draw = (sample_now or ui_changed or (menu is not None and menu.screen in ("steer", "explore", "view"))) and not standby and not panel_asleep
            if can_draw:
                if menu is not None:
                    cur_key = menu.render_key(st, t_rel_ms)
                    if cur_key != shown:
                        _reset_dirty(canvas)
                        menu.render(canvas, _self_module(), st, t_rel_ms)
                        _flush_canvas(canvas, lcd)
                        _present_screen(menu.screen.upper() if menu.active else mode_of(st)[0])
                        shown = cur_key
                elif st != shown:
                    _reset_dirty(canvas)
                    render(canvas, st)
                    _flush_canvas(canvas, lcd)
                    _present_screen(mode_of(st)[0])
                    shown = st
        except Exception:
            shown = None
        time.sleep_ms(sleep_step)
    if menu is not None:
        menu._close_to_status()
    if leds is not None:
        leds.off()


def _self_module():
    import sys
    return sys.modules[__name__]


def start():
    """Starts the 2 Hz display thread (stack 8192, then smaller when internal RAM is short). Returns False and
    reports the error (console, event ring, boot list) instead of raising."""
    global _running
    if _running:
        return True
    try:
        import _thread
    except ImportError:
        return False
    last = None
    for stack in (8192, 6144, 4096):
        try:
            _thread.stack_size(stack)
            _running = True
            _thread.start_new_thread(_guarded, ())
            return True
        except Exception as e:
            _running = False
            last = e
            _report("thread %d" % stack, e)
    try:
        import visibility

        visibility.error("display thread", last)
    except Exception as e:
        print("status_display: cannot report:", repr(e))
    return False


def _guarded():
    global _running
    try:
        _run()
    except Exception as e:
        _report("stopped", e)
    _running = False


def stop():
    global _running
    _running = False
    try:
        if _leds is not None:
            _leds.off()
    except Exception:
        pass
