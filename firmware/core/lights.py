# OpenMBot module lights for the mBuild modules on the mBot2 shield. Install as /lights.py.
# Docs: docs/LED.md ("Module lights"). Eye brightness was measured on the robot: the
# module's native scale is 0..100 (0 = off, 60 clearly lit, 100 full; camera-verified)
# and is sent verbatim.
# All functions raise ValueError on bad input and return True when the frame was queued.

import _thread
import math
import time

_COLOURS = {
    "black": 0, "red": 1, "orange": 2, "yellow": 3, "green": 4,
    "cyan": 5, "blue": 6, "purple": 7, "white": 8,
}
_QUAD, _DUAL = 0x6320, 0x6311
_native = None
_player = None  # [stop flag] list of the running eyes_play thread, or None

_BRIGHT, _DIM = 100, 10


def _core():
    global _native
    if _native is None:
        import native_core
        if not hasattr(native_core, "sonar_eyes"):
            raise OSError("native module lights not available")
        _native = native_core
    return _native


def _percent(value):
    if type(value) is not int or not 0 <= value <= 100:
        raise ValueError("level must be an int 0..100")
    return value


def _block(block):
    if type(block) is not int or not 1 <= block <= 127:
        raise ValueError("block must be an int 1..127")
    return block


def _default_block(kind):
    """Block native_core discovered for `kind` ('ultrasonic' / 'quad_color'), else 1."""
    core = _core()
    modules = getattr(core, "modules", None)
    if modules is not None:
        found = modules().get(kind)
        if found is not None:
            return _block(found)
    return 1


def eyes(level, block=None):
    """Ultrasonic eye LEDs: one level 0..100 for all, or a sequence of 8 levels.

    The default block is the one native_core.modules() found for 'ultrasonic'."""
    if isinstance(level, (tuple, list)):
        if len(level) != 8:
            raise ValueError("need 8 levels")
        value = tuple(_percent(v) for v in level)
    else:
        value = _percent(level)
    if block is None:
        block = _default_block("ultrasonic")
    _pause_character()
    return _core().sonar_eyes(value, _block(block))


def eyes_off(block=None):
    return eyes(0, block)


def color_light(colour, block=None, dual=False):
    """Colour sensor light: a colour name or a mode int 0..8 (mapping unverified).

    The default block is the one native_core.modules() found for 'quad_color'."""
    if isinstance(colour, str):
        key = colour.strip().lower()
        if key not in _COLOURS:
            raise ValueError("unknown colour: " + colour)
        mode = _COLOURS[key]
    elif type(colour) is int and 0 <= colour <= 8:
        mode = colour
    else:
        raise ValueError("colour must be a name or an int 0..8")
    if block is None:
        block = _default_block("quad_color")
    return _core().color_light(mode, _block(block), _DUAL if dual else _QUAD)


def color_light_off(block=None, dual=False):
    return color_light("black", block, dual)


# Eye presets for eyes_play. Each generator yields (delay_ms, eight levels).
# Eye segments: 0-3 the robot's right eye (left eye as seen from the front), 4-7 the
# other; see EYE_SEGMENTS below for the provisional order around each ring.
def _gen_blink():
    while True:
        yield 2700, [_BRIGHT] * 8
        yield 300, [0] * 8


def _gen_look_left():
    while True:
        yield 1000, [_BRIGHT] * 4 + [_DIM] * 4


def _gen_look_right():
    while True:
        yield 1000, [_DIM] * 4 + [_BRIGHT] * 4


def _gen_breathe():
    level, step = 5, 1
    while True:
        yield 40, [level] * 8
        level += step
        if level >= 60:
            level, step = 59, -1
        elif level <= 5:
            level, step = 6, 1


def _gen_scan():
    position = 0
    while True:
        levels = [_DIM] * 8
        levels[position] = _BRIGHT
        yield 80, levels
        position = (position + 1) % 8


_PRESETS = {
    "blink": _gen_blink,
    "look_left": _gen_look_left,
    "look_right": _gen_look_right,
    "breathe": _gen_breathe,
    "scan": _gen_scan,
}


def _wait_ms(stop, ms):
    while ms > 0 and not stop[0]:
        step = 20 if 20 < ms else ms
        time.sleep_ms(step)
        ms -= step


def _run_preset(name, seconds, stop):
    global _player
    total_ms = None if seconds is None else int(seconds * 1000)
    elapsed_ms = 0
    try:
        for delay_ms, levels in _PRESETS[name]():
            if stop[0]:
                return
            eyes(levels)
            if total_ms is not None and elapsed_ms >= total_ms:
                eyes_off()
                return
            step = delay_ms if total_ms is None else min(delay_ms, total_ms - elapsed_ms)
            _wait_ms(stop, step)
            elapsed_ms += step
    finally:
        if _player is stop:
            _player = None


def eyes_play(name, seconds=None):
    """Run an eye preset ('blink', 'look_left', 'look_right', 'breathe', 'scan') in a
    background thread until eyes_stop(), or for `seconds` and then off. Returns True."""
    global _player
    if name not in _PRESETS:
        raise ValueError("unknown preset: " + repr(name))
    if seconds is not None and (type(seconds) not in (int, float) or seconds <= 0):
        raise ValueError("seconds must be a positive number or None")
    eyes_stop()
    _pause_character()
    stop = [False]
    _player = stop
    _thread.start_new_thread(_run_preset, (name, seconds, stop))
    return True


def eyes_stop():
    """Stop a running eyes_play animation and turn the eyes off."""
    global _player
    player, _player = _player, None
    if player is not None:
        player[0] = True
    eyes_off()


# --- Eye "character" layer ---------------------------------------------------------
# Expressions are pure frame functions (name, t in seconds) -> 8 ints 0..100;
# character(on) runs a 20 Hz _thread that picks an expression from robot state,
# smooths it per segment and sends only changed frames. MicroPython-compatible:
# math, time and _thread only.

# Segment map, camera-verified on the robot: values 0-3 drive the robot's RIGHT eye
# (the left eye as seen from the front), 4-7 the other eye; index 0 is the upper-left
# quarter of that ring as seen from the front. The order of 1-3 / 5-7 around the ring
# is not mapped yet, so this ONE table assumes clockwise as seen from the front
# starting top-left: 0 top-left, 1 top-right, 2 bottom-right, 3 bottom-left (same for
# 4-7). PROVISIONAL -- keep every expression reading the map from here.
EYE_SEGMENTS = {
    "right": (0, 1, 2, 3),
    "left": (4, 5, 6, 7),
}
_UPPER = tuple(s for segs in EYE_SEGMENTS.values() for s in segs[:2])
_LOWER = tuple(s for segs in EYE_SEGMENTS.values() for s in segs[2:])


def _clamp(value):
    """Float -> int 0..100, rounding to nearest."""
    if value < 0:
        return 0
    if value > 100:
        return 100
    return int(value + 0.5)


def _rand(n):
    """Seeded LCG (glibc constants): n -> 0.0..1.0, pure and deterministic."""
    return ((n * 1103515245 + 12345) & 0x7FFFFFFF) / 2147483648.0


def _tri(phase, width):
    """Smooth 0 -> 1 -> 0 closure over [0, width), else 0."""
    if 0.0 <= phase < width:
        return math.sin(math.pi * phase / width)
    return 0.0


def _idle_blink(t):
    """Closure 0..1 of the idle blink: one short blink per 5 s slot at an LCG-seeded
    time and width, so a blink always falls inside any 7 s window."""
    slot = int(t / 5.0)
    start = slot * 5.0 + 0.5 * _rand(slot + 91)
    return _tri(t - start, 0.12 + 0.08 * _rand(slot + 577))


def _halves(upper, lower):
    frame = [0] * 8
    for i in _UPPER:
        frame[i] = upper
    for i in _LOWER:
        frame[i] = lower
    return frame


def _frame_idle(t):
    base = 22.5 + 12.5 * math.sin(2.0 * math.pi * t / 4.0)
    level = _clamp(base * (1.0 - 0.92 * _idle_blink(t)))
    return [level] * 8


def _frame_blink(t):
    level = _clamp(70.0 * (1.0 - 0.95 * _tri(t % 3.0, 0.25)))
    return [level] * 8


def _frame_happy(t):
    bounce = 0.5 + 0.5 * math.sin(2.0 * math.pi * 1.2 * t)
    return _halves(_clamp(70.0 + 30.0 * bounce), _clamp(25.0 + 15.0 * bounce))


def _frame_sleepy(t):
    slow = 0.5 + 0.5 * math.sin(2.0 * math.pi * t / 7.0)
    return _halves(_clamp(5.0 * slow), _clamp(10.0 + 12.0 * slow))


def _frame_curious(t):
    side = math.sin(2.0 * math.pi * t / 3.0)
    right = _clamp(50.0 - 38.0 * side)
    left = _clamp(50.0 + 38.0 * side)
    frame = [0] * 8
    for i in EYE_SEGMENTS["right"]:
        frame[i] = right
    for i in EYE_SEGMENTS["left"]:
        frame[i] = left
    return frame


def _frame_alert(t):
    phase = t % 1.6
    close = _tri(phase, 0.12)
    second = _tri(phase - 0.22, 0.12)
    if second > close:
        close = second
    return [_clamp(100.0 - 92.0 * close)] * 8


def _frame_look_left(t):
    frame = [15] * 8
    for i in EYE_SEGMENTS["left"]:
        frame[i] = 90
    return frame


def _frame_look_right(t):
    frame = [15] * 8
    for i in EYE_SEGMENTS["right"]:
        frame[i] = 90
    return frame


def _frame_sad(t):
    fade = 0.5 + 0.5 * math.cos(2.0 * math.pi * t / 8.0)
    return _halves(_clamp(3.0 * fade), _clamp(5.0 + 20.0 * fade))


def _frame_wink(t):
    close = _tri(t % 1.2, 0.5)
    off = _clamp(85.0 * (1.0 - 0.95 * close))
    frame = [0] * 8
    for i in EYE_SEGMENTS["right"]:
        frame[i] = 85
    for i in EYE_SEGMENTS["left"]:
        frame[i] = off
    return frame


_EXPRESSIONS = {
    "idle": _frame_idle,
    "blink": _frame_blink,
    "happy": _frame_happy,
    "sleepy": _frame_sleepy,
    "curious": _frame_curious,
    "alert": _frame_alert,
    "look_left": _frame_look_left,
    "look_right": _frame_look_right,
    "sad": _frame_sad,
    "wink": _frame_wink,
}


def expression_frame(name, t):
    """Pure character frame: an expression name and time `t` in seconds -> 8 ints 0..100."""
    try:
        gen = _EXPRESSIONS[name]
    except KeyError:
        raise ValueError("unknown expression: " + repr(name))
    return gen(t)


_CHAR_PERIOD = 0.05      # behaviour tick, 20 Hz
_CHAR_TAU = 0.12         # per-segment smoothing time constant, seconds
_CHAR_ALERT_M = 0.25     # sonar range (m) that means 'alert'
_CHAR_TURN_W = 0.3       # |yaw rate| that means turning
_CHAR_IDLE_S = 60.0      # seconds without driving before 'sleepy'
_CHAR_MOTION_S = 1.5     # seconds of 'alert' after a wake-on-motion event
_char = None             # running character state dict, or None


def _battery_percent(core):
    """Battery percent from native_core.battery() (mV tuple), or None if not fresh."""
    sample = core.battery()
    if sample is None or len(sample) < 4 or sample[3] != "fresh" or not sample[0]:
        return None
    percent = (sample[0] - 3300) // 9
    return 0 if percent < 0 else 100 if percent > 100 else percent


def _sonar_metres(core):
    """Sonar range in metres from native_core.sonar(), None when unavailable."""
    try:
        sample = core.sonar()
    except (AttributeError, OSError):
        return None
    if sample is None:
        return None
    return sample[0]


def _yaw_rate(core):
    """Fused (else wheel-only) yaw rate from native_core.odometry(), 0.0 on any gap."""
    try:
        odo = core.odometry()
        estimate = odo.get("fused")
        if estimate is None:
            estimate = odo.get("wheel_only")
        if estimate is not None:
            return estimate[4]
    except (AttributeError, KeyError, TypeError, IndexError, OSError):
        pass
    return 0.0


def _motion_count(core):
    """Wake-on-motion event count from native_core.motion_event(), None when unavailable."""
    try:
        return core.motion_event()[0]
    except (AttributeError, TypeError, IndexError, OSError):
        return None


def _pick_expression(core, state):
    """Expression for this tick from robot state; every read is guarded so the layer
    also works without native_core or with stale/unavailable sensors."""
    driving = False
    try:
        driving = bool(core.status().get("driving"))
    except (AttributeError, KeyError, TypeError, OSError):
        pass
    rng = _sonar_metres(core)
    now = state["t"]
    if driving or (rng is not None and rng < _CHAR_ALERT_M):
        state["idle_since"] = now
    try:
        percent = _battery_percent(core)
    except (AttributeError, KeyError, TypeError, OSError):
        percent = None
    motion = _motion_count(core)
    if motion is not None:
        previous = state.get("motion_n")
        state["motion_n"] = motion
        if previous is not None and motion != previous:  # tapped or moved: wake up and look
            state["idle_since"] = now
            state["motion_until"] = now + _CHAR_MOTION_S
    if percent is not None and percent < 20:
        return "sad"
    if rng is not None and rng < _CHAR_ALERT_M:
        return "alert"
    if driving:
        w = _yaw_rate(core)  # positive yaw turns to the chassis left
        if w > _CHAR_TURN_W:
            return "look_left"
        if w < -_CHAR_TURN_W:
            return "look_right"
        return "happy"
    if now < state.get("motion_until", 0.0):
        return "alert"
    if now - state["idle_since"] > _CHAR_IDLE_S:
        return "sleepy"
    return "idle"


def _eyes_raw(levels):
    """Send eight levels without pausing character mode (the behaviour loop's own path)."""
    try:
        block = _default_block("ultrasonic")
    except (OSError, ValueError):
        block = 1
    return _core().sonar_eyes(tuple(levels), block)


def _gate_open(name):
    """Debug-mode gate (docs/DEBUG.md): True unless native_core reports the gate closed."""
    try:
        return bool(_core().debug_gates().get(name, True))
    except Exception:
        return True


def _character_tick(state, dt):
    """One behaviour tick: pick the expression, smooth per segment (tau ~120 ms) and
    send only when the quantised frame changed. Returns the frame on the LEDs now."""
    state["t"] += dt
    target = expression_frame(_pick_expression(_core(), state), state["t"])
    levels = state["levels"]
    if levels is None:
        levels = state["levels"] = [0.0] * 8
    alpha = 1.0 - math.exp(-dt / _CHAR_TAU) if dt > 0 else 0.0
    for i in range(8):
        levels[i] += (target[i] - levels[i]) * alpha
    frame = tuple(_clamp(v) for v in levels)
    if frame != state["last_sent"]:
        state["last_sent"] = frame
        _eyes_raw(frame)
    return frame


def _character_loop(state):
    last_ms = None
    while not state["stop"][0]:
        now = time.ticks_ms()
        if last_ms is None:
            dt = _CHAR_PERIOD
        else:
            dt = time.ticks_diff(now, last_ms) / 1000.0
            if dt > 0.5:
                dt = 0.5
            elif dt < 0.0:
                dt = 0.0
        last_ms = now
        if not state["paused"] and _gate_open("eyes"):
            try:
                _character_tick(state, dt)
            except Exception:
                pass
        time.sleep_ms(int(_CHAR_PERIOD * 1000))


def _pause_character():
    """Manual eye calls pause behaviour mode until character(True) again."""
    if _char is not None:
        _char["paused"] = True


def character(on=True):
    """Expressive eye behaviour mode.

    `character(True)` starts a 20 Hz background thread that picks an expression from
    robot state each tick (driving turns, close sonar, idling, low battery) and sends
    smoothed eye frames only when they change. `eyes()` / `eyes_play()` calls pause it
    until the next `character(True)`. `character(False)` stops the thread and turns
    the eyes off. Returns True."""
    global _char
    if on:
        if _char is None:
            _char = {"stop": [False], "paused": False, "levels": None,
                     "last_sent": None, "t": 0.0, "idle_since": 0.0}
            _thread.start_new_thread(_character_loop, (_char,))
        else:
            _char["paused"] = False
        return True
    state, _char = _char, None
    if state is not None:
        state["stop"][0] = True
    eyes_off()
    return True