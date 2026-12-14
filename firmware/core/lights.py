# OpenMBot module lights for the mBuild modules on the mBot2 shield. Install as /lights.py.
# Docs: docs/LED.md ("Module lights"). Eye brightness was measured on the robot: the
# module's native scale is 0..100 (0 = off, 30 = clearly lit) and is sent verbatim.
# All functions raise ValueError on bad input and return True when the frame was queued.

import _thread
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
# Index map (ASSUMED, to be verified on the robot): 0-3 the left eye ring, 4-7 the
# right eye ring, order around each ring unknown.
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