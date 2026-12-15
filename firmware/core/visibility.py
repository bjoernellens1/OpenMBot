"""Boot and error visibility (docs/STATUS.md "Visibility"): what is running, what failed, on the screen, in the
console and over MAVLink. Install as /visibility.py next to /main.py.

* service(name, state, detail): one line per service of the boot list (Wi-Fi, Link TCP, MAVLink, shield, POST).
* error(where, exc): records an error; it goes to the console, the native event ring (native_core.event, sent as
  STATUSTEXT and replayed to a host that connects later, health()['errors']) and the screen.
* boot_model() / screen_fields(): pure layouts for status_display.py (boot list while starting, a compact services
  line plus the last error afterwards, until acknowledged with ack() or 60 s have passed).
Nothing here raises: a failure of the reporting itself is printed.
"""
import time

try:
    _ticks = time.ticks_ms
    _tdiff = time.ticks_diff
except AttributeError:  # host tests
    def _ticks():
        return int(time.monotonic() * 1000)

    def _tdiff(a, b):
        return a - b

SERVICES = ("wifi", "link", "mavlink", "shield", "post")
LABELS = {"wifi": "WIFI", "link": "LINK TCP", "mavlink": "MAVLINK", "shield": "SHIELD", "post": "POST"}
LETTERS = {"wifi": "W", "link": "L", "mavlink": "M", "shield": "S", "post": "P"}
WAIT, RUN, OK, WARN, FAIL = "wait", "run", "ok", "warn", "fail"
MARKS = {WAIT: ("--", "grey"), RUN: ("..", "blue"), OK: ("OK", "green"), WARN: ("WN", "amber"), FAIL: ("XX", "red")}
SEV_ERROR, SEV_WARNING, SEV_INFO = 3, 4, 6
ERROR_SHOW_MS = 60000
BOOT_MAX_MS = 120000
RING = 8

_state = {name: (WAIT, "") for name in SERVICES}
_errors = []  # (ms, text), the last RING errors of this module (the native ring has them too)
_seq = 0
_acked = 0
_boot_done = False
_t0 = _ticks()


def describe(exc):
    """'OSError can't create thread' for an exception, the text itself for a string."""
    if isinstance(exc, str):
        return exc
    message = str(exc)
    return (type(exc).__name__ + (" " + message if message else "")).strip()


def _emit(severity, text):
    """Console + native event ring (STATUSTEXT). A failure to report is printed, never swallowed."""
    text = text[:50]
    try:
        print("om:", text)
    except Exception:
        pass
    try:
        import native_core

        native_core.event(severity, text)
    except ImportError:
        pass  # host or an image without the event ring: the console line above is all there is
    except Exception as e:
        print("om: event failed:", repr(e))


def event(text, severity=SEV_INFO):
    _emit(severity, text)


def service(name, state, detail="", report=True):
    """Sets the state of one boot-list service and reports it (report=False: screen only, for frequent progress
    updates). detail is shown beside it (<= 16 characters)."""
    _state[name] = (state, detail)
    if not report:
        return
    severity = {FAIL: SEV_ERROR, WARN: SEV_WARNING}.get(state, SEV_INFO)
    _emit(severity, ("%s %s %s" % (LABELS.get(name, name), state, detail)).strip())
    if state == FAIL:
        _record(("%s: %s" % (LABELS.get(name, name), detail)).strip())


def _record(text):
    global _seq
    _seq += 1
    _errors.append((_tdiff(_ticks(), _t0), text[:50]))
    del _errors[:-RING]


def error(where, exc=None, severity=SEV_ERROR):
    """Records and reports `where: exception`. Returns the text."""
    text = ("%s: %s" % (where, describe(exc)) if exc is not None else where)[:50]
    _record(text)
    _emit(severity, text)
    return text


def errors():
    return list(_errors)


def states():
    return dict(_state)


def ack():
    """Dismisses the error line on the status screen."""
    global _acked
    _acked = _seq


def boot_finish():
    global _boot_done
    _boot_done = True


def boot_active(now=None):
    """True while the boot list owns the screen: from import until boot_finish() (at most BOOT_MAX_MS)."""
    now = _ticks() if now is None else now
    return not _boot_done and _tdiff(now, _t0) < BOOT_MAX_MS


def _reset():
    """Host tests."""
    global _seq, _acked, _boot_done, _t0
    _state.update({name: (WAIT, "") for name in SERVICES})
    del _errors[:]
    _seq, _acked, _boot_done, _t0 = 0, 0, False, _ticks()


def boot_model():
    """The boot screen: a banner and one row per service {label, mark, colour key, detail}."""
    rows = []
    worst = OK
    for name in SERVICES:
        state, detail = _state[name]
        mark, key = MARKS[state]
        rows.append((LABELS[name], mark, key, detail[:16]))
        if state == FAIL:
            worst = FAIL
        elif state == WARN and worst != FAIL:
            worst = WARN
    banner = {OK: ("STARTING", "blue"), WARN: ("STARTING", "amber"), FAIL: ("STARTING", "red")}[worst]
    return {"banner": banner, "rows": rows}


def _pending_error(now):
    if not _errors:
        return None
    ms, text = _errors[-1]
    since = _tdiff(now, _t0) - ms
    if since > ERROR_SHOW_MS or _acked >= _seq:
        return None
    return text


def marquee(text, now, width=16):
    """A `width` character window onto `text`, scrolling every 400 ms; short texts stand still."""
    if len(text) <= width:
        return text
    padded = text + "    "
    start = (now // 400) % len(padded)
    return (padded + padded)[start:start + width]


def screen_fields(now=None):
    """Fields status_display.collect() merges into its state: 'svc' = ((letter, colour key), ...) and 'err' = the
    marquee window of the last unacknowledged error, None when there is none. Hashable, so the 2 Hz redraw is
    change driven."""
    now = _ticks() if now is None else now
    svc = tuple((LETTERS[name], MARKS[_state[name][0]][1]) for name in SERVICES)
    text = _pending_error(now)
    return {"svc": svc, "err": marquee(text, now) if text else None}
