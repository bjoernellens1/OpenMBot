"""Power-on self-test (POST): checks every device, twitches the wheels a little, then shows and plays the result
(docs/SELFTEST.md). Install as /selftest.py; /main.py (main_wifi.py) starts it after the Link and MAVLink are up.

The decisions (outcome rules, when the motors may move, direction and abort limits) live in the firmware
(selftest_logic.c, native_selftest); this module orchestrates, reads the Python-side devices (Wi-Fi, screen,
audio, modules) and owns the presentation: pure functions for the lights, tones and screen model, which
status_display.py draws while a run is active.

Settings (/selftest.json): {"motor": "on" | "off", "post": "on" | "off"}; configure(motor="off") writes it.
"""
import time

try:
    import _thread
except ImportError:  # host tests
    _thread = None

try:
    import visibility as _vis
except ImportError:  # image without visibility.py: console output only
    _vis = None

try:
    _ticks = time.ticks_ms
    _tdiff = time.ticks_diff
    _sleep_ms = time.sleep_ms
except AttributeError:  # host tests
    def _ticks():
        return int(time.monotonic() * 1000)

    def _tdiff(a, b):
        return a - b

    def _sleep_ms(ms):
        time.sleep(ms / 1000)

SETTINGS_FILE = "/selftest.json"

# Vocabulary: the same numbers as firmware/core/selftest_logic.h and the OPENMBOT_POST message.
CHECKS = ("cpu", "i2c", "imu", "wifi", "mavlink", "shield", "battery", "sonar", "color", "lcd", "leds",
          "motor_left", "motor_right", "audio")
SHORT = ("CPU", "I2C", "IMU", "WIFI", "MAV", "SHLD", "BATT", "SONR", "COLR", "LCD", "LEDS", "MOTL", "MOTR", "AUDI")
(CPU, I2C, IMU, WIFI, MAVLINK, SHIELD, BATTERY, SONAR, COLOR, LCD, LEDS, MOTOR_LEFT, MOTOR_RIGHT, AUDIO) = range(14)
NOT_RUN, OK, WARN, FAIL, SKIPPED = 0, 1, 2, 3, 4
RESULT_NAMES = ("not_run", "ok", "warn", "fail", "skipped")
(R_NONE, R_ABSENT, R_RANGE, R_WRONG, R_NO_MOVE, R_DIRECTION, R_ABORTED, R_BUSY, R_PREREQ, R_BATTERY, R_TILT,
 R_MOVING, R_OFF, R_WEAK, R_NET, R_STALE, R_OTHER) = range(17)
REASON_NAMES = ("none", "absent", "range", "wrong_id", "no_movement", "wrong_direction", "aborted", "busy",
                "prerequisite", "battery", "tilt", "moving", "off", "weak", "net_displacement", "stale", "other")
REASON_WORDS = ("", "missing", "range", "wrong id", "no motion", "wrong way", "aborted", "busy", "blocked", "low",
                "tilted", "moving", "off", "weak", "net drift", "stale", "check")
OUT_NONE, OUT_OK, OUT_WARN, OUT_FAIL = 0, 1, 2, 3
OUTCOME_NAMES = ("none", "ok", "warn", "fail")
TRIGGER_NAMES = ("power_on", "install", "boot", "demand")
SLOTS = 16

# Which LED of the bar (1..5) stands for which subsystem when a check fails: 1 left wheel, 2 power (shield,
# battery), 3 the board (centre), 4 modules and radio, 5 right wheel.
LED_OF = (3, 3, 3, 4, 4, 2, 2, 4, 4, 3, 3, 1, 5, 3)

# Presentation timing (ms): how long the result stays on the LEDs and the screen after the checks.
HOLD_MS = {OUT_OK: 1500, OUT_WARN: 6000, OUT_FAIL: 10000}

_WHITE_CYAN = (0, 150, 150)
_GREEN = (0, 220, 60)
_AMBER = (255, 150, 0)
_RED = (255, 0, 0)
_DIM = (0, 0, 0)


# ---------------------------------------------------------------- settings

def settings():
    """{'motor': bool, 'post': bool}; defaults on, unreadable file = defaults."""
    out = {"motor": True, "post": True}
    try:
        import json

        with open(SETTINGS_FILE) as f:
            data = json.load(f)
        for key in out:
            value = data.get(key, "on")
            out[key] = not (value is False or str(value).lower() in ("off", "false", "0", "no"))
    except Exception:
        pass
    return out


def configure(motor=None, post=None):
    """Persist settings: configure(motor='off') disables the motor twitch, post='off' the whole boot POST."""
    import json

    current = settings()
    for key, value in (("motor", motor), ("post", post)):
        if value is not None:
            current[key] = not (value is False or str(value).lower() in ("off", "false", "0", "no"))
    with open(SETTINGS_FILE, "w") as f:
        json.dump({k: "on" if v else "off" for k, v in current.items()}, f)
    return current


# ---------------------------------------------------------------- pure rules and presentation

def outcome_of(results):
    """fail beats warn beats ok; skipped and not-run checks do not count; nothing run = OUT_NONE."""
    counts = [0] * 5
    for value in results[:len(CHECKS)]:
        counts[value if value < 5 else 0] += 1
    if counts[FAIL]:
        return OUT_FAIL
    if counts[WARN]:
        return OUT_WARN
    return OUT_OK if counts[OK] else OUT_NONE


def counts_of(results):
    counts = {"ok": 0, "warn": 0, "fail": 0, "skipped": 0}
    for value in results[:len(CHECKS)]:
        key = RESULT_NAMES[value] if value < 5 else "not_run"
        if key in counts:
            counts[key] += 1
    return counts


def problems(results, reasons, wanted):
    """['sonar missing', ...] for the checks whose result is in `wanted`, in check order."""
    out = []
    for index, name in enumerate(CHECKS):
        if results[index] in wanted:
            word = REASON_WORDS[reasons[index]] if reasons[index] < len(REASON_WORDS) else ""
            out.append((name.replace("_", " ") + " " + word).strip())
    return out


def summary(results, reasons):
    """One STATUSTEXT line (<= 50 characters): 'POST ok 14/14', 'POST warn: sonar missing'."""
    outcome = outcome_of(results)
    counts = counts_of(results)
    ran = counts["ok"] + counts["warn"] + counts["fail"]
    if outcome == OUT_OK:
        text = "POST ok %d/%d" % (counts["ok"], ran)
        if counts["skipped"]:
            text += " (%d skipped)" % counts["skipped"]
    elif outcome == OUT_NONE:
        text = "POST not run"
    else:
        wanted = (FAIL,) if outcome == OUT_FAIL else (WARN,)
        text = "POST %s: %s" % (OUTCOME_NAMES[outcome], ", ".join(problems(results, reasons, wanted)))
    return text[:50]


def severity(outcome):
    """MAV_SEVERITY of the summary STATUSTEXT: info, warning, critical."""
    return {OUT_FAIL: 2, OUT_WARN: 4}.get(outcome, 6)


def tones(outcome):
    """[(hz, ms), ...] with hz 0 as a rest: happy rising 'beep beep', one neutral beep, a low double tone."""
    if outcome == OUT_OK:
        return [(1320, 70), (0, 60), (1760, 90)]
    if outcome == OUT_WARN:
        return [(988, 180)]
    if outcome == OUT_FAIL:
        return [(330, 150), (0, 70), (262, 220)]
    return []


def eye_expression(outcome):
    return {OUT_OK: "happy", OUT_WARN: "curious", OUT_FAIL: "sad"}.get(outcome)


def guidance(results, reasons, needs_power_cycle=False):
    """Up to 3 screen lines of at most 16 characters for a warning or failure; [] when all is well."""
    outcome = outcome_of(results)
    if needs_power_cycle:
        return ["UNPLUG USB,", "CHASSIS OFF 10S,", "THEN ON"]
    if outcome not in (OUT_WARN, OUT_FAIL):
        return []
    wanted = (FAIL,) if outcome == OUT_FAIL else (WARN,)
    lines = []
    for index, name in enumerate(CHECKS):
        if results[index] in wanted:
            word = REASON_WORDS[reasons[index]] if reasons[index] < len(REASON_WORDS) else ""
            lines.append((SHORT[index] + " " + word).strip().upper()[:16])
    if len(lines) > 3:
        lines = lines[:2] + ["+%d MORE" % (len(lines) - 2)]
    return lines


def screen_model(post):
    """What the screen shows for a run state: banner word/colour key, 14 (label, mark, colour key) cells, lines.

    `post` = {'phase': 'checking'|'done', 'results': [...], 'reasons': [...], 'needs_power_cycle': bool}."""
    results = post.get("results") or [0] * SLOTS
    reasons = post.get("reasons") or [0] * SLOTS
    done = post.get("phase") == "done"
    outcome = outcome_of(results) if done else OUT_NONE
    marks = {NOT_RUN: ("..", "grey"), OK: ("OK", "green"), WARN: ("WN", "amber"), FAIL: ("XX", "red"),
             SKIPPED: ("--", "grey")}
    cells = [(SHORT[i],) + marks[results[i] if results[i] < 5 else 0] for i in range(len(CHECKS))]
    if not done:
        banner = ("SELFTEST", "blue")
        lines = []
    else:
        banner = {OUT_OK: ("ALL OK", "green"), OUT_WARN: ("WARNING", "amber"), OUT_FAIL: ("FAILED", "red")}.get(
            outcome, ("SELFTEST", "grey"))
        lines = guidance(results, reasons, post.get("needs_power_cycle", False))
        if outcome == OUT_OK:
            counts = counts_of(results)
            lines = ["%d/%d CHECKS OK" % (counts["ok"], counts["ok"] + counts["warn"] + counts["fail"])]
    return {"banner": banner, "cells": cells, "lines": lines}


def led_frame(post, t_ms):
    """15 ints (R, G, B for LEDs 1..5) for a run state at `t_ms` since it began; pure.

    Checking: a cyan chase bouncing along the bar. Done: ok = a green wipe across the bar, then all green; warn =
    amber on the whole bar, slow pulse; fail = red on the failed subsystems' LEDs (2 Hz), the others dark."""
    leds = [_DIM] * 5
    if post.get("phase") != "done":
        pos = (t_ms // 90) % 8
        pos = pos if pos < 5 else 8 - pos
        leds[pos] = _WHITE_CYAN
        for tail in (pos - 1, pos + 1):
            if 0 <= tail < 5 and leds[tail] == _DIM:
                leds[tail] = (0, 30, 30)
    else:
        results = post.get("results") or [0] * SLOTS
        outcome = outcome_of(results)
        done_ms = post.get("done_ms", 0)
        since = max(0, t_ms - done_ms)
        if outcome == OUT_OK:
            lit = min(5, since // 120 + 1)  # 120 ms per LED: wipe left to right
            for i in range(lit):
                leds[i] = _GREEN
        elif outcome == OUT_WARN:
            phase = (since % 1600) / 1600.0
            tri = 2 * phase if phase < 0.5 else 2 * (1 - phase)
            level = 0.45 + 0.55 * tri
            leds = [(int(_AMBER[0] * level), int(_AMBER[1] * level), 0)] * 5
        elif outcome == OUT_FAIL and (since // 250) % 2 == 0:
            bad = [LED_OF[i] for i in range(len(CHECKS)) if results[i] == FAIL]
            for position in bad:
                leds[position - 1] = _RED
    return tuple(channel for colour in leds for channel in colour)


# ---------------------------------------------------------------- the checks

def _core():
    import native_core

    return native_core


def _hold_check(fn):
    """Runs one check; an exception inside the check itself is a warning, never a failure of the robot."""
    try:
        return fn()
    except Exception as e:
        _note_error("check: %r" % (e,))
        _event(("POST check error: %r" % (e,))[:50], 4)
        return (WARN, R_OTHER, None)


def _check_wifi(wlan, configured):
    if not configured:
        return (SKIPPED, R_OFF, None)
    if wlan is not None and wlan.isconnected():
        try:
            return (OK, R_NONE, int(wlan.ifconfig()[0].split(".")[-1]))
        except Exception:
            return (OK, R_NONE, None)
    return (WARN, R_ABSENT, None)  # the robot stays usable over USB


def _check_mavlink(core, wifi_result):
    if wifi_result != OK:
        return (SKIPPED, R_PREREQ, None)
    health = core.health()
    if health.get("mavlink_stack_free", 0) > 0:
        return (OK, R_NONE, health.get("mavlink_tx", 0))
    return (FAIL, R_ABSENT, None)


def _check_sonar(core):
    if "ultrasonic" not in core.modules():
        return (WARN, R_ABSENT, None)
    sample = core.sonar()
    if sample[3] != "fresh":
        return (WARN, R_STALE, None)
    metres = sample[0]
    if not 0.02 <= metres <= 4.5:
        return (WARN, R_RANGE, int(metres * 1000))
    return (OK, R_NONE, int(metres * 1000))


def _check_color(core):
    if "quad_color" not in core.modules():
        return (WARN, R_ABSENT, None)
    sample = core.color_sensor()
    if sample[3] != "fresh":
        return (WARN, R_STALE, None)
    return (OK, R_NONE, None)


def _check_lcd():
    try:
        import status_display
    except ImportError:
        return (SKIPPED, R_OFF, None)
    return (OK, R_NONE, None) if status_display.lcd_ok() else (FAIL, R_ABSENT, None)


def _check_leds(core):
    row = core.drivers().get("leds")
    if row is None:
        return (SKIPPED, R_OFF, None)
    return (OK, R_NONE, None) if row.get("ok") else (FAIL, R_ABSENT, None)


def _check_audio():
    """A tone queued without error. The speaker data pin is unconfirmed (docs/AUDIO.md): nothing is heard
    on some images, and the test can neither hear it nor fail because of it."""
    try:
        import audio
    except ImportError:
        return (SKIPPED, R_OFF, None)
    return (OK, R_NONE, None) if audio.tone(1500, 20, amp=5) else (WARN, R_BUSY, None)


def _play_tones(outcome):
    try:
        import audio

        for hz, ms in tones(outcome):
            if hz:
                audio.tone(hz, ms)
            else:
                audio.rest(ms)
    except Exception:
        pass


def _eyes(outcome):
    name = eye_expression(outcome)
    if name is None:
        return
    try:
        import lights

        lights.eyes(lights.expression_frame(name, 0.4))
    except Exception:
        pass


def _eyes_resume():
    try:
        import lights

        lights.character(True)
    except Exception:
        pass


# ---------------------------------------------------------------- stages (visibility.py)

stage = "idle"  # the latest stage of the latest run: start, '<check> n/14', done, or the failure
_sync = True


def _event(text, severity=6):
    if _vis is not None:
        _vis.event(text, severity)


def _stage(text, report=False):
    global stage
    stage = text
    if _vis is not None:
        _vis.service("post", "run", text[:16], report)


def _finish(outcome, results, reasons, text):
    """The boot list and the shield row show the outcome; the summary STATUSTEXT is sent by the firmware."""
    global stage
    stage = "done " + OUTCOME_NAMES[outcome]
    if _vis is None:
        return
    counts = counts_of(results)
    detail = ("%d/%d" % (counts["ok"], counts["ok"] + counts["warn"] + counts["fail"])) if outcome == OUT_OK \
        else OUTCOME_NAMES[outcome]
    state = {OUT_OK: "ok", OUT_WARN: "warn", OUT_FAIL: "fail"}.get(outcome, "warn")
    _vis.service("post", state, detail, False)
    shield = results[SHIELD]
    word = {OK: "ok", WARN: "warn", FAIL: "fail"}.get(shield)
    if word:
        reason = REASON_WORDS[reasons[SHIELD]] if reasons[SHIELD] < len(REASON_WORDS) else ""
        _vis.service("shield", word, "chassis off" if shield == WARN and reasons[SHIELD] == R_PREREQ else reason, False)


def _fail(where, exc):
    """A failed stage: remembered, printed, in the event ring (STATUSTEXT) and on the screen."""
    global stage
    stage = "failed " + where
    _note_error("%s: %r" % (where, exc))
    if _vis is not None:
        _vis.error("POST " + where, exc)
        _vis.service("post", "fail", where[:16], False)
    try:
        import status_display

        status_display.post_clear()
    except Exception:
        pass


# ---------------------------------------------------------------- the run

_last = None
_running = False
_wlan = None
_configured = False


def last():
    """The report of the latest run, or None."""
    return _last


def run(demand=False, demand_motors=False, present=True):
    """Runs the checks (about 3 s with the motor twitch) and presents the result. Returns the report dict.

    `demand` marks an explicit request; the motor twitch then runs only with demand_motors=True (the boot rule,
    the setting and the safety gate otherwise decide). Refuses to start while a run is active."""
    global _last, _running
    if _running:
        return _last
    _running = True
    try:
        return _run(demand, demand_motors, present)
    except Exception as e:  # the run itself failed: show and report where, never silently
        _fail("run", e)
        return _last
    finally:
        _running = False


def _run(demand, demand_motors, present):
    global _last
    import native_selftest as nst

    core = _core()
    started = _ticks()
    cfg = settings()
    boot = nst.boot()
    motors, trigger = nst.plan(cfg["motor"], demand, demand_motors)
    results = [NOT_RUN] * SLOTS
    reasons = [R_NONE] * SLOTS
    values = {}
    post = {"phase": "checking", "t0": _ticks(), "results": results, "reasons": reasons, "outcome": OUT_NONE,
            "done_ms": 0, "needs_power_cycle": False}
    status = None
    if present:
        try:
            import status_display as status

            status.post_set(post)
        except Exception:
            status = None

    def publish(running=True, text=None, sev=6):
        try:
            nst.store(bytes(results), bytes(reasons), trigger, motors, running, text, sev)
        except Exception:
            pass

    def put(index, triple):
        results[index], reasons[index], values[CHECKS[index]] = triple[0], triple[1], triple[2]
        publish()
        done = sum(1 for value in results[:len(CHECKS)] if value != NOT_RUN)
        _stage("%s %d/%d" % (CHECKS[index], done, len(CHECKS)))
        if triple[0] in (WARN, FAIL):
            _event("POST %s %s %s" % (CHECKS[index], RESULT_NAMES[triple[0]], REASON_NAMES[triple[1]]),
                   3 if triple[0] == FAIL else 4)
        _sleep_ms(50)  # the screen ticks the checks off as they complete

    _stage("start", True)
    _event("POST start (%s)" % ("sync" if _sync else "rerun"), 6)
    publish()
    try:
        hw = nst.hw()  # CPU, I2C, IMU (250 ms window), shield, battery
    except Exception as e:
        hw = {}
        _note_error("hw: %r" % (e,))
        _event(("POST hw error: %r" % (e,))[:50], 3)

    def from_hw(name):
        return hw.get(name, (WARN, R_OTHER, None))

    put(CPU, from_hw("cpu"))
    put(I2C, from_hw("i2c"))
    put(IMU, from_hw("imu"))
    put(WIFI, _hold_check(lambda: _check_wifi(_wlan, _configured)))
    put(MAVLINK, _hold_check(lambda: _check_mavlink(core, results[WIFI])))
    put(SHIELD, from_hw("shield"))
    put(BATTERY, from_hw("battery"))
    put(SONAR, _hold_check(lambda: _check_sonar(core)))
    put(COLOR, _hold_check(lambda: _check_color(core)))
    put(LCD, _hold_check(_check_lcd))
    put(LEDS, _hold_check(lambda: _check_leds(core)))
    if motors:
        motor = _hold_check(lambda: nst.motor())
        if isinstance(motor, dict):
            for index, key in ((MOTOR_LEFT, "left"), (MOTOR_RIGHT, "right")):
                result, reason, forward, back = motor[key]
                put(index, (result, reason, (forward, back)))
        else:
            put(MOTOR_LEFT, (WARN, R_OTHER, None))
            put(MOTOR_RIGHT, (WARN, R_OTHER, None))
    else:
        reason = R_OFF
        put(MOTOR_LEFT, (SKIPPED, reason, None))
        put(MOTOR_RIGHT, (SKIPPED, reason, None))
    put(AUDIO, _hold_check(_check_audio))

    outcome = outcome_of(results)
    text = summary(results, reasons)
    post["outcome"] = outcome
    post["needs_power_cycle"] = bool(hw.get("needs_power_cycle"))
    post["done_ms"] = _tdiff(_ticks(), post["t0"])
    post["phase"] = "done"
    publish(False, text, severity(outcome))
    report = {"outcome": OUTCOME_NAMES[outcome], "trigger": TRIGGER_NAMES[trigger], "motors": bool(motors),
              "counts": counts_of(results), "summary": text, "boot": boot,
              "duration_ms": _tdiff(_ticks(), started),
              "checks": {name: {"result": RESULT_NAMES[results[i]], "reason": REASON_NAMES[reasons[i]],
                                "value": values.get(name)} for i, name in enumerate(CHECKS)}}
    _last = report
    _finish(outcome, results, reasons, text)
    if present:
        _play_tones(outcome)
        _eyes(outcome)
        _sleep_ms(HOLD_MS.get(outcome, 0))
        _eyes_resume()
    if status is not None:
        try:
            status.post_clear()
        except Exception:
            pass
    return report


# ---------------------------------------------------------------- boot entry

last_error = None


def _note_error(text):
    global last_error
    last_error = text
    try:
        print("selftest:", text)
    except Exception:
        pass


def _thread_start(fn):
    """One-shot thread with the largest stack internal RAM allows; raises the last error when none can start."""
    last = None
    for stack in (8192, 6144, 4096):
        try:
            _thread.stack_size(stack)
            _thread.start_new_thread(fn, ())
            return stack
        except Exception as e:  # usually too little internal RAM for the thread stack
            last = e
            _note_error("thread %d: %r" % (stack, e))
    raise last


def start(wlan=None, configured=False):
    """Runs the boot POST synchronously (about 2-4 s, called by main.py after Link and MAVLink are up) and returns
    True when it ran. There is no permanent thread: re-run requests are served by poll(), which the display
    loop calls, and which runs them in a one-shot thread.

    `configured` says the robot has Wi-Fi credentials: without them the Wi-Fi and MAVLink checks are skipped."""
    global _wlan, _configured, _sync
    _wlan, _configured = wlan, configured
    try:
        import native_selftest as nst
    except ImportError as e:
        _fail("import native_selftest", e)
        return False
    try:
        boot = nst.boot()
        if not settings()["post"] or boot.get("deep_wake"):
            _stage("skipped", True)
            if _vis is not None:
                _vis.service("post", "warn", "off", False)
            return False
    except Exception as e:
        _fail("boot", e)
        return False
    _sync = True
    run()
    return _last is not None


_rerun = False


def _rerun_main(demand_motors):
    global _rerun, _sync
    try:
        _sync = False
        run(demand=True, demand_motors=demand_motors)
    finally:
        _rerun = False


def poll():
    """Serves a MAV_CMD_USER_3 re-run request (disarmed only, checked by the firmware). Cheap: one native call.
    Called by the display loop twice a second."""
    global _rerun
    if _rerun or _running:
        return
    try:
        import native_selftest as nst
    except ImportError:
        return
    request = nst.request()
    if not request:
        return
    if _thread is None:
        _fail("rerun without threads", "no _thread")
        return
    _rerun = True
    try:
        _thread_start(lambda: _rerun_main(request == 2))
    except Exception as e:
        _rerun = False
        _fail("rerun thread", e)
