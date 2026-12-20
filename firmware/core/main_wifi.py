# OpenMBot Wi-Fi Link startup script (Connected profile). Install as /main.py.
# Silent no-op without /wifi.json and /link.key (shown as a warning on the boot list); never blocks USB Link.
# Starts the LCD status display and its boot list (/status_display.py, /visibility.py), Wi-Fi, Link TCP, MAVLink and,
# when /selftest.py is installed, runs the power-on self-test synchronously (docs/SELFTEST.md; about 2-4 s).
# Every failure is recorded (console, native event ring = STATUSTEXT, boot list, status screen): nothing is swallowed.
_wlan = None
_vis = None

try:
    import visibility as _vis
except Exception as e:  # nothing else can report this one: console only
    print("main: visibility:", repr(e))


def _svc(name, state, detail=""):
    if _vis is not None:
        _vis.service(name, state, detail)
    else:
        print("main:", name, state, detail)


def _err(where, exc):
    if _vis is not None:
        _vis.error(where, exc)
    else:
        print("main:", where, repr(exc))


def _start():
    global _wlan
    import json
    import time

    import network

    try:
        with open("/wifi.json") as f:
            cfg = json.load(f)
        with open("/link.key", "rb") as f:
            key = f.read(32)
    except OSError as e:
        _svc("wifi", "warn", "no wifi.json")
        print("main: no wifi config:", repr(e))
        return
    if len(key) != 32:
        _svc("wifi", "warn", "bad link.key")
        return
    _svc("wifi", "run", "connecting")
    wlan = network.WLAN(network.STA_IF)
    _wlan = wlan
    try:
        import status_display

        status_display.set_wlan(wlan)
    except Exception as e:
        _err("display wlan", e)
    wlan.active(True)
    try:
        wlan.config(pm=network.WLAN.PM_NONE)
    except Exception:
        wlan.config(pm=0)
    wlan.connect(cfg["ssid"], cfg["psk"])
    deadline = time.ticks_add(time.ticks_ms(), 15000)
    while not wlan.isconnected() and time.ticks_diff(deadline, time.ticks_ms()) > 0:
        time.sleep_ms(100)
    if not wlan.isconnected():
        _svc("wifi", "fail", "no connection")
        return
    ip = wlan.ifconfig()[0]
    _svc("wifi", "ok", ip)
    import native_core

    _svc("link", "run", "starting")
    try:
        native_core.link_tcp_start(7447, key, 7448, 7449)  # 7449: authenticated speech stream (docs/AUDIO.md)
        print("wifi-link: tcp 7447, ota 7448, speech 7449 on", ip)
        _svc("link", "ok", "7447")
    except TypeError:  # firmware without audio
        native_core.link_tcp_start(7447, key, 7448)
        print("wifi-link: tcp 7447, ota 7448 on", ip)
        _svc("link", "ok", "7447")
    except Exception as e:
        _svc("link", "fail", describe_short(e))
        _err("link tcp", e)
    _svc("mavlink", "run", "starting")
    try:
        native_core.mavlink_start(14550, key)  # key derives the signing key for M3 motion commands
        print("wifi-link: mavlink udp 14550")
        _svc("mavlink", "ok", "udp 14550")
    except AttributeError:
        _svc("mavlink", "warn", "not in image")
    except Exception as e:
        _svc("mavlink", "fail", describe_short(e))
        _err("mavlink", e)


def describe_short(exc):
    return (type(exc).__name__ + " " + str(exc))[:16]


def _shield_state():
    """Without the self-test the boot list still shows the shield: the supervisor's state word."""
    try:
        import native_core

        state = native_core.shield_state()
        word = state.get("state") if isinstance(state, dict) else str(state)
        _svc("shield", "ok" if word == "ok" else "warn", str(word)[:16])
    except Exception as e:
        _err("shield state", e)


try:
    # Optional /status_display.py shows robot state on the CyberPi LCD; it never blocks startup.
    import status_display

    if not status_display.start():
        _err("display", "thread not started")
    try:
        import lights

        lights.character(True)  # expressive eyes driven by robot state
    except Exception as e:
        _err("lights", e)
except ImportError as e:
    print("main: no status_display:", repr(e))
except Exception as e:
    _err("status_display", e)

try:
    _svc("shield", "run", "enumerating")
    _start()
except Exception as e:
    _err("start", e)

try:
    # Optional /selftest.py: the power-on self-test runs here, synchronously (a re-run is served by the display loop).
    import selftest
except ImportError as e:
    print("main: no selftest:", repr(e))
    _shield_state()
except Exception as e:
    _err("import selftest", e)
    _svc("post", "fail", "import")
    _shield_state()
else:
    try:
        _svc("post", "run", "starting")
        selftest.start(_wlan, _wlan is not None)
    except Exception as e:
        _err("selftest.start", e)
        _svc("post", "fail", "start")

if _vis is not None:
    _vis.boot_finish()
