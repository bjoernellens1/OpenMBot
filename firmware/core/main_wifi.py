# OpenMBot Wi-Fi Link startup script (Connected profile). Install as /main.py.
# Silent no-op without /wifi.json and /link.key (shown as a warning on the boot list); never blocks USB Link.
# Starts the LCD status display and its boot list (/status_display.py, /visibility.py), Wi-Fi, Link TCP, MAVLink and,
# when /selftest.py is installed, runs the power-on self-test synchronously (docs/SELFTEST.md; about 2-4 s).
# Every failure is recorded (console, native event ring = STATUSTEXT, boot list, status screen): nothing is swallowed.
_wlan = None
_portal = None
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


def _start_network_services(key, ip):
    if key is None or len(key) != 32:
        _svc("link", "warn", "no link.key")
        _svc("mavlink", "warn", "no link.key")
        return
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


def _start_hotspot_fallback(sta_wlan, keep_sta=False):
    global _portal
    try:
        import setup_portal
    except ImportError as e:
        print("main: no setup_portal:", repr(e))
        return None
    except Exception as e:
        _err("import setup_portal", e)
        return None
    try:
        portal = setup_portal.start_hotspot(sta_wlan=sta_wlan, keep_sta=keep_sta)
        _portal = portal
        print("wifi-ap: setup portal on", portal.host, "ssid", portal.ap_ssid)
        return portal
    except Exception as e:
        _err("setup_portal", e)
        return None


def _start():
    global _wlan
    import json
    import time

    import network

    cfg = None
    key = None
    try:
        with open("/wifi.json") as f:
            cfg = json.load(f)
    except OSError as e:
        _svc("wifi", "warn", "no wifi.json")
        print("main: no wifi config:", repr(e))
    except Exception as e:
        _svc("wifi", "fail", "bad wifi.json")
        _err("wifi.json", e)

    try:
        with open("/link.key", "rb") as f:
            key = f.read(32)
    except OSError as e:
        print("main: no link.key:", repr(e))
    except Exception as e:
        _err("link.key", e)

    if key is not None and len(key) != 32:
        _svc("wifi", "warn", "bad link.key")
        key = None

    mode = (cfg.get("mode") if isinstance(cfg, dict) else None) or "auto"
    if cfg is None or mode == "ap":
        portal = _start_hotspot_fallback(None, keep_sta=False)
        if portal is not None:
            _svc("wifi", "warn", "AP " + portal.host)
            _start_network_services(key, portal.host)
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
    wlan.connect(cfg["ssid"], cfg.get("psk", ""))
    deadline = time.ticks_add(time.ticks_ms(), 15000)
    while not wlan.isconnected() and time.ticks_diff(deadline, time.ticks_ms()) > 0:
        time.sleep_ms(100)
    if not wlan.isconnected():
        if mode in ("auto", "apsta"):
            portal = _start_hotspot_fallback(wlan, keep_sta=False)
            if portal is not None:
                _svc("wifi", "warn", "AP " + portal.host)
                _start_network_services(key, portal.host)
                return
        _svc("wifi", "fail", "no connection")
        return
    ip = wlan.ifconfig()[0]
    _svc("wifi", "ok", ip)
    if mode == "apsta":
        _start_hotspot_fallback(wlan, keep_sta=True)
    _start_network_services(key, ip)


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
