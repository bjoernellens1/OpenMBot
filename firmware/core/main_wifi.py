# OpenMBot Wi-Fi Link startup script (Connected profile). Install as /main.py.
# Silent no-op without /wifi.json and /link.key; never blocks USB Link.
# Also starts the LCD status display when /status_display.py is installed, and the power-on self-test
# (docs/SELFTEST.md) when /selftest.py is installed: it runs in its own thread after Link and MAVLink are up.
_wlan = None


def _start():
    global _wlan
    import json
    import time

    import network

    with open("/wifi.json") as f:
        cfg = json.load(f)
    with open("/link.key", "rb") as f:
        key = f.read(32)
    if len(key) != 32:
        return
    wlan = network.WLAN(network.STA_IF)
    _wlan = wlan
    try:
        import status_display

        status_display.set_wlan(wlan)
    except Exception:
        pass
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
        print("wifi-link: no connection")
        return
    import native_core

    try:
        native_core.link_tcp_start(7447, key, 7448, 7449)  # 7449: authenticated speech stream (docs/AUDIO.md)
        print("wifi-link: tcp 7447, ota 7448, speech 7449 on", wlan.ifconfig()[0])
    except TypeError:  # firmware without audio
        native_core.link_tcp_start(7447, key, 7448)
        print("wifi-link: tcp 7447, ota 7448 on", wlan.ifconfig()[0])
    try:
        native_core.mavlink_start(14550, key)  # key derives the signing key for M3 motion commands
        print("wifi-link: mavlink udp 14550")
    except AttributeError:
        pass


try:
    # Optional /status_display.py shows robot state on the CyberPi LCD; it never blocks startup.
    import status_display

    status_display.start()
    try:
        import lights

        lights.character(True)  # expressive eyes driven by robot state
    except Exception:
        pass
except Exception:
    pass

try:
    _start()
except Exception:
    pass

try:
    # Optional /selftest.py: power-on self-test; its thread never blocks Link, MAVLink or the REPL.
    import selftest

    selftest.start(_wlan, _wlan is not None)
except Exception:
    pass
