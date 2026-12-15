# OpenMBot Wi-Fi Link startup script (Connected profile). Install as /main.py.
# Silent no-op without /wifi.json and /link.key; never blocks USB Link.
def _start():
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

    native_core.link_tcp_start(7447, key, 7448)
    print("wifi-link: tcp 7447, ota 7448 on", wlan.ifconfig()[0])


try:
    _start()
except Exception:
    pass
