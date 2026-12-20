"""Tests for fallback SoftAP, tiny maintenance webserver (setup_portal.py), C AP coexistence guards, and menu/LCD hooks."""
from __future__ import annotations

import importlib.util
import json
import re
import socket
import sys
import threading
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
CORE = ROOT / "firmware/core"


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture()
def sp():
    return _load("setup_portal", CORE / "setup_portal.py")


class FakeBackend:
    def __init__(self, tmp_path, sp):
        self.base = sp.PortalBackend(fs_root=str(tmp_path))
        self.actions = []
        self.resets = []
        self.scan_results = [('Office<script>"WiFi"', -42, 3), ("LabNet", -68, 3)]
        self.errors_list = ['imu: <img src=x onerror=alert(1)>']
        self.bt_on = True

    def read_wifi_config(self):
        return self.base.read_wifi_config()

    def write_wifi_config(self, cfg):
        return self.base.write_wifi_config(cfg)

    def remove_file(self, rel):
        return self.base.remove_file(rel)

    def has_link_key(self):
        return self.base.has_link_key()

    def write_link_key(self, raw):
        return self.base.write_link_key(raw)

    def scan_wifi(self):
        return list(self.scan_results)

    def diagnostics(self):
        d = self.base.diagnostics()
        d["gamepad_mode"] = self.bt_on
        d["gamepad_coex"] = "wifi"
        d["mavlink_profile"] = "bt" if self.bt_on else "full"
        d["mem"] = {"internal_free": 96 * 1024, "internal_largest": 52 * 1024, "psram_free": 3800 * 1024}
        d["battery_pct"] = 84
        d["battery_mv"] = 4020
        d["shield"] = "ok"
        d["post_summary"] = "POST ok 14/14"
        d["errors"] = list(self.errors_list)
        return d

    def run_action(self, action):
        self.actions.append(action)
        if action not in ("run_post", "clear_errors", "bt_on", "bt_auto", "bt_off", "toggle_debug", "mbuild_scan",
                          "restart", "full_reset", "wipe_wifi", "factory_prefs"):
            return False, "Unknown action"
        if action == "bt_on":
            self.bt_on = True
            return True, "Bluetooth gamepad mode enabled"
        if action == "bt_auto":
            self.bt_on = False
            return True, "BT 5s auto-wake enabled"
        if action == "bt_off":
            self.bt_on = False
            return True, "Bluetooth gamepad mode disabled"
        if action == "wipe_wifi":
            self.remove_file("wifi.json")
            self._schedule_reset(1)
            return True, "Wi-Fi config removed"
        if action in ("restart", "full_reset", "factory_prefs"):
            self._schedule_reset(3 if action == "full_reset" else 1)
            return True, "Scheduled " + action
        return True, "Ran " + action

    def _schedule_reset(self, level):
        self._pending_reset = level

    def execute_pending_reset(self):
        lvl = getattr(self, "_pending_reset", 0)
        if lvl:
            self._pending_reset = 0
            self.resets.append(lvl)
            return True
        return False


def _parse_http(raw: bytes):
    head, _, body = raw.partition(b"\r\n\r\n")
    lines = head.decode("iso-8859-1").split("\r\n")
    status = lines[0]
    headers = {}
    set_cookies = []
    for line in lines[1:]:
        k, _, v = line.partition(":")
        kl = k.strip().lower()
        vv = v.strip()
        if kl == "set-cookie":
            set_cookies.append(vv)
        headers[kl] = vv
    return status, headers, set_cookies, body.decode("utf-8", "replace")


def _extract_csrf(html: str) -> str:
    m = re.search(r'name="csrf"\s+value="([0-9a-f]+)"', html)
    assert m, f"CSRF hidden input missing in: {html[:300]}"
    return m.group(1)


def _extract_cookie(set_cookies, name: str) -> str:
    for c in set_cookies:
        if c.startswith(name + "="):
            return c.split(";", 1)[0].split("=", 1)[1]
    raise AssertionError(f"cookie {name} not found in {set_cookies}")


def _req(method: str, path: str, body: str = "", cookies: dict | None = None) -> bytes:
    body_b = body.encode("utf-8")
    hdrs = [f"{method} {path} HTTP/1.1", "Host: 127.0.0.1"]
    if cookies:
        hdrs.append("Cookie: " + "; ".join(f"{k}={v}" for k, v in cookies.items()))
    if method == "POST":
        hdrs.append("Content-Type: application/x-www-form-urlencoded")
        hdrs.append(f"Content-Length: {len(body_b)}")
    return ("\r\n".join(hdrs) + "\r\n\r\n").encode("ascii") + body_b


def _login(portal, pin: str, ip: str = "127.0.0.1"):
    st, hdrs, sc, html = _parse_http(portal.handle_raw_request(_req("GET", "/login"), ip))
    assert st == "HTTP/1.1 200 OK"
    lcsrf = _extract_csrf(html)
    lcookie = _extract_cookie(sc, "om_lcsrf")
    assert lcsrf == lcookie
    raw = portal.handle_raw_request(
        _req("POST", "/login", f"csrf={lcsrf}&pin={pin}", {"om_lcsrf": lcookie}),
        ip,
    )
    st2, hdrs2, sc2, _ = _parse_http(raw)
    assert st2 == "HTTP/1.1 303 See Other" and hdrs2["location"] == "/"
    sid = _extract_cookie(sc2, "om_sid")
    assert any("HttpOnly" in c and "SameSite=Strict" in c for c in sc2 if c.startswith("om_sid="))
    st3, _, _, dash = _parse_http(portal.handle_raw_request(_req("GET", "/", cookies={"om_sid": sid}), ip))
    assert st3 == "HTTP/1.1 200 OK"
    return sid, _extract_csrf(dash), dash


# ------------------------------------------------------------ security & protocol tests


def test_refuses_wildcard_bind_and_enforces_security_headers(sp, tmp_path):
    bad = sp.SetupPortal(backend=FakeBackend(tmp_path, sp), host="0.0.0.0", port=0)
    with pytest.raises(ValueError):
        bad.start()

    portal = sp.SetupPortal(backend=FakeBackend(tmp_path, sp), host="127.0.0.1", port=0, ap_ssid="OpenMBot-12AB", pin="ABCD2345")
    for raw_req in (_req("GET", "/login"), _req("GET", "/style.css"), _req("GET", "/generate_204")):
        _, hdrs, _, _ = _parse_http(portal.handle_raw_request(raw_req))
        assert "script-src 'none'" in hdrs["content-security-policy"]
        assert "frame-ancestors 'none'" in hdrs["content-security-policy"]
        assert hdrs["x-content-type-options"] == "nosniff"
        assert hdrs["x-frame-options"] == "DENY"
        assert hdrs["cache-control"] == "no-store"
        assert "camera=()" in hdrs["permissions-policy"]

    # Method allow-list rejects PUT / DELETE / TRACE
    for bad_method in ("PUT", "DELETE", "TRACE", "OPTIONS"):
        st, hdrs, _, _ = _parse_http(portal.handle_raw_request(_req(bad_method, "/")))
        assert st == "HTTP/1.1 405 Method Not Allowed"
        assert hdrs["allow"] == "GET, POST"


def test_auth_csrf_rate_limit_logout_and_xss_escaping(sp, tmp_path):
    hw = FakeBackend(tmp_path, sp)
    hw.write_wifi_config({"ssid": 'Home<b>Net</b>', "psk": "SuperSecretWifiPass123!", "mode": "auto"})
    portal = sp.SetupPortal(backend=hw, host="127.0.0.1", port=0, ap_ssid="OpenMBot-CAFE", pin="2345ABCD")

    # Unauthenticated requests blocked
    st, hdrs, _, _ = _parse_http(portal.handle_raw_request(_req("GET", "/")))
    assert st == "HTTP/1.1 303 See Other" and hdrs["location"] == "/login"
    st_api, _, _, _ = _parse_http(portal.handle_raw_request(_req("GET", "/api/diag")))
    assert st_api == "HTTP/1.1 401 Unauthorized"

    # Missing login CSRF rejected
    st_nocsrf, _, _, _ = _parse_http(portal.handle_raw_request(_req("POST", "/login", "pin=2345ABCD")))
    assert st_nocsrf == "HTTP/1.1 403 Forbidden"

    # Rate limit after 5 failed PIN attempts
    for attempt in range(5):
        _, _, sc, html = _parse_http(portal.handle_raw_request(_req("GET", "/login"), "10.0.0.9"))
        tok = _extract_csrf(html)
        st_f, _, _, _ = _parse_http(
            portal.handle_raw_request(_req("POST", "/login", f"csrf={tok}&pin=WRONGPIN", {"om_lcsrf": tok}), "10.0.0.9")
        )
        assert st_f == "HTTP/1.1 401 Unauthorized"
    _, _, sc, html = _parse_http(portal.handle_raw_request(_req("GET", "/login"), "10.0.0.9"))
    tok = _extract_csrf(html)
    st_rl, _, _, _ = _parse_http(
        portal.handle_raw_request(_req("POST", "/login", f"csrf={tok}&pin=2345ABCD", {"om_lcsrf": tok}), "10.0.0.9")
    )
    assert st_rl == "HTTP/1.1 429 Too Many Requests"

    # Valid login from clean IP
    sid, csrf, dash = _login(portal, "2345ABCD", "127.0.0.1")

    # Never leaks Wi-Fi PSK or raw XSS payloads in dashboard or JSON API
    assert "SuperSecretWifiPass123!" not in dash
    assert "Home&lt;b&gt;Net&lt;/b&gt;" in dash
    assert "<img src=x" not in dash and "&lt;img src=x" in dash

    st_d, _, _, diag_json = _parse_http(portal.handle_raw_request(_req("GET", "/api/diag", cookies={"om_sid": sid})))
    assert st_d == "HTTP/1.1 200 OK"
    assert "SuperSecretWifiPass123!" not in diag_json
    assert "2345ABCD" not in diag_json
    parsed = json.loads(diag_json)
    assert parsed["wifi_cfg_ssid"] == "Home<b>Net</b>"
    assert parsed["gamepad_mode"] is True

    # Scan results are HTML-escaped
    st_s, _, _, scan_html = _parse_http(
        portal.handle_raw_request(_req("POST", "/scan", f"csrf={csrf}", {"om_sid": sid}))
    )
    assert st_s == "HTTP/1.1 200 OK"
    assert "<script>" not in scan_html and "Office&lt;script&gt;&quot;WiFi&quot;" in scan_html

    # Missing/bad CSRF on authenticated POST -> 403
    st_bad, _, _, _ = _parse_http(
        portal.handle_raw_request(_req("POST", "/action", "csrf=deadbeef&act=bt_off", {"om_sid": sid}))
    )
    assert st_bad == "HTTP/1.1 403 Forbidden"

    # Logout invalidates session
    st_lo, hdrs_lo, _, _ = _parse_http(
        portal.handle_raw_request(_req("POST", "/logout", f"csrf={csrf}", {"om_sid": sid}))
    )
    assert st_lo == "HTTP/1.1 303 See Other" and hdrs_lo["location"] == "/login"
    st_after, _, _, _ = _parse_http(portal.handle_raw_request(_req("GET", "/", cookies={"om_sid": sid})))
    assert st_after == "HTTP/1.1 303 See Other"


def test_wifi_setup_link_key_and_safe_actions(sp, tmp_path):
    hw = FakeBackend(tmp_path, sp)
    portal = sp.SetupPortal(backend=hw, host="127.0.0.1", port=0, ap_ssid="OpenMBot-0001", pin="AAAA2222")
    sid, csrf, _ = _login(portal, "AAAA2222")

    # Reject short WPA2 PSK (< 8 chars)
    st_short, _, _, html_short = _parse_http(
        portal.handle_raw_request(
            _req("POST", "/wifi", f"csrf={csrf}&ssid=MyNet&psk=12345&mode=auto&apply=save_only", {"om_sid": sid})
        )
    )
    assert st_short == "HTTP/1.1 400 Bad Request"
    assert "8..63" in html_short

    # Save valid Wi-Fi config without reboot
    st_ok, _, _, _ = _parse_http(
        portal.handle_raw_request(
            _req("POST", "/wifi", f"csrf={csrf}&ssid=LabWiFi&psk=longpassphrase&mode=auto&apply=save_only", {"om_sid": sid})
        )
    )
    assert st_ok == "HTTP/1.1 200 OK"
    saved = json.loads((tmp_path / "wifi.json").read_text())
    assert saved == {"ssid": "LabWiFi", "psk": "longpassphrase", "mode": "auto"}

    # Updating mode with empty PSK preserves existing PSK
    st_keep, _, _, _ = _parse_http(
        portal.handle_raw_request(
            _req("POST", "/wifi", f"csrf={csrf}&ssid=LabWiFi&psk=&mode=sta&apply=save_only", {"om_sid": sid})
        )
    )
    assert st_keep == "HTTP/1.1 200 OK"
    assert json.loads((tmp_path / "wifi.json").read_text())["psk"] == "longpassphrase"

    # Generate random /link.key (32 bytes, shown ONCE)
    st_gen, _, _, gen_html = _parse_http(
        portal.handle_raw_request(_req("POST", "/link-key", f"csrf={csrf}&op=generate", {"om_sid": sid}))
    )
    assert st_gen == "HTTP/1.1 200 OK"
    raw_key = (tmp_path / "link.key").read_bytes()
    assert len(raw_key) == 32
    assert raw_key.hex() in gen_html

    # Subsequent GET / does NOT show the key again
    _, _, _, dash2 = _parse_http(portal.handle_raw_request(_req("GET", "/", cookies={"om_sid": sid})))
    assert raw_key.hex() not in dash2
    assert "present (32 B)" in dash2

    # Allow-listed actions work; unknown / motion actions rejected
    st_bt, _, _, _ = _parse_http(
        portal.handle_raw_request(_req("POST", "/action", f"csrf={csrf}&act=bt_off", {"om_sid": sid}))
    )
    assert st_bt == "HTTP/1.1 200 OK" and hw.bt_on is False
    st_bton, _, _, _ = _parse_http(
        portal.handle_raw_request(_req("POST", "/action", f"csrf={csrf}&act=bt_on", {"om_sid": sid}))
    )
    assert st_bton == "HTTP/1.1 200 OK" and hw.bt_on is True
    st_btauto, _, _, _ = _parse_http(
        portal.handle_raw_request(_req("POST", "/action", f"csrf={csrf}&act=bt_auto", {"om_sid": sid}))
    )
    assert st_btauto == "HTTP/1.1 200 OK" and hw.bt_on is False

    st_badact, _, _, _ = _parse_http(
        portal.handle_raw_request(_req("POST", "/action", f"csrf={csrf}&act=drive_forward", {"om_sid": sid}))
    )
    assert st_badact == "HTTP/1.1 400 Bad Request"

    # Path traversal blocked in PortalBackend
    with pytest.raises(ValueError):
        hw.base._path("../etc/passwd")


def test_cooperative_loopback_socket_serves_without_extra_thread(sp, tmp_path):
    hw = FakeBackend(tmp_path, sp)
    portal = sp.SetupPortal(backend=hw, host="127.0.0.1", port=0, ap_ssid="OpenMBot-LOOP", pin="ZZZZ9999")
    portal.start()
    try:
        port = portal.bound_port
        assert port > 0
        resp_box = []

        def client():
            with socket.create_connection(("127.0.0.1", port), timeout=2.0) as s:
                s.sendall(_req("GET", "/generate_204"))
                chunks = []
                while True:
                    d = s.recv(4096)
                    if not d:
                        break
                    chunks.append(d)
                resp_box.append(b"".join(chunks))

        t = threading.Thread(target=client)
        t.start()
        for _ in range(200):
            portal.poll()
            if not t.is_alive():
                break
            threading.Event().wait(0.005)
        t.join(timeout=2.0)
        assert resp_box, "client did not receive response"
        st, hdrs, _, _ = _parse_http(resp_box[0])
        assert st == "HTTP/1.1 303 See Other" and hdrs["location"] == "/login"
    finally:
        portal.stop()


# ------------------------------------------------------------ SoftAP, main_wifi, menu & C coexistence checks


def test_start_ap_interface_uses_wpa2_and_disables_sta_unless_apsta(sp):
    class FakeWlan:
        def __init__(self, mac=b"\xaa\xbb\xcc\xdd\x12\x34"):
            self._active = True
            self._mac = mac
            self.cfg = {}
            self.disconnected = False
            self._ip = ("0.0.0.0", "255.255.255.0", "0.0.0.0", "0.0.0.0")

        def active(self, v=None):
            if v is not None:
                self._active = bool(v)
            return self._active

        def disconnect(self):
            self.disconnected = True

        def ifconfig(self, v=None):
            if v is not None:
                self._ip = v
            return self._ip

        def config(self, *args, **kwargs):
            if args == ("mac",):
                return self._mac
            self.cfg.update(kwargs)

    sta = FakeWlan()
    ap = FakeWlan()
    _, ssid, pw, ip = sp.start_ap_interface(ap_if=ap, sta_if=sta, keep_sta=False)
    assert ssid == "OpenMBot-1234"
    assert len(pw) == 10
    assert ip == "192.168.4.1"
    assert sta.active() is False and sta.disconnected is True
    assert ap.active() is True
    assert ap.cfg.get("max_clients") == 2
    assert ap.cfg.get("password") == pw

    # APSTA mode keeps STA active
    sta2 = FakeWlan()
    ap2 = FakeWlan()
    sp.start_ap_interface(ap_if=ap2, sta_if=sta2, keep_sta=True)
    assert sta2.active() is True


def test_status_display_and_device_menu_hotspot_ui():
    from scripts import render_status_preview as preview

    sd = preview.load_status_display()
    dm = preview.load_device_menu()

    # Status display renders AP badge instead of NO WIFI when hotspot active
    c = sd.Canvas()
    sd.render(c, {"ap_active": True, "ap_ip": "192.168.4.1", "battery": 80})
    # LED frame blinks cyan on LED 3 when AP active and no STA IP
    led_on = sd.led_frame({"ap_active": True}, None, 0)
    assert led_on[6:9] == sd._CYAN

    # DeviceMenu exposes SETUP AP view and HOTSPOT toggle in DEBUG section
    class ApBackend:
        def __init__(self):
            self.ap_on = False
            self.calls = []

        def read_buttons(self): return (0, 0, 0)
        def set_panel_menu_active(self, a): pass
        def load_prefs(self): return {}
        def save_prefs(self, p): return True
        def debug_mode(self, on=None): return False
        def debug_gates(self): return {}
        def mem_info_kb(self): return (88, 3800)
        def post_motor_enabled(self, on=None): return True
        def read_sonar_m(self): return 1.0
        def read_imu_and_bumper(self): return {"roll_deg": 0.0, "pitch_deg": 0.0, "bump_seq": 0, "bump_kind": "IDLE", "bump_region": "--"}
        def hotspot_info(self):
            return {"active": self.ap_on, "ssid": "OpenMBot-BEEF", "pass": "ABCD234567", "pin": "9876WXYZ", "ip": "192.168.4.1", "port": 80}
        def hotspot_toggle(self, on=None):
            self.ap_on = (not self.ap_on) if on is None else bool(on)
            self.calls.append(("hotspot_toggle", self.ap_on))
            return self.ap_on

    hw = ApBackend()
    menu = dm.DeviceMenu(hw)
    menu._open_menu("debug")
    ids = [row[0] for row in menu._menu_items({})]
    assert "view_ap" in ids and "tog_ap" in ids
    menu._execute_item("tog_ap", {}, 100)
    assert hw.ap_on is True
    menu._execute_item("view_ap", {"ap_active": True}, 200)
    assert menu.screen == "view" and menu.view_name == "ap"
    menu.render(c, sd, {"ap_active": True}, 200)


def test_c_coexistence_and_ap_guards_in_peripherals_and_power():
    periph = (CORE / "peripherals.c").read_text()
    assert "WIFI_MODE_APSTA" in periph and "WIFI_MODE_AP" in periph
    assert "esp_wifi_ap_get_sta_list" in periph
    # SoftAP guard before esp_wifi_set_ps
    assert "if (!has_sta || has_ap)" in periph

    power = (CORE / "power.c").read_text()
    assert "esp_wifi_ap_get_sta_list" in power
    assert "WIFI_MODE_AP" in power

    # setup_portal.py never imports _thread or native_motion
    import ast
    tree = ast.parse((CORE / "setup_portal.py").read_text())
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported.add(node.module)
    assert "_thread" not in imported
    assert "native_motion" not in imported
    assert "demand_motors=False" in (CORE / "setup_portal.py").read_text()


def test_main_wifi_fallback_modes(sp, tmp_path, monkeypatch):
    """Verify main_wifi._start() handles missing wifi.json, auto AP fallback, strict sta, and apsta."""
    import builtins
    import io

    mw = _load("main_wifi_test", CORE / "main_wifi.py")
    events = []
    monkeypatch.setattr(mw, "_svc", lambda name, state, detail="": events.append((name, state, detail)))
    monkeypatch.setattr(mw, "_err", lambda where, exc: events.append(("err", where, repr(exc))))

    portal_calls = []

    class DummyPortal:
        def __init__(self, host="192.168.4.1", ssid="OpenMBot-TEST"):
            self.host = host
            self.ap_ssid = ssid
            self.active = True

    def fake_start_hotspot(sta_wlan=None, keep_sta=False):
        portal_calls.append((sta_wlan is not None, keep_sta))
        return DummyPortal()

    fake_sp = types.SimpleNamespace(start_hotspot=fake_start_hotspot)
    monkeypatch.setitem(sys.modules, "setup_portal", fake_sp)
    monkeypatch.setitem(sys.modules, "status_display", types.SimpleNamespace(set_wlan=lambda w: None))

    link_starts = []
    fake_nc = types.SimpleNamespace(
        link_tcp_start=lambda *a: link_starts.append(("tcp", a)),
        mavlink_start=lambda *a: link_starts.append(("mav", a)),
    )
    monkeypatch.setitem(sys.modules, "native_core", fake_nc)

    class FakeSta:
        connected = False

        def active(self, v=None): pass
        def config(self, **kw): pass
        def connect(self, s, p): pass
        def isconnected(self): return self.connected
        def ifconfig(self): return ("10.0.0.42", "255.255.255.0", "10.0.0.1", "10.0.0.1")

    fake_net = types.SimpleNamespace(STA_IF=0, WLAN=lambda iface: FakeSta())
    fake_net.WLAN.PM_NONE = 0
    monkeypatch.setitem(sys.modules, "network", fake_net)

    # Speed up 15 s timeout loop in main_wifi._start()
    clock = [0]
    import time as _time
    monkeypatch.setattr(_time, "ticks_ms", lambda: clock[0], raising=False)
    monkeypatch.setattr(_time, "ticks_add", lambda a, b: a + b, raising=False)
    monkeypatch.setattr(_time, "ticks_diff", lambda a, b: a - b, raising=False)
    monkeypatch.setattr(_time, "sleep_ms", lambda ms: clock.__setitem__(0, clock[0] + 5000), raising=False)

    files = {}
    real_open = builtins.open

    def fake_open(path, mode="r", *a, **kw):
        if path in ("/wifi.json", "/link.key"):
            if path not in files:
                raise OSError("missing " + path)
            data = files[path]
            return io.BytesIO(data) if "b" in mode else io.StringIO(data)
        return real_open(path, mode, *a, **kw)

    monkeypatch.setattr(builtins, "open", fake_open)

    # 1. Missing /wifi.json -> automatic maintenance hotspot fallback
    mw._start()
    assert portal_calls == [(False, False)]
    assert any(e[:2] == ("wifi", "warn") and "AP 192.168.4.1" in e[2] for e in events)

    # 2. mode="auto" + STA fails -> falls back to AP with sta_wlan passed
    portal_calls.clear(); events.clear(); clock[0] = 0
    files["/wifi.json"] = json.dumps({"ssid": "MissingNet", "psk": "12345678", "mode": "auto"})
    files["/link.key"] = b"K" * 32
    FakeSta.connected = False
    mw._start()
    assert portal_calls == [(True, False)]
    assert len(link_starts) == 2

    # 3. mode="sta" + STA fails -> NO AP fallback
    portal_calls.clear(); events.clear(); link_starts.clear(); clock[0] = 0
    files["/wifi.json"] = json.dumps({"ssid": "MissingNet", "psk": "12345678", "mode": "sta"})
    FakeSta.connected = False
    mw._start()
    assert portal_calls == []
    assert ("wifi", "fail", "no connection") in events

    # 4. mode="apsta" + STA connects -> keeps STA and starts AP with keep_sta=True
    portal_calls.clear(); events.clear(); link_starts.clear(); clock[0] = 0
    files["/wifi.json"] = json.dumps({"ssid": "HomeNet", "psk": "12345678", "mode": "apsta"})
    FakeSta.connected = True
    mw._start()
    assert portal_calls == [(True, True)]
    assert ("wifi", "ok", "10.0.0.42") in events

