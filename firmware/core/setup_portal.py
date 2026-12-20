# OpenMBot fallback SoftAP & tiny maintenance webserver (initial setup, diagnostics, re-setup).
# Install as /setup_portal.py next to /main.py and /status_display.py.
#
# Design constraints:
#   - Zero extra _thread stack: poll() runs cooperatively inside status_display.py's existing loop
#     (or standalone via serve_forever() in headless/REPL use), preserving internal DRAM (docs/MEMORY.md).
#   - Pure HTML + static /style.css (script-src 'none'): zero inline JS/CSS, strict CSP & HTML escaping.
#   - Physical-presence authentication: WPA2-PSK SoftAP + per-boot CSPRNG setup PIN displayed only on
#     the CyberPi LCD, HttpOnly SameSite=Strict session cookie (15 min idle timeout), CSRF synchronizer
#     tokens on every POST (including login/logout), and per-IP rate limiting.
#   - Zero motor actuation endpoints (SECURITY.md): safe for initial provisioning, debugging & recovery.
#
# TODO(security): Local ESP32 SoftAP runs HTTP on 192.168.4.1 without HTTPS because browsers reject
#   self-signed certificates for private IPs and ESP32 DRAM cannot host an ACME/CA stack offline.
#   Accordingly, the cookie omits the `Secure` attribute and `__Host-` prefix when `use_tls=False`.
#   Risk is bounded by mandatory WPA2-PSK AP encryption, physical-presence LCD PIN, strict non-motion
#   scope, and 15-minute session expiry. Offline rescue portal also omits OAuth, MFA, and external
#   leaked-password checks by design.

import binascii
import hashlib
import json
import os
import select
import socket
import time

try:
    _ticks_ms = time.ticks_ms
    _ticks_diff = time.ticks_diff
except AttributeError:  # CPython host tests
    def _ticks_ms():
        return int(time.monotonic() * 1000)

    def _ticks_diff(a, b):
        return a - b


# Unambiguous 32-char alphabet (32 divides 256 evenly -> zero modulo bias from os.urandom).
_ALPHABET = "23456789ABCDEFGHJKLMNPQRSTUVWXYZ"

DEFAULT_AP_IP = "192.168.4.1"
DEFAULT_AP_MASK = "255.255.255.0"
DEFAULT_PORT = 80
MAX_REQUEST_BYTES = 4096
MAX_BODY_BYTES = 2048
MAX_CLIENTS = 2
CLIENT_TIMEOUT_MS = 3000
SESSION_IDLE_MS = 15 * 60 * 1000
LOGIN_CSRF_TTL_MS = 10 * 60 * 1000
RATE_WINDOW_MS = 60 * 1000
MAX_LOGIN_FAILS = 5
MAX_REQ_PER_MIN = 90
VALID_WIFI_MODES = ("auto", "sta", "ap", "apsta")
ALLOWED_ACTIONS = (
    "run_post",
    "clear_errors",
    "bt_on",
    "bt_auto",
    "bt_off",
    "toggle_debug",
    "mbuild_scan",
    "restart",
    "full_reset",
    "wipe_wifi",
    "factory_prefs",
)
CAPTIVE_PATHS = (
    "/generate_204",
    "/gen_204",
    "/hotspot-detect.html",
    "/library/test/success.html",
    "/connecttest.txt",
    "/ncsi.txt",
    "/fwlink",
    "/redirect",
)

_CSP = (
    "default-src 'none'; "
    "style-src 'self'; "
    "script-src 'none'; "
    "img-src 'none'; "
    "connect-src 'none'; "
    "object-src 'none'; "
    "base-uri 'none'; "
    "form-action 'self'; "
    "frame-ancestors 'none'"
)

_CSS = (
    "*{box-sizing:border-box}"
    "body{margin:0;padding:14px;background:#10131a;color:#eef2f7;font:14px/1.45 monospace}"
    "main{max-width:720px;margin:0 auto}"
    "h1{margin:0 0 8px;font-size:18px;color:#ffd043;letter-spacing:1px}"
    "h2{margin:16px 0 8px;font-size:14px;color:#ff8a3d;border-bottom:1px solid #2b3242;padding-bottom:4px}"
    ".card{background:#181d27;border:1px solid #2b3242;padding:12px;margin:10px 0}"
    ".ok{color:#5ee887}.warn{color:#ffd043}.bad{color:#ff5c6c}.dim{color:#8e9ab0}"
    ".msg{padding:8px 10px;margin:8px 0;border-left:4px solid #ffd043;background:#202736}"
    ".msg.bad{border-color:#ff5c6c}.msg.ok{border-color:#5ee887}"
    "table{width:100%;border-collapse:collapse;font-size:13px}"
    "td,th{text-align:left;padding:4px 6px;border-bottom:1px solid #252c3b;vertical-align:top}"
    "label{display:block;margin:8px 0 3px;color:#b8c4d9}"
    "input,select{width:100%;padding:7px 8px;background:#0e1118;color:#eef2f7;border:1px solid #39445a;font:14px monospace}"
    "button{margin:8px 6px 0 0;padding:7px 12px;background:#ff8a3d;color:#10131a;border:0;font:bold 13px monospace;cursor:pointer}"
    "button.sec{background:#2d3648;color:#eef2f7}"
    "button.bad{background:#ff5c6c;color:#10131a}"
    ".row{display:flex;flex-wrap:wrap;gap:6px;align-items:center}"
    "pre{margin:6px 0;padding:8px;background:#0e1118;border:1px solid #2b3242;overflow-x:auto;font-size:12px}"
    "form.inline{display:inline}"
)


# ------------------------------------------------------------------ crypto & encoding helpers


def _rand_bytes(n):
    return os.urandom(n)


def _rand_hex(nbytes=16):
    return binascii.hexlify(_rand_bytes(nbytes)).decode("ascii")


def _rand_code(length=8):
    raw = _rand_bytes(length)
    return "".join(_ALPHABET[b & 31] for b in raw)


def _const_eq(a, b):
    if isinstance(a, str):
        a = a.encode("utf-8")
    if isinstance(b, str):
        b = b.encode("utf-8")
    if len(a) != len(b):
        return False
    diff = 0
    for x, y in zip(a, b):
        diff |= x ^ y
    return diff == 0


def _hash_secret(salt, secret):
    h = hashlib.sha256()
    h.update(salt)
    h.update(secret.encode("utf-8"))
    return h.digest()


def html_escape(value):
    s = str(value)
    return (
        s.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
        .replace("'", "&#x27;")
    )


def _url_decode(text):
    out = bytearray()
    i = 0
    n = len(text)
    while i < n:
        ch = text[i]
        if ch == "+":
            out.append(32)
            i += 1
        elif ch == "%" and i + 2 < n:
            try:
                out.append(int(text[i + 1:i + 3], 16))
                i += 3
                continue
            except ValueError:
                pass
            out.append(ord(ch))
            i += 1
        else:
            out.extend(ch.encode("utf-8"))
            i += 1
    try:
        return out.decode("utf-8")
    except UnicodeError:
        return out.decode("latin-1")


def parse_form(body):
    fields = {}
    if not body:
        return fields
    if isinstance(body, (bytes, bytearray)):
        body = body.decode("utf-8", "replace")
    for pair in body.split("&"):
        if not pair:
            continue
        if "=" in pair:
            k, v = pair.split("=", 1)
        else:
            k, v = pair, ""
        key = _url_decode(k)
        if len(key) <= 64 and len(fields) < 24:
            fields[key] = _url_decode(v)
    return fields


def parse_cookies(header_val):
    out = {}
    if not header_val:
        return out
    for part in header_val.split(";"):
        part = part.strip()
        if "=" in part:
            k, v = part.split("=", 1)
            out[k.strip()] = v.strip()
    return out


def validate_wifi_config(ssid, psk, mode="auto", existing_psk=None):
    """Validate and normalize Wi-Fi station settings. Returns (cfg_dict, error_or_None)."""
    if mode not in VALID_WIFI_MODES:
        return None, "Invalid Wi-Fi mode"
    ssid = (ssid or "").strip()
    if mode in ("auto", "sta", "apsta"):
        raw_ssid = ssid.encode("utf-8")
        if not (1 <= len(raw_ssid) <= 32):
            return None, "SSID must be 1..32 bytes"
        if any(ord(c) < 32 or ord(c) == 127 for c in ssid):
            return None, "SSID contains control characters"
    if psk == "" and existing_psk is not None:
        psk = existing_psk
    if psk:
        raw_psk = psk.encode("utf-8")
        if not (8 <= len(raw_psk) <= 63):
            return None, "Wi-Fi passphrase must be 8..63 characters (or empty for open)"
        if any(ord(c) < 32 or ord(c) == 127 for c in psk):
            return None, "Passphrase contains control characters"
    cfg = {"ssid": ssid, "psk": psk, "mode": mode}
    return cfg, None


def validate_link_key_hex(hex_str):
    """Validate a 64-char hex Link key. Returns (32_bytes, error_or_None)."""
    cleaned = (hex_str or "").strip().replace(" ", "").replace("\n", "").replace("\r", "")
    if len(cleaned) != 64:
        return None, "Link key must be exactly 64 hex characters (32 bytes)"
    for ch in cleaned:
        if ch not in "0123456789abcdefABCDEF":
            return None, "Link key must contain only hexadecimal characters"
    return binascii.unhexlify(cleaned.encode("ascii")), None


# ------------------------------------------------------------------ filesystem & hardware backend


class PortalBackend:
    """Thin hardware + fixed-path filesystem bridge; override/mock in host tests."""

    def __init__(self, fs_root="/", sta_wlan=None, ap_wlan=None):
        self._root = fs_root.rstrip("/") if fs_root != "/" else ""
        self.sta_wlan = sta_wlan
        self.ap_wlan = ap_wlan

    def _path(self, rel):
        # Fixed allow-list of config files only: never accepts user-controlled paths.
        if rel not in ("wifi.json", "link.key", "selftest.json", "menu_prefs.json", "ap.json"):
            raise ValueError("disallowed config path")
        return (self._root + "/" + rel) if self._root else ("/" + rel)

    def read_wifi_config(self):
        try:
            with open(self._path("wifi.json")) as f:
                data = json.load(f)
            return data if isinstance(data, dict) else None
        except OSError:
            return None
        except Exception:
            return None

    def write_wifi_config(self, cfg):
        with open(self._path("wifi.json"), "w") as f:
            json.dump(cfg, f)
        self._sync_fs()

    def remove_file(self, rel):
        try:
            os.remove(self._path(rel))
            self._sync_fs()
            return True
        except OSError:
            return False

    def has_link_key(self):
        try:
            with open(self._path("link.key"), "rb") as f:
                return len(f.read(33)) == 32
        except OSError:
            return False

    def write_link_key(self, raw_bytes):
        if len(raw_bytes) != 32:
            raise ValueError("link.key must be 32 bytes")
        with open(self._path("link.key"), "wb") as f:
            f.write(raw_bytes)
        self._sync_fs()

    def _sync_fs(self):
        sync = getattr(os, "sync", None)
        if sync is not None:
            try:
                sync()
            except Exception:
                pass

    def scan_wifi(self):
        """Return list of (ssid, rssi, sec) sorted by strongest RSSI, or []."""
        wlan = self.sta_wlan
        if wlan is None:
            try:
                import network
                wlan = network.WLAN(network.STA_IF)
            except Exception:
                return []
        was_active = False
        try:
            was_active = bool(wlan.active())
            if not was_active:
                wlan.active(True)
            rows = wlan.scan()
        except Exception:
            return []
        finally:
            if not was_active:
                try:
                    wlan.active(False)
                except Exception:
                    pass
        seen = {}
        for row in rows or ():
            try:
                ssid = row[0].decode("utf-8", "replace") if isinstance(row[0], (bytes, bytearray)) else str(row[0])
                rssi = int(row[3])
                sec = int(row[4]) if len(row) > 4 else 0
            except Exception:
                continue
            if not ssid:
                continue
            if ssid not in seen or rssi > seen[ssid][1]:
                seen[ssid] = (ssid, rssi, sec)
        return sorted(seen.values(), key=lambda x: x[1], reverse=True)[:12]

    def diagnostics(self):
        """Collect read-only diagnostic snapshot; never exposes credentials or keys."""
        out = {
            "wifi_cfg_ssid": None,
            "wifi_cfg_mode": "auto",
            "link_key_ok": self.has_link_key(),
            "sta_connected": False,
            "sta_ip": None,
            "ap_clients": 0,
            "mem": {},
            "health": {},
            "shield": None,
            "battery_pct": None,
            "battery_mv": None,
            "sonar_m": None,
            "debug_mode": None,
            "gamepad_mode": None,
            "gamepad_connected": False,
            "gamepad_coex": None,
            "mavlink_profile": None,
            "post_summary": None,
            "errors": [],
        }
        cfg = self.read_wifi_config()
        if cfg:
            out["wifi_cfg_ssid"] = str(cfg.get("ssid", ""))[:32]
            out["wifi_cfg_mode"] = str(cfg.get("mode", "auto"))
        if self.sta_wlan is not None:
            try:
                if self.sta_wlan.isconnected():
                    out["sta_connected"] = True
                    out["sta_ip"] = self.sta_wlan.ifconfig()[0]
            except Exception:
                pass
        if self.ap_wlan is not None:
            try:
                st_fn = getattr(self.ap_wlan, "status", None)
                if st_fn is not None:
                    stations = st_fn("stations")
                    if stations is not None:
                        out["ap_clients"] = len(stations)
            except Exception:
                pass
        try:
            import native_core
            health = native_core.health() if hasattr(native_core, "health") else {}
            if isinstance(health, dict):
                out["health"] = {
                    k: health.get(k)
                    for k in ("mavlink_tx", "mavlink_rx", "mavlink_peer", "mavlink_rate_profile",
                              "gamepad_mode", "gamepad_powered", "gamepad_connected", "gamepad_sniff",
                              "gamepad_coex", "gamepad_scan_state", "gamepad_drops",
                              "gamepad_auto_wake", "gamepad_poll_cycles")
                    if k in health
                }
                out["gamepad_mode"] = health.get("gamepad_mode")
                out["gamepad_auto_wake"] = bool(health.get("gamepad_auto_wake"))
                out["gamepad_poll_cycles"] = int(health.get("gamepad_poll_cycles") or 0)
                out["gamepad_connected"] = bool(health.get("gamepad_connected"))
                out["gamepad_coex"] = health.get("gamepad_coex")
                out["mavlink_profile"] = health.get("mavlink_rate_profile")
            mem = native_core.mem() if hasattr(native_core, "mem") else health.get("mem", {})
            if isinstance(mem, dict):
                out["mem"] = mem
            if hasattr(native_core, "shield_state"):
                sh = native_core.shield_state()
                out["shield"] = sh.get("state") if isinstance(sh, dict) else str(sh)
            if hasattr(native_core, "battery"):
                bat = native_core.battery()
                if bat and len(bat) >= 2:
                    out["battery_pct"] = bat[0]
                    out["battery_mv"] = bat[1]
            if hasattr(native_core, "sonar"):
                sn = native_core.sonar()
                if sn and len(sn) >= 4 and sn[3] == "fresh":
                    out["sonar_m"] = sn[0]
            if hasattr(native_core, "debug_mode"):
                out["debug_mode"] = bool(native_core.debug_mode())
        except Exception:
            pass
        try:
            import selftest
            last = selftest.last()
            if isinstance(last, dict):
                out["post_summary"] = last.get("summary")
        except Exception:
            pass
        try:
            import visibility
            out["errors"] = [text for _, text in visibility.errors()][-8:]
        except Exception:
            pass
        return out

    def run_action(self, action):
        """Execute an allow-listed non-motion maintenance action. Returns (ok, message)."""
        if action not in ALLOWED_ACTIONS:
            return False, "Unknown action"
        if action == "clear_errors":
            try:
                import visibility
                visibility.ack()
                return True, "Errors acknowledged"
            except Exception as e:
                return False, "Ack failed: %s" % type(e).__name__
        if action == "run_post":
            try:
                import selftest
                # SECURITY.md: never twitch motors over an unencrypted HTTP maintenance page.
                rep = selftest.run(demand=True, demand_motors=False, present=False)
                if isinstance(rep, dict):
                    return True, rep.get("summary", "POST finished")
                return True, "POST finished"
            except Exception as e:
                return False, "POST failed: %s" % type(e).__name__
        if action == "bt_on":
            try:
                import native_core
                native_core.gamepad_mode(True)
                h = native_core.health() if hasattr(native_core, "health") else {}
                if isinstance(h, dict) and h.get("gamepad_reboot_needed"):
                    return True, "Bluetooth mode saved; reboot to activate BT controller"
                return True, "Bluetooth gamepad mode enabled (auto-off on 5 min idle)"
            except Exception as e:
                return False, "BT on failed: %s" % type(e).__name__
        if action == "bt_auto":
            try:
                import native_core
                native_core.gamepad_mode(False)
                native_core.gamepad_auto_wake(True)
                h = native_core.health() if hasattr(native_core, "health") else {}
                if isinstance(h, dict) and h.get("gamepad_reboot_needed"):
                    return True, "BT 5s auto-wake saved; reboot to keep BT controller ready"
                return True, "BT 5s auto-wake enabled (600 ms listen / 5 s, paused on TCP/OTA/AP)"
            except Exception as e:
                return False, "BT auto-wake failed: %s" % type(e).__name__
        if action == "bt_off":
            try:
                import native_core
                if hasattr(native_core, "gamepad_auto_wake"):
                    native_core.gamepad_auto_wake(False)
                native_core.gamepad_mode(False)
                return True, "Bluetooth gamepad mode and auto-wake disabled"
            except Exception as e:
                return False, "BT off failed: %s" % type(e).__name__
        if action == "toggle_debug":
            try:
                import native_core
                cur = bool(native_core.debug_mode())
                native_core.debug_mode(not cur)
                return True, "Debug mode %s" % ("ON" if not cur else "OFF")
            except Exception as e:
                return False, "Debug toggle failed: %s" % type(e).__name__
        if action == "mbuild_scan":
            try:
                import native_core
                st = native_core.status() if hasattr(native_core, "status") else {}
                if isinstance(st, dict) and st.get("motion_owner", 0) != 0:
                    return False, "Refused: motion is armed"
                native_core.mbuild_enumerate()
                return True, "mBuild bus re-enumeration triggered"
            except Exception as e:
                return False, "Bus scan failed: %s" % type(e).__name__
        if action == "wipe_wifi":
            self.remove_file("wifi.json")
            self._schedule_reset(1)
            return True, "Wi-Fi config removed; rebooting into setup AP"
        if action == "factory_prefs":
            try:
                import native_core
                if hasattr(native_core, "gamepad_mode"):
                    native_core.gamepad_mode(False)
            except Exception:
                pass
            self.remove_file("selftest.json")
            self.remove_file("menu_prefs.json")
            self._schedule_reset(1)
            return True, "Preferences reset (link.key kept); rebooting"
        if action == "restart":
            self._schedule_reset(1)
            return True, "Soft restart scheduled"
        if action == "full_reset":
            self._schedule_reset(3)
            return True, "Full hardware reset scheduled"
        return False, "Unsupported action"

    def _schedule_reset(self, level):
        """Deferred reset hook (override in tests; on robot called after flushing HTTP reply)."""
        self._pending_reset = int(level)

    def execute_pending_reset(self):
        level = getattr(self, "_pending_reset", 0)
        if not level:
            return False
        self._pending_reset = 0
        try:
            import native_core
            if hasattr(native_core, "system_reset"):
                native_core.system_reset(level)
                return True
        except Exception:
            pass
        try:
            import machine
            machine.reset()
            return True
        except Exception:
            return False


# ------------------------------------------------------------------ SoftAP bring-up helper


def start_ap_interface(ap_if=None, sta_if=None, keep_sta=False, ssid=None, passphrase=None,
                       ip=DEFAULT_AP_IP, mask=DEFAULT_AP_MASK):
    """Bring up a WPA2-PSK ESP32 SoftAP. Returns (ap_if, ssid, passphrase, ip)."""
    if ap_if is None:
        import network
        ap_if = network.WLAN(network.AP_IF)
    if sta_if is not None and not keep_sta:
        try:
            sta_if.disconnect()
        except Exception:
            pass
        try:
            sta_if.active(False)
        except Exception:
            pass
    if not ssid:
        suffix = "0000"
        try:
            mac = ap_if.config("mac")
            if mac and len(mac) >= 2:
                suffix = binascii.hexlify(mac[-2:]).decode("ascii").upper()
        except Exception:
            suffix = _rand_code(4)
        ssid = "OpenMBot-" + suffix
    if not passphrase:
        passphrase = _rand_code(10)
    ap_if.active(True)
    try:
        ap_if.ifconfig((ip, mask, ip, ip))
    except Exception:
        pass
    # WPA2-PSK authentication (never an open AP) and max_clients=2 to cap lwIP DRAM use.
    auth = 3  # ESP-IDF WIFI_AUTH_WPA2_PSK
    try:
        import network
        auth = getattr(network, "AUTH_WPA2_PSK", getattr(getattr(network, "WLAN", None), "SEC_WPA2", 3))
    except Exception:
        pass
    configured = False
    for kwargs in (
        {"ssid": ssid, "password": passphrase, "security": auth, "max_clients": 2},
        {"essid": ssid, "password": passphrase, "authmode": auth, "max_clients": 2},
        {"essid": ssid, "password": passphrase, "authmode": auth},
        {"ssid": ssid, "key": passphrase, "security": auth},
    ):
        try:
            ap_if.config(**kwargs)
            configured = True
            break
        except (TypeError, ValueError, OSError):
            continue
    if not configured:
        ap_if.config(essid=ssid)
    try:
        actual_ip = ap_if.ifconfig()[0] or ip
    except Exception:
        actual_ip = ip
    return ap_if, ssid, passphrase, actual_ip


# ------------------------------------------------------------------ Cooperative HTTP Server


class SetupPortal:
    """Tiny non-blocking maintenance HTTP server with zero extra thread stack."""

    def __init__(self, backend=None, host=DEFAULT_AP_IP, port=DEFAULT_PORT,
                 ap_ssid="", ap_pass="", pin=None, use_tls=False):
        self.backend = backend if backend is not None else PortalBackend()
        self.host = host
        self.port = int(port)
        self.ap_ssid = ap_ssid
        self.ap_pass = ap_pass
        self.use_tls = bool(use_tls)

        # Physical-presence setup PIN: CSPRNG 8-char code shown only on CyberPi LCD.
        self._pin_plain = pin if pin is not None else _rand_code(8)
        self._pin_salt = _rand_bytes(16)
        self._pin_hash = _hash_secret(self._pin_salt, self._pin_plain)

        self._sessions = {}      # sid -> {"csrf": str, "seen_ms": int}
        self._login_tokens = {}  # token -> created_ms
        self._rate_req = {}      # ip -> [window_start_ms, count]
        self._rate_fail = {}     # ip -> [window_start_ms, count]
        self._last_scan = []     # [(ssid, rssi, sec), ...]
        self._sock = None
        self._clients = {}       # fd -> {"sock": s, "ip": str, "buf": bytearray, "t0": int}
        self._bound_port = self.port
        self._running = False
        self._reset_after_ms = None

    @property
    def active(self):
        return self._running

    @property
    def bound_port(self):
        return self._bound_port

    def info(self):
        """Local-only info dict for CyberPi LCD display (never exposed over HTTP)."""
        return {
            "active": self._running,
            "ssid": self.ap_ssid,
            "pass": self.ap_pass,
            "pin": self._pin_plain,
            "ip": self.host,
            "port": self._bound_port,
        }

    def start(self):
        """Bind non-blocking listener specifically to self.host (never 0.0.0.0)."""
        if self._running:
            return True
        if self.host in ("0.0.0.0", "", "::"):
            raise ValueError("SetupPortal must bind to an explicit interface IP, never 0.0.0.0")
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((self.host, self.port))
        s.listen(MAX_CLIENTS)
        s.setblocking(False)
        self._sock = s
        try:
            self._bound_port = s.getsockname()[1]
        except Exception:
            self._bound_port = self.port
        self._running = True
        return True

    def stop(self):
        self._running = False
        for c in list(self._clients.values()):
            try:
                c["sock"].close()
            except Exception:
                pass
        self._clients.clear()
        if self._sock is not None:
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None
        self._sessions.clear()
        self._login_tokens.clear()

    # ---- rate limiting & sessions

    def _prune(self, now):
        for sid in [k for k, v in self._sessions.items() if _ticks_diff(now, v["seen_ms"]) > SESSION_IDLE_MS]:
            del self._sessions[sid]
        for tok in [k for k, t0 in self._login_tokens.items() if _ticks_diff(now, t0) > LOGIN_CSRF_TTL_MS]:
            del self._login_tokens[tok]
        for bucket in (self._rate_req, self._rate_fail):
            for ip in [k for k, v in bucket.items() if _ticks_diff(now, v[0]) > RATE_WINDOW_MS]:
                del bucket[ip]

    def _hit_rate(self, bucket, ip, limit, now):
        entry = bucket.get(ip)
        if entry is None or _ticks_diff(now, entry[0]) > RATE_WINDOW_MS:
            bucket[ip] = [now, 1]
            return False
        entry[1] += 1
        return entry[1] > limit

    def _is_login_blocked(self, ip, now):
        entry = self._rate_fail.get(ip)
        if entry is None:
            return False
        if _ticks_diff(now, entry[0]) > RATE_WINDOW_MS:
            del self._rate_fail[ip]
            return False
        return entry[1] >= MAX_LOGIN_FAILS

    def _record_login_fail(self, ip, now):
        entry = self._rate_fail.get(ip)
        if entry is None or _ticks_diff(now, entry[0]) > RATE_WINDOW_MS:
            self._rate_fail[ip] = [now, 1]
        else:
            entry[1] += 1

    def _mint_login_csrf(self, now):
        if len(self._login_tokens) >= 8:
            oldest = min(self._login_tokens.items(), key=lambda kv: kv[1])[0]
            del self._login_tokens[oldest]
        tok = _rand_hex(16)
        self._login_tokens[tok] = now
        return tok

    def _consume_login_csrf(self, form_tok, cookie_tok, now):
        if not form_tok or not cookie_tok or not _const_eq(form_tok, cookie_tok):
            return False
        created = self._login_tokens.pop(form_tok, None)
        if created is None:
            return False
        return _ticks_diff(now, created) <= LOGIN_CSRF_TTL_MS

    def _get_session(self, cookies, now):
        sid = cookies.get("om_sid")
        if not sid:
            return None, None
        sess = self._sessions.get(sid)
        if sess is None:
            return None, None
        if _ticks_diff(now, sess["seen_ms"]) > SESSION_IDLE_MS:
            del self._sessions[sid]
            return None, None
        sess["seen_ms"] = now
        return sid, sess

    def _cookie_attr(self, name, value, max_age=None):
        parts = ["%s=%s" % (name, value), "Path=/", "HttpOnly", "SameSite=Strict"]
        if self.use_tls:
            parts.append("Secure")
        if max_age is not None:
            parts.append("Max-Age=%d" % int(max_age))
        return "; ".join(parts)

    # ---- HTTP response formatting

    def _response(self, status, body, content_type="text/html; charset=utf-8", extra_headers=None):
        if isinstance(body, str):
            body = body.encode("utf-8")
        headers = [
            "HTTP/1.1 %s" % status,
            "Content-Type: %s" % content_type,
            "Content-Length: %d" % len(body),
            "Content-Security-Policy: %s" % _CSP,
            "X-Content-Type-Options: nosniff",
            "X-Frame-Options: DENY",
            "Permissions-Policy: camera=(), microphone=(), geolocation=()",
            "Cache-Control: no-store",
            "Referrer-Policy: no-referrer",
            "Connection: close",
        ]
        if extra_headers:
            headers.extend(extra_headers)
        return ("\r\n".join(headers) + "\r\n\r\n").encode("ascii") + body

    def _redirect(self, location, extra_headers=None):
        hdrs = ["Location: %s" % location]
        if extra_headers:
            hdrs.extend(extra_headers)
        return self._response("303 See Other", "", "text/plain; charset=utf-8", hdrs)

    # ---- HTML views (strictly escaped, zero inline JS/CSS)

    def _page(self, title, body_html):
        return (
            "<!doctype html><html lang=\"en\"><head>"
            "<meta charset=\"utf-8\">"
            "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
            "<title>" + html_escape(title) + "</title>"
            "<link rel=\"stylesheet\" href=\"/style.css\">"
            "</head><body><main>"
            + body_html
            + "</main></body></html>"
        )

    def _render_login(self, csrf_tok, error_msg=""):
        err_html = ""
        if error_msg:
            err_html = "<div class=\"msg bad\">" + html_escape(error_msg) + "</div>"
        body = (
            "<h1>OPENMBOT MAINTENANCE</h1>"
            "<div class=\"card\">"
            "<p>Enter the 8-character setup PIN shown on the CyberPi LCD.</p>"
            + err_html
            + "<form method=\"POST\" action=\"/login\" autocomplete=\"off\">"
            "<input type=\"hidden\" name=\"csrf\" value=\"" + html_escape(csrf_tok) + "\">"
            "<label for=\"pin\">Setup PIN</label>"
            "<input id=\"pin\" name=\"pin\" type=\"password\" maxlength=\"16\" required autofocus>"
            "<button type=\"submit\">Unlock Maintenance</button>"
            "</form></div>"
            "<p class=\"dim\">AP: " + html_escape(self.ap_ssid or "local")
            + " | No motor actuation is available over HTTP.</p>"
        )
        return self._page("OpenMBot Setup Login", body)

    def _render_dashboard(self, csrf_tok, flash=None, new_key_hex=None):
        diag = self.backend.diagnostics()
        parts = [
            "<div class=\"row\"><h1>OPENMBOT MAINTENANCE</h1>"
            "<form class=\"inline\" method=\"POST\" action=\"/logout\">"
            "<input type=\"hidden\" name=\"csrf\" value=\"" + html_escape(csrf_tok) + "\">"
            "<button class=\"sec\" type=\"submit\">Lock / Logout</button></form></div>"
        ]
        if flash:
            cls = "ok" if flash[0] else "bad"
            parts.append("<div class=\"msg " + cls + "\">" + html_escape(flash[1]) + "</div>")
        if new_key_hex:
            parts.append(
                "<div class=\"msg ok\"><strong>New /link.key generated (shown ONCE):</strong>"
                "<pre>" + html_escape(new_key_hex) + "</pre>"
                "<span class=\"dim\">Save to ~/.config/openmbot/link.key (32 raw bytes).</span></div>"
            )
        if diag.get("gamepad_mode"):
            parts.append(
                "<div class=\"msg\">Bluetooth gamepad mode is ON. On original ESP32, SoftAP + BT Classic "
                "compete on the 2.4 GHz radio; disable BT during Wi-Fi setup for best stability.</div>"
            )

        # Status & diagnostics table
        mem = diag.get("mem") or {}
        iram_largest = mem.get("internal_largest")
        iram_free = mem.get("internal_free")
        psram_free = mem.get("psram_free")
        mem_txt = "--"
        if iram_largest is not None or iram_free is not None:
            mem_txt = "free %s KiB / largest %s KiB / PSRAM %s KiB" % (
                (iram_free // 1024) if iram_free is not None else "?",
                (iram_largest // 1024) if iram_largest is not None else "?",
                (psram_free // 1024) if psram_free is not None else "?",
            )
        bat_txt = "--"
        if diag.get("battery_pct") is not None:
            bat_txt = "%s%% (%s mV)" % (diag["battery_pct"], diag.get("battery_mv", "?"))
        rows = [
            ("Hotspot AP", "%s (%s, %d client(s))" % (self.ap_ssid or "--", self.host, diag.get("ap_clients", 0))),
            ("Saved STA SSID", diag.get("wifi_cfg_ssid") or "(not configured)"),
            ("Wi-Fi Mode", diag.get("wifi_cfg_mode") or "auto"),
            ("STA Link", ("OK " + str(diag["sta_ip"])) if diag.get("sta_connected") else "not connected"),
            ("Link Key (/link.key)", "present (32 B)" if diag.get("link_key_ok") else "MISSING"),
            ("BT / Coex", "mode=%s coex=%s mav=%s" % (
                "ON" if diag.get("gamepad_mode") else "OFF",
                diag.get("gamepad_coex") or "wifi",
                diag.get("mavlink_profile") or "full",
            )),
            ("Shield / Battery", "%s | %s" % (diag.get("shield") or "--", bat_txt)),
            ("Memory", mem_txt),
            ("Last POST", diag.get("post_summary") or "--"),
        ]
        if diag.get("sonar_m") is not None:
            rows.append(("Sonar", "%.2f m" % float(diag["sonar_m"])))
        t_rows = "".join(
            "<tr><th>" + html_escape(k) + "</th><td>" + html_escape(v) + "</td></tr>"
            for k, v in rows
        )
        parts.append("<div class=\"card\"><h2>SYSTEM &amp; DIAGNOSTICS</h2><table>" + t_rows + "</table></div>")

        # Wi-Fi configuration form
        cur_ssid = diag.get("wifi_cfg_ssid") or ""
        cur_mode = diag.get("wifi_cfg_mode") or "auto"
        mode_opts = []
        mode_labels = {
            "auto": "auto (STA first, AP fallback)",
            "sta": "sta (Station only)",
            "ap": "ap (Maintenance Hotspot only)",
            "apsta": "apsta (STA + AP; avoid with BT)",
        }
        for m in VALID_WIFI_MODES:
            sel = " selected" if m == cur_mode else ""
            mode_opts.append("<option value=\"" + m + "\"" + sel + ">" + html_escape(mode_labels[m]) + "</option>")
        scan_html = ""
        if self._last_scan:
            srows = "".join(
                "<tr><td>" + html_escape(s) + "</td><td>" + html_escape("%d dBm" % r) + "</td></tr>"
                for s, r, _ in self._last_scan
            )
            scan_html = "<table><tr><th>Nearby SSID</th><th>RSSI</th></tr>" + srows + "</table>"
        parts.append(
            "<div class=\"card\"><h2>WI-FI STATION SETUP</h2>"
            "<form method=\"POST\" action=\"/wifi\" autocomplete=\"off\">"
            "<input type=\"hidden\" name=\"csrf\" value=\"" + html_escape(csrf_tok) + "\">"
            "<label for=\"ssid\">Station SSID</label>"
            "<input id=\"ssid\" name=\"ssid\" maxlength=\"32\" value=\"" + html_escape(cur_ssid) + "\">"
            "<label for=\"psk\">Station Passphrase (leave empty to keep existing)</label>"
            "<input id=\"psk\" name=\"psk\" type=\"password\" maxlength=\"63\">"
            "<label for=\"mode\">Wi-Fi Startup Mode</label>"
            "<select id=\"mode\" name=\"mode\">" + "".join(mode_opts) + "</select>"
            "<button type=\"submit\">Save Wi-Fi &amp; Reboot</button>"
            "<button class=\"sec\" type=\"submit\" name=\"apply\" value=\"save_only\">Save Only</button>"
            "</form>"
            "<form method=\"POST\" action=\"/scan\">"
            "<input type=\"hidden\" name=\"csrf\" value=\"" + html_escape(csrf_tok) + "\">"
            "<button class=\"sec\" type=\"submit\">Scan Nearby Wi-Fi</button>"
            "</form>" + scan_html + "</div>"
        )

        # Link key setup
        parts.append(
            "<div class=\"card\"><h2>LINK KEY (/link.key)</h2>"
            "<p class=\"dim\">Shared 32-byte secret for Link TCP (7447), OTA (7448) and MAVLink signing.</p>"
            "<form method=\"POST\" action=\"/link-key\" autocomplete=\"off\">"
            "<input type=\"hidden\" name=\"csrf\" value=\"" + html_escape(csrf_tok) + "\">"
            "<label for=\"key_hex\">Set 64-hex-char Key (or use Generate)</label>"
            "<input id=\"key_hex\" name=\"key_hex\" maxlength=\"64\" placeholder=\"64 hex characters\">"
            "<button type=\"submit\" name=\"op\" value=\"set\">Save Hex Key</button>"
            "<button class=\"sec\" type=\"submit\" name=\"op\" value=\"generate\">Generate Random 32 B Key</button>"
            "</form></div>"
        )

        # Debug & recovery actions
        def act_btn(action, label, cls="sec"):
            return (
                "<form class=\"inline\" method=\"POST\" action=\"/action\">"
                "<input type=\"hidden\" name=\"csrf\" value=\"" + html_escape(csrf_tok) + "\">"
                "<input type=\"hidden\" name=\"act\" value=\"" + html_escape(action) + "\">"
                "<button class=\"" + cls + "\" type=\"submit\">" + html_escape(label) + "</button></form>"
            )

        parts.append(
            "<div class=\"card\"><h2>DEBUG &amp; RECOVERY (NO MOTOR MOTION)</h2><div class=\"row\">"
            + act_btn("run_post", "Run Safe POST")
            + act_btn("mbuild_scan", "Bus Scan")
            + act_btn("toggle_debug", "Toggle Debug")
            + act_btn("bt_on", "BT On")
            + act_btn("bt_auto", "BT Auto-Wake")
            + act_btn("bt_off", "BT Off")
            + act_btn("clear_errors", "Clear Errors")
            + "</div><div class=\"row\">"
            + act_btn("restart", "Soft Restart", "sec")
            + act_btn("full_reset", "Full Reset", "sec")
            + act_btn("factory_prefs", "Factory Prefs", "bad")
            + act_btn("wipe_wifi", "Wipe Wi-Fi", "bad")
            + "</div></div>"
        )

        # Recent errors log
        errs = diag.get("errors") or []
        if errs:
            err_lines = "\n".join(html_escape(e) for e in errs)
            parts.append("<div class=\"card\"><h2>RECENT ERRORS</h2><pre>" + err_lines + "</pre></div>")

        return self._page("OpenMBot Maintenance", "".join(parts))

    # ---- HTTP request handling

    def handle_raw_request(self, raw_bytes, peer_ip="127.0.0.1"):
        """Parse and dispatch one HTTP/1.1 request; returns raw HTTP response bytes."""
        now = _ticks_ms()
        self._prune(now)
        if self._hit_rate(self._rate_req, peer_ip, MAX_REQ_PER_MIN, now):
            return self._response("429 Too Many Requests", "Rate limit exceeded", "text/plain; charset=utf-8")

        sep = raw_bytes.find(b"\r\n\r\n")
        if sep < 0:
            return self._response("400 Bad Request", "Malformed request", "text/plain; charset=utf-8")
        head_bytes = raw_bytes[:sep]
        body_bytes = raw_bytes[sep + 4:]
        try:
            head_text = head_bytes.decode("iso-8859-1")
        except Exception:
            return self._response("400 Bad Request", "Bad header encoding", "text/plain; charset=utf-8")

        lines = head_text.split("\r\n")
        if not lines:
            return self._response("400 Bad Request", "Empty request", "text/plain; charset=utf-8")
        req_parts = lines[0].split(" ")
        if len(req_parts) != 3:
            return self._response("400 Bad Request", "Bad request line", "text/plain; charset=utf-8")
        method, target, version = req_parts
        if not version.startswith("HTTP/1."):
            return self._response("400 Bad Request", "Unsupported HTTP version", "text/plain; charset=utf-8")
        if method not in ("GET", "POST"):
            return self._response(
                "405 Method Not Allowed",
                "Method not allowed",
                "text/plain; charset=utf-8",
                ["Allow: GET, POST"],
            )

        path = target.split("?", 1)[0]
        headers = {}
        for line in lines[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()

        if method == "POST":
            try:
                clen = int(headers.get("content-length", "0"))
            except ValueError:
                return self._response("400 Bad Request", "Invalid Content-Length", "text/plain; charset=utf-8")
            if clen < 0 or clen > MAX_BODY_BYTES:
                return self._response("413 Payload Too Large", "Body too large", "text/plain; charset=utf-8")
            body_bytes = body_bytes[:clen]

        cookies = parse_cookies(headers.get("cookie", ""))

        # Public static stylesheet
        if method == "GET" and path == "/style.css":
            return self._response("200 OK", _CSS, "text/css; charset=utf-8")

        # Captive portal probes -> redirect to /login
        if method == "GET" and path in CAPTIVE_PATHS:
            return self._redirect("/login")

        # Login routes
        if path == "/login":
            if method == "GET":
                tok = self._mint_login_csrf(now)
                hdr = ["Set-Cookie: " + self._cookie_attr("om_lcsrf", tok, 600)]
                return self._response("200 OK", self._render_login(tok), extra_headers=hdr)
            if self._is_login_blocked(peer_ip, now):
                return self._response("429 Too Many Requests", "Too many failed logins; wait 60 s",
                                      "text/plain; charset=utf-8")
            form = parse_form(body_bytes)
            if not self._consume_login_csrf(form.get("csrf", ""), cookies.get("om_lcsrf", ""), now):
                return self._response("403 Forbidden", "Invalid login CSRF token", "text/plain; charset=utf-8")
            pin_try = (form.get("pin") or "").strip().upper()
            if not _const_eq(_hash_secret(self._pin_salt, pin_try), self._pin_hash):
                self._record_login_fail(peer_ip, now)
                tok = self._mint_login_csrf(now)
                hdr = ["Set-Cookie: " + self._cookie_attr("om_lcsrf", tok, 600)]
                return self._response("401 Unauthorized", self._render_login(tok, "Invalid setup PIN"), extra_headers=hdr)
            # Reset failed counter and mint fresh session + CSRF token.
            self._rate_fail.pop(peer_ip, None)
            if len(self._sessions) >= 4:
                self._sessions.clear()
            sid = _rand_hex(16)
            csrf = _rand_hex(16)
            self._sessions[sid] = {"csrf": csrf, "seen_ms": now}
            hdrs = [
                "Set-Cookie: " + self._cookie_attr("om_sid", sid),
                "Set-Cookie: " + self._cookie_attr("om_lcsrf", "", 0),
            ]
            return self._redirect("/", hdrs)

        # Authenticated routes
        sid, sess = self._get_session(cookies, now)
        if sess is None:
            if path.startswith("/api/"):
                return self._response("401 Unauthorized", '{"error":"unauthorized"}', "application/json; charset=utf-8")
            return self._redirect("/login")

        if method == "GET":
            if path == "/":
                return self._response("200 OK", self._render_dashboard(sess["csrf"]))
            if path == "/api/diag":
                payload = json.dumps(self.backend.diagnostics())
                return self._response("200 OK", payload, "application/json; charset=utf-8")
            return self._response("404 Not Found", "Not found", "text/plain; charset=utf-8")

        # All POST routes below require valid session CSRF synchronizer token.
        form = parse_form(body_bytes)
        if not _const_eq(form.get("csrf", ""), sess["csrf"]):
            return self._response("403 Forbidden", "Invalid CSRF token", "text/plain; charset=utf-8")

        if path == "/logout":
            self._sessions.clear()
            hdrs = ["Set-Cookie: " + self._cookie_attr("om_sid", "", 0)]
            return self._redirect("/login", hdrs)

        if path == "/scan":
            self._last_scan = self.backend.scan_wifi()
            msg = "Found %d network(s)" % len(self._last_scan)
            return self._response("200 OK", self._render_dashboard(sess["csrf"], (True, msg)))

        if path == "/wifi":
            existing = self.backend.read_wifi_config() or {}
            cfg, err = validate_wifi_config(
                form.get("ssid", ""),
                form.get("psk", ""),
                form.get("mode", "auto"),
                existing_psk=existing.get("psk"),
            )
            if err:
                return self._response("400 Bad Request", self._render_dashboard(sess["csrf"], (False, err)))
            try:
                self.backend.write_wifi_config(cfg)
            except Exception as e:
                return self._response(
                    "500 Internal Server Error",
                    self._render_dashboard(sess["csrf"], (False, "Failed to write /wifi.json: %s" % type(e).__name__)),
                )
            if form.get("apply") != "save_only":
                self.backend._schedule_reset(1)
                self._reset_after_ms = _ticks_ms() + 300
                return self._response(
                    "200 OK",
                    self._render_dashboard(sess["csrf"], (True, "Saved Wi-Fi config; rebooting robot...")),
                )
            return self._response("200 OK", self._render_dashboard(sess["csrf"], (True, "Saved /wifi.json")))

        if path == "/link-key":
            op = form.get("op", "set")
            if op == "generate":
                raw_key = _rand_bytes(32)
                key_hex = binascii.hexlify(raw_key).decode("ascii")
                try:
                    self.backend.write_link_key(raw_key)
                except Exception as e:
                    return self._response(
                        "500 Internal Server Error",
                        self._render_dashboard(sess["csrf"], (False, "Write failed: %s" % type(e).__name__)),
                    )
                return self._response(
                    "200 OK",
                    self._render_dashboard(sess["csrf"], (True, "Generated /link.key"), new_key_hex=key_hex),
                )
            raw_key, err = validate_link_key_hex(form.get("key_hex", ""))
            if err:
                return self._response("400 Bad Request", self._render_dashboard(sess["csrf"], (False, err)))
            try:
                self.backend.write_link_key(raw_key)
            except Exception as e:
                return self._response(
                    "500 Internal Server Error",
                    self._render_dashboard(sess["csrf"], (False, "Write failed: %s" % type(e).__name__)),
                )
            return self._response("200 OK", self._render_dashboard(sess["csrf"], (True, "Saved /link.key (32 bytes)")))

        if path == "/action":
            act = form.get("act", "")
            ok, msg = self.backend.run_action(act)
            if ok and getattr(self.backend, "_pending_reset", 0):
                self._reset_after_ms = _ticks_ms() + 300
            status = "200 OK" if ok else "400 Bad Request"
            return self._response(status, self._render_dashboard(sess["csrf"], (ok, msg)))

        return self._response("404 Not Found", "Not found", "text/plain; charset=utf-8")

    # ---- Cooperative non-blocking socket loop

    def _close_client(self, sock):
        self._clients.pop(sock, None)
        try:
            sock.close()
        except Exception:
            pass

    def _request_complete(self, buf):
        sep = buf.find(b"\r\n\r\n")
        if sep < 0:
            return len(buf) >= MAX_REQUEST_BYTES
        head = buf[:sep].decode("iso-8859-1", "replace")
        clen = 0
        for line in head.split("\r\n")[1:]:
            if line.lower().startswith("content-length:"):
                try:
                    clen = max(0, min(MAX_BODY_BYTES + 1, int(line.split(":", 1)[1].strip())))
                except ValueError:
                    return True
                break
        return len(buf) >= sep + 4 + clen

    def poll(self, max_steps=4):
        """Advance listener + active client sockets without blocking; returns True if work happened."""
        if not self._running or self._sock is None:
            return False
        now = _ticks_ms()
        if self._reset_after_ms is not None and _ticks_diff(now, self._reset_after_ms) >= 0:
            self._reset_after_ms = None
            self.backend.execute_pending_reset()
            return True

        did_work = False
        for _ in range(max_steps):
            # Drop stale sockets
            for cs in list(self._clients.keys()):
                if _ticks_diff(now, self._clients[cs]["t0"]) > CLIENT_TIMEOUT_MS:
                    self._close_client(cs)
                    did_work = True

            rlist = [self._sock] + list(self._clients.keys())
            try:
                ready, _, _ = select.select(rlist, [], [], 0)
            except Exception:
                break
            if not ready:
                break
            did_work = True
            for s in ready:
                if s is self._sock:
                    try:
                        cs, addr = self._sock.accept()
                    except OSError:
                        continue
                    if len(self._clients) >= MAX_CLIENTS:
                        try:
                            cs.close()
                        except Exception:
                            pass
                        continue
                    cs.setblocking(False)
                    peer_ip = addr[0] if isinstance(addr, tuple) and addr else "unknown"
                    self._clients[cs] = {"sock": cs, "ip": peer_ip, "buf": bytearray(), "t0": now}
                elif s in self._clients:
                    rec = self._clients[s]
                    try:
                        chunk = s.recv(1024)
                    except OSError:
                        continue
                    if not chunk:
                        if rec["buf"]:
                            self._finish_client(s, rec)
                        else:
                            self._close_client(s)
                        continue
                    rec["buf"].extend(chunk)
                    if len(rec["buf"]) > MAX_REQUEST_BYTES or self._request_complete(rec["buf"]):
                        self._finish_client(s, rec)
        return did_work

    def _finish_client(self, s, rec):
        try:
            resp = self.handle_raw_request(bytes(rec["buf"]), rec["ip"])
            s.setblocking(True)
            try:
                s.settimeout(1.0)
            except Exception:
                pass
            mv = memoryview(resp)
            sent = 0
            while sent < len(resp):
                n = s.send(mv[sent:])
                if not n:
                    break
                sent += n
        except Exception:
            pass
        finally:
            self._close_client(s)


# ------------------------------------------------------------------ module singleton helpers

_active_portal = None


def active_portal():
    return _active_portal


def start_hotspot(sta_wlan=None, keep_sta=False, port=DEFAULT_PORT, fs_root="/"):
    """Start WPA2-PSK maintenance AP + SetupPortal and register with status_display."""
    global _active_portal
    stop_hotspot()
    ap_if, ssid, passphrase, ip = start_ap_interface(sta_if=sta_wlan, keep_sta=keep_sta)
    backend = PortalBackend(fs_root=fs_root, sta_wlan=sta_wlan, ap_wlan=ap_if)
    portal = SetupPortal(backend=backend, host=ip, port=port, ap_ssid=ssid, ap_pass=passphrase)
    portal.start()
    _active_portal = portal
    try:
        import status_display
        status_display.set_portal(portal)
    except Exception:
        pass
    return portal


def stop_hotspot():
    """Stop active SetupPortal and deactivate SoftAP if running."""
    global _active_portal
    portal = _active_portal
    _active_portal = None
    if portal is not None:
        portal.stop()
        ap = getattr(portal.backend, "ap_wlan", None)
        if ap is not None:
            try:
                ap.active(False)
            except Exception:
                pass
    try:
        import status_display
        status_display.set_portal(None)
    except Exception:
        pass
