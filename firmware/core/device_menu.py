# OpenMBot on-device retro menu, event toast system & safe joystick steering for CyberPi (128x128 LCD).
# Install as /device_menu.py next to /status_display.py. Runs identically on ESP32 MicroPython and CPython host tests.
#
# Uses all 8 physical CyberPi buttons (AW9523B 0x58 via native_core.buttons()):
#   HOME   (bit 7): Open/Close menu, Back/Safe Exit, long-press 1.5s = emergency stop / power menu
#   UP/DN  (1 / 4): Navigate menu (with repeat), drive fwd/rev in Steer mode, cycle Home/Sensors/Events on Status
#   LT/RT  (0 / 2): Adjust inline settings, turn left/right in Steer mode
#   MID    (bit 3): Select/Toggle item, Arm/Stop in Steer mode, Ack toast / Open menu on Status
#   A      (bit 6): Confirm/Select in menu, cycle Speed Cap in Steer mode (Gamepad hold-A preserved when menu closed)
#   B      (bit 5): Back/Cancel in menu, instant STOP & Disarm in Steer mode (Gamepad B shortcuts preserved when menu closed)
#
# Safety (SECURITY.md):
#   - On-device steering uses normal native_motion.arm()/drive()/stop() with a 250 ms lease & dead-man release.
#   - Refuses to steal motion ownership from USB Link, TCP Link, or an active PS Gamepad.
#   - Standby, Restart, Full Reset require 2-step confirmation; Factory Config & Wipe Wi-Fi require holding A for 1.5 s.
#   - Gamepad raw A/B shortcuts are cleanly paused via native_core.panel_menu_active(True) while the menu is open.

try:
    import json
except ImportError:
    json = None

try:
    import os
except ImportError:
    os = None

# Hardware 8-button bitmask (matches firmware/core/drivers/board_io.h BOARD_BTN_*)
BTN_LEFT = 1 << 0
BTN_UP = 1 << 1
BTN_RIGHT = 1 << 2
BTN_MID = 1 << 3
BTN_DOWN = 1 << 4
BTN_B = 1 << 5
BTN_A = 1 << 6
BTN_HOME = 1 << 7

WIDTH = 128
HEIGHT = 128

PREFS_FILE = "/menu_prefs.json"

# Operating modes selectable from DRIVE -> OP MODE
OP_MODES = ("MANUAL", "GAMEPAD", "EXPLORE", "SAFELOCK")
SPEED_CAPS = (25, 50, 75)
LED_LEVELS = (25, 50, 100)

# Safe on-device joystick speed targets at 100% reference (scaled by speed_cap%)
_STEER_MAX_LINEAR_MPS = 0.28     # 25% -> 0.07 m/s, 50% -> 0.14 m/s, 75% -> 0.21 m/s
_STEER_MAX_ANGULAR_RPS = 1.80    # 25% -> 0.45 rad/s, 50% -> 0.90 rad/s, 75% -> 1.35 rad/s
_STEER_LEASE_MS = 250

_REPEAT_DELAY_MS = 360
_REPEAT_PERIOD_MS = 140
_HOLD_CONFIRM_MS = 1500
_HOME_LONG_MS = 1400
_TOAST_DURATION_MS = 3200
_EVENT_RING_MAX = 12

# ------------------------------------------------------------------ Mistral-Inspired Retro Pixel Art Sprites
# Characters map into palette dict:
#   Y=GOLD, A=AMBER, C=CORAL, R=RED, K=CYAN, G=GREEN, W=WHITE, D=DIM, B=BLUE

SPR_MISTRAL = (
    "YY......YY",
    "YYY....YYY",
    "AAAA..AAAA",
    "AA.AAAA.AA",
    "CC..CC..CC",
    "CC......CC",
    "RR......RR",
)

SPR_DRIVE = (
    "....CC....",
    "...CCCC...",
    "....YY....",
    ".C..YY..C.",
    "CC.YYYY.CC",
    "CC.YYYY.CC",
    ".C..YY..C.",
    "....YY....",
    "...CCCC...",
    "....CC....",
)

SPR_PAD = (
    "..KKKKKK..",
    ".KWWWWWWK.",
    "KWW.WW.CKK",
    "K.W.WW.R.K",
    "KWW.WW.GKK",
    "KWW....WWK",
    ".KK....KK.",
    "..K....K..",
)

SPR_TEST = (
    "....KK....",
    "....KK....",
    "...K..K...",
    "KKK....KKK",
    "..Y....Y..",
    "..Y.CC.Y..",
    "...CCCC...",
    "....CC....",
    "...Y..Y...",
    "..Y....Y..",
)

SPR_DEBUG = (
    "GGGGGGGGGG",
    "G........G",
    "G.Y......G",
    "G..Y.....G",
    "G...Y....G",
    "G..Y.KKK.G",
    "G.Y......G",
    "G........G",
    "GGGGGGGGGG",
)

SPR_POWER = (
    "....CC....",
    "..Y.CC.Y..",
    ".Y..CC..Y.",
    "Y...CC...Y",
    "Y........Y",
    "Y........Y",
    ".Y......Y.",
    "..Y....Y..",
    "...YYYY...",
)

SPR_ALERT = (
    "....RR....",
    "...RRRR...",
    "...RYYR...",
    "..RRYYRR..",
    "..RRYYRR..",
    ".RRRYYRRR.",
    ".RRRRRRRR.",
    "RRRRYYRRRR",
    "RRRRRRRRRR",
)

SPR_BUMP = (
    "....YY....",
    ".C..YY..C.",
    "..C.CC.C..",
    "...WWWW...",
    "YYCWWWWCYY",
    "...WWWW...",
    "..C.CC.C..",
    ".C..YY..C.",
    "....YY....",
)

SPR_OK = (
    "..........",
    "........GG",
    ".......GG.",
    "......GG..",
    ".GG..GG...",
    "..GGGG....",
    "...GG.....",
    "..........",
)

SPR_BACK = (
    "....WW....",
    "...WW.....",
    "..WWWWWWW.",
    ".WWWWWWWWW",
    "..WWWWWWW.",
    "...WW.....",
    "....WW....",
)


def _palette(sd):
    return {
        "Y": sd.GOLD,
        "A": sd.AMBER,
        "C": sd.CORAL,
        "R": sd.RED,
        "K": sd.CYAN,
        "G": sd.GREEN,
        "W": sd.WHITE,
        "D": sd.DIM,
        "B": sd.BLUE,
    }


def _palette_dim(sd):
    return {
        "Y": sd.AMBER,
        "A": sd.DIM,
        "C": sd.AMBER,
        "R": sd.RED,
        "K": sd.GREY,
        "G": sd.GREY,
        "W": sd.DIM,
        "D": sd.GREY,
        "B": sd.GREY,
    }


# ------------------------------------------------------------------ Event Watcher & Priority Toast Queue


class EventWatcher:
    """Detects important robot state transitions, faults, impacts & connections; keeps a 12-entry ring."""

    def __init__(self):
        self._prev = None
        self._last_bump_seq = 0
        self._last_err = None
        self.history = []  # list of (t_ms, sev, title, detail), newest last
        self.toast = None  # (expires_ms, sev, title, detail, sprite_key)

    def push(self, t_ms, sev, title, detail="", sprite="alert"):
        """Record an event and raise an immediate on-screen toast overlay."""
        title = str(title)[:14].upper()
        detail = str(detail)[:16].upper()
        self.history.append((int(t_ms), sev, title, detail))
        if len(self.history) > _EVENT_RING_MAX:
            del self.history[:-_EVENT_RING_MAX]
        # Higher priority (red > amber > cyan/green) overrides an active lower-priority toast
        prio = {"red": 3, "amber": 2, "coral": 2, "cyan": 1, "green": 1}
        if self.toast is None or prio.get(sev, 0) >= prio.get(self.toast[1], 0) or t_ms >= self.toast[0]:
            self.toast = (int(t_ms) + _TOAST_DURATION_MS, sev, title, detail, sprite)

    def ack_toast(self):
        self.toast = None

    def active_toast(self, t_ms):
        if self.toast is None:
            return None
        if t_ms >= self.toast[0]:
            self.toast = None
            return None
        return self.toast

    def update(self, st, t_ms):
        """Inspect status dict `st` and emit events on important occurrences."""
        st = st or {}
        if self._prev is None:
            self._prev = dict(st)
            self._last_err = st.get("err")
            self._last_bump_seq = st.get("bump_seq", 0)
            return

        prev = self._prev
        # 1. Motion fault transitions (highest priority)
        stop = st.get("stop", 0)
        if stop != prev.get("stop", 0) and stop in (3, 4, 8, 9, 11):
            names = {3: "ENC STALE", 4: "WHEEL STALL", 8: "WATCHDOG", 9: "LINK LOST", 11: "BAT CRIT"}
            self.push(t_ms, "red", "MOTION FAULT", names.get(stop, "STOP %d" % stop), "alert")

        # 2. Virtual bumper H0.4 event (if available in st)
        bump_seq = st.get("bump_seq", 0)
        if bump_seq and bump_seq != self._last_bump_seq:
            self._last_bump_seq = bump_seq
            b_kind = st.get("bump_kind", "CONTACT")
            b_reg = st.get("bump_region", "")
            sev = "coral" if b_kind == "STATIC" else "amber"
            self.push(t_ms, sev, "BUMP " + b_kind, b_reg, "bump")

        # 3. Battery & power state transitions
        lvl = st.get("level")
        if lvl != prev.get("level"):
            if lvl == "critical" and not st.get("charging"):
                self.push(t_ms, "red", "BAT CRITICAL", "CHARGE NOW", "power")
            elif lvl == "low" and not st.get("charging"):
                self.push(t_ms, "amber", "BAT LOW", "%s%%" % st.get("battery", "?"), "power")
        if bool(st.get("charging")) != bool(prev.get("charging")):
            self.push(t_ms, "green" if st.get("charging") else "amber",
                      "CHARGING" if st.get("charging") else "UNPLUGGED",
                      "BAT %s%%" % st.get("battery", "--"), "power")
        if st.get("chassis") == "off" and prev.get("chassis") != "off":
            self.push(t_ms, "amber", "CHASSIS OFF", "MOTORS OFF", "power")

        # 4. Gamepad / Bluetooth mode, pairing, connect, disconnect, arm
        if st.get("pad_mode") is not None and prev.get("pad_mode") is not None:
            if bool(st.get("pad_mode")) != bool(prev.get("pad_mode")):
                if st.get("pad_mode"):
                    self.push(t_ms, "cyan", "BT ACTIVE", "AUTO OFF 5M", "pad")
                else:
                    self.push(t_ms, "amber", "BT OFF", "WIFI READY", "pad")
        if bool(st.get("gamepad_pairing")) and not bool(prev.get("gamepad_pairing")):
            self.push(t_ms, "cyan", "PAIR PS PAD", "HOLD SHR+PS", "pad")
        if bool(st.get("pad_connected")) != bool(prev.get("pad_connected")):
            if st.get("pad_connected"):
                self.push(t_ms, "green", "PS PAD LINKED", "HOLD L1+R1", "pad")
            else:
                self.push(t_ms, "amber", "PS PAD LOST", "DISARMED", "pad")
        elif st.get("pad_connected") and bool(st.get("pad_armed")) != bool(prev.get("pad_armed")):
            self.push(t_ms, "green" if st.get("pad_armed") else "amber",
                      "PAD ARMED" if st.get("pad_armed") else "PAD DISARMED",
                      "LIM %s%%" % st.get("pad_speed", 50), "pad")

        # 5. Wi-Fi, Hotspot & Link TCP transitions
        if bool(st.get("ap_active")) != bool(prev.get("ap_active")):
            if st.get("ap_active"):
                self.push(t_ms, "cyan", "HOTSPOT ON", st.get("ap_ip", "192.168.4.1"), "ok")
            else:
                self.push(t_ms, "amber", "HOTSPOT OFF", "", "ok")
        if bool(st.get("ip")) != bool(prev.get("ip")):
            if st.get("ip"):
                self.push(t_ms, "green", "WIFI READY", "." + st["ip"].split(".")[-1], "ok")
            else:
                self.push(t_ms, "amber", "WIFI LOST", "OFFLINE", "alert")
        if bool(st.get("tcp_open")) != bool(prev.get("tcp_open")):
            self.push(t_ms, "cyan" if st.get("tcp_open") else "amber",
                      "LINK TCP UP" if st.get("tcp_open") else "LINK CLOSED", "", "ok")

        # 6. OTA pending / shield / visibility error
        if bool(st.get("ota_pending")) and not bool(prev.get("ota_pending")):
            self.push(t_ms, "cyan", "NEW FIRMWARE", "CONFIRM OTA", "ok")
        if st.get("shield") == "needs_power_cycle" and prev.get("shield") != "needs_power_cycle":
            self.push(t_ms, "red", "SHIELD FAULT", "POWER CYCLE", "alert")
        err = st.get("err")
        if err and err != self._last_err:
            self._last_err = err
            self.push(t_ms, "red", "ERROR", err[:16], "alert")

        self._prev = dict(st)


# ------------------------------------------------------------------ Device Action Backend (Mockable for Host Tests)


class DeviceBackend:
    """Thin hardware/firmware bridge for menu actions; safe no-ops when native modules are absent."""

    def read_buttons(self):
        try:
            import native_core
            fn = getattr(native_core, "buttons", None)
            if fn is not None:
                res = fn()
                if res is not None:
                    return res
        except Exception:
            pass
        return (0, 0, 0)

    def set_panel_menu_active(self, active):
        try:
            import native_core
            fn = getattr(native_core, "panel_menu_active", None)
            if fn is not None:
                fn(bool(active))
        except Exception:
            pass

    def motion_arm(self):
        try:
            import native_motion
            return bool(native_motion.arm())
        except Exception:
            return False

    def motion_drive(self, linear_mps, angular_rps, lease_ms=_STEER_LEASE_MS):
        try:
            import native_motion
            native_motion.drive(float(linear_mps), float(angular_rps), int(lease_ms))
            return True
        except Exception:
            return False

    def motion_stop(self):
        try:
            import native_motion
            native_motion.stop()
            return True
        except Exception:
            return False

    def gamepad_pair(self, on=True):
        try:
            import native_core
            native_core.gamepad_pair(bool(on))
            return True
        except Exception:
            return False

    def gamepad_mode(self, on=None):
        try:
            import native_core
            if on is None:
                return bool(native_core.gamepad_mode())
            return bool(native_core.gamepad_mode(bool(on)))
        except Exception:
            return False

    def gamepad_auto_wake(self, on=None):
        try:
            import native_core
            if on is None:
                return bool(native_core.gamepad_auto_wake())
            return bool(native_core.gamepad_auto_wake(bool(on)))
        except Exception:
            return False

    def bt_status(self):
        out = {
            "mode": False,
            "powered": False,
            "released": False,
            "reboot_needed": False,
            "idle_s": 0,
            "auto_wake": False,
            "poll_cycles": 0,
        }
        try:
            import native_core
            if hasattr(native_core, "gamepad_mode"):
                out["mode"] = bool(native_core.gamepad_mode())
            if hasattr(native_core, "gamepad_auto_wake"):
                out["auto_wake"] = bool(native_core.gamepad_auto_wake())
            h = native_core.health() if hasattr(native_core, "health") else {}
            if isinstance(h, dict):
                out["powered"] = bool(h.get("gamepad_powered", False))
                out["reboot_needed"] = bool(h.get("gamepad_reboot_needed", False))
                out["idle_s"] = int(h.get("gamepad_idle_s", 0) or 0)
                out["auto_wake"] = bool(h.get("gamepad_auto_wake", out["auto_wake"]))
                out["poll_cycles"] = int(h.get("gamepad_poll_cycles", 0) or 0)
                mem = h.get("mem")
                if isinstance(mem, dict):
                    out["released"] = bool(mem.get("bt_released", False))
            if not out["released"] and hasattr(native_core, "mem"):
                mem = native_core.mem()
                if isinstance(mem, dict):
                    out["released"] = bool(mem.get("bt_released", False))
        except Exception:
            pass
        return out

    def leds_brightness(self, pct=None):
        try:
            import native_core
            if pct is None:
                return int(native_core.leds_brightness())
            native_core.leds_brightness(int(pct))
            return int(pct)
        except Exception:
            return 100 if pct is None else int(pct)

    def run_post(self):
        try:
            import selftest
            import status_display
            selftest.start(getattr(status_display, "_wlan", None), getattr(status_display, "_wlan", None) is not None)
            return True
        except Exception:
            return False

    def post_motor_enabled(self, on=None):
        try:
            import selftest
            if on is None:
                return bool(selftest.settings().get("motor", True))
            selftest.configure(motor="on" if on else "off")
            return bool(on)
        except Exception:
            return True if on is None else bool(on)

    def read_sonar_m(self):
        try:
            import native_core
            s = native_core.sonar()
            if s and s[3] == "fresh" and s[0] is not None:
                return float(s[0])
        except Exception:
            pass
        return None

    def configure_explore_sensors(self, fast=True):
        """Enable 25 ms (40 Hz) quad-color edge push & hardware edge guard during autonomous explore."""
        try:
            import native_core
            if hasattr(native_core, "edge_policy"):
                native_core.edge_policy(True, 1)
            if hasattr(native_core, "report_mode"):
                native_core.report_mode("quad_color", 2 if fast else 1, 25 if fast else 100)
            return True
        except Exception:
            return False

    def read_explore_sensors(self):
        """Read odometry, attitude, sonar, edge latch, virtual bumper & stuck state for SafeActiveExplorer."""
        out = {
            "x": 0.0, "y": 0.0, "yaw": 0.0,
            "pitch_deg": 0.0, "roll_deg": 0.0, "pitch_rate_dps": 0.0,
            "sonar_m": None, "edge_blocked": False, "stop_reason": 0,
            "bump_seq": 0, "bump_kind": "", "stuck": False,
        }
        try:
            import native_core
            odom = getattr(native_core, "odometry", lambda: None)()
            if isinstance(odom, dict):
                out["x"] = float(odom.get("x", 0.0))
                out["y"] = float(odom.get("y", 0.0))
                out["yaw"] = float(odom.get("yaw", 0.0))
                out["pitch_deg"] = float(odom.get("pitch", 0.0)) * 57.2957795
                out["roll_deg"] = float(odom.get("roll", 0.0)) * 57.2957795
                out["pitch_rate_dps"] = float(odom.get("pitch_rate", 0.0)) * 57.2957795
            s = getattr(native_core, "sonar", lambda: None)()
            if s and len(s) >= 4 and s[3] == "fresh" and s[0] is not None:
                out["sonar_m"] = float(s[0])
            st = getattr(native_core, "status", lambda: None)()
            if isinstance(st, dict):
                out["stop_reason"] = int(st.get("stop_reason", 0) or 0)
                if out["stop_reason"] == 14:
                    out["edge_blocked"] = True
            h = getattr(native_core, "health", lambda: None)()
            if isinstance(h, dict):
                mot = h.get("motion")
                if isinstance(mot, dict):
                    edge = mot.get("edge")
                    if isinstance(edge, dict) and edge.get("blocked"):
                        out["edge_blocked"] = True
                    st_info = mot.get("stuck")
                    if isinstance(st_info, dict) and (st_info.get("stuck") or st_info.get("lifted")):
                        out["stuck"] = True
            vb = getattr(native_core, "virtual_bumper", lambda: None)()
            if isinstance(vb, dict):
                out["bump_seq"] = int(vb.get("events", 0) or 0)
                out["bump_kind"] = str(vb.get("last_kind", "")).upper()
        except Exception:
            pass
        return out

    def read_imu_and_bumper(self):
        out = {"roll_deg": None, "pitch_deg": None, "bump_seq": 0, "bump_kind": "IDLE", "bump_region": "--"}
        try:
            import native_core
            odom = getattr(native_core, "odometry", lambda: None)()
            if isinstance(odom, dict):
                if "roll" in odom:
                    out["roll_deg"] = odom["roll"] * 57.2958
                if "pitch" in odom:
                    out["pitch_deg"] = odom["pitch"] * 57.2958
            vb = getattr(native_core, "virtual_bumper", lambda: None)()
            if isinstance(vb, dict):
                out["bump_seq"] = int(vb.get("events", 0))
                out["bump_kind"] = str(vb.get("last_kind", "IDLE")).upper()
                out["bump_region"] = str(vb.get("last_region", "--")).upper()
        except Exception:
            pass
        return out

    def audio_ping(self):
        try:
            import native_core
            native_core.audio_tone(880, 90)
            return True
        except Exception:
            return False

    def read_mic_level(self):
        try:
            import native_core
            lvl = native_core.mic_level()
            if isinstance(lvl, (int, float)):
                return float(lvl)
            if isinstance(lvl, (tuple, list)) and lvl:
                return float(lvl[0])
        except Exception:
            pass
        return None

    def led_walk(self):
        try:
            import led
            led.play("scanner", 2.0)
            return True
        except Exception:
            return False

    def hotspot_info(self):
        try:
            import setup_portal
            p = setup_portal.active_portal()
            if p is not None and p.active:
                return p.info()
        except Exception:
            pass
        return {"active": False, "ssid": "", "pass": "", "pin": "", "ip": "192.168.4.1", "port": 80}

    def hotspot_toggle(self, on=None):
        try:
            import setup_portal
            cur = setup_portal.active_portal()
            is_on = cur is not None and cur.active
            want = (not is_on) if on is None else bool(on)
            if want:
                wlan = None
                try:
                    import status_display
                    wlan = getattr(status_display, "_wlan", None)
                except Exception:
                    pass
                setup_portal.start_hotspot(sta_wlan=wlan, keep_sta=False)
                return True
            setup_portal.stop_hotspot()
            return False
        except Exception:
            return False

    def debug_mode(self, on=None):
        try:
            import native_core
            if on is None:
                return bool(native_core.debug_mode())
            return bool(native_core.debug_mode(bool(on)))
        except Exception:
            return False

    def debug_gates(self):
        try:
            import native_core
            return dict(native_core.debug_gates())
        except Exception:
            return {}

    def mbuild_enumerate(self):
        try:
            import native_core
            native_core.mbuild_enumerate()
            return True
        except Exception:
            return False

    def ack_errors(self):
        try:
            import visibility
            visibility.ack()
            return True
        except Exception:
            return False

    def mem_info_kb(self):
        try:
            import native_core
            m = native_core.mem()
            if isinstance(m, dict):
                return (int(m.get("heap_free", 0)) // 1024, int(m.get("psram_free", 0)) // 1024)
        except Exception:
            pass
        return (None, None)

    def enter_standby(self):
        self.motion_stop()
        try:
            import native_core
            if hasattr(native_core, "power_keep_awake"):
                native_core.power_keep_awake(False)
            if hasattr(native_core, "peripheral"):
                native_core.peripheral("lcd_panel", "off")
            return True
        except Exception:
            return False

    def system_reset(self, level=1):
        self.motion_stop()
        try:
            import native_core
            return bool(native_core.system_reset(int(level)))
        except Exception:
            return False

    def factory_reset_prefs(self, wipe_wifi=False):
        """Reset user preferences (selftest, menu prefs, gamepad mode) without bricking link keys."""
        self.motion_stop()
        self.gamepad_auto_wake(False)
        self.gamepad_mode(False)
        targets = ["/selftest.json", PREFS_FILE]
        if wipe_wifi:
            targets.append("/wifi.json")
        if os is not None:
            for path in targets:
                try:
                    os.remove(path)
                except OSError:
                    pass
        return self.system_reset(1)

    def load_prefs(self):
        if json is None:
            return {}
        try:
            with open(PREFS_FILE) as f:
                data = json.load(f)
            return data if isinstance(data, dict) else {}
        except Exception:
            return {}

    def save_prefs(self, prefs):
        if json is None:
            return False
        try:
            with open(PREFS_FILE, "w") as f:
                json.dump(prefs, f)
            return True
        except Exception:
            return False


# ------------------------------------------------------------------ Menu State Machine


class DeviceMenu:
    """Pure on-device menu, event watcher, and safe joystick steering controller."""

    def __init__(self, backend=None):
        self.hw = backend if backend is not None else DeviceBackend()
        self.events = EventWatcher()

        prefs = self.hw.load_prefs()
        self.op_mode = prefs.get("op_mode", "MANUAL")
        if self.op_mode not in OP_MODES:
            self.op_mode = "MANUAL"
        self.speed_cap = prefs.get("speed_cap", 25)
        if self.speed_cap not in SPEED_CAPS:
            self.speed_cap = 25
        self.led_bright = prefs.get("led_bright", 100)
        if self.led_bright not in LED_LEVELS:
            self.led_bright = 100

        # Screen state:
        #   "status" (subpage 0=home, 1=sensors, 2=events)
        #   "menu"   (path: [] main, ["drive"], ["gamepad"], ["test"], ["debug"], ["power"])
        #   "steer"  (live joystick steering)
        #   "view"   (live telemetry/diagnostic page: "sonar", "imu", "audio", "pad", "sys", "events")
        #   "confirm" (two-step or hold-A destructive action confirmation)
        self.screen = "status"
        self.status_page = 0
        self.menu_section = None  # None=root, else "drive"|"gamepad"|"test"|"debug"|"power"
        self.cursor = 0
        self.scroll = 0

        # Live steer state
        self.steer_armed = False
        self.steer_v = 0.0
        self.steer_w = 0.0
        self.steer_dir = 0  # held directional bitmask

        # Live autonomous explore state (SafeActiveExplorer, zero extra _thread stack)
        self.explorer = None
        self.explore_stat = None
        self.explore_v = 0.0
        self.explore_w = 0.0

        # Live view state
        self.view_name = None
        self.view_scroll = 0
        self.last_mic = None

        # Confirmation dialog state
        self.confirm_id = None
        self.confirm_title = ""
        self.confirm_lines = ()
        self.confirm_hold_ms = 0  # 0 = single tap A, >0 = hold A for confirm_hold_ms
        self._confirm_a_start = None

        # Button repeat & long-press timers
        self._repeat_btn = 0
        self._repeat_next_ms = 0
        self._home_press_ms = None
        self._home_long_fired = False
        self._panel_active = False

        # Dirty tracking for minimal redraws
        self._last_render_key = None

    @property
    def active(self):
        """True while the on-device menu/steer/view owns the LCD and A/B buttons."""
        return self.screen != "status" or self.status_page != 0

    def _sync_panel_gate(self):
        want = self.screen != "status"
        if want != self._panel_active:
            self._panel_active = want
            self.hw.set_panel_menu_active(want)

    def _save_prefs(self):
        self.hw.save_prefs({
            "op_mode": self.op_mode,
            "speed_cap": self.speed_cap,
            "led_bright": self.led_bright,
        })

    def _disarm_steer(self):
        if self.steer_armed or self.steer_v != 0.0 or self.steer_w != 0.0:
            self.hw.motion_stop()
        self.steer_armed = False
        self.steer_v = 0.0
        self.steer_w = 0.0
        self.steer_dir = 0

    def _stop_explore(self):
        if self.explorer is not None:
            self.hw.motion_stop()
            cfg_fn = getattr(self.hw, "configure_explore_sensors", None)
            if cfg_fn is not None:
                cfg_fn(False)
            self.explorer = None
            self.explore_stat = None
            self.explore_v = 0.0
            self.explore_w = 0.0

    def _close_to_status(self):
        self._disarm_steer()
        self._stop_explore()
        self.screen = "status"
        self.status_page = 0
        self.menu_section = None
        self.confirm_id = None
        self._confirm_a_start = None
        self._sync_panel_gate()

    def _open_menu(self, section=None):
        self._disarm_steer()
        self._stop_explore()
        self.screen = "menu"
        self.menu_section = section
        self.cursor = 0
        self.scroll = 0
        self.confirm_id = None
        self._confirm_a_start = None
        self._sync_panel_gate()

    def _open_confirm(self, action_id, title, lines, hold_ms=0):
        self.screen = "confirm"
        self.confirm_id = action_id
        self.confirm_title = title
        self.confirm_lines = tuple(lines)
        self.confirm_hold_ms = int(hold_ms)
        self._confirm_a_start = None
        self._sync_panel_gate()

    def _menu_items(self, st):
        """Return list of (id, label, sprite_key, value_str) for the current menu."""
        if self.menu_section is None:
            mode_tag = {"MANUAL": "MAN", "GAMEPAD": "PAD", "EXPLORE": "EXP", "SAFELOCK": "LCK"}.get(self.op_mode, "MAN")
            bt = getattr(self.hw, "bt_status", lambda: None)() or {}
            bt_on = bool(bt.get("mode")) or bool(st.get("pad_mode"))
            bt_awake = bool(bt.get("auto_wake")) or bool(st.get("bt_auto_wake"))
            bt_rbt = bool(bt.get("reboot_needed")) or bool(st.get("bt_reboot"))
            bt_tag = "RBT" if bt_rbt else ("ON" if bt_on else ("5S" if bt_awake else "OFF"))
            return [
                ("sec_drive", "DRIVE", "drive", mode_tag),
                ("sec_gamepad", "GAMEPAD", "pad", bt_tag),
                ("sec_test", "TEST", "test", ">"),
                ("sec_debug", "DEBUG", "debug", "%d" % len(self.events.history)),
                ("sec_power", "POWER", "power", ">"),
                ("act_exit", "STATUS", "back", ""),
            ]
        if self.menu_section == "drive":
            mode_tag = {"MANUAL": "MAN", "GAMEPAD": "PAD", "EXPLORE": "EXP", "SAFELOCK": "LCK"}.get(self.op_mode, "MAN")
            return [
                ("act_steer", "STEER", "drive", "%d%%" % self.speed_cap),
                ("act_explore", "EXPLORE", "test", "RUN" if self.explorer is not None else "GO"),
                ("set_op_mode", "OP MODE", "drive", mode_tag),
                ("set_speed", "SPEED", "drive", "%d%%" % self.speed_cap),
                ("act_stop_now", "STOP ALL", "alert", "!"),
                ("sec_back", "BACK", "back", ""),
            ]
        if self.menu_section == "gamepad":
            bt = getattr(self.hw, "bt_status", lambda: None)() or {}
            bt_on = bool(bt.get("mode")) or bool(st.get("pad_mode"))
            bt_awake = bool(bt.get("auto_wake")) or bool(st.get("bt_auto_wake"))
            bt_rbt = bool(bt.get("reboot_needed")) or bool(st.get("bt_reboot"))
            pair_s = st.get("pair_s") or 0
            return [
                ("act_pair_ps", "PAIR PS", "pad", ("%ds" % pair_s) if pair_s else "GO"),
                ("tog_bt", "BT RADIO", "pad", "RBT" if bt_rbt else ("ON" if bt_on else "OFF")),
                ("tog_bt_wake", "PS WAKE", "pad", "5S" if bt_awake else "OFF"),
                ("view_pad", "PAD INFO", "pad", "OK" if st.get("pad_connected") else "--"),
                ("set_led_bri", "LED BRI", "test", "%d%%" % self.led_bright),
                ("sec_back", "BACK", "back", ""),
            ]
        if self.menu_section == "test":
            post_m = self.hw.post_motor_enabled()
            return [
                ("act_post", "RUN POST", "test", "GO"),
                ("tog_post_mot", "POST MOT", "test", "ON" if post_m else "OFF"),
                ("view_sonar", "SONAR", "test", ">"),
                ("view_imu", "IMU/BUMP", "bump", ">"),
                ("view_audio", "AUDIO", "test", ">"),
                ("act_led_walk", "LED WALK", "test", "2S"),
                ("sec_back", "BACK", "back", ""),
            ]
        if self.menu_section == "debug":
            dbg = self.hw.debug_mode()
            ap_info = getattr(self.hw, "hotspot_info", lambda: {"active": False})() or {}
            ap_on = bool(ap_info.get("active")) or bool(st.get("ap_active"))
            return [
                ("view_sys", "SYS INFO", "debug", ">"),
                ("view_ap", "SETUP AP", "ok" if ap_on else "debug", "ON" if ap_on else "OFF"),
                ("tog_ap", "HOTSPOT", "ok" if ap_on else "debug", "ON" if ap_on else "OFF"),
                ("view_events", "EVENTS", "alert", "%d" % len(self.events.history)),
                ("tog_debug", "DEBUG", "debug", "ON" if dbg else "OFF"),
                ("act_reenum", "BUS SCAN", "debug", "GO"),
                ("act_ack", "CLR ERRS", "ok", "OK"),
                ("sec_back", "BACK", "back", ""),
            ]
        if self.menu_section == "power":
            return [
                ("cfm_standby", "STANDBY", "power", "?"),
                ("cfm_restart", "RESTART", "power", "?"),
                ("cfm_fullrst", "FULL RST", "power", "?"),
                ("cfm_factory", "FACTORY", "alert", "HLD"),
                ("cfm_wipewifi", "WIPE WI", "alert", "HLD"),
                ("sec_back", "BACK", "back", ""),
            ]
        return []

    def _move_cursor(self, delta, n_items):
        if n_items <= 0:
            self.cursor = 0
            self.scroll = 0
            return
        self.cursor = (self.cursor + delta) % n_items
        visible = 5
        if self.cursor < self.scroll:
            self.scroll = self.cursor
        elif self.cursor >= self.scroll + visible:
            self.scroll = self.cursor - visible + 1

    def _execute_item(self, item_id, st, t_ms, lr_delta=0):
        """Run a menu item or inline left/right setting adjustment."""
        if item_id == "sec_drive":
            self._open_menu("drive")
        elif item_id == "sec_gamepad":
            self._open_menu("gamepad")
        elif item_id == "sec_test":
            self._open_menu("test")
        elif item_id == "sec_debug":
            self._open_menu("debug")
        elif item_id == "sec_power":
            self._open_menu("power")
        elif item_id == "sec_back":
            self._open_menu(None)
        elif item_id == "act_exit":
            self._close_to_status()
        elif item_id == "act_steer":
            if self.op_mode == "SAFELOCK":
                self.events.push(t_ms, "amber", "SAFE LOCKED", "CHANGE MODE", "alert")
                return
            self.screen = "steer"
            self.steer_armed = False
            self.steer_v = 0.0
            self.steer_w = 0.0
            self._sync_panel_gate()
        elif item_id == "act_explore":
            if self.op_mode == "SAFELOCK":
                self.events.push(t_ms, "amber", "SAFE LOCKED", "CHANGE MODE", "alert")
                return
            owner = st.get("owner", 0)
            if owner not in (0, 2) or st.get("pad_armed") or st.get("chassis") == "off":
                why = "CHASSIS OFF" if st.get("chassis") == "off" else "OTHER OWNER"
                self.events.push(t_ms, "amber", "CANNOT START", why, "alert")
                return
            self._open_confirm("start_explore", "START EXPLORE?", ("AUTO ROOM MAP.", "KEEP CLEAR!"), hold_ms=0)
        elif item_id == "set_op_mode":
            step = lr_delta if lr_delta else 1
            idx = (OP_MODES.index(self.op_mode) + step) % len(OP_MODES)
            self.op_mode = OP_MODES[idx]
            if self.op_mode == "GAMEPAD":
                self.hw.gamepad_mode(True)
            elif self.op_mode == "SAFELOCK":
                self.hw.motion_stop()
            self._save_prefs()
            self.events.push(t_ms, "cyan", "MODE " + self.op_mode, "", "drive")
        elif item_id == "set_speed":
            step = lr_delta if lr_delta else 1
            idx = (SPEED_CAPS.index(self.speed_cap) + step) % len(SPEED_CAPS)
            self.speed_cap = SPEED_CAPS[idx]
            self._save_prefs()
            self.events.push(t_ms, "cyan", "SPEED %d%%" % self.speed_cap, "", "drive")
        elif item_id == "act_stop_now":
            self.hw.motion_stop()
            self.events.push(t_ms, "amber", "ALL STOPPED", "DISARMED", "alert")
        elif item_id == "act_pair_ps":
            bt = getattr(self.hw, "bt_status", lambda: None)() or {}
            released = bool(bt.get("released")) or bool(st.get("bt_released"))
            if released and st.get("ota_pending"):
                self.events.push(t_ms, "amber", "CONFIRM OTA", "BEFORE PAIR", "alert")
                return
            ok = self.hw.gamepad_pair(True)
            if ok and released:
                self._open_confirm("bt_reboot", "PAIR PS PAD?", ("REBOOT TO OPEN", "60S PAIRING?"), hold_ms=0)
                return
            self.events.push(t_ms, "cyan" if ok else "amber",
                             "PAIRING PS" if ok else "NO BT IMG",
                             "HOLD SHR+PS" if ok else "NEED GP FW", "pad")
            if ok:
                self._close_to_status()
        elif item_id == "tog_bt":
            bt = getattr(self.hw, "bt_status", lambda: None)() or {}
            cur = bool(bt.get("mode")) or bool(st.get("pad_mode"))
            target = (lr_delta > 0) if lr_delta else (not cur)
            released = bool(bt.get("released")) or bool(st.get("bt_released"))
            if target:
                if released and st.get("ota_pending"):
                    self.events.push(t_ms, "amber", "CONFIRM OTA", "BEFORE BT ON", "alert")
                    return
                self.hw.gamepad_mode(True)
                if released:
                    self._open_confirm("bt_reboot", "ENABLE BT?", ("SAVED. REBOOT", "TO START BT?"), hold_ms=0)
                    return
                self.events.push(t_ms, "green", "BT ACTIVATED", "IDLE OFF 5M", "pad")
            else:
                self.hw.gamepad_mode(False)
                self.events.push(t_ms, "amber", "BT DISABLED", "WIFI FULL SPD", "pad")
        elif item_id == "tog_bt_wake":
            bt = getattr(self.hw, "bt_status", lambda: None)() or {}
            cur = bool(bt.get("auto_wake")) or bool(st.get("bt_auto_wake"))
            target = (lr_delta > 0) if lr_delta else (not cur)
            released = bool(bt.get("released")) or bool(st.get("bt_released"))
            wake_fn = getattr(self.hw, "gamepad_auto_wake", None)
            if target:
                if released and st.get("ota_pending"):
                    self.events.push(t_ms, "amber", "CONFIRM OTA", "BEFORE WAKE", "alert")
                    return
                if wake_fn is not None:
                    wake_fn(True)
                if released:
                    self._open_confirm("bt_reboot", "PS AUTO-WAKE?", ("SAVED. REBOOT", "FOR 5S BT POLL?"), hold_ms=0)
                    return
                self.events.push(t_ms, "cyan", "PS WAKE 5S", "PAUSED ON TCP", "pad")
            else:
                if wake_fn is not None:
                    wake_fn(False)
                self.events.push(t_ms, "amber", "PS WAKE OFF", "BT STAYS OFF", "pad")
        elif item_id == "set_led_bri":
            step = lr_delta if lr_delta else 1
            idx = (LED_LEVELS.index(self.led_bright) + step) % len(LED_LEVELS)
            self.led_bright = LED_LEVELS[idx]
            self.hw.leds_brightness(self.led_bright)
            self._save_prefs()
            self.events.push(t_ms, "cyan", "LED %d%%" % self.led_bright, "", "ok")
        elif item_id == "act_post":
            ok = self.hw.run_post()
            self.events.push(t_ms, "cyan" if ok else "amber", "POST START" if ok else "POST N/A", "", "test")
            if ok:
                self._close_to_status()
        elif item_id == "tog_post_mot":
            cur = self.hw.post_motor_enabled()
            nxt = (lr_delta > 0) if lr_delta else (not cur)
            self.hw.post_motor_enabled(nxt)
            self.events.push(t_ms, "cyan", "POST MOT " + ("ON" if nxt else "OFF"), "", "test")
        elif item_id == "act_led_walk":
            self.hw.led_walk()
            self.events.push(t_ms, "green", "LED WALK", "2 SECONDS", "ok")
        elif item_id == "tog_ap":
            ap_info = getattr(self.hw, "hotspot_info", lambda: {"active": False})() or {}
            cur = bool(ap_info.get("active")) or bool(st.get("ap_active"))
            nxt = (lr_delta > 0) if lr_delta else (not cur)
            toggle_fn = getattr(self.hw, "hotspot_toggle", None)
            res = bool(toggle_fn(nxt)) if toggle_fn is not None else False
            self.events.push(t_ms, "cyan" if res else "amber",
                             "HOTSPOT ON" if res else "HOTSPOT OFF",
                             "192.168.4.1" if res else "", "ok")
        elif item_id == "tog_debug":
            cur = self.hw.debug_mode()
            nxt = (lr_delta > 0) if lr_delta else (not cur)
            self.hw.debug_mode(nxt)
            self.events.push(t_ms, "amber" if nxt else "cyan", "DEBUG " + ("ON" if nxt else "OFF"), "", "debug")
        elif item_id == "act_reenum":
            if st.get("owner", 0) != 0:
                self.events.push(t_ms, "amber", "DISARM FIRST", "BUSY", "alert")
            else:
                self.hw.mbuild_enumerate()
                self.events.push(t_ms, "cyan", "BUS SCAN", "ENUMERATING", "debug")
        elif item_id == "act_ack":
            self.hw.ack_errors()
            self.events.ack_toast()
            self.events.push(t_ms, "green", "ERRORS ACKED", "", "ok")
        elif item_id in ("view_pad", "view_sonar", "view_imu", "view_audio", "view_sys", "view_ap", "view_events"):
            self.screen = "view"
            self.view_name = item_id[5:]
            self.view_scroll = 0
            if self.view_name == "audio":
                self.hw.audio_ping()
            self._sync_panel_gate()
        elif item_id == "cfm_standby":
            self._open_confirm("standby", "STANDBY?", ("SLEEP LCD AND", "LOW POWER MODE"), hold_ms=0)
        elif item_id == "cfm_restart":
            self._open_confirm("restart", "RESTART?", ("DISARM MOTORS", "REBOOT CYBERPI"), hold_ms=0)
        elif item_id == "cfm_fullrst":
            self._open_confirm("fullrst", "FULL RESET?", ("RESET EXPANDER", "IMU + SHIELD"), hold_ms=0)
        elif item_id == "cfm_factory":
            self._open_confirm("factory", "FACTORY CFG", ("RESET PREFS/BT", "KEEPS WIFI/KEY"), hold_ms=_HOLD_CONFIRM_MS)
        elif item_id == "cfm_wipewifi":
            self._open_confirm("wipewifi", "WIPE WIFI?", ("DELETE WIFI CFG", "AND REBOOT"), hold_ms=_HOLD_CONFIRM_MS)

    def _run_confirmed_action(self, t_ms):
        aid = self.confirm_id
        self.confirm_id = None
        self._confirm_a_start = None
        if aid == "standby":
            self.hw.enter_standby()
            self.events.push(t_ms, "cyan", "STANDBY", "SLEEPING", "power")
            self._close_to_status()
        elif aid == "restart":
            self.events.push(t_ms, "amber", "RESTARTING", "PLEASE WAIT", "power")
            self.hw.system_reset(1)
            self._close_to_status()
        elif aid == "fullrst":
            self.events.push(t_ms, "amber", "FULL RESET", "HW + REBOOT", "power")
            self.hw.system_reset(3)
            self._close_to_status()
        elif aid == "factory":
            self.events.push(t_ms, "red", "FACTORY RST", "REBOOTING", "alert")
            self.hw.factory_reset_prefs(wipe_wifi=False)
            self._close_to_status()
        elif aid == "wipewifi":
            self.events.push(t_ms, "red", "WIFI WIPED", "REBOOTING", "alert")
            self.hw.factory_reset_prefs(wipe_wifi=True)
            self._close_to_status()
        elif aid == "bt_reboot":
            self.events.push(t_ms, "cyan", "STARTING BT", "REBOOTING...", "pad")
            self.hw.system_reset(1)
            self._close_to_status()
        elif aid == "start_explore":
            self._start_explore(t_ms)

    def _start_explore(self, t_ms):
        """Arm safely and launch cooperative MuJoCo-tuned room-first active exploration."""
        try:
            import explore as _explore_mod
        except ImportError:
            try:
                from firmware.core import explore as _explore_mod
            except ImportError:
                self.events.push(t_ms, "red", "NO EXPLORE", "INSTALL FW", "alert")
                self._open_menu("drive")
                return
        cfg_fn = getattr(self.hw, "configure_explore_sensors", None)
        if cfg_fn is not None:
            cfg_fn(True)
        if not self.hw.motion_arm():
            if cfg_fn is not None:
                cfg_fn(False)
            self.events.push(t_ms, "red", "ARM REFUSED", "CHECK STATE", "alert")
            self._open_menu("drive")
            return
        sens_fn = getattr(self.hw, "read_explore_sensors", None)
        s0 = sens_fn() if sens_fn is not None else {"x": 0.0, "y": 0.0}
        self.explorer = _explore_mod.SafeActiveExplorer(origin_xy=(s0.get("x", 0.0), s0.get("y", 0.0)))
        self.explore_stat = self.explorer.status_dict()
        self.explore_v = 0.0
        self.explore_w = 0.0
        self.op_mode = "EXPLORE"
        self.screen = "explore"
        self._sync_panel_gate()
        self.events.push(t_ms, "green", "EXPLORE ON", "B/MID TO STOP", "test")

    def step(self, t_ms, st, buttons=None):
        """Process 8-button input + event watcher at `t_ms`; returns True if UI/motion state changed."""
        st = st or {}
        self.events.update(st, t_ms)
        held, pressed, released = self.hw.read_buttons() if buttons is None else buttons

        # Long-press HOME (>= 1.4 s) from anywhere: emergency stop if driving/armed, else jump to POWER menu
        if pressed & BTN_HOME:
            self._home_press_ms = t_ms
            self._home_long_fired = False
        if (held & BTN_HOME) and self._home_press_ms is not None and not self._home_long_fired:
            if t_ms - self._home_press_ms >= _HOME_LONG_MS:
                self._home_long_fired = True
                if self.steer_armed or self.explorer is not None or st.get("driving") or st.get("owner", 0) != 0:
                    self._disarm_steer()
                    self._stop_explore()
                    self.hw.motion_stop()
                    self.events.push(t_ms, "red", "E-STOP", "HOME HELD", "alert")
                else:
                    self._open_menu("power")
                return True
        if released & BTN_HOME:
            short_home = self._home_press_ms is not None and not self._home_long_fired
            self._home_press_ms = None
            self._home_long_fired = False
            if short_home:
                if self.screen == "status":
                    if self.status_page != 0:
                        self.status_page = 0
                    else:
                        self._open_menu(None)
                elif self.screen == "menu" and self.menu_section is not None:
                    self._open_menu(None)
                else:
                    self._close_to_status()
                return True

        # Auto-repeat for UP/DOWN navigation in menus and event list
        nav_rep = 0
        if self.screen in ("menu", "view"):
            nav_held = held & (BTN_UP | BTN_DOWN)
            if pressed & (BTN_UP | BTN_DOWN):
                self._repeat_btn = pressed & (BTN_UP | BTN_DOWN)
                self._repeat_next_ms = t_ms + _REPEAT_DELAY_MS
            elif nav_held and (nav_held & self._repeat_btn) and t_ms >= self._repeat_next_ms:
                nav_rep = self._repeat_btn
                self._repeat_next_ms = t_ms + _REPEAT_PERIOD_MS
            elif not nav_held:
                self._repeat_btn = 0

        # ---- Screen: STATUS (existing status layout + quick-cycle telemetry pages + Gamepad A/B intact!)
        if self.screen == "status":
            if pressed & BTN_MID:
                if self.events.active_toast(t_ms) is not None:
                    self.events.ack_toast()
                else:
                    self._open_menu(None)
                return True
            if pressed & BTN_DOWN:
                self.status_page = (self.status_page + 1) % 3
                return True
            if pressed & BTN_UP:
                self.status_page = (self.status_page - 1) % 3
                return True
            if self.status_page != 0 and (pressed & BTN_B):
                self.status_page = 0
                return True
            return False

        # ---- Screen: MENU
        if self.screen == "menu":
            items = self._menu_items(st)
            if (pressed | nav_rep) & BTN_UP:
                self._move_cursor(-1, len(items))
                return True
            if (pressed | nav_rep) & BTN_DOWN:
                self._move_cursor(1, len(items))
                return True
            if pressed & BTN_B:
                if self.menu_section is not None:
                    self._open_menu(None)
                else:
                    self._close_to_status()
                return True
            if items and (pressed & (BTN_LEFT | BTN_RIGHT)):
                iid = items[self.cursor][0]
                if iid.startswith(("set_", "tog_")):
                    self._execute_item(iid, st, t_ms, lr_delta=(1 if (pressed & BTN_RIGHT) else -1))
                    return True
                if (pressed & BTN_LEFT) and self.menu_section is not None:
                    self._open_menu(None)
                    return True
                if (pressed & BTN_RIGHT) and iid.startswith(("sec_", "view_")):
                    self._execute_item(iid, st, t_ms)
                    return True
            if items and (pressed & (BTN_A | BTN_MID)):
                self._execute_item(items[self.cursor][0], st, t_ms)
                return True
            return False

        # ---- Screen: EXPLORE LIVE (Autonomous safe room-first exploration + overhang recovery)
        if self.screen == "explore":
            # Instant emergency stop on B, MID, or HOME
            if pressed & (BTN_B | BTN_MID):
                self._stop_explore()
                self.events.push(t_ms, "amber", "EXPLORE STOP", "DISARMED", "alert")
                self._close_to_status()
                return True
            owner = st.get("owner", 0)
            stop_code = st.get("stop", 0)
            foreign = owner not in (0, 2) or st.get("pad_armed") or st.get("chassis") == "off"
            hard_fault = stop_code in (3, 4, 8, 9, 11)
            if self.explorer is None or foreign or hard_fault:
                self._stop_explore()
                self.events.push(t_ms, "red", "EXPLORE HALT", "SAFETY STOP", "alert")
                self._close_to_status()
                return True
            sens_fn = getattr(self.hw, "read_explore_sensors", None)
            s = sens_fn() if sens_fn is not None else {}
            v, w, estat = self.explorer.step(
                t_ms / 1000.0,
                s.get("x", 0.0), s.get("y", 0.0), s.get("yaw", 0.0),
                sonar_m=s.get("sonar_m"),
                pitch_deg=s.get("pitch_deg", 0.0),
                roll_deg=s.get("roll_deg", 0.0),
                pitch_rate_dps=s.get("pitch_rate_dps", 0.0),
                edge_blocked=bool(s.get("edge_blocked")),
                stop_reason=int(s.get("stop_reason", 0)),
                bump_seq=int(s.get("bump_seq", 0)),
                bump_kind=s.get("bump_kind", ""),
                stuck=bool(s.get("stuck")),
            )
            self.explore_stat = estat
            self.explore_v = v
            self.explore_w = w
            ph = estat.get("phase", "")
            if ph == "DONE":
                self._stop_explore()
                self.events.push(t_ms, "green", "EXPLORE DONE", "R%d MAPPED" % estat.get("room_id", 1), "ok")
                self._close_to_status()
                return True
            if ph == "FAULT":
                self._stop_explore()
                self.events.push(t_ms, "red", "OVERHANG HALT", "CHECK ROBOT", "alert")
                self._close_to_status()
                return True
            self.hw.motion_drive(v, w, _STEER_LEASE_MS)
            return True

        # ---- Screen: STEER LIVE (Dead-man safe joystick control via native_motion authority + 250 ms lease)
        if self.screen == "explore":
            es = self.explore_stat or {}
            r_m = self.hw.read_sonar_m()
            r_cm = None if r_m is None else int(r_m * 100)
            return ("explore", es.get("phase"), es.get("room_id"), es.get("free_cells", 0) // 4,
                    es.get("overhang_events", 0), r_cm, t_key)
        if self.screen == "steer":
            # Immediate STOP & disarm on B
            if pressed & BTN_B:
                self._disarm_steer()
                self.events.push(t_ms, "amber", "STEER STOP", "DISARMED", "alert")
                return True
            # Refuse hijack if another owner (USB Link=1, TCP Link=3, Gamepad=4) holds motion!
            owner = st.get("owner", 0)
            foreign_owner = owner not in (0, 2)  # 0=NONE, 2=PYTHON (used by native_motion)
            if foreign_owner or st.get("pad_armed") or st.get("chassis") == "off":
                self._disarm_steer()
                if pressed & (BTN_MID | BTN_A):
                    why = "CHASSIS OFF" if st.get("chassis") == "off" else "OTHER OWNER"
                    self.events.push(t_ms, "amber", "CANNOT ARM", why, "alert")
                return True
            # Cycle speed cap with A (only while stationary / no stick deflection)
            if (pressed & BTN_A) and not (held & (BTN_UP | BTN_DOWN | BTN_LEFT | BTN_RIGHT)):
                idx = (SPEED_CAPS.index(self.speed_cap) + 1) % len(SPEED_CAPS)
                self.speed_cap = SPEED_CAPS[idx]
                self._save_prefs()
                return True
            # Toggle arm/disarm on MID press
            if pressed & BTN_MID:
                if self.steer_armed:
                    self._disarm_steer()
                else:
                    if self.hw.motion_arm():
                        self.steer_armed = True
                        self.events.push(t_ms, "green", "STEER ARMED", "CAP %d%%" % self.speed_cap, "drive")
                    else:
                        self.events.push(t_ms, "red", "ARM REFUSED", "CHECK STATE", "alert")
                return True

            # Dead-man directional joystick mapping (only drives while armed AND stick deflected!)
            dir_mask = held & (BTN_UP | BTN_DOWN | BTN_LEFT | BTN_RIGHT)
            self.steer_dir = dir_mask
            if self.steer_armed:
                scale = self.speed_cap / 100.0
                v = 0.0
                w = 0.0
                if dir_mask & BTN_UP:
                    v += _STEER_MAX_LINEAR_MPS * scale
                if dir_mask & BTN_DOWN:
                    v -= _STEER_MAX_LINEAR_MPS * scale
                if dir_mask & BTN_LEFT:
                    w += _STEER_MAX_ANGULAR_RPS * scale
                if dir_mask & BTN_RIGHT:
                    w -= _STEER_MAX_ANGULAR_RPS * scale
                # Slight speed reduction on curved turns for stable steering
                if v != 0.0 and w != 0.0:
                    v *= 0.78
                self.steer_v = v
                self.steer_w = w
                if v != 0.0 or w != 0.0:
                    self.hw.motion_drive(v, w, _STEER_LEASE_MS)
                else:
                    # Centered stick: immediately send zero twist (keeps armed ready without coasting)
                    self.hw.motion_drive(0.0, 0.0, _STEER_LEASE_MS)
            return True

        # ---- Screen: VIEW (Live Diagnostic Pages)
        if self.screen == "view":
            if pressed & BTN_B:
                self._open_menu(self.menu_section)
                return True
            if self.view_name == "audio" and (pressed & (BTN_A | BTN_MID)):
                self.hw.audio_ping()
                return True
            if self.view_name == "events":
                n = len(self.events.history)
                if (pressed | nav_rep) & BTN_UP and self.view_scroll > 0:
                    self.view_scroll -= 1
                    return True
                if (pressed | nav_rep) & BTN_DOWN and self.view_scroll + 4 < n:
                    self.view_scroll += 1
                    return True
                if pressed & (BTN_A | BTN_MID):
                    self.hw.ack_errors()
                    self.events.ack_toast()
                    return True
            return False

        # ---- Screen: CONFIRM (2-Step or Hold-A Safety Confirmation)
        if self.screen == "confirm":
            if pressed & BTN_B:
                self._open_menu(self.menu_section or "power")
                return True
            if self.confirm_hold_ms <= 0:
                if pressed & (BTN_A | BTN_MID):
                    self._run_confirmed_action(t_ms)
                    return True
            else:
                if pressed & BTN_A:
                    self._confirm_a_start = t_ms
                    return True
                if (held & BTN_A) and self._confirm_a_start is not None:
                    if t_ms - self._confirm_a_start >= self.confirm_hold_ms:
                        self._run_confirmed_action(t_ms)
                    return True
                if released & BTN_A:
                    self._confirm_a_start = None
                    return True
            return False

        return False

    # ------------------------------------------------------------------ Retro Rendering (Mistral-Inspired Style)

    def render_key(self, st, t_ms):
        """Compact hashable key so LCD is only redrawn when visible UI content actually changes."""
        toast = self.events.active_toast(t_ms)
        t_key = None if toast is None else (toast[1], toast[2], toast[3])
        if self.screen == "status":
            return ("status", self.status_page, t_key, tuple(sorted((k, str(v)) for k, v in (st or {}).items())))
        if self.screen == "menu":
            return ("menu", self.menu_section, self.cursor, self.scroll, self.op_mode,
                    self.speed_cap, self.led_bright, bool(st.get("pad_mode")),
                    bool(st.get("pad_connected")), st.get("pair_s"), len(self.events.history), t_key)
        if self.screen == "explore":
            es = self.explore_stat or {}
            r_m = self.hw.read_sonar_m()
            r_cm = None if r_m is None else int(r_m * 100)
            return ("explore", es.get("phase"), es.get("room_id"), es.get("free_cells", 0) // 4,
                    es.get("overhang_events", 0), r_cm, t_key)
        if self.screen == "steer":
            r_m = self.hw.read_sonar_m()
            r_cm = None if r_m is None else int(r_m * 100)
            return ("steer", self.steer_armed, self.speed_cap, self.steer_dir,
                    round(self.steer_v, 2), round(self.steer_w, 2), r_cm, st.get("owner", 0), t_key)
        if self.screen == "confirm":
            prog = 0
            if self.confirm_hold_ms > 0 and self._confirm_a_start is not None:
                prog = min(10, int(10 * max(0, t_ms - self._confirm_a_start) / self.confirm_hold_ms))
            return ("confirm", self.confirm_id, prog)
        # Live views refresh on telemetry changes
        return ("view", self.view_name, self.view_scroll, t_ms // 250, t_key)

    def _draw_header(self, canvas, sd, title, sprite_key=None, right_text=""):
        # Mistral-inspired 2 px segmented warm gradient top accent bar
        canvas.rect(0, 0, 32, 2, sd.GOLD)
        canvas.rect(32, 0, 32, 2, sd.AMBER)
        canvas.rect(64, 0, 32, 2, sd.CORAL)
        canvas.rect(96, 0, 32, 2, sd.RED)
        canvas.rect(0, 2, WIDTH, 16, sd.CARD)
        canvas.rect(0, 18, WIDTH, 1, sd.BORDER)
        spr = _SPRITES.get(sprite_key)
        tx = 4
        if spr is not None:
            canvas.sprite(3, 5, spr, _palette(sd), 1)
            tx = 16
        canvas.text(title[:11], tx, 6, 1, sd.WHITE)
        if right_text:
            rx = WIDTH - 8 * len(right_text) - 3
            canvas.text(right_text, rx, 6, 1, sd.GOLD)

    def _draw_footer(self, canvas, sd, hint):
        canvas.rect(0, 112, WIDTH, 1, sd.BORDER)
        canvas.rect(0, 113, WIDTH, 15, sd.CARD)
        canvas.text(hint[:16], 2, 117, 1, sd.DIM)

    def _draw_bar(self, canvas, sd, x, y, w, h, frac, fill_color):
        """Retro segmented pixel progress / sensor bar."""
        canvas.rect(x, y, w, h, sd.CARD)
        canvas.frame(x, y, w, h, sd.BORDER)
        inner = max(0, int((w - 4) * max(0.0, min(1.0, frac))))
        if inner > 0:
            # Draw 4 px retro blocks with 1 px dark gaps
            pos = 0
            while pos < inner:
                bw = min(4, inner - pos)
                canvas.rect(x + 2 + pos, y + 2, bw, h - 4, fill_color)
                pos += 5

    def render_toast(self, canvas, sd, toast):
        """Overlay a crisp floating retro event banner at the top (only dirties y=0..29)."""
        _, sev, title, detail, spr_key = toast
        cols = {"red": sd.RED, "amber": sd.AMBER, "coral": sd.CORAL, "cyan": sd.CYAN, "green": sd.GREEN}
        accent = cols.get(sev, sd.CORAL)
        canvas.rect(2, 2, WIDTH - 4, 26, sd.CARD)
        canvas.frame(2, 2, WIDTH - 4, 26, accent)
        canvas.rect(2, 2, 4, 26, accent)
        spr = _SPRITES.get(spr_key, SPR_ALERT)
        canvas.sprite(9, 10, spr, _palette(sd), 1)
        canvas.text(title[:12], 22, 6, 1, sd.WHITE)
        if detail:
            canvas.text(detail[:12], 22, 16, 1, accent)

    def render(self, canvas, sd, st, t_ms):
        """Draw the active on-device screen (status + toast, retro menu, live steer, diagnostic, or confirm)."""
        st = st or {}
        if self.screen == "status":
            if self.status_page == 0:
                sd.render(canvas, st)
                # Subtle retro menu badge in bottom-right corner when no error occupies the footer
                if not st.get("err"):
                    canvas.text("H:MNU", 86, 120, 1, sd.CORAL)
            elif self.status_page == 1:
                self._render_sensors_page(canvas, sd, st)
            else:
                self._render_events_page(canvas, sd, footer_hint="U/D:PG  H:MENU")
            toast = self.events.active_toast(t_ms)
            if toast is not None:
                self.render_toast(canvas, sd, toast)
            return

        if self.screen == "menu":
            self._render_menu(canvas, sd, st)
        elif self.screen == "explore":
            self._render_explore(canvas, sd, st)
        elif self.screen == "steer":
            self._render_steer(canvas, sd, st)
        elif self.screen == "view":
            self._render_view(canvas, sd, st)
        elif self.screen == "confirm":
            self._render_confirm(canvas, sd, t_ms)

        toast = self.events.active_toast(t_ms)
        if toast is not None and self.screen != "confirm":
            self.render_toast(canvas, sd, toast)

    def _render_menu(self, canvas, sd, st):
        canvas.clear(sd.BLACK)
        title = "OPENMBOT" if self.menu_section is None else self.menu_section.upper()
        spr_hdr = "mistral" if self.menu_section is None else {
            "drive": "drive", "gamepad": "pad", "test": "test", "debug": "debug", "power": "power"
        }.get(self.menu_section, "mistral")
        bat = st.get("battery")
        rtxt = ("%d%%" % bat) if bat is not None else ""
        self._draw_header(canvas, sd, title, spr_hdr, rtxt)

        items = self._menu_items(st)
        pal_hi = _palette(sd)
        pal_lo = _palette_dim(sd)
        visible = 5
        for row_i in range(visible):
            idx = self.scroll + row_i
            if idx >= len(items):
                break
            _, label, spr_k, val = items[idx]
            y = 21 + row_i * 18
            selected = idx == self.cursor
            if selected:
                canvas.rect(2, y, WIDTH - 6, 16, sd.CARD)
                canvas.rect(2, y, 3, 16, sd.CORAL)
                canvas.rect(5, y, 1, 16, sd.GOLD)
            spr = _SPRITES.get(spr_k)
            if spr is not None:
                canvas.sprite(8, y + 3, spr, pal_hi if selected else pal_lo, 1)
            vx = (WIDTH - 6 - 8 * len(val)) if val else (WIDTH - 6)
            max_chars = max(1, (vx - 23) // 8)
            canvas.text(label[:max_chars], 21, y + 4, 1, sd.WHITE if selected else sd.DIM)
            if val:
                vcol = sd.GOLD if selected else sd.GREY
                if val == "ON":
                    vcol = sd.GREEN
                elif val in ("!", "HLD"):
                    vcol = sd.CORAL if selected else sd.RED
                canvas.text(val, vx, y + 4, 1, vcol)

        # Compact 2 px scrollbar when list overflows 5 rows
        if len(items) > visible:
            track_h = 88
            thumb_h = max(12, track_h * visible // len(items))
            thumb_y = 21 + (track_h - thumb_h) * self.scroll // max(1, len(items) - visible)
            canvas.rect(WIDTH - 3, 21, 2, track_h, sd.CARD)
            canvas.rect(WIDTH - 3, thumb_y, 2, thumb_h, sd.CORAL)

        self._draw_footer(canvas, sd, "A:OK B:BK H:HOME")

    def _render_explore(self, canvas, sd, st):
        canvas.clear(sd.BLACK)
        es = self.explore_stat or {}
        ph = str(es.get("phase", "SWEEP"))
        rid = int(es.get("room_id", 1))
        self._draw_header(canvas, sd, "EXPLORE", "test", "R%d" % rid)

        pcol = sd.RED if ph == "RECOVER" else (sd.GOLD if ph == "DOORWAY" else (sd.CYAN if ph == "SWEEP" else sd.GREEN))
        canvas.rect(4, 22, WIDTH - 8, 15, pcol)
        fg = sd.BLACK if pcol in (sd.GOLD, sd.AMBER, sd.CYAN) else sd.WHITE
        canvas.text(ph[:12], (WIDTH - 8 * len(ph[:12])) // 2, 26, 1, fg)

        canvas.text("ROOM : %d (OK %d)" % (rid, int(es.get("rooms_completed", 0))), 4, 42, 1, sd.WHITE)
        canvas.text("MAP  : %d FREE" % int(es.get("free_cells", 0)), 4, 54, 1, sd.CYAN)
        haz = int(es.get("overhang_events", 0))
        canvas.text("EDGES: %d SAFE" % haz, 4, 66, 1, sd.CORAL if haz else sd.GREEN)
        canvas.text("V:%+4d W:%+4d" % (int(round(self.explore_v * 1000)), int(round(self.explore_w * 57.3))), 4, 78, 1, sd.DIM)

        r_m = self.hw.read_sonar_m()
        if r_m is None:
            canvas.text("SNR >3.0m", 4, 94, 1, sd.CYAN)
            self._draw_bar(canvas, sd, 80, 93, 44, 10, 1.0, sd.CYAN)
        else:
            scol = sd.RED if r_m < 0.30 else (sd.AMBER if r_m < 0.70 else sd.GREEN)
            canvas.text("SNR %3dcm" % int(r_m * 100), 4, 94, 1, scol)
            self._draw_bar(canvas, sd, 80, 93, 44, 10, min(1.0, r_m / 3.0), scol)

        self._draw_footer(canvas, sd, "B/MID/H: STOP!")

    def _render_steer(self, canvas, sd, st):
        canvas.clear(sd.BLACK)
        owner = st.get("owner", 0)
        locked = owner not in (0, 2) or st.get("chassis") == "off"
        hdr_tag = "LOCK" if locked else ("ARM" if self.steer_armed else "SAFE")
        self._draw_header(canvas, sd, "STEER", "drive", "%d%%" % self.speed_cap)

        # Status badge bar
        st_col = sd.RED if locked else (sd.GREEN if self.steer_armed else sd.AMBER)
        st_txt = "BUSY/OFF" if locked else ("ARMED LIVE" if self.steer_armed else "MID TO ARM")
        canvas.rect(4, 22, WIDTH - 8, 14, st_col)
        fg = sd.BLACK if st_col == sd.AMBER else sd.WHITE
        canvas.text(st_txt, (WIDTH - 8 * len(st_txt)) // 2, 25, 1, fg)

        # Retro 4-way joystick direction arrows (light up bright CORAL/GREEN when pushed!)
        cx, cy = 64, 62
        u_col = sd.GREEN if (self.steer_dir & BTN_UP) else sd.BORDER
        d_col = sd.CORAL if (self.steer_dir & BTN_DOWN) else sd.BORDER
        l_col = sd.GOLD if (self.steer_dir & BTN_LEFT) else sd.BORDER
        r_col = sd.GOLD if (self.steer_dir & BTN_RIGHT) else sd.BORDER
        c_col = sd.GREEN if self.steer_armed else sd.DIM

        # UP triangle
        canvas.rect(cx - 2, cy - 20, 4, 3, u_col)
        canvas.rect(cx - 5, cy - 17, 10, 3, u_col)
        canvas.rect(cx - 8, cy - 14, 16, 3, u_col)
        # DOWN triangle
        canvas.rect(cx - 8, cy + 11, 16, 3, d_col)
        canvas.rect(cx - 5, cy + 14, 10, 3, d_col)
        canvas.rect(cx - 2, cy + 17, 4, 3, d_col)
        # LEFT triangle
        canvas.rect(cx - 24, cy - 2, 3, 4, l_col)
        canvas.rect(cx - 21, cy - 5, 3, 10, l_col)
        canvas.rect(cx - 18, cy - 8, 3, 16, l_col)
        # RIGHT triangle
        canvas.rect(cx + 15, cy - 8, 3, 16, r_col)
        canvas.rect(cx + 18, cy - 5, 3, 10, r_col)
        canvas.rect(cx + 21, cy - 2, 3, 4, r_col)
        # Center hub
        canvas.rect(cx - 6, cy - 6, 12, 12, sd.CARD)
        canvas.frame(cx - 6, cy - 6, 12, 12, c_col)
        canvas.rect(cx - 2, cy - 2, 4, 4, c_col)

        # Live velocity & sonar safety bar
        v_mm = int(round(self.steer_v * 1000))
        w_deg = int(round(self.steer_w * 57.3))
        canvas.text("V:%+4d W:%+4d" % (v_mm, w_deg), 4, 86, 1, sd.WHITE)
        r_m = self.hw.read_sonar_m()
        if r_m is None:
            canvas.text("SNR >3.0m", 4, 98, 1, sd.CYAN)
            self._draw_bar(canvas, sd, 80, 97, 44, 10, 1.0, sd.CYAN)
        else:
            scol = sd.RED if r_m < 0.35 else (sd.AMBER if r_m < 0.85 else sd.GREEN)
            canvas.text("SNR %3dcm" % int(r_m * 100), 4, 98, 1, scol)
            self._draw_bar(canvas, sd, 80, 97, 44, 10, min(1.0, r_m / 3.0), scol)

        self._draw_footer(canvas, sd, "M:ARM A:SP B:STP")

    def _render_sensors_page(self, canvas, sd, st):
        canvas.clear(sd.BLACK)
        self._draw_header(canvas, sd, "SENSORS", "test", "2/3")
        r_m = self.hw.read_sonar_m()
        if r_m is None:
            canvas.text("SONAR: OPEN >3M", 4, 24, 1, sd.CYAN)
            self._draw_bar(canvas, sd, 4, 34, 120, 10, 1.0, sd.CYAN)
        else:
            zone = "NEAR" if r_m <= 0.85 else ("MID" if r_m <= 1.80 else "FAR")
            col = sd.RED if zone == "NEAR" else (sd.AMBER if zone == "MID" else sd.CYAN)
            canvas.text("SONAR %3dcm %s" % (int(r_m * 100), zone), 4, 24, 1, col)
            self._draw_bar(canvas, sd, 4, 34, 120, 10, min(1.0, r_m / 3.0), col)

        ib = self.hw.read_imu_and_bumper()
        r_txt = "--" if ib["roll_deg"] is None else ("%+.0f" % ib["roll_deg"])
        p_txt = "--" if ib["pitch_deg"] is None else ("%+.0f" % ib["pitch_deg"])
        canvas.text("IMU R:%s P:%s" % (r_txt, p_txt), 4, 50, 1, sd.WHITE)
        canvas.text("BUMP: %s" % ib["bump_kind"][:9], 4, 62, 1, sd.CORAL if ib["bump_seq"] else sd.DIM)
        canvas.text("ZONE: %s" % ib["bump_region"][:9], 4, 73, 1, sd.GOLD if ib["bump_seq"] else sd.DIM)
        bat = st.get("battery")
        canvas.text("BAT:%s%%  ENC:%s" % (bat if bat is not None else "--", st.get("enc", "--")[:3]), 4, 86, 1, sd.GREEN)
        canvas.text("MODE: %s" % self.op_mode, 4, 98, 1, sd.CYAN)
        self._draw_footer(canvas, sd, "U/D:PG  H:MENU")

    def _render_events_page(self, canvas, sd, footer_hint="U/D:SCR B:BACK"):
        canvas.clear(sd.BLACK)
        n = len(self.events.history)
        self._draw_header(canvas, sd, "EVENTS", "alert", "%d" % n)
        if not n:
            canvas.text("NO EVENTS YET", 12, 54, 1, sd.DIM)
        else:
            cols = {"red": sd.RED, "amber": sd.AMBER, "coral": sd.CORAL, "cyan": sd.CYAN, "green": sd.GREEN}
            # Show newest first
            rev = list(reversed(self.events.history))
            for i in range(4):
                idx = self.view_scroll + i
                if idx >= len(rev):
                    break
                _, sev, title, detail = rev[idx]
                y = 22 + i * 22
                c = cols.get(sev, sd.GOLD)
                canvas.rect(3, y, 3, 18, c)
                canvas.text(title[:14], 9, y + 1, 1, sd.WHITE)
                if detail:
                    canvas.text(detail[:14], 9, y + 10, 1, c)
        self._draw_footer(canvas, sd, footer_hint)

    def _render_view(self, canvas, sd, st):
        if self.view_name == "events":
            self._render_events_page(canvas, sd, footer_hint="A:ACK  B:BACK")
            return
        if self.view_name == "sonar":
            canvas.clear(sd.BLACK)
            self._draw_header(canvas, sd, "SONAR LIVE", "test")
            r_m = self.hw.read_sonar_m()
            if r_m is None:
                canvas.text(">3.00m", 16, 30, 2, sd.CYAN)
                canvas.text("OPEN CORRIDOR", 12, 54, 1, sd.GREEN)
                self._draw_bar(canvas, sd, 8, 70, 112, 14, 1.0, sd.CYAN)
            else:
                zone = "NEAR" if r_m <= 0.85 else ("MID" if r_m <= 1.80 else "FAR")
                col = sd.RED if zone == "NEAR" else (sd.AMBER if zone == "MID" else sd.CYAN)
                canvas.text("%.2fm" % r_m, 24, 30, 2, col)
                canvas.text("ZONE: " + zone, 24, 54, 1, sd.WHITE)
                self._draw_bar(canvas, sd, 8, 70, 112, 14, min(1.0, r_m / 3.0), col)
            canvas.text("30 DEG CONE", 20, 92, 1, sd.DIM)
            self._draw_footer(canvas, sd, "B:BACK  H:HOME")
            return
        if self.view_name == "imu":
            canvas.clear(sd.BLACK)
            self._draw_header(canvas, sd, "IMU & BUMP", "bump")
            ib = self.hw.read_imu_and_bumper()
            r_txt = "--" if ib["roll_deg"] is None else ("%+5.1f" % ib["roll_deg"])
            p_txt = "--" if ib["pitch_deg"] is None else ("%+5.1f" % ib["pitch_deg"])
            canvas.text("ROLL : %s" % r_txt, 6, 26, 1, sd.WHITE)
            canvas.text("PITCH: %s" % p_txt, 6, 38, 1, sd.WHITE)
            canvas.rect(4, 52, WIDTH - 8, 1, sd.BORDER)
            canvas.text("H0.4 BUMPER", 6, 58, 1, sd.GOLD)
            canvas.text("EVTS : %d" % ib["bump_seq"], 6, 70, 1, sd.CYAN)
            canvas.text("TYPE : %s" % ib["bump_kind"][:8], 6, 82, 1, sd.CORAL)
            canvas.text("SITE : %s" % ib["bump_region"][:8], 6, 94, 1, sd.WHITE)
            self._draw_footer(canvas, sd, "B:BACK  H:HOME")
            return
        if self.view_name == "audio":
            canvas.clear(sd.BLACK)
            self._draw_header(canvas, sd, "AUDIO TEST", "test")
            lvl = self.hw.read_mic_level()
            canvas.text("SPEAKER: 880HZ", 6, 28, 1, sd.GOLD)
            if lvl is None:
                canvas.text("MIC: N/A", 6, 46, 1, sd.DIM)
                frac = 0.0
            else:
                canvas.text("MIC LVL: %.1f" % lvl, 6, 46, 1, sd.CYAN)
                frac = min(1.0, max(0.0, abs(lvl) / 100.0))
            self._draw_bar(canvas, sd, 8, 62, 112, 14, frac, sd.CORAL)
            canvas.text("PRESS A TO PING", 4, 88, 1, sd.WHITE)
            self._draw_footer(canvas, sd, "A:PING  B:BACK")
            return
        if self.view_name == "pad":
            canvas.clear(sd.BLACK)
            self._draw_header(canvas, sd, "PAD STATUS", "pad")
            conn = bool(st.get("pad_connected"))
            bt_info = getattr(self.hw, "bt_status", lambda: None)() or {}
            bt = bool(bt_info.get("mode")) or bool(st.get("pad_mode"))
            awake = bool(bt_info.get("auto_wake")) or bool(st.get("bt_auto_wake"))
            rbt = bool(bt_info.get("reboot_needed")) or bool(st.get("bt_reboot"))
            bt_txt = "REBOOT" if rbt else ("ON" if bt else ("WAKE 5S" if awake else "OFF"))
            canvas.text("BT   : " + bt_txt, 6, 24, 1, sd.AMBER if rbt else (sd.GREEN if bt else (sd.CYAN if awake else sd.DIM)))
            canvas.text("LINK : " + ("ONLINE" if conn else "NONE"), 6, 36, 1, sd.GREEN if conn else sd.AMBER)
            canvas.text("STATE: " + ("ARMED" if st.get("pad_armed") else "DISARM"), 6, 48, 1, sd.WHITE)
            sticks = st.get("pad_sticks") or 1
            spd = st.get("pad_speed") or 50
            canvas.text("MODE : %dS  %d%%" % (sticks, spd), 6, 60, 1, sd.CYAN)
            idle_s = int(bt_info.get("idle_s") or st.get("pad_idle_s") or 0)
            cycles = int(bt_info.get("poll_cycles") or st.get("bt_poll_cycles") or 0)
            if conn:
                canvas.text("IDLE : %ds/300s" % idle_s, 6, 72, 1, sd.GOLD)
            elif awake:
                canvas.text("POLL : %d (5S)" % cycles, 6, 72, 1, sd.CYAN)
            else:
                canvas.text("IDLE : 5M AUTO", 6, 72, 1, sd.DIM)
            canvas.text("L1+R1:ARM O:STP", 4, 92, 1, sd.DIM)
            self._draw_footer(canvas, sd, "B:BACK  H:HOME")
            return
        if self.view_name == "ap":
            canvas.clear(sd.BLACK)
            self._draw_header(canvas, sd, "SETUP AP", "debug")
            info = getattr(self.hw, "hotspot_info", lambda: None)() or {}
            if info.get("active"):
                canvas.text("SSID:", 4, 22, 1, sd.DIM)
                canvas.text(str(info.get("ssid", ""))[:15], 4, 32, 1, sd.GOLD)
                canvas.text("WPA2:", 4, 46, 1, sd.DIM)
                canvas.text(str(info.get("pass", ""))[:15], 4, 56, 1, sd.WHITE)
                canvas.text("PIN :", 4, 70, 1, sd.DIM)
                canvas.text(str(info.get("pin", ""))[:15], 4, 80, 1, sd.CYAN)
                canvas.text("HTTP://" + str(info.get("ip", "192.168.4.1"))[:9], 4, 96, 1, sd.GREEN)
            else:
                canvas.text("HOTSPOT IS OFF", 8, 44, 1, sd.AMBER)
                canvas.text("USE DEBUG ->", 12, 62, 1, sd.DIM)
                canvas.text("HOTSPOT TO", 20, 74, 1, sd.DIM)
                canvas.text("ENABLE SETUP", 16, 86, 1, sd.WHITE)
            self._draw_footer(canvas, sd, "B:BACK  H:HOME")
            return
        # "sys" info page
        canvas.clear(sd.BLACK)
        self._draw_header(canvas, sd, "SYS INFO", "debug")
        ip = st.get("ip") or "OFFLINE"
        bat = st.get("battery")
        heap_kb, psram_kb = self.hw.mem_info_kb()
        canvas.text("IP : " + ip[-11:], 4, 24, 1, sd.GREEN if st.get("ip") else sd.RED)
        canvas.text("BAT: %s%% %s" % (bat if bat is not None else "--", "CHG" if st.get("charging") else ""), 4, 36, 1, sd.GOLD)
        canvas.text("TCP:%s USB:%s" % ("OK" if st.get("tcp_open") else "--", "OK" if st.get("usb") else "--"), 4, 48, 1, sd.CYAN)
        canvas.text("RAM: %sK" % (heap_kb if heap_kb is not None else "--"), 4, 60, 1, sd.WHITE)
        canvas.text("PSR: %sK" % (psram_kb if psram_kb is not None else "--"), 4, 72, 1, sd.WHITE)
        gates = self.hw.debug_gates()
        dbg_txt = "ON" if self.hw.debug_mode() else "OFF"
        canvas.text("DBG:%s G:%d" % (dbg_txt, sum(1 for v in gates.values() if v)), 4, 86, 1, sd.AMBER)
        canvas.text("MOD: %s" % self.op_mode, 4, 98, 1, sd.CORAL)
        self._draw_footer(canvas, sd, "B:BACK  H:HOME")

    def _render_confirm(self, canvas, sd, t_ms):
        canvas.clear(sd.BLACK)
        self._draw_header(canvas, sd, "CONFIRM", "alert")
        canvas.sprite(59, 24, SPR_ALERT, _palette(sd), 1)
        canvas.text(self.confirm_title[:14], (WIDTH - 8 * len(self.confirm_title[:14])) // 2, 38, 1, sd.GOLD)
        y = 54
        for line in self.confirm_lines[:2]:
            canvas.text(line[:15], (WIDTH - 8 * len(line[:15])) // 2, y, 1, sd.WHITE)
            y += 12
        if self.confirm_hold_ms > 0:
            prog = 0.0
            if self._confirm_a_start is not None:
                prog = min(1.0, max(0.0, (t_ms - self._confirm_a_start) / float(self.confirm_hold_ms)))
            self._draw_bar(canvas, sd, 14, 84, 100, 12, prog, sd.RED)
            canvas.text("HOLD A 1.5S", 20, 99, 1, sd.CORAL)
            self._draw_footer(canvas, sd, "HOLD A   B:NO")
        else:
            canvas.rect(14, 84, 44, 16, sd.GREEN)
            canvas.text("A:YES", 16, 88, 1, sd.WHITE)
            canvas.rect(70, 84, 44, 16, sd.RED)
            canvas.text("B:NO", 76, 88, 1, sd.WHITE)
            self._draw_footer(canvas, sd, "A:CONFIRM  B:NO")


_SPRITES = {
    "mistral": SPR_MISTRAL,
    "drive": SPR_DRIVE,
    "pad": SPR_PAD,
    "test": SPR_TEST,
    "debug": SPR_DEBUG,
    "power": SPR_POWER,
    "alert": SPR_ALERT,
    "bump": SPR_BUMP,
    "ok": SPR_OK,
    "back": SPR_BACK,
}
