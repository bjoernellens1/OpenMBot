"""Tests for the CyberPi on-device retro menu, 8-button controls, event toasts, safe steering & partial SPI flush."""
from __future__ import annotations

import tempfile
from pathlib import Path

from scripts import render_status_preview as preview


class FakeBackend:
    """In-memory mock of DeviceBackend capturing every firmware call cleanly."""

    def __init__(self):
        self.calls = []
        self.panel_active = False
        self.armed = False
        self.arm_allow = True
        self.bt_mode = False
        self.led_bri = 100
        self.post_motor = True
        self.dbg_mode = False
        self.prefs = {}
        self.sonar_m = 1.25
        self.last_drive = None

    def read_buttons(self):
        return (0, 0, 0)

    def set_panel_menu_active(self, active):
        self.panel_active = bool(active)
        self.calls.append(("panel_menu_active", bool(active)))

    def motion_arm(self):
        self.calls.append(("motion_arm",))
        if self.arm_allow:
            self.armed = True
            return True
        return False

    def motion_drive(self, v, w, lease_ms=250):
        self.last_drive = (round(v, 4), round(w, 4), int(lease_ms))
        self.calls.append(("motion_drive", self.last_drive))
        return True

    def motion_stop(self):
        self.armed = False
        self.last_drive = (0.0, 0.0, 0)
        self.calls.append(("motion_stop",))
        return True

    def gamepad_pair(self, on=True):
        self.calls.append(("gamepad_pair", bool(on)))
        return True

    def gamepad_mode(self, on=None):
        if on is not None:
            self.bt_mode = bool(on)
            self.calls.append(("gamepad_mode", self.bt_mode))
        return self.bt_mode

    def leds_brightness(self, pct=None):
        if pct is not None:
            self.led_bri = int(pct)
            self.calls.append(("leds_brightness", self.led_bri))
        return self.led_bri

    def run_post(self):
        self.calls.append(("run_post",))
        return True

    def post_motor_enabled(self, on=None):
        if on is not None:
            self.post_motor = bool(on)
            self.calls.append(("post_motor", self.post_motor))
        return self.post_motor

    def read_sonar_m(self):
        return self.sonar_m

    def read_imu_and_bumper(self):
        return {"roll_deg": 1.2, "pitch_deg": -0.5, "bump_seq": 2, "bump_kind": "STATIC", "bump_region": "FRONT"}

    def audio_ping(self):
        self.calls.append(("audio_ping",))
        return True

    def read_mic_level(self):
        return 42.0

    def led_walk(self):
        self.calls.append(("led_walk",))
        return True

    def debug_mode(self, on=None):
        if on is not None:
            self.dbg_mode = bool(on)
            self.calls.append(("debug_mode", self.dbg_mode))
        return self.dbg_mode

    def debug_gates(self):
        return {"imu": True, "display": True, "motion": False}

    def mbuild_enumerate(self):
        self.calls.append(("mbuild_enumerate",))
        return True

    def ack_errors(self):
        self.calls.append(("ack_errors",))
        return True

    def mem_info_kb(self):
        return (96, 3900)

    def enter_standby(self):
        self.motion_stop()
        self.calls.append(("enter_standby",))
        return True

    def system_reset(self, level=1):
        self.motion_stop()
        self.calls.append(("system_reset", int(level)))
        return True

    def factory_reset_prefs(self, wipe_wifi=False):
        self.motion_stop()
        self.calls.append(("factory_reset_prefs", bool(wipe_wifi)))
        return True

    def load_prefs(self):
        return dict(self.prefs)

    def save_prefs(self, prefs):
        self.prefs = dict(prefs)
        return True


def _tap(menu, t_ms, btn, st=None):
    st = st or {}
    menu.step(t_ms, st, (btn, btn, 0))
    menu.step(t_ms + 50, st, (0, 0, btn))


def test_canvas_dirty_band_and_partial_flush_reduce_spi_bytes():
    sd = preview.load_status_display()
    canvas = sd.Canvas()
    canvas.reset_dirty()
    assert canvas.dirty_band() is None

    # Drawing a 26 px top toast dirties only rows 2..28 (not all 128 rows!)
    canvas.rect(2, 2, 124, 26, sd.CARD)
    canvas.text("BUMP", 22, 6, 1, sd.WHITE)
    y0, y1 = canvas.dirty_band()
    assert y0 == 2 and y1 == 28

    # Verify flush_band slices only the dirty strip without copying the whole frame
    sent = []

    class FakeLcd(sd.Lcd):
        def __init__(self):
            pass

        def _command(self, cmd, data=None):
            sent.append(("cmd", cmd, data))

        def _pins(self, set_bits=0, clear_bits=0):
            pass

        def _cs(self, v):
            pass

        class _spi:
            @staticmethod
            def write(buf):
                sent.append(("write", len(buf)))

    lcd = FakeLcd()
    lcd.flush_band(canvas.buffer, y0, y1)
    pixel_writes = [n for kind, n in [(s[0], s[1]) for s in sent] if kind == "write" and n > 1]
    assert pixel_writes == [(y1 - y0) * sd.WIDTH * 2]
    assert pixel_writes[0] < sd.WIDTH * sd.HEIGHT * 2 // 4


def test_menu_navigation_and_gamepad_panel_coexistence():
    dm = preview.load_device_menu()
    hw = FakeBackend()
    menu = dm.DeviceMenu(hw)
    st = {"battery": 80, "pad_mode": False}

    # Initially on Status screen: panel_menu_active is False so native Gamepad A/B shortcuts stay intact!
    assert menu.screen == "status"
    assert hw.panel_active is False

    # Short press HOME opens Main Menu and suppresses raw Gamepad A/B shortcuts
    _tap(menu, 100, dm.BTN_HOME, st)
    assert menu.screen == "menu" and menu.menu_section is None
    assert hw.panel_active is True

    # Navigate DOWN to GAMEPAD, press A to enter, press A on PAIR PS -> calls gamepad_pair(True) and returns to Status
    _tap(menu, 200, dm.BTN_DOWN, st)
    _tap(menu, 300, dm.BTN_A, st)
    assert menu.menu_section == "gamepad"
    _tap(menu, 400, dm.BTN_A, st)
    assert ("gamepad_pair", True) in hw.calls
    assert menu.screen == "status"
    assert hw.panel_active is False  # Gamepad shortcuts restored immediately on menu close!

    # Status screen UP/DOWN cycles Home -> Sensors -> Events without touching Gamepad A/B
    _tap(menu, 500, dm.BTN_DOWN, st)
    assert menu.status_page == 1
    _tap(menu, 600, dm.BTN_DOWN, st)
    assert menu.status_page == 2
    _tap(menu, 700, dm.BTN_B, st)
    assert menu.status_page == 0


def test_safe_on_device_steering_deadman_and_owner_interlock():
    dm = preview.load_device_menu()
    hw = FakeBackend()
    menu = dm.DeviceMenu(hw)
    st = {"owner": 0, "battery": 85}

    # Open DRIVE -> STEER
    _tap(menu, 100, dm.BTN_HOME, st)
    _tap(menu, 200, dm.BTN_A, st)  # DRIVE
    _tap(menu, 300, dm.BTN_A, st)  # STEER
    assert menu.screen == "steer"
    assert menu.steer_armed is False
    assert menu.speed_cap == 25  # safe default

    # Pushing UP while disarmed NEVER drives motors
    menu.step(400, st, (dm.BTN_UP, dm.BTN_UP, 0))
    assert hw.last_drive is None

    # Press A while stopped to raise speed cap 25 -> 50%
    _tap(menu, 450, dm.BTN_A, st)
    assert menu.speed_cap == 50

    # Press MID to arm
    _tap(menu, 550, dm.BTN_MID, st)
    assert menu.steer_armed is True
    assert hw.armed is True

    # Hold UP + LEFT -> drives forward-left with 250 ms lease
    menu.step(650, st, (dm.BTN_UP | dm.BTN_LEFT, dm.BTN_UP | dm.BTN_LEFT, 0))
    assert hw.last_drive is not None
    v, w, lease = hw.last_drive
    assert v > 0.0 and w > 0.0 and lease == 250

    # Release joystick -> dead-man zero twist immediately!
    menu.step(700, st, (0, 0, dm.BTN_UP | dm.BTN_LEFT))
    assert hw.last_drive == (0.0, 0.0, 250)

    # Press B -> instant STOP & disarm
    _tap(menu, 750, dm.BTN_B, st)
    assert menu.steer_armed is False
    assert ("motion_stop",) in hw.calls

    # Foreign owner interlock: if TCP Link (owner=3) or armed PS pad owns motion, refuse to arm!
    st_busy = {"owner": 3, "tcp_armed": True}
    _tap(menu, 850, dm.BTN_MID, st_busy)
    assert menu.steer_armed is False
    assert menu.events.active_toast(900)[2] == "CANNOT ARM"


def test_event_watcher_detects_faults_impacts_and_connections():
    dm = preview.load_device_menu()
    ew = dm.EventWatcher()
    base = {"stop": 0, "bump_seq": 0, "pad_connected": False, "ip": None, "level": "ok", "charging": False}
    ew.update(base, 0)
    assert ew.active_toast(10) is None

    # Virtual bumper static hit -> instant coral toast
    ew.update({**base, "bump_seq": 1, "bump_kind": "STATIC", "bump_region": "FRONT_R"}, 500)
    t1 = ew.active_toast(600)
    assert t1 is not None and t1[1] == "coral" and "STATIC" in t1[2]

    # Higher-priority motion fault overrides lower-priority toast immediately
    ew.update({**base, "bump_seq": 1, "stop": 4}, 700)
    t2 = ew.active_toast(750)
    assert t2 is not None and t2[1] == "red" and t2[2] == "MOTION FAULT"

    # Auto-expires after 3.2 s
    assert ew.active_toast(5000) is None
    assert len(ew.history) == 2


def test_power_actions_require_confirmation_and_hold_a_for_factory_reset():
    dm = preview.load_device_menu()
    hw = FakeBackend()
    menu = dm.DeviceMenu(hw)
    st = {}

    # Open POWER menu
    menu._open_menu("power")
    # Row 0 = STANDBY -> press A opens confirm, B cancels cleanly
    _tap(menu, 100, dm.BTN_A, st)
    assert menu.screen == "confirm" and menu.confirm_id == "standby"
    _tap(menu, 200, dm.BTN_B, st)
    assert menu.screen == "menu" and ("enter_standby",) not in hw.calls

    # Row 1 = RESTART -> confirm with A calls system_reset(1)
    _tap(menu, 300, dm.BTN_DOWN, st)
    _tap(menu, 400, dm.BTN_A, st)
    _tap(menu, 500, dm.BTN_A, st)
    assert ("system_reset", 1) in hw.calls

    # FACTORY CFG requires holding A for 1.5 s (short tap or early release MUST NOT trigger!)
    menu._open_menu("power")
    menu.cursor = 3  # FACTORY
    _tap(menu, 1000, dm.BTN_A, st)
    assert menu.screen == "confirm" and menu.confirm_hold_ms >= 1500
    menu.step(1100, st, (dm.BTN_A, dm.BTN_A, 0))
    menu.step(1800, st, (0, 0, dm.BTN_A))  # released after 700 ms -> cancelled!
    assert ("factory_reset_prefs", False) not in hw.calls
    # Full 1.5 s hold succeeds and preserves Wi-Fi/link.key (wipe_wifi=False)
    menu.step(2000, st, (dm.BTN_A, dm.BTN_A, 0))
    menu.step(3600, st, (dm.BTN_A, 0, 0))
    assert ("factory_reset_prefs", False) in hw.calls


def test_all_retro_menu_previews_render_valid_pngs():
    with tempfile.TemporaryDirectory() as tmp:
        paths = preview.render_menu_previews(tmp, scale=1)
        assert len(paths) == 6
        for p in paths:
            assert Path(p).read_bytes().startswith(b"\x89PNG")


def test_menu_bluetooth_activate_deactivate_reboot_and_idle_toast():
    dm = preview.load_device_menu()

    class BtBackend(FakeBackend):
        def __init__(self, released=False):
            super().__init__()
            self.released = released
            self.reboot_needed = False

        def bt_status(self):
            return {
                "mode": self.bt_mode,
                "powered": self.bt_mode and not self.released,
                "released": self.released,
                "reboot_needed": self.reboot_needed,
                "idle_s": 42,
            }

        def gamepad_mode(self, on=None):
            if on is not None:
                self.bt_mode = bool(on)
                if self.bt_mode and self.released:
                    self.reboot_needed = True
                self.calls.append(("gamepad_mode", self.bt_mode))
            return self.bt_mode

    # 1. BT stack already active (bt_released=False): immediate ON and OFF toggle from GAMEPAD -> BT RADIO
    hw = BtBackend(released=False)
    menu = dm.DeviceMenu(hw)
    menu._open_menu("gamepad")
    _tap(menu, 100, dm.BTN_DOWN, {})  # row 1 = BT RADIO
    _tap(menu, 200, dm.BTN_A, {})     # activate BT immediately
    assert hw.bt_mode is True and menu.screen == "menu"
    assert ("gamepad_mode", True) in hw.calls
    assert menu.events.active_toast(250)[2] == "BT ACTIVATED"

    _tap(menu, 300, dm.BTN_A, {})     # deactivate BT immediately
    assert hw.bt_mode is False
    assert ("gamepad_mode", False) in hw.calls
    assert menu.events.active_toast(350)[2] == "BT DISABLED"

    # 2. Booted with BT DRAM released (bt_released=True): activating BT persists NVS and prompts for reboot
    hw_rel = BtBackend(released=True)
    menu_rel = dm.DeviceMenu(hw_rel)
    menu_rel._open_menu("gamepad")
    _tap(menu_rel, 100, dm.BTN_DOWN, {})
    _tap(menu_rel, 200, dm.BTN_A, {})
    assert hw_rel.bt_mode is True
    assert menu_rel.screen == "confirm" and menu_rel.confirm_id == "bt_reboot"
    _tap(menu_rel, 300, dm.BTN_A, {})  # confirm reboot
    assert ("system_reset", 1) in hw_rel.calls

    # 3. Unconfirmed OTA blocks BT activation reboot safely
    hw_ota = BtBackend(released=True)
    menu_ota = dm.DeviceMenu(hw_ota)
    menu_ota._open_menu("gamepad")
    _tap(menu_ota, 100, dm.BTN_DOWN, {"ota_pending": True})
    _tap(menu_ota, 200, dm.BTN_A, {"ota_pending": True})
    assert hw_ota.bt_mode is False and menu_ota.screen == "menu"
    assert menu_ota.events.active_toast(250)[2] == "CONFIRM OTA"

    # 4. EventWatcher surfaces automatic controller-idle BT deactivation
    ew = dm.EventWatcher()
    ew.update({"pad_mode": True}, 0)
    ew.update({"pad_mode": False}, 500)
    toast = ew.active_toast(600)
    assert toast is not None and toast[2] == "BT OFF"

    # 5. GAMEPAD -> PS WAKE toggles 5 s periodic BT auto-wake (with reboot prompt when bt_released=True)
    class WakeBackend(BtBackend):
        def __init__(self, released=False):
            super().__init__(released=released)
            self.auto_wake = False

        def bt_status(self):
            d = super().bt_status()
            d["auto_wake"] = self.auto_wake
            d["poll_cycles"] = 7
            return d

        def gamepad_auto_wake(self, on=None):
            if on is not None:
                self.auto_wake = bool(on)
                if self.auto_wake and self.released:
                    self.reboot_needed = True
                self.calls.append(("gamepad_auto_wake", self.auto_wake))
            return self.auto_wake

    hw_w = WakeBackend(released=False)
    menu_w = dm.DeviceMenu(hw_w)
    menu_w._open_menu("gamepad")
    _tap(menu_w, 100, dm.BTN_DOWN, {})  # row 1 = BT RADIO
    _tap(menu_w, 150, dm.BTN_DOWN, {})  # row 2 = PS WAKE
    _tap(menu_w, 200, dm.BTN_A, {})     # enable PS WAKE
    assert hw_w.auto_wake is True and ("gamepad_auto_wake", True) in hw_w.calls
    assert menu_w.events.active_toast(250)[2] == "PS WAKE 5S"
    _tap(menu_w, 300, dm.BTN_A, {})     # disable PS WAKE
    assert hw_w.auto_wake is False and ("gamepad_auto_wake", False) in hw_w.calls

    # With bt_released=True, enabling PS WAKE prompts for 1-tap reboot
    hw_wr = WakeBackend(released=True)
    menu_wr = dm.DeviceMenu(hw_wr)
    menu_wr._open_menu("gamepad")
    menu_wr._execute_item("tog_bt_wake", {}, 100)
    assert hw_wr.auto_wake is True
    assert menu_wr.screen == "confirm" and menu_wr.confirm_id == "bt_reboot"
    _tap(menu_wr, 200, dm.BTN_A, {})
    assert ("system_reset", 1) in hw_wr.calls


def test_explore_menu_flow_confirm_overhang_recovery_and_instant_stop():
    dm = preview.load_device_menu()
    sd = preview.load_status_display()

    class ExploreBackend(FakeBackend):
        def __init__(self):
            super().__init__()
            self.explore_fast = False
            self.sensor_state = {
                "x": 0.0, "y": 0.0, "yaw": 0.0, "sonar_m": 1.4,
                "pitch_deg": 0.0, "roll_deg": 0.0, "pitch_rate_dps": 0.0,
                "edge_blocked": False, "stop_reason": 0,
                "bump_seq": 0, "bump_kind": "", "stuck": False,
            }

        def configure_explore_sensors(self, fast=True):
            self.explore_fast = bool(fast)
            self.calls.append(("configure_explore_sensors", self.explore_fast))
            return True

        def read_explore_sensors(self):
            return dict(self.sensor_state)

    hw = ExploreBackend()
    menu = dm.DeviceMenu(hw)
    st = {"owner": 0, "battery": 88}

    # 1. SAFELOCK refuses EXPLORE
    menu.op_mode = "SAFELOCK"
    menu._open_menu("drive")
    _tap(menu, 100, dm.BTN_DOWN, st)  # row 1 = EXPLORE
    _tap(menu, 150, dm.BTN_A, st)
    assert menu.screen == "menu" and menu.explorer is None
    assert menu.events.active_toast(180)[2] == "SAFE LOCKED"

    # 2. Foreign owner (Link TCP owner=3) refuses EXPLORE
    menu.op_mode = "MANUAL"
    _tap(menu, 200, dm.BTN_A, {"owner": 3})
    assert menu.screen == "menu" and menu.explorer is None
    assert menu.events.active_toast(220)[2] == "CANNOT START"

    # 3. Clean start: DRIVE -> EXPLORE opens 1-tap safety confirm; A confirms & starts live explore
    _tap(menu, 300, dm.BTN_A, st)
    assert menu.screen == "confirm" and menu.confirm_id == "start_explore"
    _tap(menu, 400, dm.BTN_A, st)
    assert menu.screen == "explore"
    assert menu.op_mode == "EXPLORE"
    assert menu.explorer is not None
    assert ("configure_explore_sensors", True) in hw.calls
    assert ("motion_arm",) in hw.calls

    # 4. Stepping live explore drives via 250 ms lease & renders retro explore LCD cleanly
    menu.step(500, st, (0, 0, 0))
    assert hw.last_drive is not None and hw.last_drive[2] == 250
    canvas = sd.Canvas()
    menu.render(canvas, sd, st, 500)
    assert canvas.dirty_band() is not None

    # 5. Overhang trigger -> explorer enters RECOVER and brakes immediately
    hw.sensor_state["edge_blocked"] = True
    hw.sensor_state["pitch_deg"] = -4.2
    menu.step(550, st, (0, 0, 0))
    assert menu.explore_stat["phase"] == "RECOVER"
    assert menu.explore_stat["overhang_events"] == 1
    assert hw.last_drive[:2] == (0.0, 0.0)

    # 6. Pressing B (or MID) immediately stops motion, restores sensors, and returns to status
    _tap(menu, 650, dm.BTN_B, st)
    assert menu.screen == "status"
    assert menu.explorer is None
    assert ("motion_stop",) in hw.calls
    assert ("configure_explore_sensors", False) in hw.calls



