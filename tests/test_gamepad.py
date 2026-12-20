"""DualShock 4 teleoperation (firmware/core/drivers/gamepad_logic.h, gamepad.c, docs/GAMEPAD.md).

The pure C state machine and stick mapping are compiled with the host C compiler and compared with
an independent Python mirror; static guards pin the no-allocation rule for the report callback and
the lease path.
"""
import pathlib
import random
import re
import shutil
import subprocess

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
LOGIC = CORE / "drivers/gamepad_logic.h"
SOURCE = CORE / "drivers/gamepad.c"

HARNESS = r'''
#include <stdio.h>
#include <string.h>
#include "gamepad_logic.h"
int main(void) {
    gp_machine_t m = {0};
    char cmd[16];
    while (scanf("%15s", cmd) == 1) {
        if (!strcmp(cmd, "twist")) {
            int ly, rx, r2, lin, ang;
            scanf("%d %d %d", &ly, &rx, &r2);
            gp_twist(ly, rx, r2, &lin, &ang);
            printf("%d %d\n", lin, ang);
        } else if (!strcmp(cmd, "connect")) {
            unsigned t; scanf("%u", &t); gp_connect(&m, t); printf("-\n");
        } else if (!strcmp(cmd, "disconnect")) {
            gp_disconnect(&m); printf("-\n");
        } else if (!strcmp(cmd, "timeout")) {
            unsigned t; scanf("%u", &t); int fired = gp_timeout(&m, t); printf("%d %d\n", fired, m.mode);
        } else if (!strcmp(cmd, "idle")) {
            unsigned t; scanf("%u", &t); printf("%d\n", gp_idle_expired(&m, t));
        } else if (!strcmp(cmd, "coex")) {
            unsigned t; int sniff; scanf("%u %d", &t, &sniff);
            printf("%d\n", (int)gp_connected_coex(&m, sniff != 0, t));
        } else if (!strcmp(cmd, "extra")) {
            gp_input_t in = {0};
            int extra;
            scanf("%u %d", &in.now_ms, &extra);
            in.extra_buttons = extra != 0;
            gp_step(&m, &in);
            printf("%u\n", m.last_activity_ms);
        } else if (!strcmp(cmd, "poll_reset")) {
            static gp_poll_t poll;
            unsigned t; scanf("%u", &t);
            gp_poll_reset(&poll, t);
            printf("-\n");
        } else if (!strcmp(cmd, "poll")) {
            static gp_poll_t poll;
            gp_poll_in_t pin = {0};
            int en, mo, conn, bond, cting, wbusy, mbusy, lp;
            scanf("%u %d %d %d %d %d %d %d %d", &pin.now_ms, &en, &mo, &conn, &bond, &cting, &wbusy, &mbusy, &lp);
            pin.enabled = en; pin.mode_on = mo; pin.connected = conn; pin.bonded = bond;
            pin.connecting = cting; pin.wifi_busy = wbusy; pin.motion_busy = mbusy; pin.low_power = lp;
            if (en < 0) { gp_poll_reset(&poll, pin.now_ms); poll.wake_cycles = 0; printf("-\n"); continue; }
            gp_poll_act_t act = gp_poll_step(&poll, &pin);
            printf("%d %d %u\n", (int)act, (int)poll.window_open, poll.wake_cycles);
        } else if (!strcmp(cmd, "speed")) {
            printf("%d\n", m.speed_percent);
        } else if (!strcmp(cmd, "panel")) {
            static gp_panel_t panel;
            unsigned t, buttons, valid;
            scanf("%u %u %u", &t, &buttons, &valid);
            printf("%d\n", gp_panel_step(&panel, valid, buttons, t));
        } else if (!strcmp(cmd, "step") || !strcmp(cmd, "steer")) {
            gp_input_t in = {0};
            int l1, r1, c, ps, up, down;
            scanf("%u %d %d %d %d %d %d %d %d %d", &in.now_ms, &in.ly, &in.rx, &in.r2,
                   &l1, &r1, &c, &ps, &up, &down);
            in.l1 = l1; in.r1 = r1; in.circle = c; in.ps = ps;
            in.speed_up = up; in.speed_down = down;
            in.lx = in.rx;
            if (!strcmp(cmd, "steer")) {
                int one, two;
                scanf("%d %d %d", &in.lx, &one, &two);
                in.one_stick = one; in.two_sticks = two;
            }
            gp_output_t o = gp_step(&m, &in);
            printf("%d %d %d %d\n", o.action, o.linear_mm_s, o.angular_mrad_s, m.mode);
        }
    }
    return 0;
}
'''

NONE, ARMED, DRIVE, STOP, DISARM = range(5)
DISCONNECTED, DISARMED, ARMED_MODE = range(3)
DEADZONE_PM, FULL, TRIGGER = 120, 512, 1023


def cdiv(a, b):
    """C integer division (truncates toward zero)."""
    q = abs(a) // abs(b)
    return q if (a < 0) == (b < 0) else -q


def axis_pm(axis):
    mag = min(abs(axis), FULL)
    pm = mag * 1000 // FULL
    if pm <= DEADZONE_PM:
        return 0
    pm = (pm - DEADZONE_PM) * 1000 // (1000 - DEADZONE_PM)
    return -pm if axis < 0 else pm


def twist(ly, rx, r2):
    boost = min(max(r2, 0), TRIGGER) * 1000 // TRIGGER
    lin_cap = 400 + 450 * boost // 1000
    ang_cap = 3200 + 800 * boost // 1000
    travel = 1000 - 300 * abs(axis_pm(rx)) // 1000
    return cdiv(cdiv(-axis_pm(ly) * lin_cap, 1000) * travel, 1000), cdiv(-axis_pm(rx) * ang_cap, 1000)


class Mirror:
    def __init__(self):
        self.mode = DISCONNECTED
        self.holding = self.need_release = self.driving = False
        self.hold_start = self.last = 0

    def connect(self, t):
        self.mode, self.holding, self.need_release, self.driving, self.last = DISARMED, False, True, False, t

    def disconnect(self):
        self.mode, self.holding, self.driving = DISCONNECTED, False, False

    def disarm(self):
        self.mode, self.holding, self.need_release, self.driving = DISARMED, False, True, False

    def timeout(self, t):
        if self.mode == ARMED_MODE and (t - self.last) & 0xFFFFFFFF > 250:
            self.disarm()
            return True
        return False

    def step(self, t, ly, rx, r2, l1, r1, circle, ps, up, down):
        assert not up and not down  # dedicated tests below exercise speed selection
        if self.mode == DISCONNECTED:
            return NONE, 0, 0
        self.last = t
        if circle or ps:
            act = DISARM if self.mode == ARMED_MODE else NONE
            self.disarm()
            return act, 0, 0
        if self.mode == DISARMED:
            if not (l1 and r1):
                self.holding = self.need_release = False
            elif not self.need_release:
                if not self.holding:
                    self.holding, self.hold_start = True, t
                elif t - self.hold_start >= 1000 and twist(ly, rx, 0) == (0, 0):
                    self.mode, self.holding = ARMED_MODE, False
                    return ARMED, 0, 0
            return NONE, 0, 0
        lin, ang = twist(ly, rx, r2)
        lin, ang = cdiv(lin, 2), cdiv(ang, 2)
        if lin == 0 and ang == 0:
            act = STOP if self.driving else NONE
            self.driving = False
        else:
            act, self.driving = DRIVE, True
        return act, lin, ang


@pytest.fixture(scope="module")
def harness(tmp_path_factory):
    cc = shutil.which("gcc") or shutil.which("cc")
    if cc is None:
        pytest.skip("no host C compiler")
    work = tmp_path_factory.mktemp("gamepad")
    (work / "h.c").write_text(HARNESS)
    exe = work / "h"
    subprocess.run([cc, "-std=c11", "-Wall", "-Werror", "-I", str(LOGIC.parent), str(work / "h.c"), "-o", str(exe)],
                   check=True)

    def run(script):
        out = subprocess.run([str(exe)], input=script, text=True, capture_output=True, check=True).stdout
        return [tuple(int(v) for v in line.split()) if line != "-" else () for line in out.splitlines()]
    return run


def test_twist_matches_mirror_on_a_grid(harness):
    axes = [-512, -511, -300, -78, -62, -61, -60, 0, 60, 61, 62, 78, 300, 511]
    triggers = [0, 1, 512, 1023, 1100, -5]
    cases = [(ly, rx, r2) for ly in axes for rx in axes for r2 in triggers]
    got = harness("".join(f"twist {ly} {rx} {r2}\n" for ly, rx, r2 in cases))
    assert got == [twist(*c) for c in cases]


def test_twist_contract():
    assert twist(0, 0, 0) == (0, 0)
    assert twist(-512, 0, 0) == (400, 0)           # forward at the normal cap
    assert twist(-512, 0, 1023) == (850, 0)        # R2 boosts to the firmware maximum
    assert twist(0, -512, 0)[1] > 0                # right stick left turns left
    assert twist(60, 0, 0) == (0, 0)               # inside the 0.12 deadzone (61 of 512)
    assert twist(70, 0, 0)[0] < 0                  # just outside: reverse
    assert twist(0, 0, 1023) == (0, 0)             # boost alone never moves
    assert twist(-512, -512, 0) == (280, 3200)
    assert twist(-512, -512, 1023) == (595, 4000)


def run_sequence(harness, events):
    script, mirror, expected = [], Mirror(), []
    for event in events:
        script.append(" ".join(str(int(v)) if isinstance(v, bool) else str(v) for v in event))
        name, *args = event
        if name == "connect":
            mirror.connect(*args)
            expected.append(())
        elif name == "disconnect":
            mirror.disconnect()
            expected.append(())
        elif name == "timeout":
            expected.append((int(mirror.timeout(*args)), mirror.mode))
        else:
            expected.append(mirror.step(*args) + (mirror.mode,))
    return harness("\n".join(script) + "\n"), expected


def step(t, ly=0, rx=0, r2=0, l1=0, r1=0, circle=0, ps=0, up=0, down=0):
    return ("step", t, ly, rx, r2, l1, r1, circle, ps, up, down)


def test_speed_limits_apply_to_both_axes_and_boost(harness):
    events = [("connect", 0), step(1, up=1), ("speed",), step(2), step(3, down=1),
              ("speed",), step(4, down=1), step(5), step(6, down=1), ("speed",),
              step(10, l1=1, r1=1), step(1010, l1=1, r1=1),
              step(1020, ly=-512, rx=-512, r2=1023, up=1), ("speed",),
              step(1030, circle=1), step(1040), step(1050, up=1), ("speed",),
              step(1060), step(1070, up=1), ("speed",), step(1080), step(1090, up=1),
              ("speed",), ("disconnect",), ("connect", 1100), ("speed",)]
    result = harness("".join(" ".join(map(str, event)) + "\n" for event in events))
    assert [row[0] for row in result if len(row) == 1] == [50, 25, 25, 25, 50, 100, 100, 50]
    assert result[12] == (DRIVE, 148, 1000, ARMED_MODE)


def test_armed_limit_and_layout_change_requires_neutral(harness):
    def steer(t, *, lx=0, rx=0, r2=0, up=0, one=0, two=0):
        return ("steer", t, 0, rx, r2, 0, 0, 0, 0, up, 0, lx, one, two)

    events = [("connect", 0), step(1), step(2, l1=1, r1=1), step(1002, l1=1, r1=1),
              steer(1010, lx=-512, two=1), steer(1020, rx=-512),
              steer(1030, r2=50, up=1), ("speed",), steer(1040),
              steer(1050, up=1), ("speed",), steer(1060), steer(1070, two=1),
              steer(1080, lx=-512), steer(1090, rx=-512)]
    result = harness("".join(" ".join(map(str, event)) + "\n" for event in events))
    assert result[4] == (DRIVE, 0, 1600, ARMED_MODE)  # left stick turns by default
    assert result[5][2] == 0                       # right stick was ignored in one-stick mode
    assert result[7] == (50,)                      # R2 was held
    assert result[10] == (100,)                    # armed and neutral: limit changes
    assert result[13][2] == 0                      # left horizontal is ignored in two-stick mode
    assert result[14] == (DRIVE, 0, 3200, ARMED_MODE)


def test_panel_buttons_debounce_and_act_once_on_release(harness):
    # Columns are clock, active button bits, sample validity. Actions are on/pair/off (1/2/3).
    samples = [(100, 2, 1), (150, 2, 1), (200, 0, 1), (250, 0, 1),  # held at startup, ignored
               (300, 2, 1), (350, 2, 1), (450, 0, 1), (500, 0, 1),
               (550, 2, 1), (600, 2, 1), (2100, 2, 1), (2150, 0, 1), (2200, 0, 1), (2250, 0, 1),
               (2300, 3, 1), (2350, 3, 1), (2400, 1, 1), (2450, 1, 1), (4000, 0, 1), (4050, 0, 1),
               (4100, 1, 1), (4150, 1, 1), (4200, 0, 0), (6000, 0, 1), (6050, 0, 1),
               (6100, 1, 1), (6150, 1, 1), (7650, 0, 1), (7700, 0, 1)]
    got = harness("".join(f"panel {t} {bits} {valid}\n" for t, bits, valid in samples))
    assert [(i, action) for i, (action,) in enumerate(got) if action] == [(7, 1), (12, 2), (28, 3)]


def test_arm_requires_one_second_hold_and_centred_sticks(harness):
    events = [step(0), ("connect", 0), step(10)]
    events += [step(t, l1=1, r1=1) for t in range(100, 1100, 100)]       # 900 ms held
    events += [step(1100, l1=1, r1=1)]                                    # exactly 1000 ms
    got, expected = run_sequence(harness, events)
    assert got == expected
    assert got[0][0] == NONE and got[0][3] == DISCONNECTED                # ignored while disconnected
    assert [g[0] for g in got[2:12]] == [NONE] * 10                       # not armed before 1 s
    assert got[-1][0] == ARMED and got[-1][3] == ARMED_MODE


def test_buttons_held_while_connecting_never_arm_until_released(harness):
    events = [("connect", 0)] + [step(t, l1=1, r1=1) for t in range(0, 3000, 100)]
    got, expected = run_sequence(harness, events)
    assert got == expected and all(g[0] == NONE for g in got[1:])
    got, expected = run_sequence(harness, events + [step(3000), step(3100, l1=1, r1=1), step(4100, l1=1, r1=1)])
    assert got == expected and got[-1][0] == ARMED


def test_off_centre_stick_blocks_arming_until_centred(harness):
    events = [("connect", 0), step(0)]
    events += [step(t, ly=-512, l1=1, r1=1) for t in range(0, 1500, 100)]   # held 1.4 s, stick forward
    events += [step(1500, l1=1, r1=1), step(1600, l1=1, r1=1)]              # centred: arms now, once
    got, expected = run_sequence(harness, events)
    assert got == expected
    assert [g[0] for g in got[2:-2]] == [NONE] * 15 and got[-2][0] == ARMED and got[-1][0] == NONE
    # Letting go of the buttons restarts the full one second hold.
    events = [("connect", 0), step(0), step(100, l1=1, r1=1), step(600), step(700, l1=1, r1=1), step(1600, l1=1, r1=1)]
    got, expected = run_sequence(harness, events)
    assert got == expected and got[-1][0] == NONE


def test_drive_stop_and_circle_ps_disarm(harness):
    arm = [("connect", 0), step(0), step(100, l1=1, r1=1), step(1100, l1=1, r1=1)]
    events = arm + [step(1200, ly=-512), step(1300, ly=-200, rx=-300, r2=1023), step(1400), step(1500),
                    step(1600, circle=1), step(1700, ly=-512), step(1800, ly=-512, ps=1)]
    got, expected = run_sequence(harness, events)
    assert got == expected
    assert [g[0] for g in got[4:]] == [DRIVE, DRIVE, STOP, NONE, DISARM, NONE, NONE]
    assert got[-3][3] == DISARMED and got[-3][1:3] == (0, 0)             # circle disarms and stops
    assert got[-2][0] == NONE                                            # disarmed controller never drives


def test_timeout_and_disconnect_disarm(harness):
    arm = [("connect", 0), step(0), step(100, l1=1, r1=1), step(1100, l1=1, r1=1), step(1150, ly=-512)]
    got, expected = run_sequence(harness, arm + [("timeout", 1400), ("timeout", 1401), ("timeout", 1402)])
    assert got == expected and got[-3] == (0, ARMED_MODE) and got[-2] == (1, DISARMED) and got[-1] == (0, DISARMED)
    got, expected = run_sequence(harness, arm + [("disconnect",), step(1200, ly=-512), ("timeout", 5000)])
    assert got == expected and got[-2][0] == NONE and got[-1] == (0, DISCONNECTED)


def test_random_sequences_match_the_mirror(harness):
    rng = random.Random(4)
    armed = driven = 0
    for _ in range(40):
        events, t = [("connect", 0)], 0
        for _ in range(250):
            t += rng.choice([20, 20, 20, 100, 300, 1100])
            if rng.random() < 0.05:
                events.append(("timeout", t))
            elif rng.random() < 0.01:
                events.append(("connect", t) if rng.random() < 0.5 else ("disconnect",))
            else:
                held = rng.random() < 0.7
                events.append(step(t, rng.choice([0, 0, -512, 511, rng.randint(-512, 511)]),
                                   rng.choice([0, 0, -512, 511, rng.randint(-512, 511)]),
                                   rng.choice([0, 1023, rng.randint(0, 1023)]), held, held or rng.random() < 0.2,
                                   rng.random() < 0.03, rng.random() < 0.02))
        got, expected = run_sequence(harness, events)
        assert got == expected
        armed += sum(1 for g in got if g and g[0] == ARMED)
        driven += sum(1 for g in got if g and g[0] == DRIVE)
    assert armed >= 10 and driven >= 50  # the sequences exercise arming and driving, not only idling


# --- static guards -----------------------------------------------------------------------------

FORBIDDEN = re.compile(
    r"\b(malloc|calloc|realloc|free|printf|snprintf|logi|loge|logd|ESP_LOG\w*|heap_caps_\w+|pvPortMalloc|"
    r"m_new\w*|mp_obj_new_\w+|vTaskDelay|vTaskDelete|xTaskCreate\w*|nvs_\w+|uni_bt_\w+)\s*\(")


def _strip(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _function(text, signature):
    start = text.index(signature)
    brace = text.index("{", start)
    depth, i = 1, brace + 1
    while depth:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return text[brace:i]


def test_report_callback_and_lease_path_do_not_allocate_or_log():
    source = _strip(SOURCE.read_text())
    for signature in ("static void on_controller_data(", "static void apply_output(", "static void watchdog_fire("):
        assert not FORBIDDEN.search(_function(source, signature)), signature
    assert not FORBIDDEN.search(_strip(LOGIC.read_text()))
    # The lease is renewed per report with the documented length, not a longer one.
    assert "openmbot_motion_drive(MOTION_GAMEPAD, out->linear_mm_s, out->angular_mrad_s, GP_LEASE_MS)" in source
    assert re.search(r"#define GP_LEASE_MS 300\b", LOGIC.read_text())
    assert re.search(r"#define GP_STALE_MS 250\b", LOGIC.read_text())


def test_report_callback_takes_no_blocking_primitives():
    source = _strip(SOURCE.read_text())
    callback = _function(source, "static void on_controller_data(")
    assert "xSemaphore" not in callback and "portENTER_CRITICAL(&state_lock)" in callback
    for name in re.findall(r"portENTER_CRITICAL\(&(\w+)\)", callback):
        assert name == "state_lock"


def test_scanning_only_in_pairing_window_and_low_duty_page_scan():
    source = _strip(SOURCE.read_text())
    header = (CORE / "drivers/gamepad.h").read_text()
    # The only call that starts inquiry/BLE scanning sits in the pairing branch of apply_radio().
    assert source.count("uni_bt_start_scanning_and_autoconnect_unsafe()") == 1
    radio = _function(source, "static void apply_radio(")
    pairing_branch = radio[radio.index("else if (pairing)"):radio.index("else if (bonded > 0)")]
    assert "uni_bt_start_scanning_and_autoconnect_unsafe()" in pairing_branch
    assert "gap_connectable_control(1)" in pairing_branch
    # Connected: scanning, connectable and discoverable all off, balanced coexistence.
    connected = radio[radio.index("if (active != NULL)"):radio.index("else if (pairing)")]
    for call in ("uni_bt_stop_scanning_unsafe()", "gap_connectable_control(0)", "ESP_COEX_PREFER_BALANCE"):
        assert call in connected
    # Bonded but absent: page scan only at ~1 % (1.28 s interval, 11.25 ms window), Wi-Fi preferred.
    assert re.search(r"#define PAGE_SCAN_INTERVAL 0x0800\b", source) and re.search(r"#define PAGE_SCAN_WINDOW 0x0012\b", source)
    assert 0x12 / 0x800 < 0.01
    page = radio[radio.index("else if (bonded > 0)"):radio.rindex("else {")]
    assert "gap_set_page_scan_activity(PAGE_SCAN_INTERVAL, PAGE_SCAN_WINDOW)" in page
    assert "uni_bt_start_scanning" not in page and "ESP_COEX_PREFER_WIFI" in radio.split("if (active")[0]
    # Nothing bonded: not even page scan.
    assert "gap_connectable_control(0)" in radio[radio.rindex("else {"):]
    # Nothing outside apply_radio() turns scanning on, and init leaves it to apply_radio().
    assert "uni_bt_start_scanning" not in _function(source, "static void platform_on_init_complete(")
    assert "ESP_COEX_PREFER_WIFI" in radio and "esp_coex_preference_set(prefer)" in radio
    assert "GAMEPAD_SCAN_PAIRING" in header


def test_pairing_window_auto_closes_after_60_s():
    source = _strip(SOURCE.read_text())
    assert re.search(r"#define PAIRING_WINDOW_MS 60000\b", source)
    assert "esp_timer_get_time() + (int64_t)PAIRING_WINDOW_MS * 1000" in _function(source, "static void set_pairing(")
    watchdog = _function(source, "static void watchdog_fire(")
    assert "pairing && esp_timer_get_time() >= pairing_deadline_us" in watchdog and "close_pairing()" in watchdog
    close = _function(source, "static void close_pairing(void) {")
    assert "pairing = false" in close and "apply_radio()" in close
    # A completed pairing, connect and disconnect all re-evaluate the radio.
    assert "apply_radio()" in _function(source, "static uni_error_t platform_on_device_ready(")
    assert "apply_radio()" in _function(source, "static void platform_on_device_disconnected(")


def test_gamepad_mode_powers_bluetooth_off_by_default():
    source = _strip(SOURCE.read_text())
    off = _function(source, "static void mode_power_off(")
    assert "hci_power_control(HCI_POWER_OFF)" in off and "esp_coex_preference_set(ESP_COEX_PREFER_WIFI)" in off
    assert "scan_state = GAMEPAD_SCAN_OFF" in off and "powered = false" in off
    assert "hci_power_control(HCI_POWER_ON)" in _function(source, "static void mode_power_on(void) {")
    # Default off: the stored value starts at 0 and boot powers off when the mode is off.
    start = _function(source, "void openmbot_gamepad_start(")
    assert "uint8_t stored = 0" in start and "mode_on = stored != MODE_SAVED_OFF" in start
    assert "NVS_KEY_MODE" in start and re.search(r'#define NVS_KEY_MODE "gpmode"', source)
    assert re.search(r'#define NVS_NAMESPACE "openmbot"', source)
    init = _function(source, "static void platform_on_init_complete(")
    assert "mode_power_off()" in init and "if (mode_on)" in init
    # The radio policy never runs while powered off.
    assert "!mode_on" in _function(source, "static void apply_radio(")
    # The ESP controller is only disabled by the HCI transport close, never deinitialised here.
    assert "esp_bt_controller_deinit" not in source


def test_pairing_turns_gamepad_mode_on_and_persists():
    source = _strip(SOURCE.read_text())
    pairing = _function(source, "static void set_pairing(")
    assert "mode_on = true" in pairing and "mode_save()" in pairing and "mode_power_on()" in pairing
    assert "save_mode_value(mode_on ? MODE_SAVED_ON : MODE_SAVED_OFF)" in _function(source, "static void mode_save(void) {")
    assert "nvs_set_u8(handle, NVS_KEY_MODE" in _function(source, "static bool save_mode_value(")
    start = _function(source, "void openmbot_gamepad_start(")
    assert "pair_request = stored == MODE_SAVED_PAIR_ON_BOOT && save_mode_value(MODE_SAVED_ON)" in start
    assert "mode_set(mode_request, true)" in _function(source, "static void mode_callback(")


def test_gamepad_mode_auto_off_when_idle():
    source = _strip(SOURCE.read_text())
    assert re.search(r"#define GAMEPAD_IDLE_OFF_MS 600000\b", source)
    watchdog = _function(source, "static void watchdog_fire(")
    assert "active == NULL" in watchdog and "GAMEPAD_IDLE_OFF_MS" in watchdog and "mode_set(false, true)" in watchdog
    assert "idle_since_us" in _function(source, "static void platform_on_device_disconnected(")
    header = (CORE / "drivers/gamepad.h").read_text()
    assert "bool mode;" in header and "bool powered;" in header


def test_motion_owner_and_arbitration():
    motion_h = (CORE / "motion.h").read_text()
    assert "MOTION_GAMEPAD" in motion_h
    source = _strip(SOURCE.read_text())
    apply = _function(source, "static void apply_output(")
    # Never take ownership while another owner is armed: arm() fails then and the machine stands down.
    assert apply.count("openmbot_motion_arm(MOTION_GAMEPAD)") == 2 and "gp_disarm(&machine)" in apply
    assert "MOTION_GAMEPAD" in _function(source, "static void platform_on_device_disconnected(")


def test_build_wiring_and_surface():
    cmake = (CORE / "micropython.cmake").read_text()
    assert 'OPENMBOT_GAMEPAD' in cmake and "drivers/gamepad.c" in cmake
    core = (CORE / "native_core.c").read_text()
    for name in ("MP_QSTR_gamepad)", "MP_QSTR_gamepad_pair)", "MP_QSTR_gamepad_connected", "MP_QSTR_gamepad_rate_hz",
                 "MP_QSTR_gamepad_drops", "MP_QSTR_gamepad_scan_state", "MP_QSTR_gamepad_pairing_left_s",
                 "MP_QSTR_gamepad_pairing)", "MP_QSTR_gamepad_mode)", "MP_QSTR_gamepad_mode,",
                 "MP_QSTR_gamepad_powered", "DRV_GAMEPAD"):
        assert name in core, name
    patch = (CORE / "micropython-v1.29.0-gamepad.patch").read_text()
    assert "sdkconfig.openmbot-gamepad" in patch and "BTstack_project" in patch
    assert "CONFIG_BTDM_CTRL_MODE_BTDM=y" in patch and "CONFIG_ESP_COEX_SW_COEXIST_ENABLE=y" in patch
    # MicroPython's own bluetooth module stays disabled.
    wifi = (CORE / "micropython-v1.29.0-wifi-link.patch").read_text()
    assert "MICROPY_PY_BLUETOOTH=0" in wifi
    assert "MICROPY_PY_BLUETOOTH=1" not in patch


def _logic_constant(name):
    match = re.search(rf"#define {name}\s+(\d+)", LOGIC.read_text())
    assert match, name
    return int(match.group(1))


def test_poll_flags_helper_matches_ds4_contract():
    harness = r'''
#include <stdio.h>
#include "gamepad_logic.h"
int main(void) {
    unsigned v[] = {0, 1, 4, 10, 16, 62, 63, 1000};
    for (int i = 0; i < 8; ++i) printf("%u\n", gp_ds4_poll_flags(v[i]));
    return 0;
}
'''
    cc = shutil.which("gcc") or shutil.which("cc")
    if cc is None:
        pytest.skip("no host C compiler")
    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        src = pathlib.Path(tmp) / "h.c"
        src.write_text(harness)
        exe = pathlib.Path(tmp) / "h"
        subprocess.run([cc, "-I", str(CORE / "drivers"), str(src), "-o", str(exe)], check=True)
        out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.split()
    assert [int(x) for x in out] == [0xC4, 0xC1, 0xC4, 0xCA, 0xD0, 0xFE, 0xC4, 0xC4]


def test_airtime_constants_are_within_budget():
    # <= 100 Hz input, sniff interval no more than 20 ms of added latency, even slot counts.
    assert 10 <= _logic_constant("GP_DS4_POLL_MS") <= 62
    low, high = _logic_constant("GP_SNIFF_MIN_SLOTS"), _logic_constant("GP_SNIFF_MAX_SLOTS")
    assert low % 2 == 0 and high % 2 == 0 and low <= high and high * 0.625 <= 20
    assert _logic_constant("GP_SNIFF_ENABLE") == 1 and _logic_constant("GP_COEX_SNIFF_WIFI") == 1


def test_report_rate_requested_on_connect_and_after_each_lightbar_write():
    source = _strip(SOURCE.read_text())
    poll = _function(source, "static void ds4_set_poll_rate(")
    assert "gp_ds4_poll_flags(GP_DS4_POLL_MS)" in poll and "report[1] = 0x11" in poll
    assert "uni_hid_device_send_intr_report" in poll and "CONTROLLER_TYPE_PS4Controller" in poll
    # Bluepad32 resets the interval in every output report, so it is re-sent after the lightbar write,
    # which runs on connect.
    assert "ds4_set_poll_rate();" in _function(source, "static void update_lightbar(")
    assert "update_lightbar();" in _function(source, "static uni_error_t platform_on_device_ready(")


def test_sniff_requested_on_connect_with_graceful_fallback():
    source = _strip(SOURCE.read_text())
    request = _function(source, "static void request_sniff(")
    assert "gap_sniff_mode_enter(active->conn.handle, GP_SNIFF_MIN_SLOTS, GP_SNIFF_MAX_SLOTS" in request
    assert "GP_SNIFF_MAX_REQUESTS" in request  # bounded retries, then stays in active mode
    assert "request_sniff();" in _function(source, "static uni_error_t platform_on_device_ready(")
    event = _function(source, "static void hci_event(")
    assert "HCI_EVENT_MODE_CHANGE" in event and "sniff_active = sniffing" in event
    assert "sniff_active = false;" in _function(source, "static void platform_on_device_disconnected(")


def test_coex_prioritizes_bt_when_connected_and_yields_when_idle(harness):
    active_ms = _logic_constant("GP_ACTIVE_COEX_MS")
    assert active_ms == 10000
    # 0=WIFI, 1=BALANCE, 2=BT
    res = harness(
        f"connect 1000\n"
        f"coex 1000 1\n"                          # freshly connected -> BT(2) even while sniffing!
        f"coex {1000 + active_ms - 1} 1\n"        # still active 1 ms before idle threshold -> BT(2)
        f"coex {1000 + active_ms} 1\n"            # disarmed & idle >= 10 s, sniffing -> WIFI(0)
        f"coex {1000 + active_ms} 0\n"            # disarmed & idle >= 10 s, not sniffing -> BALANCE(1)
        f"step {1000 + active_ms + 50} -200 0 0 0 0 0 0 0 0\n"  # stick activity resumes -> BT(2)
        f"coex {1000 + active_ms + 50} 1\n"
        f"step {1000 + active_ms + 100} 0 0 0 1 1 0 0 0 0\n"    # start L1+R1 arm hold
        f"step {1000 + active_ms + 1100} 0 0 0 1 1 0 0 0 0\n"   # armed!
        f"coex {1000 + active_ms + 1100 + active_ms + 5000} 1\n"  # armed ALWAYS keeps BT(2)!
    )
    assert res[1] == (2,)  # BT prioritized on connect
    assert res[2] == (2,)  # BT prioritized before 10 s idle
    assert res[3] == (0,)  # yields to Wi-Fi once idle (sniffing)
    assert res[4] == (1,)  # yields to balance once idle (not sniffing)
    assert res[6] == (2,)  # immediately returns to BT on input
    assert res[9] == (2,)  # armed stays BT prioritized

    source = _strip(SOURCE.read_text())
    radio = _function(source, "static void apply_radio(")
    assert "gp_connected_coex(&machine, sniff_active, now_ms())" in radio
    assert "ESP_COEX_PREFER_BT" in radio
    on_data = _function(source, "static void on_controller_data(")
    assert "ESP_COEX_PREFER_BT" in on_data
    watchdog = _function(source, "static void watchdog_fire(")
    assert "gp_is_active(&machine, now_ms())" in watchdog


def test_mavlink_rate_profile_switches_on_bluetooth_power():
    mav = _strip((CORE / "native_mavlink.c").read_text())
    assert "openmbot_gamepad_radio_busy()" in mav and "MAV_BT_PROFILE" in mav
    for name in ("WHEELS", "IMU"):
        full = int(re.search(rf"{name}_FULL_US = (\d+)", mav).group(1))
        bt = int(re.search(rf"{name}_BT_US = (\d+)", mav).group(1))
        assert bt == 100000 and bt >= full
    assert "send_odometry(now_us, &pose_stamp_sent_us);" in mav
    # Heartbeat and status keep their rates in both profiles.
    assert "schedule_t heartbeat = {1000000, 0};" in mav and "schedule_t status = {1000000, 100000};" in mav
    gamepad = _strip(SOURCE.read_text())
    assert "return mode_on && powered;" in _function(gamepad, "bool openmbot_gamepad_radio_busy(")


def test_health_exposes_coexistence_state():
    core = (CORE / "native_core.c").read_text()
    for name in ("MP_QSTR_gamepad_report_hz", "MP_QSTR_gamepad_sniff", "MP_QSTR_gamepad_coex", "MP_QSTR_mavlink_rate_profile"):
        assert name in core, name
    assert '"wifi"' in core and '"balance"' in core and '"bt"' in core and '"full"' in core


def test_link_tcp_replies_are_one_nodelay_segment():
    tcp = (CORE / "native_link_tcp.c").read_text()
    assert "TCP_NODELAY" in tcp
    # A record (length, payload, tag) is assembled first and sent with a single send_all call.
    assert "send_all(connection->fd, record, 1 + payload + TAG_BYTES)" in tcp


def test_connected_controller_idle_deactivates_bluetooth(harness):
    idle_ms = _logic_constant("GP_IDLE_OFF_MS")
    assert idle_ms == 300000

    # Idle never fires when disconnected.
    res = harness(
        f"idle {idle_ms + 1000}\n"
        f"connect 1000\n"
        f"idle {1000 + idle_ms - 1}\n"
        f"step {1000 + idle_ms - 10} 0 0 10 0 0 0 0 0 0\n"   # centred + trigger below noise floor (10 <= 32)
        f"idle {1000 + idle_ms}\n"                            # continuous centred reports STILL time out!
        f"step {1000 + idle_ms + 50} -200 0 0 0 0 0 0 0 0\n"  # stick input resets activity timestamp
        f"idle {1000 + idle_ms + 50 + idle_ms - 1}\n"
        f"extra {1000 + idle_ms + 50 + idle_ms - 1} 1\n"      # face button / L2 resets activity timestamp
        f"idle {1000 + idle_ms + 50 + idle_ms + idle_ms - 2}\n"
        f"idle {1000 + idle_ms + 50 + idle_ms + idle_ms - 1}\n"
    )
    assert res[0] == (0,)      # disconnected
    assert res[2] == (0,)      # 1 ms before idle timeout
    assert res[4] == (1,)      # exact timeout despite neutral reports
    assert res[6] == (0,)      # reset by stick movement
    assert res[8] == (0,)      # reset by extra button press
    assert res[9] == (1,)      # expired again after GP_IDLE_OFF_MS

    # Static C wiring: watchdog disconnects & turns BT off on connected idle, and mode_power_off calls gap_disconnect.
    source = _strip(SOURCE.read_text())
    watchdog = _function(source, "static void watchdog_fire(")
    assert "active != NULL" in watchdog and "gp_idle_expired(&machine, now_ms())" in watchdog
    off = _function(source, "static void mode_power_off(")
    assert "gap_disconnect(active->conn.handle)" in off
    core = (CORE / "native_core.c").read_text()
    assert "MP_QSTR_gamepad_idle_s" in core and "MP_QSTR_gamepad_reboot_needed" in core


def test_periodic_bt_auto_wake_poll_state_machine_and_wiring(harness):
    interval = _logic_constant("GP_POLL_INTERVAL_MS")
    window = _logic_constant("GP_POLL_WINDOW_MS")
    grace = _logic_constant("GP_POLL_CONNECT_GRACE_MS")
    assert interval == 5000 and window == 600 and grace == 3000
    off_ms = interval - window  # 4400 ms

    def p(t, en=1, mo=0, conn=0, bond=1, cting=0, wbusy=0, mbusy=0, lp=0):
        return f"poll {t} {en} {mo} {conn} {bond} {cting} {wbusy} {mbusy} {lp}\n"

    # Reset poll at t=0, verify:
    # 1. Stays asleep for 4399 ms, wakes at 4400 ms (cycle 1), sleeps after 600 ms at 5000 ms
    # 2. Pauses immediately (returns SLEEP=2) if Wi-Fi teleop/OTA/AP becomes busy during a wake window
    # 3. Extends wake window up to GP_POLL_CONNECT_GRACE_MS (3000 ms) while an incoming ACL handshake connects
    # 4. Never wakes when unbonded, low-power, or motion-busy
    script = (
        p(0, en=-1)                              # reset poll at t=0
        + p(off_ms - 1)                          # still asleep -> HOLD(0), open=0, cycles=0
        + p(off_ms)                              # wake! -> WAKE(1), open=1, cycles=1
        + p(off_ms + window - 1)                 # still listening -> HOLD(0), open=1
        + p(off_ms + window)                     # burst done -> SLEEP(2), open=0
        + p(off_ms + window + off_ms)            # cycle 2 wake -> WAKE(1), open=1, cycles=2
        + p(off_ms + window + off_ms + 100, wbusy=1)  # Wi-Fi TCP/OTA started -> immediate SLEEP(2)!
        + p(19900, wbusy=1)                      # stays silent while Wi-Fi busy (phase_ms=19900)
        + p(20000, wbusy=0)                      # Wi-Fi idle again (100 ms elapsed < 4400 ms -> still asleep)
        + p(20000 + off_ms, bond=0)              # unbonded -> never wakes
        + p(30000, lp=1)                         # low power -> never wakes
        + p(35000, mbusy=1)                      # motion busy -> never wakes
        + p(40000)                               # idle & allowed (phase reset at 35000, +5000 >= 4400) -> WAKE(1), cycles=3
        + p(40200, cting=1)                      # incoming PS ACL handshake -> grace extended to 40200+3000!
        + p(40200 + window + 500, cting=1)       # still open past 600 ms normal window!
        + p(40200 + grace - 1, cting=1)          # still open 1 ms before grace expires
        + p(40200 + grace, cting=1)              # grace expired -> SLEEP(2)
    )
    res = harness(script)
    assert res[1] == (0, 0, 0)
    assert res[2] == (1, 1, 1)
    assert res[3] == (0, 1, 1)
    assert res[4] == (2, 0, 1)
    assert res[5] == (1, 1, 2)
    assert res[6] == (2, 0, 2)   # immediately yielded to Wi-Fi!
    assert res[7] == (0, 0, 2)
    assert res[8] == (0, 0, 2)
    assert res[9] == (0, 0, 2)   # unbonded
    assert res[10] == (0, 0, 2)  # low power
    assert res[11] == (0, 0, 2)  # motion busy
    assert res[12] == (1, 1, 3)  # cycle 3 wake
    assert res[13] == (0, 1, 3)  # connecting grace started
    assert res[14] == (0, 1, 3)  # held open past 600 ms!
    assert res[15] == (0, 1, 3)
    assert res[16] == (2, 0, 3)  # closed after 3000 ms grace

    # Static C wiring checks
    source = _strip(SOURCE.read_text())
    assert 'NVS_KEY_AUTOWAKE "gpawake"' in source
    assert "poll_tick(now_ms())" in _function(source, "static void watchdog_fire(")
    assert "gp_poll_step(&poll_state" in _function(source, "static void poll_tick(uint32_t t_ms) {")
    assert "openmbot_link_tcp_session_open()" in _function(source, "static bool poll_wifi_busy(")
    assert "WIFI_MODE_AP" in _function(source, "static bool poll_wifi_busy(")
    assert "poll_listening" in _function(source, "static uni_error_t platform_on_device_ready(")
    core = (CORE / "native_core.c").read_text()
    for q in ("MP_QSTR_gamepad_auto_wake", "MP_QSTR_gamepad_poll_listening", "MP_QSTR_gamepad_poll_cycles"):
        assert q in core, q
