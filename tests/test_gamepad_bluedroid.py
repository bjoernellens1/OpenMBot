"""Bluedroid DualShock 4 driver (firmware/core/drivers/gamepad_bluedroid.c, ds4_report.h, docs/GAMEPAD-STACKS.md).

The report codec is pure C compiled with the host compiler and checked against golden reports and an
independent Python encoder. Static guards pin the rules the Bluepad32 driver also follows: nothing
allocates or logs on the input report path, lease and disarm rules come only from gamepad_logic.h,
Bluetooth is off unless gamepad mode is on, and the build selects the stack by one variable.
"""
import pathlib
import re
import shutil
import subprocess
import zlib

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
HEADER = CORE / "drivers/ds4_report.h"
SOURCE = CORE / "drivers/gamepad_bluedroid.c"
LOGIC = CORE / "drivers/gamepad_logic.h"

HARNESS = r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ds4_report.h"
static size_t hex(const char *s, uint8_t *out) {
    size_t n = 0;
    for (; s[0] && s[1]; s += 2) { unsigned v; sscanf(s, "%2x", &v); out[n++] = (uint8_t)v; }
    return n;
}
int main(void) {
    char cmd[16], arg[512];
    while (scanf("%15s", cmd) == 1) {
        uint8_t buf[256];
        if (!strcmp(cmd, "parse")) {
            scanf("%511s", arg);
            size_t n = hex(arg, buf);
            ds4_input_t in;
            memset(&in, 0x55, sizeof(in));
            unsigned id = ds4_parse_input(buf, n, &in);
            if (!id) { printf("0\n"); continue; }
            printf("%u %d %d %d %d %d %d %u %u %u\n", id, in.lx, in.ly, in.rx, in.ry, in.l2, in.r2, in.dpad,
                   in.misc, in.buttons);
        } else if (!strcmp(cmd, "output")) {
            unsigned flags, r, g, b, small, large;
            scanf("%x %u %u %u %u %u", &flags, &r, &g, &b, &small, &large);
            ds4_build_output(buf, (uint8_t)flags, r, g, b, small, large);
            for (int i = 0; i < DS4_OUTPUT_LEN; ++i) printf("%02x", buf[i]);
            printf("\n");
        }
    }
    return 0;
}
'''


@pytest.fixture(scope="module")
def codec(tmp_path_factory):
    cc = shutil.which("gcc") or shutil.which("cc")
    if cc is None:
        pytest.skip("no host C compiler")
    work = tmp_path_factory.mktemp("ds4")
    (work / "h.c").write_text(HARNESS)
    exe = work / "h"
    subprocess.run([cc, "-std=c11", "-Wall", "-Werror", "-I", str(HEADER.parent), str(work / "h.c"), "-o", str(exe)],
                   check=True)

    def run(script):
        out = subprocess.run([str(exe)], input=script, text=True, capture_output=True, check=True).stdout
        return out.splitlines()
    return run


def full_report(lx=128, ly=128, rx=128, ry=128, hat=8, face=0, shoulder=0, system=0, l2=0, r2=0, header=b""):
    """Independent encoder for BT input report 0x11 (id, two header bytes, common block, padding)."""
    body = bytes([0x11, 0xC0, 0x00, lx, ly, rx, ry, (face & 0xF0) | hat, shoulder, system, l2, r2])
    return header + body + bytes(77 - len(body))


def parse(codec, report):
    line = codec(f"parse {report.hex()}\n")[0]
    return tuple(int(v) for v in line.split())


def test_idle_report_is_centred_and_buttonless(codec):
    assert parse(codec, full_report()) == (0x11, 0, 0, 0, 0, 0, 0, 0, 0, 0)


def test_sticks_triggers_and_dpad(codec):
    got = parse(codec, full_report(lx=0, ly=255, rx=64, ry=192, l2=255, r2=128, hat=1))
    assert got[:8] == (0x11, -512, 508, -256, 256, 1020, 512, 0x01 | 0x04)
    hats = {0: 1, 1: 5, 2: 4, 3: 6, 4: 2, 5: 10, 6: 8, 7: 9, 8: 0, 15: 0}
    for hat, dpad in hats.items():
        assert parse(codec, full_report(hat=hat))[7] == dpad


def test_buttons_and_misc_follow_gamepad_h_encoding(codec):
    # cross circle square triangle -> A B X Y bits; L1 R1 L2 R2 L3 R3; PS share options touchpad
    face = parse(codec, full_report(face=0xF0))
    assert face[9] == 0x1 | 0x2 | 0x4 | 0x8
    shoulders = parse(codec, full_report(shoulder=0xCF))
    assert shoulders[9] == 0x10 | 0x20 | 0x40 | 0x80 | 0x100 | 0x200
    assert parse(codec, full_report(shoulder=0x10))[8] == 0x02       # share
    assert parse(codec, full_report(shoulder=0x20))[8] == 0x04       # options
    assert parse(codec, full_report(system=0x01))[8] == 0x01         # PS
    assert parse(codec, full_report(system=0x02))[8] == 0x08         # touchpad
    assert parse(codec, full_report(system=0xFC))[8] == 0            # frame counter bits are not buttons


def test_guard_inputs_match_what_gamepad_logic_reads(codec):
    # L1+R1 arm hold, circle and PS disarm: the exact bits gamepad_bluedroid.c passes to gp_step()
    got = parse(codec, full_report(shoulder=0x03, face=0x40, system=0x01))
    assert got[9] & 0x10 and got[9] & 0x20 and got[9] & 0x02 and got[8] & 0x01


def test_simple_report_0x01_and_transaction_header(codec):
    simple = bytes([0x01, 255, 0, 128, 128, 0x28, 0x01, 0x00, 255, 0])
    assert parse(codec, simple) == (0x01, 508, -512, 0, 0, 1020, 0, 0, 0, 0x01 | 0x10)  # cross + L1
    framed = full_report(lx=255, header=b"\xa1")
    assert parse(codec, framed)[:2] == (0x11, 508)


def test_malformed_reports_are_rejected_without_writing_output(codec):
    for bad in (b"\x11", bytes([0x11, 0xC0, 0x00, 1, 2, 3]), bytes([0x01, 1, 2, 3]), bytes([0x05] + [0] * 60),
                b"\xa1", b"\xa1\x07"):
        assert codec(f"parse {bad.hex()}\n") == ["0"], bad.hex()


def test_output_report_has_flags_lightbar_and_crc(codec):
    report = bytes.fromhex(codec("output c4 0 255 0 0 0\n")[0])
    assert len(report) == 78 and report[0] == 0x11 and report[1] == 0xC4 and report[3] == 0x07
    assert report[8:11] == bytes([0, 255, 0]) and report[6:8] == bytes([0, 0])
    assert int.from_bytes(report[74:], "little") == zlib.crc32(b"\xa2" + report[:74])
    assert report[11:74] == bytes(63)
    amber = bytes.fromhex(codec("output ca 255 120 0 10 20\n")[0])   # 10 ms poll interval
    assert amber[1] == 0xCA and amber[6:11] == bytes([10, 20, 255, 120, 0])
    assert int.from_bytes(amber[74:], "little") == zlib.crc32(b"\xa2" + amber[:74])
    # the poll flag byte equals gp_ds4_poll_flags(GP_DS4_POLL_MS) = 0xC0 | 10
    assert "#define GP_DS4_POLL_MS 10" in LOGIC.read_text() and 0xC0 | 10 == 0xCA


# --- static guards -----------------------------------------------------------------------------

FORBIDDEN = re.compile(
    r"\b(malloc|calloc|realloc|free|printf|snprintf|logi|loge|logd|ESP_LOG\w*|heap_caps_\w+|pvPortMalloc|"
    r"m_new\w*|mp_obj_new_\w+|vTaskDelay|vTaskDelete|xTaskCreate\w*|nvs_\w+|esp_bt_gap_start_discovery|"
    r"esp_bt_hid_host_send_data|esp_bt_hid_host_connect|esp_bt_controller_\w+|esp_bluedroid_\w+)\s*\(")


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


@pytest.fixture(scope="module")
def source():
    return _strip(SOURCE.read_text())


def test_report_path_does_not_allocate_log_or_block(source):
    for signature in ("static void on_report(", "static void apply_output(", "static void hidh_event(",
                      "static void link_up(", "static void link_down("):
        body = _function(source, signature)
        assert not FORBIDDEN.search(body), signature
        assert "xSemaphore" not in body
        assert all(name == "state_lock" for name in re.findall(r"portENTER_CRITICAL\(&(\w+)\)", body)), signature
    report = _function(source, "static void on_report(")
    assert "ds4_parse_input(" in report and "portENTER_CRITICAL(&state_lock)" in report
    # the pure codec allocates nothing either
    assert not re.search(r"\b(malloc|calloc|free|printf)\s*\(", _strip(HEADER.read_text()))
    # the HID host callback is the only caller of the parser
    assert source.count("on_report(") == 2  # definition and the DATA_IND call


def test_gap_callback_only_answers_pairing_requests(source):
    body = _function(source, "static void gap_event(")
    assert not re.search(r"\b(malloc|calloc|free|printf|ESP_LOG\w*|nvs_\w+)\s*\(", body)
    # PIN and SSP confirmation are accepted only inside the pairing window
    assert "esp_bt_gap_pin_reply(param->pin_req.bda, pairing, 4, pin)" in body
    assert "esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, pairing)" in body


def test_lease_and_disarm_rules_come_from_gamepad_logic(source):
    assert '#include "gamepad_logic.h"' in source and '#include "ds4_report.h"' in source
    for call in ("gp_step(&machine, &in)", "gp_timeout(&machine, now_ms())", "gp_connect(&machine, now_ms())",
                 "gp_disconnect(&machine)", "gp_disarm(&machine)"):
        assert call in source, call
    assert "openmbot_motion_drive(MOTION_GAMEPAD, out->linear_mm_s, out->angular_mrad_s, GP_LEASE_MS)" in source
    # no private copies of the thresholds or the stick mapping
    for needle in ("GP_STALE_MS 250", "GP_LEASE_MS 300", "GP_ARM_HOLD_MS", "gp_twist", "GP_DEADZONE_PM"):
        assert f"#define {needle}" not in source and needle not in source.replace("GP_STALE_MS * 1000", ""), needle
    assert "GP_STALE_MS * 1000" in source  # report gap counter uses the shared constant
    # the same arbitration as the Bluepad32 driver: never take ownership while another owner is armed
    apply = _function(source, "static void apply_output(")
    assert apply.count("openmbot_motion_arm(MOTION_GAMEPAD)") == 2 and "machine_disarm()" in apply
    assert "MOTION_GAMEPAD" in _function(source, "static void link_down(")
    # a stale controller disarms and releases the lease from the watchdog
    watchdog = _function(source, "static void watchdog_fire(")
    assert "gp_timeout(&machine" in watchdog and "MOTION_LINK_LOST" in watchdog


def test_same_public_api_as_the_bluepad32_driver(source):
    header = (CORE / "drivers/gamepad.h").read_text()
    other = _strip((CORE / "drivers/gamepad.c").read_text())
    names = set(re.findall(r"\b(openmbot_gamepad_\w+)\(", header))
    assert {"start", "pair", "mode_set", "mode_get", "read", "health", "radio_busy", "pairing_left_s"} <= {
        n.removeprefix("openmbot_gamepad_") for n in names}
    for name in names:
        assert re.search(rf"^\S.*\b{name}\(.*\) \{{", source, re.M), name
        assert re.search(rf"^\S.*\b{name}\(.*\) \{{", other, re.M), name
    for const in ("PAIRING_WINDOW_MS 60000", "GAMEPAD_IDLE_OFF_MS 600000", 'NVS_NAMESPACE "openmbot"',
                  'NVS_KEY_MODE "gpmode"'):
        assert f"#define {const}" in source and f"#define {const}" in other, const


def test_scanning_only_in_pairing_window_and_low_duty_page_scan(source):
    assert source.count("esp_bt_gap_start_discovery(") == 1
    radio = _function(source, "static void apply_radio(")
    pairing = radio[radio.index("else if (pairing)"):radio.index("else if (bonded)")]
    assert "esp_bt_gap_start_discovery(" in pairing and "ESP_BT_CONNECTABLE" in pairing
    assert "ESP_COEX_PREFER_BALANCE" in pairing
    connected = radio[radio.index("if (active)"):radio.index("else if (pairing)")]
    assert "ESP_BT_NON_CONNECTABLE" in connected and "ESP_COEX_PREFER_BALANCE" in connected
    page = radio[radio.index("else if (bonded)"):radio.rindex("else {")]
    assert "esp_bt_gap_start_discovery" not in page and "ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE" in page
    assert "ESP_BT_NON_CONNECTABLE" in radio[radio.rindex("else {"):]
    assert "ESP_COEX_PREFER_WIFI" in radio and "esp_coex_preference_set(prefer)" in radio
    # nothing else discovers or makes the device discoverable
    assert "ESP_BT_GENERAL_DISCOVERABLE" not in source and "ESP_BT_LIMITED_DISCOVERABLE" not in source
    assert "!mode_on || !powered" in radio


def test_pairing_window_and_bond_replacement(source):
    pair = _function(source, "static void set_pairing(")
    assert "PAIRING_WINDOW_MS" in pair and "mode_set(true, true)" in pair
    assert "pairing && now_us >= pairing_deadline_us" in _function(source, "static void watchdog_fire(")
    assert "pairing || (bond_valid && addr_equal(bond_addr, addr))" in _function(source, "static void link_up(")
    adopt = _function(source, "static void adopt_linked_controller(")
    assert "bonds_refresh()" in adopt
    assert "esp_bt_gap_remove_bond_device(list[i])" in _function(source, "static void bonds_refresh(")
    # an unknown device that opens the HID link is dropped and its bond removed
    assert "esp_bt_hid_host_disconnect(addr)" in source and "esp_bt_gap_remove_bond_device(addr)" in source


def test_gamepad_mode_powers_the_controller_off_by_default(source):
    off = _function(source, "static void mode_power_off(")
    for call in ("esp_bt_hid_host_deinit()", "esp_bluedroid_disable()", "esp_bluedroid_deinit()",
                 "esp_bt_controller_disable()", "esp_bt_controller_deinit()",
                 "esp_coex_preference_set(ESP_COEX_PREFER_WIFI)", "scan_state = GAMEPAD_SCAN_OFF", "powered = false"):
        assert call in off, call
    up = _function(source, "static bool stack_up(")
    assert "ESP_BT_MODE_CLASSIC_BT" in up and "esp_bt_hid_host_init()" in up
    assert "ESP_BT_IO_CAP_NONE" in up and "esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, 4, pin)" in up
    start = _function(source, "void openmbot_gamepad_start(")
    assert "uint8_t stored = 0" in start and "mode_on = stored != 0" in start
    task = _function(source, "static void gamepad_task(")
    assert "if (mode_on)" in task  # never powers the stack when the mode is off
    assert "stack_up()" not in task
    assert "nvs_set_u8(handle, NVS_KEY_MODE" in _function(source, "static void mode_save(void) {")
    idle = _function(source, "static void watchdog_fire(")
    assert "GAMEPAD_IDLE_OFF_MS" in idle and "mode_set(false, true)" in idle


def test_controller_is_switched_to_full_reports_and_lightbar_follows_mode(source):
    out = _function(source, "static void send_output(")
    assert "gp_ds4_poll_flags(GP_DS4_POLL_MS)" in out and "ds4_build_output(" in out
    assert "esp_bt_hid_host_send_data(addr, report, sizeof(report))" in out
    assert "ESP_HIDH_REPORT_TYPE_FEATURE, 0x02" in source


# --- build selection ---------------------------------------------------------------------------

def test_stack_selection_defaults_to_bluedroid():
    cmake = (CORE / "micropython.cmake").read_text()
    block = cmake[cmake.index('if("$ENV{OPENMBOT_GAMEPAD}" STREQUAL "1")\n    if(NOT'):]
    assert 'STREQUAL "" OR "$ENV{OPENMBOT_GAMEPAD_STACK}" STREQUAL "bluedroid"' in block
    assert block.index("gamepad_bluedroid.c") < block.index("drivers/gamepad.c)")
    assert 'STREQUAL "bluepad32"' in block and "OPENMBOT_GAMEPAD_STACK must be bluedroid or bluepad32" in block
    assert cmake.count("drivers/gamepad.c") == 1 and cmake.count("gamepad_bluedroid.c") == 1
    # native_core.c is stack independent: only the shared header
    core = (CORE / "native_core.c").read_text()
    assert '#include "gamepad.h"' in core and "bluedroid" not in core.lower() and "bluepad" not in core.lower()


def test_bluedroid_patch_is_well_formed():
    patch = (CORE / "micropython-v1.29.0-bluedroid.patch").read_text()
    for token in ("sdkconfig.openmbot-bluedroid", "CONFIG_BT_BLUEDROID_ENABLED=y", "CONFIG_BT_CLASSIC_ENABLED=y",
                  "CONFIG_BT_HID_HOST_ENABLED=y", "CONFIG_BTDM_CTRL_MODE_BR_EDR_ONLY=y", "CONFIG_BT_BLE_ENABLED=n",
                  "CONFIG_ESP_COEX_SW_COEXIST_ENABLE=y", "list(APPEND IDF_COMPONENTS bt)"):
        assert token in patch, token
    # not the BTstack stack: no VHCI controller-only mode, no Bluepad32 or BTstack component
    assert "CONFIG_BT_CONTROLLER_ONLY" not in patch and "bluepad32" not in patch.lower() and "btstack" not in patch.lower()
    # the gamepad patch (Bluepad32) is the alternative, not an add-on
    assert "sdkconfig.openmbot-gamepad" not in patch
    # hunk headers must agree with their bodies, or git apply refuses the patch
    lines = patch.splitlines()
    i = 0
    hunks = 0
    while i < len(lines):
        match = re.match(r"@@ -\d+(?:,(\d+))? \+\d+(?:,(\d+))? @@", lines[i])
        if match:
            old, new = int(match.group(1) or 1), int(match.group(2) or 1)
            j = i + 1
            seen_old = seen_new = 0
            while j < len(lines) and not lines[j].startswith(("@@", "diff ")):
                tag = lines[j][:1]
                seen_old += tag in " -"
                seen_new += tag in " +"
                j += 1
            assert (seen_old, seen_new) == (old, new), lines[i]
            hunks += 1
            i = j
        else:
            i += 1
    assert hunks == 3


def test_gamepad_stacks_doc_lists_both_stacks():
    doc = (ROOT / "docs/GAMEPAD-STACKS.md").read_text()
    for needle in ("OPENMBOT_GAMEPAD_STACK", "Apache-2.0", "BlueKitchen", "Bluepad32", "Bluedroid"):
        assert needle in doc, needle
