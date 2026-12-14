# Gamepad Bluetooth stacks: Bluedroid and Bluepad32 + BTstack

The DualShock 4 driver has two interchangeable host stacks behind the same `drivers/gamepad.h` API
(`native_core.c` does not know which one is built) and the same pure logic in
`drivers/gamepad_logic.h` (stick mapping, arm/disarm state machine, lease and staleness rules).
[GAMEPAD.md](GAMEPAD.md) describes the controls and safety model, which are identical for both.

| | Bluedroid (default) | Bluepad32 + BTstack |
|---|---|---|
| Source | `drivers/gamepad_bluedroid.c` + `drivers/ds4_report.h` | `drivers/gamepad.c` |
| Select | `OPENMBOT_GAMEPAD=1` (`OPENMBOT_GAMEPAD_STACK=bluedroid` or unset) | `OPENMBOT_GAMEPAD=1 OPENMBOT_GAMEPAD_STACK=bluepad32` |
| MicroPython patch | `micropython-v1.29.0-bluedroid.patch` (after wifi-link) | `micropython-v1.29.0-gamepad.patch` (after wifi-link), apply one of the two |
| Extra inputs | none (ESP-IDF component `bt`) | `OPENMBOT_BLUEPAD32_DIR`, `OPENMBOT_GAMEPAD_COMPONENTS` |

## Comparison

Build numbers are ESP-IDF 5.5.6, MicroPython v1.29.0 with the qemu-core, native-link, motion-reset and
wifi-link patches, `ESP32_GENERIC` `SPIRAM`, physical profile with Link TCP, built from the same worktree
(`xtensa-esp32-elf-size` and `esp_idf_size` on the `.elf`/`.map`). The no-gamepad column is the same
profile built without `OPENMBOT_GAMEPAD`.

| | No gamepad | Bluedroid | Bluepad32 + BTstack |
|---|---|---|---|
| Licence of the stack | n/a | Apache-2.0 (ESP-IDF `bt`), ships in the normal image | BTstack: BlueKitchen licence, personal and non-commercial use only; Bluepad32 Apache-2.0; opt-in add-on, not redistributable in the default image |
| App image `micropython.bin` | 1,312,016 B | 1,690,128 B (+378,112) | 1,685,696 B (+373,680) |
| Free in the 3 MiB OTA slot | 1,833,712 B | 1,455,600 B | 1,460,032 B |
| Static DRAM | 93,824 B (.data 16,808 + .bss 77,016) | 116,688 B (.data 23,480 + .bss 93,208) | 120,712 B (.data 23,880 + .bss 96,832) |
| Static DRAM left (tool figure) | 86,912 B | 7,892 B | 3,868 B |
| Static IRAM | 83,703 B | 111,439 B (19,633 left) | 124,475 B (6,597 left) |
| Flash used by code and rodata | 1,211,256 B | 1,554,960 B | 1,537,092 B |
| Heap at boot with gamepad mode on / off | to be measured on the robot | to be measured on the robot | to be measured on the robot |
| Controllers | n/a | DualShock 4 only (parser written for it); any other HID pad would need its own report parser | DS4 qualified; Bluepad32 parses many Classic and BLE pads (not tested here) |
| Bluetooth mode | n/a | BR/EDR controller only (`CONFIG_BTDM_CTRL_MODE_BR_EDR_ONLY`), BLE off | Classic + LE controller through VHCI (`BTDM`) |
| Bonding | Bluedroid bond database in NVS | BTstack link keys + Bluepad32 allow-list in NVS | same NVS |
| Wi-Fi coexistence | n/a | software coexistence (`CONFIG_ESP_COEX_SW_COEXIST_ENABLE`), same `esp_coex_preference_set` policy; the closed controller is the same one | same |
| Maintenance | n/a | only ESP-IDF updates and the two small files here; HID host API is public and stable across 5.x | tracks BTstack + Bluepad32 submodules, a patched HCI config component (`firmware/core/gamepad/btstack_config`), a pinned external checkout |

Reading the table: the images are within 1 % of each other. Bluedroid spends 4 KB more flash but 4 KB less
static DRAM and 13 KB less static IRAM than the BTstack build, and the Classic-only controller is what makes the
difference (the BTstack build links the dual-mode controller). Both builds lose most of the DRAM the
no-gamepad build had left, because the Bluetooth controller reserves its blocks at link time; the heap that
Wi-Fi and lwIP actually have is the number that matters and is not measured yet. The "tool figure" row
reports what `esp_idf_size` sees as the remaining static region, not free heap.

Bluedroid-specific costs that are not in the static numbers: Bluedroid allocates its stack buffers and the
BTC/BTU tasks from the heap when gamepad mode is turned on (and frees them again when it is turned off, which the
BTstack build cannot do because the ESP VHCI transport keeps the controller memory), so Wi-Fi gets the heap back with
the mode off. The Bluedroid image also sets `CONFIG_BT_BLE_ENABLED=n`; enabling `CONFIG_BT_ALLOCATION_FROM_SPIRAM_FIRST`
would move that heap use into PSRAM at the cost of Bluetooth task latency and is deliberately left off until
measured.

## What differs in behaviour

| | Bluedroid | Bluepad32 |
|---|---|---|
| Pairing | inquiry (`esp_bt_gap_start_discovery`, 12.8 s cycles for 60 s) filtered on the gamepad/joystick class of device, then `esp_bt_hid_host_connect`; SSP just works (IO capability none) and legacy PIN `0000`, both answered only inside the pairing window | BTstack inquiry through Bluepad32's autoconnect |
| Reconnect (PS button) | the stored controller is registered with the HID host (`esp_bt_hid_host_set_info`) after power on; the controller pages us and opens PSM 17/19 | BTstack accepts the allow-listed address |
| Page scan | Bluedroid defaults, 1.28 s interval and 11.25 ms window, the same ~1 % duty | set explicitly (same values) |
| Sniff mode | not requested by the driver (no public Bluedroid call); `gamepad_sniff` and the Wi-Fi preference follow whatever the stack and controller negotiate (`ESP_BT_GAP_MODE_CHG_EVT`) | requested with `gap_sniff_mode_enter` (10-15 ms) |
| Report rate | output report 0x11 byte 1 `0xC0 \| 10` (100 Hz) sent with every lightbar update, shared `GP_DS4_POLL_MS` | same, sent after each Bluepad32 output |
| Full reports | output report 0x11 plus a GET_REPORT feature 0x02 after connecting (controllers send the simple report 0x01 until then; the parser accepts both) | Bluepad32 handles it |
| Task layout | one `core_gamepad` task (4 KB) owns radio policy and the watchdog; Bluedroid's BTC task runs the report callback | BTstack run loop task (8 KB) |

Both drivers keep the rules that matter for safety unchanged: bonded-only reconnects, L1+R1 held for a second
with centred sticks to arm, circle or PS disarms, 250 ms staleness disarms, 300 ms motion lease renewed per
report, disconnect releases the lease, Bluetooth fully powered off unless gamepad mode is on, at most 60 s
of inquiry per pairing window, 10 min idle returns the radio to Wi-Fi.

## What is verified and what needs hardware

Verified on the host (`tests/test_gamepad_bluedroid.py`, `tests/test_gamepad.py`):

- report 0x11 and 0x01 parsing against golden bytes and an independent Python encoder, output report CRC;
- the input report path takes no allocation, log or blocking primitive; the lease, staleness and arm rules are
  the ones in `gamepad_logic.h` (no private copies);
- the radio policy (inquiry only in the pairing branch, page scan only when bonded, off when connected),
  power-off sequence and persisted default-off mode, by static checks of the source;
- the bluedroid patch applies on a pristine MicroPython v1.29.0 tree after qemu-core, native-link, motion-reset
  and wifi-link, and both stacks build (sizes above).

Needs the robot and a real DS4 (not done):

- pairing a real DS4 through the inquiry path and the `0000`/SSP handling, and PS-button reconnect (this is where
  Bluedroid differs most from BTstack: the HID host must know the bonded address before the controller connects);
- whether the DS4 switches to report 0x11 after the first output report plus feature report 0x02;
- stick-to-lease latency and `gamepad_drops`, `gamepad_report_hz`, Wi-Fi ping and Link TCP drive success with the pad
  absent, idle and driving (the measurement list in [GAMEPAD.md](GAMEPAD.md)), compared against the Bluepad32 build;
- heap at boot with the mode on and off, and that tearing the stack down and up repeatedly does not leak;
- sniff behaviour (negotiated by the controller here, requested by the BTstack build).

Without a controller, `scripts/fake_ds4.py` emulates one from this PC's BlueZ adapter (see its docstring): the report
codec and SDP record are checked by `--selftest` and the report stream by `--dry-run`, which need no privileges.
Serving the emulated controller needs root, `bluetoothd --noplugin=input` (BlueZ's HID host holds PSM 17/19; with it
running `RegisterProfile` fails with "UUID already registered", which was confirmed on this PC) and
`btmgmt class 5 8` so the robot's gamepad-class filter accepts it. It was not run against the robot.

## Decision

Bluedroid keeps the safety rules and costs about the same flash and less static RAM, and it removes the
non-commercial dependency, so it is the default and the only stack that can ship in the normal image. Switch the
robot over once the hardware items above pass; until then the Bluepad32 build stays available for comparison and
as the fallback if a real DS4 does not pair through Bluedroid.
