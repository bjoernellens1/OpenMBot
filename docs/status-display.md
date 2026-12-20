# CyberPi status display

`firmware/core/status_display.py` draws robot state on the CyberPi 128x128 LCD: a banner with the mode (MAINT blue, DRIVE green, ARMED amber, FAULT red with stop reason, STOP/IDLE grey), Wi-Fi (last octet), TCP and USB Link indicators, battery percent and mean wheel speed (rad/s, uncalibrated) or encoder freshness. It shows no SSID, password or key.

## Hardware facts and provenance

ST7789 controller, RGB565, 20 MHz SPI mode 0. MOSI GPIO2, SCLK GPIO4, CS GPIO12 (MISO parked on GPIO26, because the SPI default GPIO19 is the I2C SDA line). D/C, RESET and backlight are outputs P1_4, P1_5, P1_7 of the AW9523B expander at I2C 0x58 (SCL GPIO18, SDA GPIO19); the backlight is on/off only. Init: hardware reset pulse, SWRESET, SLPOUT, COLMOD 0x05, MADCTL 0xA8 (BGR, MV, MY), INVOFF, DISPON; window offset (3, 2). These are facts, not code, taken from the owner's private hardware notes (verified on a physical unit, 2026-08-23) and cross-checked against the public Makeblock CyberPi Arduino library's pin table (library not copied; registers are the standard ST7789 and AW9523B datasheet commands). Rocky and openbricks were not consulted for the display. No GPIO overlaps Core's UART0 (GPIO1/3) or UART2 (GPIO15/21).

## LED bar

The 5 CyberPi LEDs mirror the mode. The bar is two AW9523B chips (facts from the owner's private hardware notes, verified by a white walk over LED1..5): 0x5B selects the die (GPIO push-pull outputs, a LOW channel lights it) and 0x58 is the constant-current rail (LED mode). Sink channels, R/G/B: LED1 9/10/11, LED2 12/0/1, LED3 2/3/4, LED4 5/6/7, LED5 13/14/15 (channel n is P0_n below 8, else P1_(n-8); channel 8 unused). `Leds` shares the LCD's I2C bus and uses read-modify-write only: the rail's LCD pins (channels 12, 13, 15 = D/C, RESET, backlight) are never reconfigured or written; the rail's other channels (0-11, 14) go to LED mode with DIM 0xFF. There is no usable brightness control on this arrangement, so colours are on/off per primary.

| Mode | LEDs |
|---|---|
| DRIVE | all 5 green |
| ARMED | all 5 amber (R+G) |
| FAULT | all 5 red |
| MAINT | all 5 blue |
| STOP / IDLE | LED3 only, white |
| chassis off + USB charging | LED3 slow green pulse (4 s), docs/POWER.md "Power state" |
| battery low (< 3.6 V) | LED5 amber blink 1 Hz on the ready/network rows |
| battery critical (< 3.4 V, not charging) | whole bar red blink 1 Hz |

Writes happen only when the mode changes; `stop()` turns every die off. Known open point (needs a robot test): which rail channels feed which LED is undocumented, so a LED whose rail channel is one of the LCD-reserved ones (12, 13, 15) may stay dark, for example LED5. Lighting several dies at once can show a weak glow on a neighbour (crosstalk); there is no Wi-Fi or battery per-LED indication for that reason.

## Scheduling & low-latency partial updates

One `_thread` (8 KiB stack) reads debounced 8-button edges (`native_core.buttons()`, `< 5 µs` spinlock read of the 25 Hz CPU1 task, zero I2C traffic from Python) adaptively at 10 Hz when idle and 20 Hz when the menu or live steering is active, while keeping idle telemetry collection (`collect()`) at 2 Hz (5 Hz on live sensor views) and LEDs at 10 Hz. `Canvas` uses native C `framebuf.text()` for 1x text and tracks changed vertical strips (`dirty_band()`), flushing only the modified horizontal band over SPI (`Lcd.flush_band()`, zero-copy `memoryview` slice) so menu cursor moves and event toasts transfer ~3–7x fewer bytes (~2–4 ms vs ~15 ms). `main_wifi.py` passes in its WLAN object and starts the thread before Wi-Fi joins. `status_display.stop()` ends it; a soft reset ends it too.

## On-device retro menus, all 8 buttons & event toasts

`firmware/core/device_menu.py` (install as `/device_menu.py` beside `/status_display.py`) adds a Mistral-inspired retro pixel-art menu system, real-time event toast overlays (faults, `H0.4` virtual bumper contacts, gamepad/Wi-Fi/battery transitions, 12-entry history), and dead-man safe joystick steering using all 8 CyberPi physical buttons on AW9523B `0x58` (`P0_0..P0_6` = Left/Up/Right/Middle/Down/B/A, `P1_0` = Home):

- **Home**: open/close menu, back/safe exit; hold 1.4 s = immediate E-stop (when armed/driving) or quick Power menu.
- **Joystick Up/Down/Left/Right/Middle**: scroll menus (with repeat), adjust inline settings, steer robot in `DRIVE -> STEER` (`MID` arms/stops, releasing stick immediately sends zero twist, 250 ms lease, refuses hijack if Link/Gamepad owns motion), or cycle Status ↔ Sensors ↔ Events when the menu is closed.
- **A / B**: Confirm / Back inside menus; `A` cycles speed cap (`25/50/75%`) and `B` stops & disarms in Steer mode. While the menu is open, `native_core.panel_menu_active(True)` pauses raw A/B gamepad panel shortcuts so menu actions never accidentally toggle Bluetooth; closing the menu restores all `docs/GAMEPAD.md` A/B shortcuts intact.
- **Menus**: `DRIVE` (Steer, Operating Mode, Speed Cap, Stop All), `GAMEPAD` (Pair PS, BT Radio, Pad Info, LED Brightness), `TEST` (Run POST, POST Motor toggle, Sonar Live, IMU & Virtual Bumper, Audio Ping + Mic, LED Walk), `DEBUG` (Sys Info, Event Log, Debug Mode, Bus Re-Enum, Ack Errors), and `POWER` (Standby, Restart, Full Reset with 2-step confirm; Factory Config & Wipe Wi-Fi with 1.5 s hold-A confirm).

## State source

`native_core.status()` (read-only) returns `motion_owner` (0 none, 1 USB Link, 2 Python, 3 TCP Link), `driving`, `maintenance`, `stop_reason` (`motion_stop_t`), `usb_frame_age_ms` (None until a valid USB frame; USB has no close event, so it is shown active for 3 s after the last frame), `tcp_open`, `tcp_armed`. Motion values are copied under the motion lock; the TCP flags are single-byte unlocked reads for display only. `native_core.buttons()` returns `(held, pressed_edges, released_edges)` as 8-bit `BOARD_BTN_*` masks.

## Preview

`python scripts/render_status_preview.py` writes one PNG per status state (and `render_menu_previews()` renders the retro menus, steer HUD, diagnostics, confirmation dialog and event toast) using the real layout code and a framebuf stand-in; glyphs come from a MicroPython source tree (`--mpy-source`), otherwise text is drawn as blocks.
