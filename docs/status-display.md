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

## Scheduling

One `_thread` (8 KiB stack) wakes every 500 ms, reads read-only state and flushes 32 KiB only when the shown state changed (about 15 ms at 20 MHz). It does not touch motion or Link objects, so maintenance handover and the REPL are unaffected. `main_wifi.py` passes in its WLAN object (the display never constructs it) and starts the thread before Wi-Fi joins. `status_display.stop()` ends it; a soft reset ends it too.

## State source

`native_core.status()` (new, read-only) returns `motion_owner` (0 none, 1 USB Link, 2 Python, 3 TCP Link), `driving`, `maintenance`, `stop_reason` (`motion_stop_t`), `usb_frame_age_ms` (None until a valid USB frame; USB has no close event, so it is shown active for 3 s after the last frame), `tcp_open`, `tcp_armed`. Motion values are copied under the motion lock; the TCP flags are single-byte unlocked reads for display only.

## Preview

`python scripts/render_status_preview.py` writes one PNG per state using the real layout code and a framebuf stand-in; glyphs come from a MicroPython source tree (`--mpy-source`), otherwise text is drawn as blocks.
