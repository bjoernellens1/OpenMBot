# CyberPi status display

`firmware/core/status_display.py` draws robot state on the CyberPi 128x128 LCD: a banner with the mode (MAINT blue, DRIVE green, ARMED amber, FAULT red with stop reason, STOP/IDLE grey), Wi-Fi (last octet), TCP and USB Link indicators, battery percent and mean wheel speed (rad/s, uncalibrated) or encoder freshness. It shows no SSID, password or key.

## Hardware facts and provenance

ST7789 controller, RGB565, 20 MHz SPI mode 0. MOSI GPIO2, SCLK GPIO4, CS GPIO12 (MISO parked on GPIO26, because the SPI default GPIO19 is the I2C SDA line). D/C, RESET and backlight are outputs P1_4, P1_5, P1_7 of the AW9523B expander at I2C 0x58 (SCL GPIO18, SDA GPIO19); the backlight is on/off only. Init: hardware reset pulse, SWRESET, SLPOUT, COLMOD 0x05, MADCTL 0xA8 (BGR, MV, MY), INVOFF, DISPON; window offset (3, 2). These are facts, not code, taken from the owner's private hardware notes (verified on a physical unit, 2026-08-23) and cross-checked against the public Makeblock CyberPi Arduino library's pin table (library not copied; registers are the standard ST7789 and AW9523B datasheet commands). Rocky and openbricks were not consulted for the display. No GPIO overlaps Core's UART0 (GPIO1/3) or UART2 (GPIO15/21).

## Scheduling

One `_thread` (8 KiB stack) wakes every 500 ms, reads read-only state and flushes 32 KiB only when the shown state changed (about 15 ms at 20 MHz). It does not touch motion or Link objects, so maintenance handover and the REPL are unaffected. `main_wifi.py` passes in its WLAN object (the display never constructs it) and starts the thread before Wi-Fi joins. `status_display.stop()` ends it; a soft reset ends it too.

## State source

`native_core.status()` (new, read-only) returns `motion_owner` (0 none, 1 USB Link, 2 Python, 3 TCP Link), `driving`, `maintenance`, `stop_reason` (`motion_stop_t`), `usb_frame_age_ms` (None until a valid USB frame; USB has no close event, so it is shown active for 3 s after the last frame), `tcp_open`, `tcp_armed`. Motion values are copied under the motion lock; the TCP flags are single-byte unlocked reads for display only.

## Preview

`python scripts/render_status_preview.py` writes one PNG per state using the real layout code and a framebuf stand-in; glyphs come from a MicroPython source tree (`--mpy-source`), otherwise text is drawn as blocks.
