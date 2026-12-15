// OpenMBot Core UART0 light-sleep hold policy: pure decision logic (no ESP-IDF calls), host-testable.
// Automatic light sleep stops the APB clock that clocks UART0 (the CH340 USB Link / REPL), which corrupts TX
// bytes mid-character and loses RX bytes. uart0_pm.c holds ESP_PM_NO_LIGHT_SLEEP whenever this returns true.
// Design: docs/POWER.md "USB and light sleep".
#pragma once

#include <stdbool.h>
#include <stdint.h>

enum {
    UART0_PM_BOOT_HOLD_MS = 30000,  // after boot: a host that opened the port (and reset the board) can connect
    UART0_PM_RX_HOLD_MS = 30000,    // after any UART0 RX byte (renewed by every byte)
    UART0_PM_TX_HOLD_MS = 50,       // after a TX write: the 128-byte FIFO drains in 11 ms at 115200 baud
};

typedef struct {
    uint32_t uptime_ms;         // ms since boot
    uint32_t rx_age_ms;         // since the last UART0 RX byte; UINT32_MAX = never
    uint32_t tx_age_ms;         // since the end of the last UART0 TX write; UINT32_MAX = never
    bool maintenance;           // Link MAINTENANCE (raw REPL) session: held for its whole length
    uint32_t usb_frame_age_ms;  // since the last CRC-valid USB Link frame; UINT32_MAX = never
} uart0_pm_inputs_t;

// True while light sleep must stay off to keep UART0 intact.
bool uart0_pm_hold(const uart0_pm_inputs_t *inputs);

// Maintenance inactivity timeout: seconds left before the auto-exit. The idle time is counted from the most
// recent of the last UART0 RX byte and the last REPL output (timestamps are low-32-bit microseconds; wrap-safe).
// Returns 0 when limit_s has elapsed without either.
uint32_t uart0_pm_maint_remaining_s(uint32_t now_us, uint32_t last_rx_us, uint32_t last_tx_us, uint32_t limit_s);
