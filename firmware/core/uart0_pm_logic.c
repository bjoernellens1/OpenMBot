#include "uart0_pm_logic.h"

bool uart0_pm_hold(const uart0_pm_inputs_t *in) {
    return in->maintenance
        || in->uptime_ms < UART0_PM_BOOT_HOLD_MS
        || in->rx_age_ms < UART0_PM_RX_HOLD_MS  // UINT32_MAX (never) compares false
        || in->tx_age_ms < UART0_PM_TX_HOLD_MS
        || in->usb_frame_age_ms < UART0_PM_RX_HOLD_MS;
}

uint32_t uart0_pm_maint_remaining_s(uint32_t now_us, uint32_t last_rx_us, uint32_t last_tx_us, uint32_t limit_s) {
    uint32_t rx_age = now_us - last_rx_us;
    uint32_t tx_age = now_us - last_tx_us;
    uint32_t idle_s = (rx_age < tx_age ? rx_age : tx_age) / 1000000u;
    return idle_s >= limit_s ? 0 : limit_s - idle_s;
}
