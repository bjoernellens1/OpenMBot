#include "uart0_pm_logic.h"

bool uart0_pm_hold(const uart0_pm_inputs_t *in) {
    return in->maintenance
        || in->uptime_ms < UART0_PM_BOOT_HOLD_MS
        || in->rx_age_ms < UART0_PM_RX_HOLD_MS  // UINT32_MAX (never) compares false
        || in->tx_age_ms < UART0_PM_TX_HOLD_MS
        || in->usb_frame_age_ms < UART0_PM_RX_HOLD_MS;
}
