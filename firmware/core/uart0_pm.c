/* SPDX-License-Identifier: MIT */
// Keeps UART0 intact under automatic light sleep: a lock while TX/REPL/RX activity is possible plus a UART wake
// source so the first byte of a host wakes the chip (that byte may be lost; the host tools send a preamble and retry).

#include "uart0_pm.h"

#include <stdint.h>

#include "sdkconfig.h"
#include "uart0_pm_logic.h"

#ifdef CONFIG_PM_ENABLE
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_pm.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "native_link.h"

enum { WAKE_EDGES = 3 };  // rising edges on RXD that wake the chip (one character is enough at 115200)

static esp_pm_lock_handle_t lock;
static bool held;
static DRAM_ATTR portMUX_TYPE guard = portMUX_INITIALIZER_UNLOCKED;
static volatile int64_t last_tx_us;  // 0 = never

static uint32_t age_ms(int64_t now_us, int64_t then_us) {
    return then_us == 0 ? UINT32_MAX : (uint32_t)((now_us - then_us) / 1000);
}

static void set_held(bool want) {
    if (lock == NULL) {
        return;
    }
    portENTER_CRITICAL(&guard);
    if (want && !held) {
        esp_pm_lock_acquire(lock);
        held = true;
    } else if (!want && held) {
        esp_pm_lock_release(lock);
        held = false;
    }
    portEXIT_CRITICAL(&guard);
}

void openmbot_uart0_pm_init(void) {
    if (lock == NULL && esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "uart0", &lock) != ESP_OK) {
        lock = NULL;
        return;
    }
    uart_set_wakeup_threshold(UART_NUM_0, WAKE_EDGES);
    esp_sleep_enable_uart_wakeup(UART_NUM_0);
    set_held(true);  // boot window; the Link task releases it when the policy allows
}

void openmbot_uart0_pm_tx(void) {
    last_tx_us = esp_timer_get_time();
    set_held(true);
}

void openmbot_uart0_pm_service(void) {
    const int64_t now_us = esp_timer_get_time();
    uart0_pm_inputs_t in = {
        .uptime_ms = (uint32_t)(now_us / 1000),
        .rx_age_ms = openmbot_link_rx_age_ms(),
        .tx_age_ms = age_ms(now_us, last_tx_us),
        .maintenance = openmbot_link_maintenance,
        .usb_frame_age_ms = openmbot_link_usb_frame_age_ms(),
    };
    set_held(uart0_pm_hold(&in));
}
#else
void openmbot_uart0_pm_init(void) {}
void openmbot_uart0_pm_tx(void) {}
void openmbot_uart0_pm_service(void) {}
#endif
