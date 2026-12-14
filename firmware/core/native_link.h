/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sdkconfig.h"

extern volatile bool openmbot_link_maintenance;

typedef struct {
    uint32_t rx_high_water;
    uint32_t rx_drops;
    uint32_t tx_drops;
    #if OPENMBOT_SIM_STANDBY
    uint32_t standby_call_us;
    int32_t standby_result;
    uint8_t standby_wake;
    bool standby_disarmed;
    bool startup_disarmed;
    #endif
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    uint32_t dispatches;
    uint32_t max_dispatch_us;
    uint64_t dispatch_us;
    #endif
} openmbot_link_health_t;

void openmbot_link_start(void);
void openmbot_link_set_gc_free(size_t bytes);
void openmbot_link_receive_isr(const uint8_t *bytes, size_t length);
openmbot_link_health_t openmbot_link_health(void);

// The ESP32 port provides a nonblocking, all-or-none write into the UART FIFO.
bool openmbot_link_uart_write(const uint8_t *bytes, size_t length);
