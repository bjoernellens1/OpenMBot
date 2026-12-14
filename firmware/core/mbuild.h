/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "sdkconfig.h"

typedef enum {
    MBUILD_BATTERY,
    MBUILD_LEFT_ENCODER,
    MBUILD_RIGHT_ENCODER,
    MBUILD_SONAR,
    MBUILD_SENSOR_COUNT,
} mbuild_sensor_t;

typedef enum {
    MBUILD_MISSED,
    MBUILD_NO_ECHO,
    MBUILD_SAMPLE,
} mbuild_result_t;

typedef struct {
    int64_t receipt_us;
    int32_t wire_value;
    float angle_rad;
    unsigned examined;
    size_t max_rx_buffered;
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    uint32_t uart_read_wait_us;
    bool partial_frame;
    #endif
} mbuild_reply_t;

enum { MBUILD_RX_CAPACITY = 256 };

esp_err_t mbuild_init(void);
mbuild_result_t mbuild_read(mbuild_sensor_t sensor, int64_t deadline_us, mbuild_reply_t *reply);
