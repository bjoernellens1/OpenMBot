/* SPDX-License-Identifier: MIT */
#pragma once

#include <stddef.h>
#include "esp_err.h"

typedef struct {
    size_t psram_bytes;
    size_t high_bytes;
    size_t free_bytes;
    size_t free_after;
    size_t window_bytes;
    unsigned banks;
    esp_err_t result;
} openmbot_himem_report_t;

openmbot_himem_report_t openmbot_himem_probe(void);
