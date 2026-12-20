#pragma once
#include "esp_timer.h"
static inline esp_err_t esp_task_wdt_add(void *h) { (void)h; return 0; }
static inline esp_err_t esp_task_wdt_reset(void) { return 0; }
