#pragma once
typedef enum { ESP_RST_TASK_WDT, ESP_RST_INT_WDT } esp_reset_reason_t;
static inline esp_reset_reason_t esp_reset_reason(void) { return 0; }
static inline void esp_restart(void) {}
