/* SPDX-License-Identifier: MIT */
// Power manager (docs/POWER.md): a low-priority task samples power inputs every 100 ms,
// calls power_policy_step() and applies the decision (frequency scaling / light sleep,
// the STANDBY level flag, or deep sleep). Pure decision logic lives in power_policy.h.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "power_policy.h"

// Runtime-configurable thresholds (native_core.power_config(**kwargs)).
typedef enum {
    POWER_CFG_IDLE_AFTER_MS = 0,
    POWER_CFG_STANDBY_AFTER_MS,
    POWER_CFG_DEEP_AFTER_MS,        // 0 disables deep sleep
    POWER_CFG_DEEP_NO_WIFI_AFTER_MS,
    POWER_CFG_CHECKIN_INTERVAL_S,
    POWER_CFG_LOW_BATTERY_CHECKIN_S,
    POWER_CFG_LOW_BATTERY_PERCENT,
    POWER_CFG_COUNT,
} power_config_key_t;

// Creates the power manager task (static 3 KiB stack, CPU0, priority 2). Call once from app_main.
void openmbot_power_start(void);

// Applied level: IDLE/STANDBY enable dynamic frequency scaling and light sleep (see power_apply_pm
// in power.c); STANDBY is also readable here so drivers may slow down later.
power_level_t openmbot_power_level(void);

// Host asks to stay awake: a hard hold until `seconds` from now have passed.
void openmbot_power_keep_awake(uint32_t seconds);

// Set when the last boot woke from the RTC timer; the check-in task (separate assignment)
// consumes and clears it.
bool openmbot_power_checkin_pending(void);
void openmbot_power_checkin_done(void);

// esp_sleep_get_wakeup_cause() of the boot that started the manager.
uint32_t openmbot_power_wake_cause(void);
// Deep sleep cycles entered; survives deep sleep through RTC memory.
uint32_t openmbot_power_deep_sleep_count(void);
// Monotonic ms since boot when the level last changed.
uint32_t openmbot_power_last_change_ms(void);
// True when CONFIG_PM_ENABLE is on and esp_pm_configure() succeeded.
bool openmbot_power_pm_enabled(void);

// Runtime configuration: snapshot for display, or set one key (false on a bad key).
void openmbot_power_config_get(power_config_t *out);
bool openmbot_power_config_set(power_config_key_t key, uint32_t value);

// Ceiling of the dynamic frequency scaling (80, 160 or 240 MHz; default 240). Applied by the power task on its
// next 100 ms pass. False for any other value (peripheral power API, docs/POWER.md).
bool openmbot_power_set_cpu_max(uint32_t mhz);
uint32_t openmbot_power_cpu_max(void);
