/* SPDX-License-Identifier: MIT */
// Per-peripheral on / off / auto power control (docs/POWER.md "Peripheral power"). hw_logic.h holds the pure
// policy; this task applies it: auto follows the power manager's level, explicit modes override it.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hw_logic.h"

typedef struct {
    periph_mode_t mode[PERIPH_COUNT];
    periph_state_t want[PERIPH_COUNT];    // what was last applied
    periph_state_t actual[PERIPH_COUNT];  // read back from the hardware or its owner
    uint16_t cpu_mhz;                     // current CPU frequency
    uint16_t cpu_max_mhz;                 // configured ceiling
    bool estimator_paused;
} peripherals_snapshot_t;

void openmbot_peripherals_start(void);
// Wakes the peripheral task now (it also runs the chassis-rail sample, chassis_sense.c).
void openmbot_peripherals_wake(void);
peripherals_snapshot_t openmbot_peripherals_snapshot(void);

typedef enum {
    PERIPH_SET_OK = 0,
    PERIPH_SET_BAD_ID = -1,
    PERIPH_SET_BAD_VALUE = -2,
    PERIPH_SET_NEEDS_FORCE = -3,  // IMU off while the estimator is not explicitly paused
} periph_set_result_t;

// mode AUTO / ON / OFF. `value` is the CPU ceiling in MHz (80/160/240) for PERIPH_CPU, ignored otherwise.
// `force` = true confirms that the estimator is paused (needed for imu off; it is cleared again by on / auto).
periph_set_result_t openmbot_peripheral_set(periph_id_t id, periph_mode_t mode, uint32_t value, bool force);
// Peripherals owned by MicroPython report their real state here (the LCD panel, status_display.py).
void openmbot_peripheral_report(periph_id_t id, periph_state_t state);
// lcd_panel: true = awake wanted, polled by status_display.py.
bool openmbot_lcd_panel_awake_wanted(void);
// The sonar poll is stopped while sonar is off (read by the acquisition task).
bool openmbot_sonar_polling_enabled(void);
