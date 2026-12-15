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

// Quad colour sensor LEDs (drivers/color_light.h): brightness 0..100 %, colour triple, auto caps. The periph task
// applies them (changes wake it); all calls are short critical sections.
typedef struct {
    uint8_t user_pct, effective_pct, applied_pct;
    bool autom;
    uint8_t r, g, b;
} openmbot_color_light_state_t;
void openmbot_color_light_set_brightness(int pct, bool autom);  // pct < 0 keeps it, autom switches the caps
void openmbot_color_light_set_rgb(uint8_t r, uint8_t g, uint8_t b);
void openmbot_color_light_set_off_value(uint8_t value);
void openmbot_color_light_note_consumer(void);  // color_sensor() was read: lights follow
openmbot_color_light_state_t openmbot_color_light_state(void);
// Last frame bytes sent by the brightness path (probe output); returns the length.
size_t openmbot_color_light_last_frame(uint8_t *out, size_t capacity);
