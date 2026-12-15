/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "control_logic.h"

/* Named, range-checked access to the control parameters (docs/CONTROL.md "Parameters"). The table maps
 * MAVLink PARAM ids (<= 16 characters) onto ctl_params_t fields; NVS persistence is control_nvs.c.
 * Reads are lock-free word copies (a float is written atomically); motion.c applies a new set only while
 * disarmed. Pure C, host-compiled by the tests. */

#define CTL_PARAM_COUNT 28
// Read-only live values after the settable table (PARAM_REQUEST_READ polls them at a few Hz).
#define CTL_LIVE_COUNT 8

typedef struct {
    char name[17];
    float min, max;
} ctl_param_info_t;

// Current parameter set (defaults until loaded from NVS or set).
const ctl_params_t *openmbot_control_params(void);
// Index of a settable or live parameter by id, -1 when unknown.
int openmbot_control_param_index(const char *name);
unsigned openmbot_control_param_total(void);  // settable + live
bool openmbot_control_param_name(unsigned index, char name[17]);
// Settable value or live value by index; false when out of range.
bool openmbot_control_param_get(unsigned index, float *value);
// Validate and store a settable value; false for a read-only, unknown or out-of-range value (no change).
bool openmbot_control_param_set(unsigned index, float value);
void openmbot_control_params_reset(void);

// Live values published by motion.c each tick (names CTL_V_L .. CTL_STATE).
typedef struct {
    float v_left, v_right, v_wheel, w_wheel, v_prof, w_prof, tip_scale, state;
} ctl_live_t;
void openmbot_control_live_set(const ctl_live_t *live);

// NVS persistence (control_nvs.c; stubbed by the host tests): load at boot, save on request.
bool openmbot_control_params_load(void);
bool openmbot_control_params_save(void);
