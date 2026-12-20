/* SPDX-License-Identifier: MIT */
/* ESP-IDF PSRAM-backed Virtual Bumper (H0.4) service header.
 *
 * Opt-in via OPENMBOT_IMPACT_H0=1. Strictly advisory sensing; never alters motor
 * commands, motion leases, or disarmed recovery safeguards.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "py/obj.h"
#include "virtual_bumper_logic.h"

void openmbot_virtual_bumper_start(void);
bool openmbot_virtual_bumper_step(uint64_t time_us, const impact_h0_sample_t *sample,
                                  virtual_bumper_event_t *out_event);

extern const mp_obj_fun_builtin_fixed_t openmbot_virtual_bumper_obj;
