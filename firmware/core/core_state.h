/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "mbuild.h"

typedef struct {
    int32_t wire_value;
    float angle_rad;
    int64_t receipt_us;   // when the reply bytes were read (freshness, estimation pairing)
    int64_t stamp_us;     // acquisition time on the device clock (docs/TIMING.md)
    uint32_t rtt_us;      // request -> first reply byte, the +-rtt/2 error bound (0 for pushes)
    uint32_t sequence;
    mbuild_result_t result;
} core_sample_t;

void openmbot_core_snapshot(mbuild_sensor_t first, size_t count, core_sample_t *output);
bool openmbot_core_sample_current(mbuild_sensor_t sensor, const core_sample_t *sample, int64_t now_us);
