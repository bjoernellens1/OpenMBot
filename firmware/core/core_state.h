/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "mbuild.h"

typedef struct {
    int32_t wire_value;
    float angle_rad;
    int64_t receipt_us;
    uint32_t sequence;
    mbuild_result_t result;
} core_sample_t;

void openmbot_core_snapshot(mbuild_sensor_t first, size_t count, core_sample_t *output);
bool openmbot_core_sample_current(mbuild_sensor_t sensor, const core_sample_t *sample, int64_t now_us);
