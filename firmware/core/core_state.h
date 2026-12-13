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

enum { CORE_UNAVAILABLE, CORE_FRESH, CORE_STALE, CORE_NO_ECHO };
typedef struct {
    uint64_t time_us;
    uint32_t sequences[MBUILD_SENSOR_COUNT];
    int32_t values[MBUILD_SENSOR_COUNT];
    uint16_t ages_ms[MBUILD_SENSOR_COUNT];
    uint8_t status;
} core_wire_snapshot_t;

void openmbot_core_snapshot(mbuild_sensor_t first, size_t count, core_sample_t *output);
bool openmbot_core_sample_current(mbuild_sensor_t sensor, const core_sample_t *sample, int64_t now_us);
void openmbot_core_wire_snapshot(core_wire_snapshot_t *output);
