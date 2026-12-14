/* SPDX-License-Identifier: MIT */
// Continuous wheel-only odometry plus a RAM history of the estimates (docs/MAVLINK.md,
// firmware/core/README.md). The IMU gyro is not read on this build, so gyro-only and fused
// estimates are reported as unavailable instead of being faked.

#include <math.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "py/objint.h"
#include "py/runtime.h"

#include "core_state.h"
#include "estimation.h"

enum {
    POLL_MS = 10,
    MAX_PAIR_SKEW_US = 25000,
    MAX_RATE_GAP_US = 160000,
    FRESHNESS_US = 80000,
    HISTORY_RECORDS = 2048,
    HISTORY_PAGE = 8,
    STACK_BYTES = 3072,
};

// Uncalibrated nominal mBot2 geometry. The right encoder is already negated by the mBuild
// decoder, so forward motion is positive on both wheels.
#define WHEEL_RADIUS_M 0.0325f
#define HALF_TRACK_M 0.056f
#define DEG_TO_RAD 0.017453292519943295f

// 32-byte little-endian history record v1 (wheel-only estimate; gyro/fused unavailable).
typedef struct {
    uint64_t time_us;
    float x_m, y_m, yaw_rad, v_mps, w_rps;
    uint32_t flags;  // bit 0 rate valid
} history_t;
_Static_assert(sizeof(history_t) == 32, "estimation history format v1");

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static openmbot_estimation_t published;
static history_t *history;
static uint64_t history_written;
static StackType_t stack[STACK_BYTES / sizeof(StackType_t)];
static StaticTask_t task;

// Integration step shared with the host mirror (tests/test_estimation.py). Increments are
// signed wheel rotations in degrees since the previous pair; dt_us is the pair spacing.
static void integrate(openmbot_estimation_t *state, int32_t left_deg, int32_t right_deg, int64_t dt_us) {
    const float dl = (float)left_deg * DEG_TO_RAD * WHEEL_RADIUS_M;
    const float dr = (float)right_deg * DEG_TO_RAD * WHEEL_RADIUS_M;
    const float ds = 0.5f * (dl + dr);
    const float dyaw = (dr - dl) / (2.0f * HALF_TRACK_M);
    const float mid = state->yaw_rad + 0.5f * dyaw;
    state->x_m += ds * cosf(mid);
    state->y_m += ds * sinf(mid);
    state->yaw_rad += dyaw;
    state->rate_valid = dt_us > 0 && dt_us <= MAX_RATE_GAP_US;
    state->v_mps = state->rate_valid ? ds * 1e6f / (float)dt_us : 0.0f;
    state->w_rps = state->rate_valid ? dyaw * 1e6f / (float)dt_us : 0.0f;
}

static void estimate(void *arg) {
    openmbot_estimation_t next = {0};
    uint32_t sequences[2] = {0};
    int32_t last_deg[2] = {0};
    TickType_t release = xTaskGetTickCount();
    for (;;) {
        core_sample_t wheels[2];
        openmbot_core_snapshot(MBUILD_LEFT_ENCODER, 2, wheels);
        const int64_t now = esp_timer_get_time();
        bool usable = true;
        for (unsigned i = 0; i < 2; ++i) {
            usable = usable && wheels[i].sequence != sequences[i] && wheels[i].result == MBUILD_SAMPLE
                && openmbot_core_sample_current(MBUILD_LEFT_ENCODER + i, &wheels[i], now);
        }
        if (usable) {
            const int64_t left = wheels[0].receipt_us;
            const int64_t right = wheels[1].receipt_us;
            const int64_t oldest = left < right ? left : right;
            const int64_t newest = left > right ? left : right;
            if (newest - oldest <= MAX_PAIR_SKEW_US && newest > next.time_us) {
                if (next.valid) {
                    // Counters wrap modulo 2^32: unsigned subtraction keeps the signed delta.
                    integrate(&next, (int32_t)((uint32_t)wheels[0].wire_value - (uint32_t)last_deg[0]),
                        (int32_t)((uint32_t)wheels[1].wire_value - (uint32_t)last_deg[1]),
                        newest - next.time_us);
                }
                next.valid = true;
                next.time_us = newest;
                next.oldest_receipt_us = oldest;
                ++next.pairs;
                for (unsigned i = 0; i < 2; ++i) {
                    sequences[i] = wheels[i].sequence;
                    last_deg[i] = wheels[i].wire_value;
                }
                const history_t record = {
                    .time_us = (uint64_t)newest, .x_m = next.x_m, .y_m = next.y_m,
                    .yaw_rad = next.yaw_rad, .v_mps = next.v_mps, .w_rps = next.w_rps,
                    .flags = next.rate_valid,
                };
                portENTER_CRITICAL(&lock);
                published = next;
                if (history != NULL) {
                    history[history_written++ % HISTORY_RECORDS] = record;
                }
                portEXIT_CRITICAL(&lock);
            }
        }
        if (!xTaskDelayUntil(&release, pdMS_TO_TICKS(POLL_MS))) {
            release = xTaskGetTickCount();
        }
    }
}

void openmbot_estimation_start(void) {
    history = heap_caps_malloc(HISTORY_RECORDS * sizeof(history_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    xTaskCreateStaticPinnedToCore(estimate, "core_est", sizeof(stack), NULL, 4, stack, &task, 0);
}

openmbot_estimation_t openmbot_estimation_read(void) {
    portENTER_CRITICAL(&lock);
    const openmbot_estimation_t copy = published;
    portEXIT_CRITICAL(&lock);
    return copy;
}

// native_core.odometry(): None before the first pair, else a dict. Only the wheel-only
// estimate exists; gyro_only and fused are None (no IMU on this build).
static mp_obj_t read_odometry(void) {
    const openmbot_estimation_t state = openmbot_estimation_read();
    if (!state.valid) {
        return mp_const_none;
    }
    const int64_t age_us = esp_timer_get_time() - state.oldest_receipt_us;
    const bool fresh = age_us <= FRESHNESS_US;
    mp_obj_t pose[] = {
        mp_obj_new_float(state.x_m), mp_obj_new_float(state.y_m), mp_obj_new_float(state.yaw_rad),
    };
    mp_obj_t wheel_only[] = {
        mp_obj_new_float(state.x_m), mp_obj_new_float(state.y_m), mp_obj_new_float(state.yaw_rad),
        mp_obj_new_float(state.v_mps), mp_obj_new_float(state.w_rps),
    };
    mp_obj_t dict = mp_obj_new_dict(10);
    #define STORE(key, value) mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(key), (value))
    STORE(MP_QSTR_time_us, mp_obj_new_int_from_ull(state.time_us));
    STORE(MP_QSTR_age_us, mp_obj_new_int_from_ull(age_us));
    STORE(MP_QSTR_pose, mp_obj_new_tuple(3, pose));
    STORE(MP_QSTR_v, state.rate_valid && fresh ? mp_obj_new_float(state.v_mps) : mp_const_none);
    STORE(MP_QSTR_w, state.rate_valid && fresh ? mp_obj_new_float(state.w_rps) : mp_const_none);
    STORE(MP_QSTR_pairs, mp_obj_new_int_from_uint(state.pairs));
    STORE(MP_QSTR_quality, MP_OBJ_NEW_QSTR(fresh ? MP_QSTR_wheel_only : MP_QSTR_stale));
    STORE(MP_QSTR_wheel_only, mp_obj_new_tuple(5, wheel_only));
    STORE(MP_QSTR_gyro_only, mp_const_none);
    STORE(MP_QSTR_fused, mp_const_none);
    #undef STORE
    return dict;
}
MP_DEFINE_CONST_FUN_OBJ_0(openmbot_estimation_odometry_obj, read_odometry);

// native_core.odometry_history(first) -> (cursor, bytes): up to 8 records of 32 bytes,
// <Q5fI = time_us, x, y, yaw, v, w, flags. Cursor is the first record actually returned.
static mp_obj_t read_history(mp_obj_t first_obj) {
    if (history == NULL) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("estimation history is unavailable"));
    }
    if (!mp_obj_is_int(first_obj)) {
        mp_raise_ValueError(MP_ERROR_TEXT("expected an unsigned cursor"));
    }
    uint64_t first;
    mp_obj_int_to_bytes(first_obj, sizeof(first), (byte *)&first, false, false, true);
    history_t page[HISTORY_PAGE];
    portENTER_CRITICAL(&lock);
    const uint64_t end = history_written;
    const uint64_t oldest = end > HISTORY_RECORDS ? end - HISTORY_RECORDS : 0;
    const uint64_t actual = first < oldest ? oldest : first;
    size_t copied = 0;
    while (copied < HISTORY_PAGE && actual + copied < end) {
        page[copied] = history[(actual + copied) % HISTORY_RECORDS];
        ++copied;
    }
    portEXIT_CRITICAL(&lock);
    if (first > end) {
        mp_raise_ValueError(MP_ERROR_TEXT("cursor is ahead of history"));
    }
    mp_obj_t items[] = {
        mp_obj_new_int_from_ull(actual),
        mp_obj_new_bytes((byte *)page, copied * sizeof(history_t)),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(items), items);
}
MP_DEFINE_CONST_FUN_OBJ_1(openmbot_estimation_history_obj, read_history);
