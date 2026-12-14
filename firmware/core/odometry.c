/* SPDX-License-Identifier: MIT */

#include "esp_cpu.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "py/runtime.h"

#include "core_state.h"
#include "planar_ekf.h"

enum {
    POLL_MS = 10,
    MAX_PAIR_SKEW_US = 25000,
    FRESHNESS_US = 80000,
    MAX_PREDICTION_GAP_US = 160000,
    STACK_BYTES = 3072,
};

// Match the virtual mBot2 fixture's wheel geometry. No board calibration is implied.
static const ekf_calibration_t calibration = {
    .left_metres_per_degree = 0.03f * 0.01745329252f,
    .right_metres_per_degree = 0.03f * 0.01745329252f,
    .track_m = 0.12f,
};

typedef struct {
    ekf_output_t estimate;
    uint64_t time_us;
    uint64_t oldest_receipt_us;
    uint64_t admitted_oldest_receipt_us;
    uint32_t sequences[2];
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS && !CONFIG_PM_ENABLE
    uint32_t kernel_calls;
    uint32_t max_kernel_elapsed_cycles;
    #endif
} odometry_snapshot_t;

static portMUX_TYPE odometry_lock = portMUX_INITIALIZER_UNLOCKED;
static odometry_snapshot_t published;
static StackType_t stack[STACK_BYTES / sizeof(StackType_t)];
static StaticTask_t task;

static bool read_wheels(core_sample_t wheels[2], const odometry_snapshot_t *last,
                        ekf_sample_t *sample, uint64_t *oldest) {
    openmbot_core_snapshot(MBUILD_LEFT_ENCODER, 2, wheels);
    const int64_t now = esp_timer_get_time();
    for (unsigned i = 0; i < 2; ++i) {
        if (wheels[i].sequence == last->sequences[i] || wheels[i].result != MBUILD_SAMPLE
                || !openmbot_core_sample_current(MBUILD_LEFT_ENCODER + i, &wheels[i], now)) {
            return false;
        }
    }
    const uint64_t left = wheels[0].receipt_us;
    const uint64_t right = wheels[1].receipt_us;
    *oldest = left < right ? left : right;
    const uint64_t newest = left > right ? left : right;
    if (newest - *oldest > MAX_PAIR_SKEW_US || newest <= last->time_us) {
        return false;
    }
    *sample = (ekf_sample_t){
        .time_us = newest,
        .left_deg = wheels[0].wire_value,
        .right_deg = wheels[1].wire_value,
        .available = EKF_WHEELS,
    };
    return true;
}

static void estimate(void *arg) {
    planar_ekf_t ekf;
    odometry_snapshot_t next = {0};
    planar_ekf_init(&ekf, &calibration);
    TickType_t release = xTaskGetTickCount();
    for (;;) {
        core_sample_t wheels[2];
        ekf_sample_t sample;
        uint64_t oldest;
        if (read_wheels(wheels, &next, &sample, &oldest)) {
            if (next.time_us && sample.time_us - next.time_us > MAX_PREDICTION_GAP_US) {
                // Preserve local pose and grow uncertainty through the gap. A stale velocity
                // cannot account for travel during an unobserved interval.
                ekf.state[EKF_SPEED] = 0.0f;
                ekf.wheel_rate = 0.0f;
            }
            #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS && !CONFIG_PM_ENABLE
            uint32_t started = esp_cpu_get_cycle_count();
            #endif
            if (!planar_ekf_update(&ekf, &sample, &next.estimate)) {
                // The last coherent estimate will expire for readers.
                for (;;) {
                    vTaskSuspend(NULL);
                }
            }
            #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS && !CONFIG_PM_ENABLE
            uint32_t elapsed = esp_cpu_get_cycle_count() - started;
            ++next.kernel_calls;
            if (elapsed > next.max_kernel_elapsed_cycles) {
                next.max_kernel_elapsed_cycles = elapsed;
            }
            #endif
            next.time_us = sample.time_us;
            next.oldest_receipt_us = oldest;
            if (next.estimate.wheel_update == EKF_SPEED_ONLY || next.estimate.wheel_update == EKF_JOINT) {
                next.admitted_oldest_receipt_us = oldest;
            }
            next.sequences[0] = wheels[0].sequence;
            next.sequences[1] = wheels[1].sequence;
            portENTER_CRITICAL(&odometry_lock);
            published = next;
            portEXIT_CRITICAL(&odometry_lock);
        }
        if (!xTaskDelayUntil(&release, pdMS_TO_TICKS(POLL_MS))) {
            release = xTaskGetTickCount();
        }
    }
}

void openmbot_odometry_start(void) {
    xTaskCreateStaticPinnedToCore(estimate, "core_odom", sizeof(stack), NULL, 4,
                                stack, &task, OPENMBOT_CONTROL_CORE);
}

static mp_obj_t read_odometry(void) {
    portENTER_CRITICAL(&odometry_lock);
    const odometry_snapshot_t snapshot = published;
    portEXIT_CRITICAL(&odometry_lock);
    if (!snapshot.time_us) {
        return mp_const_none;
    }

    const ekf_output_t *state = &snapshot.estimate;
    const uint64_t now = esp_timer_get_time();
    const uint64_t age_us = now - snapshot.oldest_receipt_us;
    const bool admitted = snapshot.admitted_oldest_receipt_us != 0;
    const uint64_t admitted_age_us = now - snapshot.admitted_oldest_receipt_us;
    const bool fresh = admitted && admitted_age_us <= FRESHNESS_US;
    mp_obj_t pose[] = {
        mp_obj_new_float(state->state[EKF_X]),
        mp_obj_new_float(state->state[EKF_Y]),
        mp_obj_new_float(state->state[EKF_HEADING]),
    };
    mp_obj_t variance[EKF_N * EKF_N];
    for (unsigned row = 0; row < EKF_N; ++row) {
        for (unsigned col = 0; col < EKF_N; ++col) {
            variance[row * EKF_N + col] = mp_obj_new_float(state->covariance[row][col]);
        }
    }
    mp_obj_t sequences[] = {
        mp_obj_new_int_from_uint(snapshot.sequences[0]),
        mp_obj_new_int_from_uint(snapshot.sequences[1]),
    };
    mp_obj_t dict = mp_obj_new_dict(8);
    #define STORE(key, value) mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(key), (value))
    STORE(MP_QSTR_time_us, mp_obj_new_int_from_ull(snapshot.time_us));
    STORE(MP_QSTR_wheel_age_us, mp_obj_new_int_from_ull(age_us));
    STORE(MP_QSTR_admitted_wheel_age_us, admitted ? mp_obj_new_int_from_ull(admitted_age_us) : mp_const_none);
    STORE(MP_QSTR_wheel_sequences, mp_obj_new_tuple(2, sequences));
    STORE(MP_QSTR_pose, mp_obj_new_tuple(3, pose));
    STORE(MP_QSTR_forward_mps, fresh ? mp_obj_new_float(state->state[EKF_SPEED]) : mp_const_none);
    STORE(MP_QSTR_covariance, mp_obj_new_tuple(EKF_N * EKF_N, variance));
    STORE(MP_QSTR_quality, MP_OBJ_NEW_QSTR(fresh ? MP_QSTR_wheel_only :
                                        admitted ? MP_QSTR_stale : MP_QSTR_unavailable));
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS && !CONFIG_PM_ENABLE
    STORE(MP_QSTR_kernel_calls, mp_obj_new_int_from_uint(snapshot.kernel_calls));
    STORE(MP_QSTR_max_kernel_elapsed_cycles, mp_obj_new_int_from_uint(snapshot.max_kernel_elapsed_cycles));
    STORE(MP_QSTR_kernel_cpu_mhz, MP_OBJ_NEW_SMALL_INT(CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ));
    #endif
    #undef STORE
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(read_odometry_obj, read_odometry);

static const mp_rom_map_elem_t odometry_globals[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_native_odom) },
    { MP_ROM_QSTR(MP_QSTR_read), MP_ROM_PTR(&read_odometry_obj) },
};
static MP_DEFINE_CONST_DICT(odometry_dict, odometry_globals);
const mp_obj_module_t native_odom_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&odometry_dict,
};
MP_REGISTER_MODULE(MP_QSTR_native_odom, native_odom_module);
