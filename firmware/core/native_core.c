/* SPDX-License-Identifier: MIT */

#include <limits.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "py/runtime.h"

#include "core_state.h"
#if OPENMBOT_SIM_IMU
#include "imu.h"
#endif
#include "native_link.h"
#if OPENMBOT_CONNECTED
#include "mbedtls/constant_time.h"
#include "mbedtls/md.h"
#endif
#if OPENMBOT_SIM_MOTION
#include "motion.h"
#endif
#if OPENMBOT_SIM_STANDBY || OPENMBOT_SLEEP_PROFILE
#include "esp_sleep.h"
#endif
#if OPENMBOT_SIM_PLACEMENT
#include "esp_intr_alloc.h"
#endif

#define ACQUISITION_CORE 0
#define STACK_BYTES 3072

// The late-reply guard applies to the failed address/command/port only.
#define FAILED_QUERY_COOLDOWN_US 80000

static const struct {
    uint32_t period_us;
    uint32_t timeout_us;
} schedule[MBUILD_SENSOR_COUNT] = {
    [MBUILD_BATTERY] = {500000, 25000},
    [MBUILD_LEFT_ENCODER] = {40000, 18000},
    [MBUILD_RIGHT_ENCODER] = {40000, 18000},
    [MBUILD_SONAR] = {100000, 25000},
};

_Static_assert(portNUM_PROCESSORS == 2, "OpenMBot Core requires ESP32 dual-core FreeRTOS");
_Static_assert(configTICK_RATE_HZ >= 100, "UART waits require 10 ms or better resolution");

static portMUX_TYPE snapshot_lock = portMUX_INITIALIZER_UNLOCKED;
static StaticTask_t acquisition_task;
static TaskHandle_t acquisition_handle;
static StackType_t acquisition_stack[STACK_BYTES / sizeof(StackType_t)];
static esp_err_t startup_error;
static int32_t acquisition_core = -1;
static core_sample_t samples[MBUILD_SENSOR_COUNT];

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
static struct {
    uint32_t attempts;
    uint32_t misses;
    uint32_t deadline_misses;
    uint32_t partial_reply_deadline_misses;
    uint32_t rx_budget_exhausted;
    uint32_t max_rx_buffered;
    uint32_t max_start_lateness_us;
    uint32_t max_transaction_us;
    uint32_t max_uart_read_wait_us;
    uint64_t transaction_us;
    uint64_t uart_read_wait_us;
    #if OPENMBOT_SLEEP_PROFILE
    uint32_t light_sleep_calls;
    uint32_t light_sleep_active;
    uint64_t light_sleep_start_us;
    uint64_t light_sleep_call_us;
    #endif
} profile;
#endif

#if OPENMBOT_SLEEP_PROFILE
esp_err_t __real_esp_light_sleep_start(void);

esp_err_t __wrap_esp_light_sleep_start(void) {
    portENTER_CRITICAL(&snapshot_lock);
    if (profile.light_sleep_active == 0) {
        profile.light_sleep_start_us = esp_timer_get_time();
    }
    ++profile.light_sleep_calls;
    ++profile.light_sleep_active;
    portEXIT_CRITICAL(&snapshot_lock);

    esp_err_t result = __real_esp_light_sleep_start();

    portENTER_CRITICAL(&snapshot_lock);
    --profile.light_sleep_active;
    if (profile.light_sleep_active == 0) {
        // Accumulate the union of call windows if two callers overlap.
        profile.light_sleep_call_us += esp_timer_get_time() - profile.light_sleep_start_us;
    }
    portEXIT_CRITICAL(&snapshot_lock);
    return result;
}
#endif

static void acquire(void *arg) {
    esp_err_t error = mbuild_init();
    portENTER_CRITICAL(&snapshot_lock);
    startup_error = error;
    acquisition_core = xPortGetCoreID();
    portEXIT_CRITICAL(&snapshot_lock);
    if (error != ESP_OK) {
        vTaskSuspend(NULL);
    }

    int64_t due[MBUILD_SENSOR_COUNT];
    int64_t first_us = esp_timer_get_time();
    for (unsigned sensor = 0; sensor < MBUILD_SENSOR_COUNT; ++sensor) {
        due[sensor] = first_us + sensor * 10000;
    }
    for (;;) {
        mbuild_sensor_t sensor = MBUILD_BATTERY;
        for (unsigned candidate = 1; candidate < MBUILD_SENSOR_COUNT; ++candidate) {
            if (due[candidate] < due[sensor]) {
                sensor = candidate;
            }
        }
        int64_t start_us = esp_timer_get_time();
        if (start_us < due[sensor]) {
            int64_t delay_us = due[sensor] - start_us;
            vTaskDelay(pdMS_TO_TICKS(delay_us / 1000) + 1);
            continue;
        }

        int64_t deadline_us = start_us + schedule[sensor].timeout_us;
        mbuild_reply_t reply = {0};
        mbuild_result_t result = mbuild_read(sensor, deadline_us, &reply);
        int64_t end_us = esp_timer_get_time();

        portENTER_CRITICAL(&snapshot_lock);
        core_sample_t *sample = &samples[sensor];
        sample->result = result;
        if (result != MBUILD_MISSED) {
            sample->wire_value = reply.wire_value;
            sample->angle_rad = reply.angle_rad;
            sample->receipt_us = reply.receipt_us;
            ++sample->sequence;
        }
        #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
        bool deadline_missed = result == MBUILD_MISSED && end_us >= deadline_us;
        ++profile.attempts;
        profile.misses += result == MBUILD_MISSED;
        profile.deadline_misses += deadline_missed;
        profile.partial_reply_deadline_misses += deadline_missed && reply.partial_frame;
        profile.rx_budget_exhausted += reply.examined == MBUILD_RX_CAPACITY
            && result == MBUILD_MISSED;
        uint32_t transaction_us = end_us - start_us;
        profile.transaction_us += transaction_us;
        profile.uart_read_wait_us += reply.uart_read_wait_us;
        if (reply.uart_read_wait_us > profile.max_uart_read_wait_us) {
            profile.max_uart_read_wait_us = reply.uart_read_wait_us;
        }
        if (transaction_us > profile.max_transaction_us) {
            profile.max_transaction_us = transaction_us;
        }
        if (reply.max_rx_buffered > profile.max_rx_buffered) {
            profile.max_rx_buffered = reply.max_rx_buffered;
        }
        uint32_t lateness_us = start_us - due[sensor];
        if (lateness_us > profile.max_start_lateness_us) {
            profile.max_start_lateness_us = lateness_us;
        }
        #endif
        portEXIT_CRITICAL(&snapshot_lock);

        due[sensor] += schedule[sensor].period_us;
        if (due[sensor] <= end_us) {
            // Skip a missed period instead of issuing back-to-back queries.
            due[sensor] = end_us + schedule[sensor].period_us;
        }
        if (result == MBUILD_MISSED && due[sensor] < end_us + FAILED_QUERY_COOLDOWN_US) {
            due[sensor] = end_us + FAILED_QUERY_COOLDOWN_US;
        }
    }
}

void openmbot_micropython_main(void);
#if OPENMBOT_SIM_RECORDING
void openmbot_recording_start(void);
#endif
#if OPENMBOT_SIM_PLACEMENT
void openmbot_odometry_start(void);
#endif

void app_main(void) {
    startup_error = ESP_ERR_INVALID_STATE;
    acquisition_handle = xTaskCreateStaticPinnedToCore(acquire, "core_acquire", sizeof(acquisition_stack),
        NULL, 5, acquisition_stack, &acquisition_task, ACQUISITION_CORE);
    if (acquisition_handle == NULL) {
        startup_error = ESP_ERR_NO_MEM;
    }
    #if OPENMBOT_SIM_IMU
    openmbot_imu_start();
    #endif
    #if OPENMBOT_SIM_MOTION
    openmbot_motion_start();
    #endif
    #if OPENMBOT_SIM_PLACEMENT
    openmbot_odometry_start();
    #endif
    #if OPENMBOT_SIM_RECORDING
    openmbot_recording_start();
    #endif
    openmbot_micropython_main();
}

void openmbot_core_snapshot(mbuild_sensor_t first, size_t count, core_sample_t *output) {
    portENTER_CRITICAL(&snapshot_lock);
    memcpy(output, &samples[first], count * sizeof(*output));
    portEXIT_CRITICAL(&snapshot_lock);
}

bool openmbot_core_sample_current(mbuild_sensor_t sensor, const core_sample_t *sample, int64_t now_us) {
    return sample->receipt_us && now_us - sample->receipt_us < 2 * schedule[sensor].period_us;
}

void openmbot_core_wire_snapshot(core_wire_snapshot_t *output) {
    core_sample_t copy[MBUILD_SENSOR_COUNT];
    openmbot_core_snapshot(MBUILD_BATTERY, MBUILD_SENSOR_COUNT, copy);
    int64_t now = esp_timer_get_time();
    output->time_us = now;
    output->status = 0;
    for (unsigned i = 0; i < MBUILD_SENSOR_COUNT; ++i) {
        const core_sample_t *sample = &copy[i];
        unsigned state = CORE_UNAVAILABLE;
        output->sequences[i] = sample->sequence;
        output->values[i] = sample->wire_value;
        output->ages_ms[i] = UINT16_MAX;
        if (sample->receipt_us) {
            uint64_t elapsed = (now - sample->receipt_us) / 1000;
            output->ages_ms[i] = elapsed < UINT16_MAX ? elapsed : UINT16_MAX - 1;
            if (!openmbot_core_sample_current(i, sample, now) || sample->result == MBUILD_MISSED) {
                state = CORE_STALE;
            } else {
                state = sample->result == MBUILD_NO_ECHO ? CORE_NO_ECHO : CORE_FRESH;
            }
        }
        output->status |= state << (i * 2);
    }
}

static mp_obj_t sample_object(mbuild_sensor_t sensor, const core_sample_t *sample, int64_t now_us) {
    bool encoder = sensor == MBUILD_LEFT_ENCODER || sensor == MBUILD_RIGHT_ENCODER;
    bool current = openmbot_core_sample_current(sensor, sample, now_us);
    bool valid = current && sample->result == MBUILD_SAMPLE;
    qstr validity = MP_QSTR_unavailable;
    mp_obj_t value = mp_const_none;
    if (valid) {
        validity = MP_QSTR_fresh;
        if (encoder) {
            value = mp_obj_new_float(sample->angle_rad);
        } else if (sensor == MBUILD_SONAR) {
            value = mp_obj_new_float(sample->wire_value * 0.001f);
        } else {
            value = MP_OBJ_NEW_SMALL_INT(sample->wire_value);
        }
    } else if (sample->receipt_us && (!current || sample->result == MBUILD_MISSED)) {
        validity = MP_QSTR_stale;
    }
    mp_obj_t fields[] = {
        value,
        sample->receipt_us ? mp_obj_new_int_from_ll(sample->receipt_us) : mp_const_none,
        mp_obj_new_int_from_uint(sample->sequence),
        MP_OBJ_NEW_QSTR(validity),
        valid ? mp_obj_new_int(sample->wire_value) : mp_const_none,
    };
    // Preserve the C1 four-field battery binding.
    return mp_obj_new_tuple(sensor == MBUILD_BATTERY ? 4 : MP_ARRAY_SIZE(fields), fields);
}

static mp_obj_t read_sample(mbuild_sensor_t sensor) {
    core_sample_t sample;
    openmbot_core_snapshot(sensor, 1, &sample);
    return sample_object(sensor, &sample, esp_timer_get_time());
}

static mp_obj_t core_battery(void) {
    return read_sample(MBUILD_BATTERY);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_battery_obj, core_battery);

static mp_obj_t core_sonar(void) {
    return read_sample(MBUILD_SONAR);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_sonar_obj, core_sonar);

static mp_obj_t core_encoders(void) {
    core_sample_t wheels[2];
    openmbot_core_snapshot(MBUILD_LEFT_ENCODER, MP_ARRAY_SIZE(wheels), wheels);
    int64_t now_us = esp_timer_get_time();
    mp_obj_t pair[] = {
        sample_object(MBUILD_LEFT_ENCODER, &wheels[0], now_us),
        sample_object(MBUILD_RIGHT_ENCODER, &wheels[1], now_us),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(pair), pair);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_encoders_obj, core_encoders);

#if OPENMBOT_CONNECTED
static mp_obj_t core_monotonic_us(void) {
    return mp_obj_new_int_from_ll(esp_timer_get_time());
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_monotonic_us_obj, core_monotonic_us);

static mp_obj_t core_radio_state(void) {
    core_wire_snapshot_t snap;
    openmbot_core_wire_snapshot(&snap);
    mp_obj_t sequences[MBUILD_SENSOR_COUNT], values[MBUILD_SENSOR_COUNT], ages[MBUILD_SENSOR_COUNT];
    for (unsigned i = 0; i < MBUILD_SENSOR_COUNT; ++i) {
        sequences[i] = mp_obj_new_int_from_uint(snap.sequences[i]);
        values[i] = mp_obj_new_int(snap.values[i]);
        ages[i] = MP_OBJ_NEW_SMALL_INT(snap.ages_ms[i]);
    }
    mp_obj_t items[] = {
        mp_obj_new_int_from_ull(snap.time_us),
        mp_obj_new_tuple(MBUILD_SENSOR_COUNT, sequences),
        mp_obj_new_tuple(MBUILD_SENSOR_COUNT, values),
        mp_obj_new_tuple(MBUILD_SENSOR_COUNT, ages),
        MP_OBJ_NEW_SMALL_INT(snap.status),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(items), items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_radio_state_obj, core_radio_state);

enum { RADIO_MAC_BYTES = 16, RADIO_HASH_BYTES = 32, RADIO_MAX_BYTES = 249 };

static void radio_hash(mp_obj_t key_obj, const byte *data, size_t length, byte output[RADIO_HASH_BYTES]) {
    mp_buffer_info_t key;
    mp_get_buffer_raise(key_obj, &key, MP_BUFFER_READ);
    if ((key.len != 16 && key.len != RADIO_HASH_BYTES) || length > RADIO_MAX_BYTES) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid Connected message size or key size"));
    }
    if (mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256),
            key.buf, key.len, data, length, output) != 0) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("Connected authentication failed"));
    }
}

static mp_obj_t core_radio_mac(mp_obj_t key_obj, mp_obj_t data_obj) {
    mp_buffer_info_t data;
    mp_get_buffer_raise(data_obj, &data, MP_BUFFER_READ);
    byte output[RADIO_HASH_BYTES];
    radio_hash(key_obj, data.buf, data.len, output);
    return mp_obj_new_bytes(output, sizeof(output));
}
static MP_DEFINE_CONST_FUN_OBJ_2(core_radio_mac_obj, core_radio_mac);

static mp_obj_t core_radio_verify(mp_obj_t key_obj, mp_obj_t packet_obj) {
    mp_buffer_info_t data;
    mp_get_buffer_raise(packet_obj, &data, MP_BUFFER_READ);
    if (data.len <= RADIO_MAC_BYTES || data.len > RADIO_MAX_BYTES) {
        return mp_const_false;
    }
    size_t body = data.len - RADIO_MAC_BYTES;
    byte output[RADIO_HASH_BYTES];
    radio_hash(key_obj, data.buf, body, output);
    return mp_obj_new_bool(mbedtls_ct_memcmp(output, (const byte *)data.buf + body, RADIO_MAC_BYTES) == 0);
}
static MP_DEFINE_CONST_FUN_OBJ_2(core_radio_verify_obj, core_radio_verify);
#endif

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
static mp_obj_t task_runtime(TaskHandle_t task) {
    TaskStatus_t status;
    vTaskGetInfo(task, &status, pdFALSE, eRunning);
    return mp_obj_new_int_from_ull(status.ulRunTimeCounter);
}

static void store_task_profile(mp_obj_t dict, TaskHandle_t task, qstr runtime, qstr stack) {
    if (task != NULL) {
        mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(runtime), task_runtime(task));
        mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(stack), mp_obj_new_int_from_uint(uxTaskGetStackHighWaterMark(task)));
    }
}
#endif

static mp_obj_t core_health(void) {
    portENTER_CRITICAL(&snapshot_lock);
    esp_err_t error = startup_error;
    int32_t core = acquisition_core;
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    __typeof__(profile) health = profile;
    const uint64_t uptime_us = esp_timer_get_time();
    #if OPENMBOT_SLEEP_PROFILE
    if (health.light_sleep_active) {
        health.light_sleep_call_us += uptime_us - health.light_sleep_start_us;
    }
    #endif
    #endif
    portEXIT_CRITICAL(&snapshot_lock);

    mp_obj_t dict = mp_obj_new_dict(0);
    #define STORE(key, value) mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(key), (value))
    #define UINT(key, value) STORE(key, mp_obj_new_int_from_uint(value))
    UINT(MP_QSTR_startup_error, error);
    STORE(MP_QSTR_acquisition_core, MP_OBJ_NEW_SMALL_INT(core));
    UINT(MP_QSTR_vm_core, xPortGetCoreID());
    openmbot_link_health_t link = openmbot_link_health();
    UINT(MP_QSTR_link_rx_high_water, link.rx_high_water);
    UINT(MP_QSTR_link_rx_drops, link.rx_drops);
    UINT(MP_QSTR_link_tx_drops, link.tx_drops);
    #if OPENMBOT_SIM_STANDBY
    UINT(MP_QSTR_standby_call_us, link.standby_call_us);
    STORE(MP_QSTR_standby_result, mp_obj_new_int(link.standby_result));
    STORE(MP_QSTR_standby_disarmed, mp_obj_new_bool(link.standby_disarmed));
    STORE(MP_QSTR_startup_disarmed, mp_obj_new_bool(link.startup_disarmed));
    STORE(MP_QSTR_standby_wake, MP_OBJ_NEW_QSTR(link.standby_wake == ESP_SLEEP_WAKEUP_TIMER ? MP_QSTR_timer :
          link.standby_wake == ESP_SLEEP_WAKEUP_UART ? MP_QSTR_uart : MP_QSTR_unavailable));
    #endif
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    STORE(MP_QSTR_uptime_us, mp_obj_new_int_from_ull(uptime_us));
    #if OPENMBOT_SLEEP_PROFILE
    UINT(MP_QSTR_light_sleep_calls, health.light_sleep_calls);
    STORE(MP_QSTR_light_sleep_call_us, mp_obj_new_int_from_ull(health.light_sleep_call_us));
    #endif
    UINT(MP_QSTR_link_dispatches, link.dispatches);
    UINT(MP_QSTR_max_link_dispatch_us, link.max_dispatch_us);
    STORE(MP_QSTR_link_dispatch_us, mp_obj_new_int_from_ull(link.dispatch_us));
    UINT(MP_QSTR_attempts, health.attempts);
    UINT(MP_QSTR_misses, health.misses);
    UINT(MP_QSTR_deadline_misses, health.deadline_misses);
    UINT(MP_QSTR_partial_reply_deadline_misses, health.partial_reply_deadline_misses);
    UINT(MP_QSTR_rx_budget_exhausted, health.rx_budget_exhausted);
    UINT(MP_QSTR_max_rx_buffered, health.max_rx_buffered);
    UINT(MP_QSTR_max_start_lateness_us, health.max_start_lateness_us);
    UINT(MP_QSTR_max_transaction_us, health.max_transaction_us);
    STORE(MP_QSTR_transaction_us, mp_obj_new_int_from_ull(health.transaction_us));
    UINT(MP_QSTR_max_uart2_read_wait_us, health.max_uart_read_wait_us);
    STORE(MP_QSTR_uart2_read_wait_us, mp_obj_new_int_from_ull(health.uart_read_wait_us));
    core_wire_snapshot_t sensors;
    openmbot_core_wire_snapshot(&sensors);
    mp_obj_t ages[MBUILD_SENSOR_COUNT];
    for (unsigned i = 0; i < MBUILD_SENSOR_COUNT; ++i) {
        ages[i] = sensors.ages_ms[i] == UINT16_MAX ? mp_const_none : MP_OBJ_NEW_SMALL_INT(sensors.ages_ms[i]);
    }
    STORE(MP_QSTR_sensor_age_ms, mp_obj_new_tuple(MBUILD_SENSOR_COUNT, ages));
    UINT(MP_QSTR_sensor_validity, sensors.status);
    UINT(MP_QSTR_min_internal_heap_bytes, heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    UINT(MP_QSTR_min_psram_heap_bytes, heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM));
    STORE(MP_QSTR_task_runtime_counter_bits, MP_OBJ_NEW_SMALL_INT(sizeof(configRUN_TIME_COUNTER_TYPE) * CHAR_BIT));
    STORE(MP_QSTR_idle0_us, task_runtime(xTaskGetIdleTaskHandleForCore(0)));
    STORE(MP_QSTR_idle1_us, task_runtime(xTaskGetIdleTaskHandleForCore(1)));
    #if OPENMBOT_SLEEP_PROFILE
    portENTER_CRITICAL(&snapshot_lock);
    bool idle_sample_overlaps_sleep = health.light_sleep_active || health.light_sleep_calls != profile.light_sleep_calls;
    portEXIT_CRITICAL(&snapshot_lock);
    STORE(MP_QSTR_idle_sample_overlaps_sleep, mp_obj_new_bool(idle_sample_overlaps_sleep));
    #endif
    if (error == ESP_OK) {
        store_task_profile(dict, acquisition_handle, MP_QSTR_acquisition_cpu_us, MP_QSTR_min_acquisition_stack_bytes);
    }
    store_task_profile(dict, xTaskGetHandle("mp_task"), MP_QSTR_vm_cpu_us, MP_QSTR_min_vm_stack_bytes);
    store_task_profile(dict, xTaskGetHandle("core_link"), MP_QSTR_link_cpu_us, MP_QSTR_min_link_stack_bytes);
    #if OPENMBOT_SIM_IMU
    store_task_profile(dict, xTaskGetHandle("core_imu"), MP_QSTR_imu_cpu_us, MP_QSTR_min_imu_stack_bytes);
    #endif
    #if OPENMBOT_SIM_MOTION
    store_task_profile(dict, xTaskGetHandle("core_control"), MP_QSTR_control_cpu_us, MP_QSTR_min_control_stack_bytes);
    #endif
    #if OPENMBOT_SIM_RECORDING
    store_task_profile(dict, xTaskGetHandle("core_record"), MP_QSTR_recorder_cpu_us, MP_QSTR_min_recorder_stack_bytes);
    #endif
    #if OPENMBOT_SIM_PLACEMENT
    store_task_profile(dict, xTaskGetHandle("core_odom"), MP_QSTR_odometry_cpu_us, MP_QSTR_min_odometry_stack_bytes);
    #endif
    #endif
    #undef UINT
    #undef STORE
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_health_obj, core_health);

#if OPENMBOT_SIM_PLACEMENT
static mp_obj_t task_affinity(const char *name) {
    TaskHandle_t task = xTaskGetHandle(name);
    if (task == NULL) {
        return mp_const_none;
    }
    BaseType_t core = xTaskGetCoreID(task);
    return MP_OBJ_NEW_SMALL_INT(core == tskNO_AFFINITY ? -1 : core);
}

static mp_obj_t core_placement(void) {
    // Dump the installed interrupt routes from disarmed maintenance.
    if (!openmbot_link_maintenance) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("placement requires Link maintenance"));
    }
    esp_intr_dump(stdout);
    fflush(stdout);
    mp_obj_t fields[] = {
        MP_OBJ_NEW_SMALL_INT(xPortGetCoreID()),
        task_affinity("core_acquire"),
        task_affinity("core_control"),
        task_affinity("core_link"),
        task_affinity("core_record"),
        task_affinity("core_odom"),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(fields), fields);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_placement_obj, core_placement);
#endif

static const mp_rom_map_elem_t core_globals[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_native_core) },
    { MP_ROM_QSTR(MP_QSTR_battery), MP_ROM_PTR(&core_battery_obj) },
    { MP_ROM_QSTR(MP_QSTR_encoders), MP_ROM_PTR(&core_encoders_obj) },
    { MP_ROM_QSTR(MP_QSTR_sonar), MP_ROM_PTR(&core_sonar_obj) },
    { MP_ROM_QSTR(MP_QSTR_health), MP_ROM_PTR(&core_health_obj) },
    #if OPENMBOT_SIM_PLACEMENT
    { MP_ROM_QSTR(MP_QSTR_placement), MP_ROM_PTR(&core_placement_obj) },
    #endif
    #if OPENMBOT_CONNECTED
    { MP_ROM_QSTR(MP_QSTR_monotonic_us), MP_ROM_PTR(&core_monotonic_us_obj) },
    { MP_ROM_QSTR(MP_QSTR_radio_state), MP_ROM_PTR(&core_radio_state_obj) },
    { MP_ROM_QSTR(MP_QSTR_radio_mac), MP_ROM_PTR(&core_radio_mac_obj) },
    { MP_ROM_QSTR(MP_QSTR_radio_verify), MP_ROM_PTR(&core_radio_verify_obj) },
    #endif
};
static MP_DEFINE_CONST_DICT(core_dict, core_globals);
const mp_obj_module_t native_core_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&core_dict,
};
MP_REGISTER_MODULE(MP_QSTR_native_core, native_core_module);
