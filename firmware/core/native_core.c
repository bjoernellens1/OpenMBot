/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "py/runtime.h"

#include "core_state.h"
#include "native_link.h"
#if OPENMBOT_LINK_TCP
#include "native_ota.h"
#endif
#if OPENMBOT_SIM_MOTION
#include "motion.h"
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
    uint64_t transaction_us;
} profile;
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
#if OPENMBOT_SIM_ODOMETRY
void openmbot_odometry_start(void);
#endif

void app_main(void) {
    startup_error = ESP_ERR_INVALID_STATE;
    acquisition_handle = xTaskCreateStaticPinnedToCore(acquire, "core_acquire", sizeof(acquisition_stack),
        NULL, 5, acquisition_stack, &acquisition_task, ACQUISITION_CORE);
    if (acquisition_handle == NULL) {
        startup_error = ESP_ERR_NO_MEM;
    }
    #if OPENMBOT_SIM_MOTION
    openmbot_motion_start();
    #endif
    #if OPENMBOT_SIM_ODOMETRY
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

#if OPENMBOT_LINK_TCP
// link_tcp_start(port, key[, ota_port]): ota_port 0 or absent leaves Wi-Fi OTA off.
static mp_obj_t core_link_tcp_start(size_t n_args, const mp_obj_t *args) {
    mp_int_t port = mp_obj_get_int(args[0]);
    mp_int_t ota_port = n_args > 2 ? mp_obj_get_int(args[2]) : 0;
    if (port < 1 || port > UINT16_MAX || ota_port < 0 || ota_port > UINT16_MAX || ota_port == port) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid port"));
    }
    mp_buffer_info_t key;
    mp_get_buffer_raise(args[1], &key, MP_BUFFER_READ);
    if (key.len != 32) {
        mp_raise_ValueError(MP_ERROR_TEXT("Link key must be 32 bytes"));
    }
    openmbot_link_tcp_start(port, ota_port, key.buf);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_link_tcp_start_obj, 2, 3, core_link_tcp_start);

static mp_obj_t core_ota_state(void) {
    char label[OPENMBOT_OTA_LABEL_MAX + 1];
    bool pending;
    openmbot_ota_state(label, &pending);
    mp_obj_t items[2] = {mp_obj_new_str(label, strlen(label)), mp_obj_new_bool(pending)};
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_ota_state_obj, core_ota_state);
#endif

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
static uint32_t task_runtime(TaskHandle_t task) {
    TaskStatus_t status;
    vTaskGetInfo(task, &status, pdFALSE, eRunning);
    return status.ulRunTimeCounter;
}
#endif

static mp_obj_t core_health(void) {
    portENTER_CRITICAL(&snapshot_lock);
    esp_err_t error = startup_error;
    int32_t core = acquisition_core;
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    __typeof__(profile) health = profile;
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
    #if OPENMBOT_LINK_TCP
    openmbot_link_tcp_health_t tcp = openmbot_link_tcp_health();
    UINT(MP_QSTR_link_tcp_connections, tcp.connections);
    UINT(MP_QSTR_link_tcp_auth_failures, tcp.auth_failures);
    UINT(MP_QSTR_link_tcp_link_lost, tcp.link_lost);
    UINT(MP_QSTR_link_tcp_stack_free, openmbot_link_tcp_stack_free());
    #endif
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    STORE(MP_QSTR_uptime_us, mp_obj_new_int_from_ll(esp_timer_get_time()));
    UINT(MP_QSTR_attempts, health.attempts);
    UINT(MP_QSTR_misses, health.misses);
    UINT(MP_QSTR_deadline_misses, health.deadline_misses);
    UINT(MP_QSTR_partial_reply_deadline_misses, health.partial_reply_deadline_misses);
    UINT(MP_QSTR_rx_budget_exhausted, health.rx_budget_exhausted);
    UINT(MP_QSTR_max_rx_buffered, health.max_rx_buffered);
    UINT(MP_QSTR_max_start_lateness_us, health.max_start_lateness_us);
    UINT(MP_QSTR_max_transaction_us, health.max_transaction_us);
    STORE(MP_QSTR_transaction_us, mp_obj_new_int_from_ull(health.transaction_us));
    UINT(MP_QSTR_min_internal_heap_bytes, heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    UINT(MP_QSTR_min_psram_heap_bytes, heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM));
    UINT(MP_QSTR_idle0_us, task_runtime(xTaskGetIdleTaskHandleForCore(0)));
    UINT(MP_QSTR_idle1_us, task_runtime(xTaskGetIdleTaskHandleForCore(1)));
    if (error == ESP_OK) {
        UINT(MP_QSTR_acquisition_cpu_us, task_runtime(acquisition_handle));
        UINT(MP_QSTR_min_acquisition_stack_bytes, uxTaskGetStackHighWaterMark(acquisition_handle));
    }
    #if OPENMBOT_SIM_ODOMETRY
    TaskHandle_t odometry_handle = xTaskGetHandle("core_odom");
    if (odometry_handle != NULL) {
        UINT(MP_QSTR_odometry_cpu_us, task_runtime(odometry_handle));
        UINT(MP_QSTR_min_odometry_stack_bytes, uxTaskGetStackHighWaterMark(odometry_handle));
    }
    #endif
    #endif
    #undef UINT
    #undef STORE
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_health_obj, core_health);

// maint_baud(rate): raise or lower UART0 during a firmware update. Allowed only
// while Link maintenance is active and rate is one of the standard bauds.
static mp_obj_t core_maint_baud(mp_obj_t rate_obj) {
    mp_int_t rate = mp_obj_get_int(rate_obj);
    if (!openmbot_link_maintenance
            || (rate != 115200 && rate != 230400 && rate != 460800 && rate != 921600)) {
        mp_raise_ValueError(MP_ERROR_TEXT("maintenance baud 115200/230400/460800/921600"));
    }
    uart_wait_tx_done(UART_NUM_0, pdMS_TO_TICKS(1000));
    uart_set_baudrate(UART_NUM_0, rate);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(core_maint_baud_obj, core_maint_baud);

static const mp_rom_map_elem_t core_globals[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_native_core) },
    { MP_ROM_QSTR(MP_QSTR_battery), MP_ROM_PTR(&core_battery_obj) },
    { MP_ROM_QSTR(MP_QSTR_encoders), MP_ROM_PTR(&core_encoders_obj) },
    { MP_ROM_QSTR(MP_QSTR_sonar), MP_ROM_PTR(&core_sonar_obj) },
    { MP_ROM_QSTR(MP_QSTR_health), MP_ROM_PTR(&core_health_obj) },
    { MP_ROM_QSTR(MP_QSTR_maint_baud), MP_ROM_PTR(&core_maint_baud_obj) },
    #if OPENMBOT_LINK_TCP
    { MP_ROM_QSTR(MP_QSTR_link_tcp_start), MP_ROM_PTR(&core_link_tcp_start_obj) },
    { MP_ROM_QSTR(MP_QSTR_ota_state), MP_ROM_PTR(&core_ota_state_obj) },
    #endif
};
static MP_DEFINE_CONST_DICT(core_dict, core_globals);
const mp_obj_module_t native_core_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&core_dict,
};
MP_REGISTER_MODULE(MP_QSTR_native_core, native_core_module);
