/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "py/runtime.h"

#define BATTERY_UART UART_NUM_2
#define ACQUISITION_CORE 0
#define ACQUISITION_PERIOD_MS 500
#define REPLY_TIMEOUT_US 80000
#define STALE_AFTER_US 1000000
#define RX_CAPACITY 256
#define STACK_BYTES 3072

_Static_assert(portNUM_PROCESSORS == 2, "OpenMBot Core requires ESP32 dual-core FreeRTOS");
_Static_assert(configTICK_RATE_HZ >= 100, "UART waits require 10 ms or better resolution");

/* Fixture-backed mBuild battery query from tests/fixtures/mbuild-battery-level.json. */
static const uint8_t battery_request[] = {0xf0, 0x01, 0x67, 0x07, 0x79, 0x68, 0xf7};

static portMUX_TYPE snapshot_lock = portMUX_INITIALIZER_UNLOCKED;
static StaticTask_t acquisition_task;
static TaskHandle_t acquisition_handle;
static StackType_t acquisition_stack[STACK_BYTES / sizeof(StackType_t)];
static esp_err_t startup_error;
static int32_t acquisition_core = -1;
static struct {
    int64_t receipt_us;
    uint32_t sequence;
    uint16_t permille;
    bool last_attempt_valid;
} battery;

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
static struct {
    uint32_t attempts;
    uint32_t misses;
    uint32_t deadline_misses;
    uint32_t rx_budget_exhausted;
    uint32_t max_rx_buffered;
    uint32_t max_start_lateness_us;
    uint32_t max_transaction_us;
    uint64_t transaction_us;
} profile;
#endif

static esp_err_t init_uart(void) {
    // Interrupt allocation happens on the task's pinned core.
    const uart_config_t config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t error = uart_param_config(BATTERY_UART, &config);
    if (error == ESP_OK) {
        error = uart_set_pin(BATTERY_UART, 15, 21, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    }
    if (error == ESP_OK) {
        error = uart_driver_install(BATTERY_UART, RX_CAPACITY, 0, 0, NULL, 0);
    }
    return error;
}

static int read_battery(int64_t deadline_us, unsigned *examined, size_t *max_buffered) {
    if (uart_flush_input(BATTERY_UART) != ESP_OK
            || uart_write_bytes(BATTERY_UART, battery_request, sizeof(battery_request))
            != sizeof(battery_request)) {
        return -1;
    }

    uint8_t reply[8];
    size_t length = 0;
    while (*examined < RX_CAPACITY && esp_timer_get_time() < deadline_us) {
        #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
        size_t buffered;
        if (uart_get_buffered_data_len(BATTERY_UART, &buffered) == ESP_OK && buffered > *max_buffered) {
            *max_buffered = buffered;
        }
        #endif

        uint8_t byte;
        int count = uart_read_bytes(BATTERY_UART, &byte, 1, 1);
        if (count < 0 || esp_timer_get_time() >= deadline_us) {
            break;
        }
        if (count == 0) {
            continue;
        }
        ++*examined;
        if (byte == battery_request[0]) {
            length = 0;
        } else if (length == 0) {
            continue;
        }
        reply[length++] = byte;
        if (length == sizeof(reply)) {
            unsigned checksum = reply[1] + reply[2] + reply[3] + reply[4] + reply[5];
            if (memcmp(reply + 1, battery_request + 1, 4) == 0
                    && reply[5] <= 100 && reply[6] == (checksum & 0x7f) && reply[7] == 0xf7) {
                return reply[5];
            }
            length = 0;
        }
    }
    return -1;
}

static void acquire(void *arg) {
    esp_err_t error = init_uart();
    portENTER_CRITICAL(&snapshot_lock);
    startup_error = error;
    acquisition_core = xPortGetCoreID();
    portEXIT_CRITICAL(&snapshot_lock);
    if (error != ESP_OK) {
        vTaskSuspend(NULL);
    }

    TickType_t last_wake = xTaskGetTickCount();
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    int64_t release_us = esp_timer_get_time();
    #endif
    for (;;) {
        int64_t start_us = esp_timer_get_time();
        unsigned examined = 0;
        size_t max_buffered = 0;
        int percent = read_battery(start_us + REPLY_TIMEOUT_US, &examined, &max_buffered);
        int64_t receipt_us = esp_timer_get_time();
        portENTER_CRITICAL(&snapshot_lock);
        battery.last_attempt_valid = percent >= 0;
        if (battery.last_attempt_valid) {
            battery.permille = percent * 10;
            battery.receipt_us = receipt_us;
            ++battery.sequence;
        }
        #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
        ++profile.attempts;
        profile.misses += percent < 0;
        profile.deadline_misses += receipt_us - start_us >= REPLY_TIMEOUT_US;
        profile.rx_budget_exhausted += examined == RX_CAPACITY && percent < 0;
        uint32_t transaction_us = receipt_us - start_us;
        profile.transaction_us += transaction_us;
        if (transaction_us > profile.max_transaction_us) {
            profile.max_transaction_us = transaction_us;
        }
        if (max_buffered > profile.max_rx_buffered) {
            profile.max_rx_buffered = max_buffered;
        }
        int64_t lateness_us = start_us - release_us;
        if (lateness_us > profile.max_start_lateness_us) {
            profile.max_start_lateness_us = lateness_us;
        }
        #endif
        portEXIT_CRITICAL(&snapshot_lock);

        if (xTaskGetTickCount() - last_wake >= pdMS_TO_TICKS(ACQUISITION_PERIOD_MS)) {
            // Skip a missed period instead of issuing back-to-back queries.
            last_wake = xTaskGetTickCount();
            #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
            release_us = receipt_us;
            #endif
        }
        #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
        release_us += ACQUISITION_PERIOD_MS * 1000;
        #endif
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ACQUISITION_PERIOD_MS));
    }
}

void openmbot_micropython_main(void);

void app_main(void) {
    startup_error = ESP_ERR_INVALID_STATE;
    acquisition_handle = xTaskCreateStaticPinnedToCore(acquire, "core_acquire", sizeof(acquisition_stack),
        NULL, 5, acquisition_stack, &acquisition_task, ACQUISITION_CORE);
    if (acquisition_handle == NULL) {
        startup_error = ESP_ERR_NO_MEM;
    }
    openmbot_micropython_main();
}

/* (value in parts per thousand, UART receipt in us, sequence, validity). */
static mp_obj_t core_battery(void) {
    portENTER_CRITICAL(&snapshot_lock);
    __typeof__(battery) sample = battery;
    portEXIT_CRITICAL(&snapshot_lock);

    bool valid = sample.last_attempt_valid && esp_timer_get_time() - sample.receipt_us < STALE_AFTER_US;
    mp_obj_t fields[] = {
        valid ? MP_OBJ_NEW_SMALL_INT(sample.permille) : mp_const_none,
        sample.receipt_us ? mp_obj_new_int_from_ll(sample.receipt_us) : mp_const_none,
        mp_obj_new_int_from_uint(sample.sequence),
        MP_OBJ_NEW_QSTR(valid ? MP_QSTR_fresh : sample.receipt_us ? MP_QSTR_stale : MP_QSTR_unavailable),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(fields), fields);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_battery_obj, core_battery);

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
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    STORE(MP_QSTR_uptime_us, mp_obj_new_int_from_ll(esp_timer_get_time()));
    UINT(MP_QSTR_attempts, health.attempts);
    UINT(MP_QSTR_misses, health.misses);
    UINT(MP_QSTR_deadline_misses, health.deadline_misses);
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
    #endif
    #undef UINT
    #undef STORE
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_health_obj, core_health);

static const mp_rom_map_elem_t core_globals[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_native_core) },
    { MP_ROM_QSTR(MP_QSTR_battery), MP_ROM_PTR(&core_battery_obj) },
    { MP_ROM_QSTR(MP_QSTR_health), MP_ROM_PTR(&core_health_obj) },
};
static MP_DEFINE_CONST_DICT(core_dict, core_globals);
const mp_obj_module_t native_core_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&core_dict,
};
MP_REGISTER_MODULE(MP_QSTR_native_core, native_core_module);
