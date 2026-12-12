/* Inert ESP-IDF timer-task feasibility witness for MicroPython on ESP32. */

#include <stdint.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "py/mperrno.h"
#include "py/runtime.h"

static portMUX_TYPE latch_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t latch_us;
static unsigned expiry_count;

static void record_expiry(void *unused) {
    (void)unused;
    portENTER_CRITICAL(&latch_lock);
    latch_us = esp_timer_get_time();
    ++expiry_count;
    portEXIT_CRITICAL(&latch_lock);
}

static mp_obj_t timer_latch_probe(mp_obj_t timeout_obj, mp_obj_t hold_obj) {
    mp_int_t timeout_ms = mp_obj_get_int(timeout_obj);
    mp_int_t hold_ms = mp_obj_get_int(hold_obj);
    if (timeout_ms < 1 || timeout_ms >= hold_ms || hold_ms > 500) {
        mp_raise_ValueError(MP_ERROR_TEXT("expected 1 <= timeout < hold <= 500 ms"));
    }

    const esp_timer_create_args_t config = {
        .callback = record_expiry,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "latch_probe",
    };
    esp_timer_handle_t handle;
    if (esp_timer_create(&config, &handle) != ESP_OK) {
        mp_raise_OSError(MP_EIO);
    }

    portENTER_CRITICAL(&latch_lock);
    latch_us = 0;
    expiry_count = 0;
    portEXIT_CRITICAL(&latch_lock);

    mp_sched_lock();
    int64_t start_us = esp_timer_get_time();
    esp_err_t started = esp_timer_start_once(handle, (uint64_t)timeout_ms * 1000);
    if (started == ESP_OK) {
        /* A delay can start partway through its first RTOS tick. */
        vTaskDelay(pdMS_TO_TICKS(hold_ms) + 1);
    }
    portENTER_CRITICAL(&latch_lock);
    int64_t resume_us = esp_timer_get_time();
    int64_t fired_us = latch_us;
    unsigned count = expiry_count;
    portEXIT_CRITICAL(&latch_lock);
    mp_sched_unlock();

    esp_timer_stop(handle);
    if (esp_timer_delete(handle) != ESP_OK || started != ESP_OK) {
        mp_raise_OSError(MP_EIO);
    }

    mp_obj_t results[] = {
        mp_obj_new_int_from_ll(start_us),
        mp_obj_new_int_from_ll(fired_us),
        mp_obj_new_int_from_ll(resume_us),
        mp_obj_new_int_from_uint(count),
    };
    return mp_obj_new_tuple(4, results);
}
static MP_DEFINE_CONST_FUN_OBJ_2(timer_latch_probe_obj, timer_latch_probe);

static const mp_rom_map_elem_t timer_latch_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_native_timer_latch) },
    { MP_ROM_QSTR(MP_QSTR_probe), MP_ROM_PTR(&timer_latch_probe_obj) },
};
static MP_DEFINE_CONST_DICT(timer_latch_globals, timer_latch_globals_table);

const mp_obj_module_t native_timer_latch_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&timer_latch_globals,
};
MP_REGISTER_MODULE(MP_QSTR_native_timer_latch, native_timer_latch_module);
