/* Inert ESP-IDF timer-task feasibility witness for MicroPython on ESP32. */

#include <stdbool.h>
#include <stdint.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "py/mperrno.h"
#include "py/objint.h"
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

/* The interpreter task owns command admission. The timer task clears the
 * memory-only output even when the interpreter is held. */
static esp_timer_handle_t lease_timer;
static uint32_t active_generation;
/* The emulator reads one aligned word. Linear mm/s occupies the low 16 bits,
 * and angular mrad/s occupies the high 16 bits, both signed. */
static volatile uint32_t active_setpoint;
static int64_t lease_deadline_us;
static unsigned lease_expirations;

static void expire_lease(void *unused) {
    (void)unused;
    portENTER_CRITICAL(&latch_lock);
    /* A callback dispatched before stop or rearm cannot shorten a new lease. */
    if (active_generation && esp_timer_get_time() >= lease_deadline_us) {
        active_setpoint = 0;
        active_generation = 0;
        ++lease_expirations;
    }
    portEXIT_CRITICAL(&latch_lock);
}

static bool arm_lease(mp_obj_t generation_obj, mp_obj_t lifetime_obj,
                      mp_int_t linear_mm_s, mp_int_t angular_mrad_s) {
    if (!mp_obj_is_int(generation_obj) || mp_obj_int_sign(generation_obj) <= 0
            || !mp_obj_is_small_int(lifetime_obj)) {
        return false;
    }
    // Link sequences cover all positive uint32_t values, including boxed integers.
    if (!mp_obj_is_small_int(generation_obj)
            && mp_obj_is_true(mp_binary_op(MP_BINARY_OP_MORE, generation_obj,
                                         mp_obj_new_int_from_uint(UINT32_MAX)))) {
        return false;
    }
    uint32_t generation = mp_obj_get_uint(generation_obj);
    mp_int_t lifetime_ms = MP_OBJ_SMALL_INT_VALUE(lifetime_obj);
    if (lifetime_ms < 1 || lifetime_ms > 500
            || linear_mm_s < -400 || linear_mm_s > 400
            || angular_mrad_s < -2000 || angular_mrad_s > 2000
            || (linear_mm_s == 0 && angular_mrad_s == 0)) {
        return false;
    }

    if (lease_timer == NULL) {
        const esp_timer_create_args_t config = {
            .callback = expire_lease,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "lease_probe",
        };
        if (esp_timer_create(&config, &lease_timer) != ESP_OK) {
            return false;
        }
    }

    portENTER_CRITICAL(&latch_lock);
    bool active = active_generation != 0;
    portEXIT_CRITICAL(&latch_lock);
    if (active) {
        return false;
    }

    int64_t lifetime_us = (int64_t)lifetime_ms * 1000;
    int64_t deadline_us = esp_timer_get_time() + lifetime_us;
    if (esp_timer_start_once(lease_timer, (uint64_t)lifetime_us) != ESP_OK) {
        return false;
    }

    uint32_t setpoint = (uint16_t)linear_mm_s | ((uint32_t)(uint16_t)angular_mrad_s << 16);
    portENTER_CRITICAL(&latch_lock);
    /* A short lease can expire while the interpreter is preempted here. */
    bool live = esp_timer_get_time() < deadline_us;
    if (live) {
        lease_deadline_us = deadline_us;
        active_generation = generation;
        active_setpoint = setpoint;
    }
    portEXIT_CRITICAL(&latch_lock);
    if (!live) {
        esp_timer_stop(lease_timer);
    }
    return live;
}

static mp_obj_t timer_latch_arm(mp_obj_t generation_obj, mp_obj_t lifetime_obj) {
    return mp_obj_new_bool(arm_lease(generation_obj, lifetime_obj, 100, 0));
}
static MP_DEFINE_CONST_FUN_OBJ_2(timer_latch_arm_obj, timer_latch_arm);

static mp_obj_t timer_latch_arm_velocity(size_t n_args, const mp_obj_t *args) {
    (void)n_args;
    if (!mp_obj_is_small_int(args[2]) || !mp_obj_is_small_int(args[3])) {
        return mp_const_false;
    }
    return mp_obj_new_bool(arm_lease(args[0], args[1], MP_OBJ_SMALL_INT_VALUE(args[2]),
                                    MP_OBJ_SMALL_INT_VALUE(args[3])));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(timer_latch_arm_velocity_obj, 4, 4,
                                          timer_latch_arm_velocity);

static mp_obj_t timer_latch_stop(void) {
    portENTER_CRITICAL(&latch_lock);
    active_setpoint = 0;
    active_generation = 0;
    portEXIT_CRITICAL(&latch_lock);
    if (lease_timer != NULL) {
        esp_timer_stop(lease_timer);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(timer_latch_stop_obj, timer_latch_stop);

static mp_obj_t timer_latch_state(void) {
    portENTER_CRITICAL(&latch_lock);
    uint32_t generation = active_generation;
    unsigned count = lease_expirations;
    portEXIT_CRITICAL(&latch_lock);
    mp_obj_t results[] = {
        mp_obj_new_int_from_uint(generation),
        mp_obj_new_int_from_uint(count),
    };
    return mp_obj_new_tuple(2, results);
}
static MP_DEFINE_CONST_FUN_OBJ_0(timer_latch_state_obj, timer_latch_state);

static mp_obj_t timer_latch_hold(mp_obj_t hold_obj) {
    mp_int_t hold_ms = mp_obj_get_int(hold_obj);
    if (hold_ms < 1 || hold_ms > 500) {
        mp_raise_ValueError(MP_ERROR_TEXT("expected 1 <= hold <= 500 ms"));
    }

    mp_sched_lock();
    portENTER_CRITICAL(&latch_lock);
    int64_t start_us = esp_timer_get_time();
    uint32_t generation_at_start = active_generation;
    unsigned count_at_start = lease_expirations;
    portEXIT_CRITICAL(&latch_lock);
    vTaskDelay(pdMS_TO_TICKS(hold_ms) + 1);
    portENTER_CRITICAL(&latch_lock);
    int64_t end_us = esp_timer_get_time();
    uint32_t generation_at_end = active_generation;
    unsigned count_at_end = lease_expirations;
    portEXIT_CRITICAL(&latch_lock);
    mp_sched_unlock();

    mp_obj_t results[] = {
        mp_obj_new_int_from_ll(start_us),
        mp_obj_new_int_from_ll(end_us),
        mp_obj_new_int_from_uint(generation_at_start),
        mp_obj_new_int_from_uint(count_at_start),
        mp_obj_new_int_from_uint(generation_at_end),
        mp_obj_new_int_from_uint(count_at_end),
    };
    return mp_obj_new_tuple(6, results);
}
static MP_DEFINE_CONST_FUN_OBJ_1(timer_latch_hold_obj, timer_latch_hold);

static const mp_rom_map_elem_t timer_latch_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_native_timer_latch) },
    { MP_ROM_QSTR(MP_QSTR_probe), MP_ROM_PTR(&timer_latch_probe_obj) },
    { MP_ROM_QSTR(MP_QSTR_arm), MP_ROM_PTR(&timer_latch_arm_obj) },
    { MP_ROM_QSTR(MP_QSTR_arm_velocity), MP_ROM_PTR(&timer_latch_arm_velocity_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop), MP_ROM_PTR(&timer_latch_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_state), MP_ROM_PTR(&timer_latch_state_obj) },
    { MP_ROM_QSTR(MP_QSTR_hold), MP_ROM_PTR(&timer_latch_hold_obj) },
};
static MP_DEFINE_CONST_DICT(timer_latch_globals, timer_latch_globals_table);

const mp_obj_module_t native_timer_latch_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&timer_latch_globals,
};
MP_REGISTER_MODULE(MP_QSTR_native_timer_latch, native_timer_latch_module);
