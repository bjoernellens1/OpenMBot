/* SPDX-License-Identifier: MIT */

#include <math.h>

#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "py/runtime.h"

#include "core_state.h"
#include "motion.h"

#if OPENMBOT_SIM_RTC_WDT
#include "esp_rom_sys.h"
#include "hal/wdt_hal.h"
#include "soc/rtc.h"
#endif

#ifndef OPENMBOT_CONTROL_CORE
#define OPENMBOT_CONTROL_CORE 0
#endif
#define CONTROL_PERIOD_MS 10
#define STACK_BYTES 3072
#define MAX_LINEAR_MM_S 400
#define MAX_ANGULAR_MRAD_S 2000
#define MAX_LEASE_MS 500
#define STALL_CHECK_MIN_MM_S 40
#define STALL_TIMEOUT_US 220000
// The QEMU peer uses the simulator's 120 mm axle track.
#define SIM_HALF_TRACK_MM 60

_Static_assert(pdMS_TO_TICKS(CONTROL_PERIOD_MS) > 0, "C4 requires at least a 100 Hz RTOS tick");

static portMUX_TYPE motion_lock = portMUX_INITIALIZER_UNLOCKED;
static StaticTask_t control_task;
static StackType_t control_stack[STACK_BYTES / sizeof(StackType_t)];
static uint32_t generation;

typedef struct {
    core_sample_t encoder;
    int64_t last_progress_us;
    int8_t sign;
} monitored_wheel_t;

static struct {
    motion_owner_t owner;
    int64_t deadline_us;
    bool watchdog_ok;
    bool maintenance;
    bool watchdog_test;
    monitored_wheel_t wheel[2];
    uint32_t ticks;
    uint32_t max_period_us;
    uint32_t missed_periods;
} authority;

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
enum { JITTER_BIN_US = 250, JITTER_OVERFLOW_BIN = 32 };
typedef struct {
    uint32_t bins[JITTER_OVERFLOW_BIN + 1];
    uint32_t max_abs_jitter_us;
    uint32_t max_decision_us;
} motion_timing_t;
static motion_timing_t timing;
#endif

/* Memory-only fixture output. The host observes aligned words through QEMU.
 * A nonzero generation publishes the setpoint and lease. Views invalidated
 * by a concurrent change are retried by the peer. */
static volatile uint32_t c4_output_generation;
static volatile uint32_t c4_output_setpoint;
static volatile uint32_t c4_output_lease_ms;
static volatile uint32_t c4_stop_reason;

#if OPENMBOT_SIM_RTC_WDT
static bool boot_disarmed;
#endif

static void disarm_locked(motion_stop_t reason) {
    c4_output_generation = 0;
    c4_output_setpoint = 0;
    c4_output_lease_ms = 0;
    c4_stop_reason = reason;
    authority.owner = 0;
    authority.deadline_us = 0;
}

void openmbot_motion_disarm(motion_stop_t reason) {
    portENTER_CRITICAL(&motion_lock);
    disarm_locked(reason);
    portEXIT_CRITICAL(&motion_lock);
}

void openmbot_motion_set_maintenance(bool blocked) {
    portENTER_CRITICAL(&motion_lock);
    authority.maintenance = blocked;
    disarm_locked(MOTION_MAINTENANCE);
    portEXIT_CRITICAL(&motion_lock);
}

#if OPENMBOT_SIM_STANDBY
bool openmbot_motion_is_disarmed(void) {
    portENTER_CRITICAL(&motion_lock);
    bool disarmed = authority.owner == 0 && c4_output_generation == 0;
    portEXIT_CRITICAL(&motion_lock);
    return disarmed;
}
#endif

bool openmbot_motion_arm(motion_owner_t owner) {
    portENTER_CRITICAL(&motion_lock);
    bool accepted = authority.watchdog_ok && !authority.maintenance && authority.owner == 0;
    if (accepted) {
        authority.owner = owner;
        authority.deadline_us = esp_timer_get_time() + MAX_LEASE_MS * 1000;
    }
    portEXIT_CRITICAL(&motion_lock);
    return accepted;
}

static bool encoder_valid(unsigned wheel, const core_sample_t *sample, int64_t now) {
    return sample->result == MBUILD_SAMPLE
        && openmbot_core_sample_current(MBUILD_LEFT_ENCODER + wheel, sample, now);
}

static int8_t progress_sign(int32_t linear, int32_t angular, unsigned wheel) {
    int32_t scaled_turn = angular * SIM_HALF_TRACK_MM;
    int32_t scaled_target = linear * 1000 + (wheel ? scaled_turn : -scaled_turn);
    int32_t threshold = STALL_CHECK_MIN_MM_S * 1000;
    return (scaled_target >= threshold) - (scaled_target <= -threshold);
}

bool openmbot_motion_drive(motion_owner_t owner, int32_t linear, int32_t angular, uint32_t lifetime) {
    if (linear < -MAX_LINEAR_MM_S || linear > MAX_LINEAR_MM_S
            || angular < -MAX_ANGULAR_MRAD_S || angular > MAX_ANGULAR_MRAD_S
            || lifetime == 0 || lifetime > MAX_LEASE_MS || (linear == 0 && angular == 0)) {
        return false;
    }

    core_sample_t wheels[2];
    openmbot_core_snapshot(MBUILD_LEFT_ENCODER, 2, wheels);
    portENTER_CRITICAL(&motion_lock);
    int64_t now = esp_timer_get_time();
    bool accepted = authority.owner == owner && now < authority.deadline_us
        && c4_output_generation == 0 && encoder_valid(0, &wheels[0], now)
        && encoder_valid(1, &wheels[1], now);
    if (accepted) {
        for (unsigned i = 0; i < 2; ++i) {
            authority.wheel[i].encoder = wheels[i];
            authority.wheel[i].last_progress_us = now;
            authority.wheel[i].sign = progress_sign(linear, angular, i);
        }
        authority.deadline_us = now + lifetime * 1000;
        c4_output_setpoint = (uint16_t)linear | ((uint32_t)(uint16_t)angular << 16);
        c4_output_lease_ms = lifetime;
        c4_stop_reason = MOTION_IDLE;
        if (++generation == 0) {
            ++generation;
        }
        c4_output_generation = generation;
    }
    portEXIT_CRITICAL(&motion_lock);
    return accepted;
}

static motion_stop_t wheel_stop(const core_sample_t wheels[2], int64_t now) {
    for (unsigned i = 0; i < 2; ++i) {
        const core_sample_t *sample = &wheels[i];
        if (!encoder_valid(i, sample, now)) {
            return MOTION_ENCODER_STALE;
        }
        monitored_wheel_t *watch = &authority.wheel[i];
        if (watch->sign == 0) {
            continue;
        }
        if (sample->receipt_us > watch->encoder.receipt_us) {
            // Difference in the modulo-2^32 shield angle domain.
            int32_t delta = (uint32_t)sample->wire_value - (uint32_t)watch->encoder.wire_value;
            if ((watch->sign > 0 && delta > 0) || (watch->sign < 0 && delta < 0)) {
                watch->last_progress_us = sample->receipt_us;
                watch->encoder = *sample;
            }
        }
        if (now - watch->last_progress_us >= STALL_TIMEOUT_US) {
            return MOTION_WHEEL_STALLED;
        }
    }
    return MOTION_IDLE;
}

static void control(void *arg) {
    esp_err_t subscribed = esp_task_wdt_add(NULL);
    portENTER_CRITICAL(&motion_lock);
    authority.watchdog_ok = subscribed == ESP_OK;
    portEXIT_CRITICAL(&motion_lock);
    if (subscribed != ESP_OK) {
        openmbot_motion_disarm(MOTION_WATCHDOG_FAILURE);
        vTaskSuspend(NULL);
    }

    TickType_t release = xTaskGetTickCount();
    int64_t last_us = esp_timer_get_time();
    for (;;) {
        #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
        int64_t started = esp_timer_get_time();
        #endif
        core_sample_t wheels[2];
        openmbot_core_snapshot(MBUILD_LEFT_ENCODER, 2, wheels);
        int64_t now = esp_timer_get_time();
        uint32_t elapsed_us = now - last_us;
        last_us = now;
        portENTER_CRITICAL(&motion_lock);
        ++authority.ticks;
        if (elapsed_us > authority.max_period_us) {
            authority.max_period_us = elapsed_us;
        }
        if (elapsed_us > 2 * CONTROL_PERIOD_MS * 1000) {
            ++authority.missed_periods;
        }
        motion_stop_t reason = MOTION_IDLE;
        if (authority.owner && now >= authority.deadline_us) {
            reason = MOTION_EXPIRED;
        } else if (c4_output_generation) {
            reason = wheel_stop(wheels, now);
        }
        if (reason != MOTION_IDLE) {
            disarm_locked(reason);
        }
        bool watchdog_test = authority.watchdog_test;
        #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
        uint32_t decision_us = esp_timer_get_time() - started;
        if (decision_us > timing.max_decision_us) {
            timing.max_decision_us = decision_us;
        }
        if (authority.ticks > 1) {
            const uint32_t period_us = CONTROL_PERIOD_MS * 1000;
            uint32_t jitter = elapsed_us > period_us ? elapsed_us - period_us : period_us - elapsed_us;
            unsigned bin = jitter / JITTER_BIN_US;
            ++timing.bins[bin < JITTER_OVERFLOW_BIN ? bin : JITTER_OVERFLOW_BIN];
            if (jitter > timing.max_abs_jitter_us) {
                timing.max_abs_jitter_us = jitter;
            }
        }
        #endif
        portEXIT_CRITICAL(&motion_lock);

        if (!watchdog_test && esp_task_wdt_reset() != ESP_OK) {
            portENTER_CRITICAL(&motion_lock);
            authority.watchdog_ok = false;
            disarm_locked(MOTION_WATCHDOG_FAILURE);
            portEXIT_CRITICAL(&motion_lock);
        }
        if (!xTaskDelayUntil(&release, pdMS_TO_TICKS(CONTROL_PERIOD_MS))) {
            release = xTaskGetTickCount();
        }
    }
}

void openmbot_motion_start(void) {
    #if OPENMBOT_SIM_RTC_WDT
    boot_disarmed = authority.owner == 0 && c4_output_generation == 0;
    #endif
    xTaskCreateStaticPinnedToCore(control, "core_control", sizeof(control_stack), NULL, 6,
                                  control_stack, &control_task, OPENMBOT_CONTROL_CORE);
}

static mp_obj_t motion_arm(void) {
    return mp_obj_new_bool(openmbot_motion_arm(MOTION_PYTHON));
}
static MP_DEFINE_CONST_FUN_OBJ_0(motion_arm_obj, motion_arm);

static mp_obj_t motion_drive(mp_obj_t linear_obj, mp_obj_t angular_obj, mp_obj_t lifetime_obj) {
    mp_float_t linear = mp_obj_get_float(linear_obj);
    mp_float_t angular = mp_obj_get_float(angular_obj);
    mp_float_t seconds = mp_obj_get_float(lifetime_obj);
    if (!isfinite(linear) || !isfinite(angular) || !isfinite(seconds)
            || MICROPY_FLOAT_C_FUN(fabs)(linear) > (mp_float_t)MAX_LINEAR_MM_S / 1000
            || MICROPY_FLOAT_C_FUN(fabs)(angular) > (mp_float_t)MAX_ANGULAR_MRAD_S / 1000
            || seconds < (mp_float_t)0.001 || seconds > (mp_float_t)MAX_LEASE_MS / 1000) {
        return mp_const_false;
    }
    int32_t mm_s = MICROPY_FLOAT_C_FUN(nearbyint)(linear * 1000);
    int32_t mrad_s = MICROPY_FLOAT_C_FUN(nearbyint)(angular * 1000);
    if (mm_s == 0 && mrad_s == 0) {
        openmbot_motion_disarm(MOTION_REQUESTED_STOP);
        return mp_const_true;
    }
    return mp_obj_new_bool(openmbot_motion_drive(MOTION_PYTHON, mm_s, mrad_s, seconds * 1000));
}
static MP_DEFINE_CONST_FUN_OBJ_3(motion_drive_obj, motion_drive);

static mp_obj_t motion_stop(void) {
    openmbot_motion_disarm(MOTION_REQUESTED_STOP);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(motion_stop_obj, motion_stop);

static mp_obj_t motion_health(void) {
    portENTER_CRITICAL(&motion_lock);
    bool ready = authority.watchdog_ok;
    uint32_t ticks = authority.ticks;
    uint32_t max_period_us = authority.max_period_us;
    uint32_t missed_periods = authority.missed_periods;
    motion_owner_t owner = authority.owner;
    bool maintenance = authority.maintenance;
    portEXIT_CRITICAL(&motion_lock);
    mp_obj_t fields[] = {
        mp_obj_new_bool(ready),
        mp_obj_new_bool(esp_reset_reason() == ESP_RST_TASK_WDT),
        mp_obj_new_int_from_uint(ticks),
        mp_obj_new_int_from_uint(max_period_us),
        mp_obj_new_int_from_uint(missed_periods),
        mp_obj_new_int_from_uint(owner),
        mp_obj_new_bool(maintenance),
        mp_obj_new_bool(esp_reset_reason() == ESP_RST_INT_WDT),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(fields), fields);
}
static MP_DEFINE_CONST_FUN_OBJ_0(motion_health_obj, motion_health);

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
static mp_obj_t motion_timing(void) {
    portENTER_CRITICAL(&motion_lock);
    const motion_timing_t snapshot = timing;
    uint32_t missed_periods = authority.missed_periods;
    portEXIT_CRITICAL(&motion_lock);

    mp_obj_t bins[MP_ARRAY_SIZE(snapshot.bins)];
    for (unsigned i = 0; i < MP_ARRAY_SIZE(bins); ++i) {
        bins[i] = mp_obj_new_int_from_uint(snapshot.bins[i]);
    }
    mp_obj_t dict = mp_obj_new_dict(6);
    #define STORE(key, value) mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(key), (value))
    STORE(MP_QSTR_period_us, MP_OBJ_NEW_SMALL_INT(CONTROL_PERIOD_MS * 1000));
    STORE(MP_QSTR_jitter_bin_us, MP_OBJ_NEW_SMALL_INT(JITTER_BIN_US));
    STORE(MP_QSTR_jitter_bins, mp_obj_new_tuple(MP_ARRAY_SIZE(bins), bins));
    STORE(MP_QSTR_max_abs_jitter_us, mp_obj_new_int_from_uint(snapshot.max_abs_jitter_us));
    STORE(MP_QSTR_max_decision_us, mp_obj_new_int_from_uint(snapshot.max_decision_us));
    STORE(MP_QSTR_missed_periods, mp_obj_new_int_from_uint(missed_periods));
    #undef STORE
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(motion_timing_obj, motion_timing);
#endif

static mp_obj_t motion_watchdog_witness(mp_obj_t interrupt_obj) {
    bool interrupt = mp_obj_is_true(interrupt_obj);
    portENTER_CRITICAL(&motion_lock);
    bool accepted = authority.maintenance && authority.watchdog_ok && authority.owner == 0;
    if (accepted && !interrupt) {
        authority.watchdog_test = true;
    }
    portEXIT_CRITICAL(&motion_lock);
    if (accepted && interrupt) {
        // QEMU only. Stop the VM core's tick without holding the motion lock.
        portDISABLE_INTERRUPTS();
        for (;;) {
            __asm__ volatile ("nop");
        }
    }
    return mp_obj_new_bool(accepted);
}
static MP_DEFINE_CONST_FUN_OBJ_1(motion_watchdog_witness_obj, motion_watchdog_witness);

#if OPENMBOT_SIM_RTC_WDT
static mp_obj_t motion_rtc_watchdog_witness(void) {
    portENTER_CRITICAL(&motion_lock);
    bool accepted = authority.maintenance && authority.watchdog_ok && !authority.watchdog_test
        && authority.owner == 0 && c4_output_generation == 0;
    portEXIT_CRITICAL(&motion_lock);

    wdt_hal_context_t rtc = RWDT_HAL_CONTEXT_DEFAULT();
    if (!accepted || wdt_hal_is_enabled(&rtc)) {
        return mp_const_false;
    }

    // Let the RTC watchdog expire while the control task and both tick ISRs continue.
    const uint32_t timeout_ticks = rtc_clk_slow_freq_get_hz() / 4;
    wdt_hal_init(&rtc, WDT_RWDT, 0, false);
    wdt_hal_write_protect_disable(&rtc);
    wdt_hal_config_stage(&rtc, WDT_STAGE0, timeout_ticks, WDT_STAGE_ACTION_RESET_SYSTEM);
    wdt_hal_feed(&rtc);
    wdt_hal_enable(&rtc);
    wdt_hal_write_protect_enable(&rtc);
    return mp_obj_new_bool(wdt_hal_is_enabled(&rtc));
}
static MP_DEFINE_CONST_FUN_OBJ_0(motion_rtc_watchdog_witness_obj, motion_rtc_watchdog_witness);

static mp_obj_t motion_rtc_watchdog_status(void) {
    soc_reset_reason_t reason = esp_rom_get_reset_reason(0);
    wdt_hal_context_t rtc = RWDT_HAL_CONTEXT_DEFAULT();
    mp_obj_t result = mp_obj_new_dict(5);
    #define STORE(key, value) mp_obj_dict_store(result, MP_OBJ_NEW_QSTR(key), (value))
    STORE(MP_QSTR_rom_reset_reason, mp_obj_new_int(reason));
    STORE(MP_QSTR_rtc_system_reset, mp_obj_new_bool(reason == RESET_REASON_CORE_RTC_WDT));
    STORE(MP_QSTR_idf_watchdog_reset, mp_obj_new_bool(esp_reset_reason() == ESP_RST_WDT));
    STORE(MP_QSTR_boot_disarmed, mp_obj_new_bool(boot_disarmed));
    STORE(MP_QSTR_rtc_watchdog_enabled, mp_obj_new_bool(wdt_hal_is_enabled(&rtc)));
    #undef STORE
    return result;
}
static MP_DEFINE_CONST_FUN_OBJ_0(motion_rtc_watchdog_status_obj, motion_rtc_watchdog_status);
#endif

static const mp_rom_map_elem_t motion_globals[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_native_motion) },
    { MP_ROM_QSTR(MP_QSTR_arm), MP_ROM_PTR(&motion_arm_obj) },
    { MP_ROM_QSTR(MP_QSTR_drive), MP_ROM_PTR(&motion_drive_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop), MP_ROM_PTR(&motion_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_health), MP_ROM_PTR(&motion_health_obj) },
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    { MP_ROM_QSTR(MP_QSTR_timing), MP_ROM_PTR(&motion_timing_obj) },
    #endif
    { MP_ROM_QSTR(MP_QSTR_watchdog_witness), MP_ROM_PTR(&motion_watchdog_witness_obj) },
    #if OPENMBOT_SIM_RTC_WDT
    { MP_ROM_QSTR(MP_QSTR_rtc_watchdog_witness), MP_ROM_PTR(&motion_rtc_watchdog_witness_obj) },
    { MP_ROM_QSTR(MP_QSTR_rtc_watchdog_status), MP_ROM_PTR(&motion_rtc_watchdog_status_obj) },
    #endif
};
static MP_DEFINE_CONST_DICT(motion_dict, motion_globals);
const mp_obj_module_t motion_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&motion_dict,
};
MP_REGISTER_MODULE(MP_QSTR_native_motion, motion_module);
