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
#include "debug_gates.h"
#if OPENMBOT_MOTION
#include "control_hooks.h"
#include "control_logic.h"
#include "control_params.h"
#if OPENMBOT_ESTIMATION
#include "estimation.h"
#endif
#endif
#if OPENMBOT_HW
#include "power_state.h"
#endif

#define CONTROL_CORE 0
#define CONTROL_PERIOD_MS 10
#define STACK_BYTES 3072
#define MAX_LINEAR_MM_S 850
#define MAX_ANGULAR_MRAD_S 4000
#define MAX_LEASE_MS 500
#define STALL_TIMEOUT_US 220000
#if OPENMBOT_MOTION
#define STALL_START_TIMEOUT_US 450000
// UNCALIBRATED nominal mBot2 geometry; replace with bench measurements.
#define WHEEL_RADIUS_MM 32.5f
#define HALF_TRACK_MM 56.0f
#define MAX_WHEEL_RPM 250.0f
// Equivalent of 20 rpm at the nominal wheel radius, rounded up.
#define STALL_CHECK_MIN_MM_S 69
#else
#define STALL_CHECK_MIN_MM_S 40
#define STALL_START_TIMEOUT_US STALL_TIMEOUT_US
// The QEMU peer uses the simulator's 120 mm axle track.
#define HALF_TRACK_MM 60
#endif

#include "motion_stall.h"

_Static_assert(pdMS_TO_TICKS(CONTROL_PERIOD_MS) > 0, "C4 requires at least a 100 Hz RTOS tick");

static portMUX_TYPE motion_lock = portMUX_INITIALIZER_UNLOCKED;
static StaticTask_t control_task;
static StackType_t control_stack[STACK_BYTES / sizeof(StackType_t)];
static uint32_t generation;

typedef stall_watch_t monitored_wheel_t;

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

/* Memory-only fixture output. The host observes aligned words through QEMU.
 * A nonzero generation publishes the setpoint and lease. Views invalidated
 * by a concurrent change are retried by the peer. */
static volatile uint32_t c4_output_generation;
static volatile uint32_t c4_output_setpoint;
static volatile uint32_t c4_output_lease_ms;
static volatile uint32_t c4_stop_reason;
#if OPENMBOT_MOTION
// Physical request consumed by the UART2 owner. Guarded by motion_lock.
static float wheel_left_rpm;
static float wheel_right_rpm;
static bool stop_pending;
// Requested body speed for the controller (control_logic.h), guarded by motion_lock. `ctl_epoch` counts
// disarms and new arms so a tick that raced one never publishes a stale rpm.
static float target_v_mps;
static float target_w_rps;
static uint32_t ctl_epoch;
static ctl_t ctl;  // owned by the control task

__attribute__((weak)) bool openmbot_control_attitude(float *roll_rad, float *pitch_rad) {
    (void)roll_rad;
    (void)pitch_rad;
    return false;
}
__attribute__((weak)) bool openmbot_control_stuck(void) {
    return false;
}
#endif

// Power-state gate (power_state.h): chassis off or battery critical.
motion_stop_t openmbot_motion_arm_block(void) {
    #if OPENMBOT_HW
    switch (openmbot_power_motion_block()) {
    case PS_MOTION_CHASSIS_OFF: return MOTION_CHASSIS_OFF;
    case PS_MOTION_BATTERY_CRITICAL: return MOTION_BATTERY_CRITICAL;
    default: break;
    }
    #endif
    return MOTION_IDLE;
}

static uint32_t stop_counts[16];  // disarms per reason since boot (diagnostics)

void openmbot_motion_stop_counts(uint32_t out[16]) {
    portENTER_CRITICAL(&motion_lock);
    for (int i = 0; i < 16; ++i) {
        out[i] = stop_counts[i];
    }
    portEXIT_CRITICAL(&motion_lock);
}

static void disarm_locked(motion_stop_t reason) {
    if (authority.owner != 0 && (unsigned)reason < 16) {
        ++stop_counts[reason];
    }
    #if OPENMBOT_MOTION
    stop_pending = true;
    wheel_left_rpm = wheel_right_rpm = 0;
    target_v_mps = target_w_rps = 0;
    ++ctl_epoch;
    #endif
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

bool openmbot_motion_disarm_owner(motion_owner_t owner, motion_stop_t reason) {
    portENTER_CRITICAL(&motion_lock);
    bool held = authority.owner == owner;
    if (held) {
        disarm_locked(reason);
    }
    portEXIT_CRITICAL(&motion_lock);
    return held;
}

void openmbot_motion_set_maintenance(bool blocked) {
    portENTER_CRITICAL(&motion_lock);
    authority.maintenance = blocked;
    disarm_locked(MOTION_MAINTENANCE);
    portEXIT_CRITICAL(&motion_lock);
}

openmbot_motion_status_t openmbot_motion_status(void) {
    portENTER_CRITICAL(&motion_lock);
    openmbot_motion_status_t status = {
        .owner = authority.owner,
        .driving = c4_output_generation != 0,
        .maintenance = authority.maintenance,
        .stop = c4_stop_reason,
    };
    portEXIT_CRITICAL(&motion_lock);
    return status;
}

bool openmbot_motion_arm(motion_owner_t owner) {
    const motion_stop_t block = openmbot_motion_arm_block();
    portENTER_CRITICAL(&motion_lock);
    bool accepted = authority.watchdog_ok && !authority.maintenance && authority.owner == 0
        && debug_arm_allowed() && block == MOTION_IDLE;
    if (!accepted && block != MOTION_IDLE && authority.owner == 0) {
        c4_stop_reason = block;  // an explicit reason instead of "wheel stalled" or a bare refusal
    }
    if (accepted) {
        authority.owner = owner;
        authority.deadline_us = esp_timer_get_time() + MAX_LEASE_MS * 1000;
    }
    portEXIT_CRITICAL(&motion_lock);
    return accepted;
}

#if OPENMBOT_MOTION
// Physical shield: one missed poll (18 ms timeout + 80 ms retry cooldown) must not disarm. A missed
// poll keeps the last good receipt, so the age alone bounds blind travel; 160 ms stays below the
// 220 ms stall timeout (<= 10 cm at 0.6 m/s).
#define ENCODER_MAX_AGE_US 160000
static bool encoder_valid(unsigned wheel, const core_sample_t *sample, int64_t now) {
    (void)wheel;
    return sample->receipt_us && now - sample->receipt_us < ENCODER_MAX_AGE_US;
}
#else
static bool encoder_valid(unsigned wheel, const core_sample_t *sample, int64_t now) {
    return sample->result == MBUILD_SAMPLE
        && openmbot_core_sample_current(MBUILD_LEFT_ENCODER + wheel, sample, now);
}
#endif

static int8_t progress_sign(int32_t linear, int32_t angular, unsigned wheel) {
    int32_t scaled_turn = angular * (int32_t)HALF_TRACK_MM;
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
    #if OPENMBOT_MOTION
    // Physical teleoperation: the current owner may renew an active lease.
    bool renewal = c4_output_generation != 0;
    #else
    // The QEMU shield model accepts each generation once.
    bool renewal = false;
    if (c4_output_generation != 0) {
        portEXIT_CRITICAL(&motion_lock);
        return false;
    }
    #endif
    bool accepted = authority.owner == owner && now < authority.deadline_us
        && encoder_valid(0, &wheels[0], now) && encoder_valid(1, &wheels[1], now);
    if (accepted) {
        for (unsigned i = 0; i < 2; ++i) {
            int8_t sign = progress_sign(linear, angular, i);
            // A renewal with the same direction keeps the stall timer running.
            if (!renewal || sign != authority.wheel[i].sign) {
                stall_start(&authority.wheel[i], wheels[i].wire_value, wheels[i].receipt_us, now, sign);
            }
        }
        authority.deadline_us = now + lifetime * 1000;
        c4_output_setpoint = (uint16_t)linear | ((uint32_t)(uint16_t)angular << 16);
        c4_output_lease_ms = lifetime;
        c4_stop_reason = MOTION_IDLE;
        if (++generation == 0) {
            ++generation;
        }
        c4_output_generation = generation;
        #if OPENMBOT_MOTION
        // The control tick (control_logic.h) turns the target into wheel rpm: profile, feedforward, loops.
        target_v_mps = (float)linear * 0.001f;
        target_w_rps = (float)angular * 0.001f;
        stop_pending = false;
        #endif
    }
    portEXIT_CRITICAL(&motion_lock);
    return accepted;
}

#if OPENMBOT_MOTION
bool openmbot_motion_wheel_request(float *left_rpm, float *right_rpm, bool *stop, int64_t now_us) {
    portENTER_CRITICAL(&motion_lock);
    *stop = stop_pending;
    stop_pending = false;
    bool drive = !*stop && c4_output_generation != 0 && authority.owner != 0
        && now_us < authority.deadline_us;
    if (drive) {
        *left_rpm = wheel_left_rpm;
        *right_rpm = wheel_right_rpm;
    }
    portEXIT_CRITICAL(&motion_lock);
    return drive;
}
#endif

static motion_stop_t wheel_stop(const core_sample_t wheels[2], int64_t now) {
    for (unsigned i = 0; i < 2; ++i) {
        const core_sample_t *sample = &wheels[i];
        if (!encoder_valid(i, sample, now)) {
            return MOTION_ENCODER_STALE;
        }
        if (stall_update(&authority.wheel[i], sample->wire_value, sample->receipt_us, now)) {
            return MOTION_WHEEL_STALLED;
        }
    }
    return MOTION_IDLE;
}

#if OPENMBOT_MOTION
// One control tick: wheel speed fit, fused-pose inputs, ctl_step(), publish the wheel rpm. Runs on the
// control task only; no allocation, no blocking, bounded work (CTL_FIT_MAX samples per wheel).
static void control_tick(const core_sample_t wheels[2], float dt) {
    for (unsigned i = 0; i < 2; ++i) {
        if (wheels[i].receipt_us != 0) {
            ctl_wheel_push(&ctl, i, wheels[i].stamp_us ? wheels[i].stamp_us : wheels[i].receipt_us,
                            wheels[i].wire_value);
        }
    }
    const ctl_params_t *params = openmbot_control_params();
    ctl_update_speeds(&ctl, params);

    ctl_input_t in = {0};
    uint32_t epoch;
    portENTER_CRITICAL(&motion_lock);
    in.active = c4_output_generation != 0 && authority.owner != 0 && esp_timer_get_time() < authority.deadline_us;
    in.v_target = target_v_mps;
    in.w_target = target_w_rps;
    epoch = ctl_epoch;
    portEXIT_CRITICAL(&motion_lock);
    static uint32_t seen_epoch;
    if (epoch != seen_epoch) {
        seen_epoch = epoch;
        ctl_reset(&ctl);  // a stop or a new arm happened since the last tick: start from rest
    }
    #if OPENMBOT_ESTIMATION
    {
        openmbot_estimation_t state;
        openmbot_fusion_t fusion;
        openmbot_estimation_fusion_read(&state, &fusion);
        in.w_valid = state.valid && fusion.gyro_valid && fusion.gyro_fresh && !fusion.hold;
        in.w_meas = fusion.fw_rps;
        in.yaw_meas = fusion.fyaw_rad;
        in.inhibit = fusion.slip;
    }
    #endif
    in.inhibit = in.inhibit || openmbot_control_stuck();
    in.v_valid = ctl.speed_valid;
    in.v_meas = ctl.v_wheel;
    in.att_valid = openmbot_control_attitude(&in.roll_rad, &in.pitch_rad);

    ctl_output_t out;
    ctl_step(&ctl, params, &in, dt, &out);

    portENTER_CRITICAL(&motion_lock);
    if (epoch == ctl_epoch && in.active) {  // not disarmed meanwhile
        wheel_left_rpm = out.left_rpm;
        wheel_right_rpm = out.right_rpm;
    }
    portEXIT_CRITICAL(&motion_lock);
    const ctl_live_t live = {ctl.v_left, ctl.v_right, ctl.v_wheel, ctl.w_wheel, out.v_prof, out.w_prof,
                             ctl.tip_scale, in.active ? 1.0f : 0.0f};
    openmbot_control_live_set(&live);
}
#endif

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
        core_sample_t wheels[2];
        openmbot_core_snapshot(MBUILD_LEFT_ENCODER, 2, wheels);
        const bool chassis_off = openmbot_motion_arm_block() == MOTION_CHASSIS_OFF;
        int64_t now = esp_timer_get_time();
        uint32_t elapsed_us = now - last_us;
        last_us = now;
        #if OPENMBOT_MOTION
        // dt of the profile and loops: the real period, bounded so a missed tick cannot jump the profile.
        control_tick(wheels, fminf((float)elapsed_us * 1e-6f, 0.05f));
        #endif
        portENTER_CRITICAL(&motion_lock);
        ++authority.ticks;
        if (elapsed_us > authority.max_period_us) {
            authority.max_period_us = elapsed_us;
        }
        if (elapsed_us > 2 * CONTROL_PERIOD_MS * 1000) {
            ++authority.missed_periods;
        }
        motion_stop_t reason = MOTION_IDLE;
        if (authority.owner && chassis_off) {
            reason = MOTION_CHASSIS_OFF;  // the motor stage lost power: stop instead of waiting for a stall
        } else if (authority.owner && now >= authority.deadline_us) {
            reason = MOTION_EXPIRED;
        } else if (c4_output_generation) {
            reason = wheel_stop(wheels, now);
        }
        if (reason != MOTION_IDLE) {
            disarm_locked(reason);
        }
        bool watchdog_test = authority.watchdog_test;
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
    #if OPENMBOT_MOTION
    openmbot_control_params_load();  // calibrated parameters from NVS; defaults when none is stored
    ctl_reset(&ctl);
    #endif
    xTaskCreateStaticPinnedToCore(control, "core_control", sizeof(control_stack), NULL, 6,
                                  control_stack, &control_task, CONTROL_CORE);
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

static const mp_rom_map_elem_t motion_globals[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_native_motion) },
    { MP_ROM_QSTR(MP_QSTR_arm), MP_ROM_PTR(&motion_arm_obj) },
    { MP_ROM_QSTR(MP_QSTR_drive), MP_ROM_PTR(&motion_drive_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop), MP_ROM_PTR(&motion_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_health), MP_ROM_PTR(&motion_health_obj) },
    { MP_ROM_QSTR(MP_QSTR_watchdog_witness), MP_ROM_PTR(&motion_watchdog_witness_obj) },
};
static MP_DEFINE_CONST_DICT(motion_dict, motion_globals);
const mp_obj_module_t motion_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&motion_dict,
};
MP_REGISTER_MODULE(MP_QSTR_native_motion, motion_module);
