/* SPDX-License-Identifier: MIT */
// Power-on self-test, native side. Decisions live in selftest_logic.c (host-tested); this file gathers the inputs,
// runs the bounded motor twitch through the normal motion authority and publishes the record.
#include "selftest.h"

#include <string.h>

#include "esp_app_desc.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_ota_ops.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "py/runtime.h"

#include "core_state.h"
#include "hw_reset.h"
#include "chassis_sense.h"
#include "motion.h"
#include "shield_supervisor.h"
#if OPENMBOT_BOARD_IO
#include "board_io.h"
#endif
#if OPENMBOT_IMU
#include "imu.h"
#endif

#define RTC_MAGIC 0x4F4D5354u  // "OMST"
#define ENCODER_MAX_AGE_US 160000

typedef struct {
    uint32_t magic;
    uint32_t boot_build;    // image that booted last (first boot after an install = differs)
    uint32_t motor_build;   // image the motor twitch was last started for
    uint8_t seq;
} rtc_state_t;
RTC_DATA_ATTR static rtc_state_t rtc;

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static selftest_record_t record;
static char text[51];
static uint8_t text_severity;
static bool text_pending;
static bool request_pending, request_motors;

// Boot facts, computed once before the RTC state is rewritten.
static struct {
    bool ready, power_on, build_changed, session_done, deep_wake;
    uint32_t build;
    char build_hex[9];
    char slot[17];
} boot;

static void boot_init(void) {
    if (boot.ready) {
        return;
    }
    const esp_app_desc_t *desc = esp_app_get_description();
    uint32_t hash = 0;
    for (int i = 0; i < 4; ++i) {
        hash = (hash << 8) | desc->app_elf_sha256[i];
    }
    if (hash == 0) {
        hash = 1;
    }
    boot.build = hash;
    for (int i = 0; i < 8; ++i) {
        boot.build_hex[i] = "0123456789abcdef"[(hash >> (28 - 4 * i)) & 15];
    }
    const esp_partition_t *part = esp_ota_get_running_partition();
    strlcpy(boot.slot, part != NULL ? part->label : "?", sizeof(boot.slot));
    const esp_reset_reason_t reason = esp_reset_reason();
    boot.power_on = reason == ESP_RST_POWERON;
    boot.deep_wake = reason == ESP_RST_DEEPSLEEP;
    const bool valid = rtc.magic == RTC_MAGIC;
    if (!valid) {
        memset(&rtc, 0, sizeof(rtc));
        rtc.magic = RTC_MAGIC;
    }
    boot.build_changed = rtc.boot_build != hash;
    boot.session_done = rtc.motor_build == hash;
    rtc.boot_build = hash;
    boot.ready = true;
}

// Only called with the GIL released (selftest_hw, selftest_motor): no MicroPython object is touched there, and
// the pulse monitor must not wait for the GIL between samples.
static void pause_ms(uint32_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms));
}

/* ---- public C API (MAVLink) ---- */

bool openmbot_selftest_record(selftest_record_t *out) {
    portENTER_CRITICAL(&lock);
    *out = record;
    portEXIT_CRITICAL(&lock);
    return out->valid;
}

bool openmbot_selftest_text(char out[51], uint8_t *severity) {
    portENTER_CRITICAL(&lock);
    const bool pending = text_pending;
    if (pending) {
        memcpy(out, text, sizeof(text));
        *severity = text_severity;
    }
    portEXIT_CRITICAL(&lock);
    return pending;
}

void openmbot_selftest_text_sent(void) {
    portENTER_CRITICAL(&lock);
    text_pending = false;
    portEXIT_CRITICAL(&lock);
}

bool openmbot_selftest_request(bool motors) {
    if (openmbot_motion_status().owner != 0 || record.running) {
        return false;
    }
    portENTER_CRITICAL(&lock);
    const bool accepted = !request_pending;
    if (accepted) {
        request_pending = true;
        request_motors = motors;
    }
    portEXIT_CRITICAL(&lock);
    return accepted;
}

/* ---- MicroPython helpers ---- */

static void put(mp_obj_t dict, const char *key, mp_obj_t value) {
    mp_obj_dict_store(dict, mp_obj_new_str(key, strlen(key)), value);
}

static mp_obj_t check_tuple(uint8_t result, uint8_t reason, int value) {
    mp_obj_t items[3] = {MP_OBJ_NEW_SMALL_INT(result), MP_OBJ_NEW_SMALL_INT(reason), mp_obj_new_int(value)};
    return mp_obj_new_tuple(3, items);
}

static const char *reset_reason_name(esp_reset_reason_t reason) {
    switch (reason) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_EXT: return "ext";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT: return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT: return "brownout";
    default: return "other";
    }
}

// boot() -> dict: reset reason, image, slot, heap, and the facts the motor rule needs.
static mp_obj_t selftest_boot(void) {
    boot_init();
    const esp_reset_reason_t reason = esp_reset_reason();
    mp_obj_t dict = mp_obj_new_dict(0);
    put(dict, "reason", mp_obj_new_str(reset_reason_name(reason), strlen(reset_reason_name(reason))));
    put(dict, "power_on", mp_obj_new_bool(boot.power_on));
    put(dict, "deep_wake", mp_obj_new_bool(boot.deep_wake));
    put(dict, "build", mp_obj_new_str(boot.build_hex, 8));
    put(dict, "build_changed", mp_obj_new_bool(boot.build_changed));
    put(dict, "session_done", mp_obj_new_bool(boot.session_done));
    put(dict, "slot", mp_obj_new_str(boot.slot, strlen(boot.slot)));
    put(dict, "heap_free", mp_obj_new_int_from_uint(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
    put(dict, "uptime_ms", mp_obj_new_int_from_ll(esp_timer_get_time() / 1000));
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(selftest_boot_obj, selftest_boot);

// plan(setting_on, on_demand, demand_motors) -> (motors, trigger)
static mp_obj_t selftest_plan(mp_obj_t setting, mp_obj_t demand, mp_obj_t demand_motors) {
    boot_init();
    const st_motor_plan_t plan = {
        .setting_on = mp_obj_is_true(setting), .power_on_reset = boot.power_on, .build_changed = boot.build_changed,
        .session_done = boot.session_done, .on_demand = mp_obj_is_true(demand),
        .demand_motors = mp_obj_is_true(demand_motors),
    };
    mp_obj_t items[2] = {mp_obj_new_bool(st_motors_wanted(&plan)),
        MP_OBJ_NEW_SMALL_INT(st_trigger(plan.power_on_reset, plan.build_changed, plan.on_demand))};
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_3(selftest_plan_obj, selftest_plan);

/* ---- IMU window ---- */

typedef struct {
    st_imu_t imu;
    int ax_mg, ay_mg, az_mg;
    int tilt_deg_x10;
} imu_window_t;

#if OPENMBOT_IMU
// Mean over `window_ms` from the cumulative sums (the IMU task samples at 200 Hz).
static void imu_window(uint32_t window_ms, imu_window_t *out) {
    memset(out, 0, sizeof(*out));
    out->tilt_deg_x10 = -1;
    const openmbot_imu_t first = openmbot_imu_read();
    pause_ms(window_ms);
    const openmbot_imu_t last = openmbot_imu_read();
    const int64_t n = (int64_t)last.count - (int64_t)first.count;
    out->imu.present = last.ok && n > 0 && last.accel_lsb_per_g > 0 && last.gyro_lsb_per_dps > 0;
    out->imu.who_am_i = last.who_am_i;
    out->imu.gyro_valid = last.gyro_valid;
    out->imu.samples = (int)n;
    if (!out->imu.present) {
        return;
    }
    out->ax_mg = (int)((last.sum_ax - first.sum_ax) * 1000.0f / (n * last.accel_lsb_per_g));
    out->ay_mg = (int)((last.sum_ay - first.sum_ay) * 1000.0f / (n * last.accel_lsb_per_g));
    out->az_mg = (int)((last.sum_az - first.sum_az) * 1000.0f / (n * last.accel_lsb_per_g));
    out->imu.accel_mg = st_norm(out->ax_mg, out->ay_mg, out->az_mg);
    const float gx = (last.sum_gx - first.sum_gx) / (float)n, gy = (last.sum_gy - first.sum_gy) / (float)n,
        gz = (last.sum_gz - first.sum_gz) / (float)n;
    out->imu.gyro_dps_x10 = st_norm((int)(gx * 10.0f / last.gyro_lsb_per_dps), (int)(gy * 10.0f / last.gyro_lsb_per_dps),
        (int)(gz * 10.0f / last.gyro_lsb_per_dps));
    out->tilt_deg_x10 = st_tilt_deg_x10(out->ax_mg, out->ay_mg, out->az_mg);
}
#else
static void imu_window(uint32_t window_ms, imu_window_t *out) {
    memset(out, 0, sizeof(*out));
    out->tilt_deg_x10 = -1;
    pause_ms(window_ms);
}
#endif

static bool battery_mv(int *mv) {
    core_sample_t sample;
    openmbot_core_snapshot(MBUILD_BATTERY, 1, &sample);
    const bool fresh = sample.receipt_us && esp_timer_get_time() - sample.receipt_us < 3000000
        && sample.result == MBUILD_SAMPLE;
    *mv = fresh ? sample.wire_value : 0;
    return fresh;
}

// The one place POST reads the power situation from: shield supervisor state, chassis-rail sense and battery mV.
// When the unified power-state model (operating_state) lands, only this function changes.
typedef struct {
    shield_state_t shield;
    bool needs_power_cycle;
    bool chassis_on;   // the chassis rail is on (sense when trusted, else implied by the shield state)
    int battery_mv;    // <= 0 unknown
} power_view_t;

static power_view_t power_view(void) {
    const shield_status_t shield = openmbot_shield_status();
    const chassis_sense_t sense = openmbot_chassis_sense();
    power_view_t view = {.shield = shield.state, .needs_power_cycle = shield.needs_power_cycle};
    view.chassis_on = shield.state != SHIELD_CHASSIS_OFF;
    if (sense.use && sense.valid) {
        view.chassis_on = sense.high_is_on ? sense.mv >= sense.threshold_mv : sense.mv < sense.threshold_mv;
    }
    battery_mv(&view.battery_mv);
    return view;
}

// hw() -> {cpu, i2c, imu, shield, battery: (result, reason, value)} plus imu detail. Blocks about 260 ms.
static mp_obj_t selftest_hw(void) {
    boot_init();
    mp_obj_t dict = mp_obj_new_dict(0);
    uint8_t result, reason;

    // cpu: reason of the last reset, free internal heap, an unfinished reset record
    const esp_reset_reason_t rr = esp_reset_reason();
    const uint32_t heap = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    hw_reset_record_t last;
    const bool unfinished = openmbot_hw_last_reset(&last) && !last.finished;
    result = ST_OK;
    reason = ST_R_NONE;
    if (rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT
            || rr == ESP_RST_BROWNOUT || unfinished || heap < 30000) {
        result = ST_WARN;
        reason = heap < 30000 ? ST_R_RANGE : ST_R_OTHER;
    }
    put(dict, "cpu", check_tuple(result, reason, (int)(heap / 1024)));

    // i2c: both AW9523B expanders (0x58, 0x5B) answer one read
    #if OPENMBOT_BOARD_IO
    uint8_t inputs[4];
    const bool expanders = board_io_expander_inputs(inputs);
    put(dict, "i2c", check_tuple(expanders ? ST_OK : ST_FAIL, expanders ? ST_R_NONE : ST_R_ABSENT, expanders));
    #else
    put(dict, "i2c", check_tuple(ST_SKIPPED, ST_R_OFF, 0));
    #endif

    // imu: identity, gyro valid and quiet, accel about 1 g
    imu_window_t window;
    MP_THREAD_GIL_EXIT();
    imu_window(250, &window);
    MP_THREAD_GIL_ENTER();
    st_eval_imu(&window.imu, &result, &reason);
    put(dict, "imu", check_tuple(result, reason, window.imu.accel_mg));
    put(dict, "tilt_deg_x10", mp_obj_new_int(window.tilt_deg_x10));
    put(dict, "gyro_dps_x10", mp_obj_new_int(window.imu.gyro_dps_x10));
    put(dict, "accel_mg", mp_obj_new_int(window.imu.accel_mg));
    put(dict, "who_am_i", mp_obj_new_int(window.imu.who_am_i));

    // shield: ok / chassis off (warn: motors and modules have no power) / silent or unpowered (fail)
    const power_view_t power = power_view();
    if (power.needs_power_cycle || power.shield == SHIELD_SILENT || power.shield == SHIELD_UNPOWERED) {
        result = ST_FAIL;
        reason = power.shield == SHIELD_UNPOWERED ? ST_R_PREREQ : ST_R_ABSENT;
    } else if (power.shield == SHIELD_CHASSIS_OFF || !power.chassis_on) {
        result = ST_WARN;
        reason = ST_R_PREREQ;
    } else {
        result = ST_OK;
        reason = ST_R_NONE;
    }
    put(dict, "shield", check_tuple(result, reason, power.shield));
    put(dict, "needs_power_cycle", mp_obj_new_bool(power.needs_power_cycle));
    put(dict, "chassis_on", mp_obj_new_bool(power.chassis_on));

    // battery
    st_eval_battery(power.battery_mv, &result, &reason);
    put(dict, "battery", check_tuple(result, reason, power.battery_mv));
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(selftest_hw_obj, selftest_hw);

/* ---- motor twitch ---- */

#if OPENMBOT_MOTION && OPENMBOT_IMU
static bool read_encoders(int32_t out[2]) {
    core_sample_t wheels[2];
    openmbot_core_snapshot(MBUILD_LEFT_ENCODER, 2, wheels);
    const int64_t now = esp_timer_get_time();
    for (int i = 0; i < 2; ++i) {
        if (!wheels[i].receipt_us || now - wheels[i].receipt_us >= ENCODER_MAX_AGE_US) {
            return false;
        }
        out[i] = wheels[i].wire_value;
    }
    return true;
}

static int absolute(int value) {
    return value < 0 ? -value : value;
}

// One pulse; returns an st_abort_t (0 = completed) or -1 (refused before moving). delta[] = encoder change from
// the start until the end of the settle time.
static int pulse(int wheel, int sign, int rest_mg, int delta[2]) {
    int32_t linear, angular, start[2], end[2];
    delta[0] = delta[1] = 0;
    st_twitch_command(wheel, sign, &linear, &angular);
    if (!read_encoders(start) || !openmbot_motion_arm(MOTION_SELFTEST)) {
        return -1;
    }
    if (!openmbot_motion_drive(MOTION_SELFTEST, linear, angular, ST_TWITCH_LEASE_MS)) {
        openmbot_motion_disarm_owner(MOTION_SELFTEST, MOTION_REQUESTED_STOP);
        return -1;
    }
    int abort_code = ST_ABORT_NONE;
    const int64_t t0 = esp_timer_get_time();
    for (;;) {
        const int64_t elapsed_ms = (esp_timer_get_time() - t0) / 1000;
        const openmbot_imu_t imu = openmbot_imu_read();
        int32_t now_enc[2];
        const bool fresh = read_encoders(now_enc);
        st_monitor_t m = {
            .accel_dev_mg = imu.accel_lsb_per_g > 0
                ? absolute(st_norm((int)(imu.ax * 1000.0f / imu.accel_lsb_per_g), (int)(imu.ay * 1000.0f / imu.accel_lsb_per_g),
                    (int)(imu.az * 1000.0f / imu.accel_lsb_per_g)) - rest_mg) : 0,
            .gyro_dps_x10 = imu.gyro_lsb_per_dps > 0
                ? st_norm((int)(imu.gx * 10.0f / imu.gyro_lsb_per_dps), (int)(imu.gy * 10.0f / imu.gyro_lsb_per_dps),
                    (int)(imu.gz * 10.0f / imu.gyro_lsb_per_dps)) : 0,
            .own_delta_deg = fresh ? absolute(now_enc[wheel] - start[wheel]) : 0,
            .other_delta_deg = fresh ? absolute(now_enc[1 - wheel] - start[1 - wheel]) : 0,
            .imu_age_ms = imu.last_us ? (int)((esp_timer_get_time() - imu.last_us) / 1000) : 1000,
            .owner_lost = openmbot_motion_status().owner != MOTION_SELFTEST,
        };
        abort_code = st_twitch_abort(&m);
        if (abort_code != ST_ABORT_NONE || elapsed_ms >= ST_TWITCH_ACTIVE_MS) {
            break;
        }
        pause_ms(10);
    }
    openmbot_motion_disarm_owner(MOTION_SELFTEST, MOTION_REQUESTED_STOP);
    pause_ms(ST_TWITCH_SETTLE_MS);
    if (read_encoders(end)) {
        delta[0] = end[0] - start[0];
        delta[1] = end[1] - start[1];
    }
    return abort_code;
}
#endif

// motor() -> {left: (result, reason, forward_deg, back_deg), right: ..., skipped: reason, abort: code}.
// Runs left forward/back, then right forward/back (about 1.4 s) under MOTION_SELFTEST. Never raises.
static mp_obj_t selftest_motor(void) {
    boot_init();
    rtc.motor_build = boot.build;  // the twitch is consumed for this power session whatever the outcome
    mp_obj_t dict = mp_obj_new_dict(0);
    uint8_t result[2] = {ST_SKIPPED, ST_SKIPPED}, reason[2] = {ST_R_OTHER, ST_R_OTHER};
    int forward[2] = {0, 0}, back[2] = {0, 0}, abort_code = 0, skipped = ST_R_OTHER;
    #if OPENMBOT_MOTION && OPENMBOT_IMU
    imu_window_t window;
    MP_THREAD_GIL_EXIT();  // no MicroPython object is touched until the verdicts are final
    imu_window(200, &window);
    int32_t enc[2];
    const power_view_t power = power_view();
    const openmbot_motion_status_t motion = openmbot_motion_status();
    const st_motor_gate_t gate = {
        .shield_ok = power.shield == SHIELD_OK && !power.needs_power_cycle && power.chassis_on,
        .battery_mv = power.battery_mv,
        .tilt_deg_x10 = window.tilt_deg_x10, .imu_ok = window.imu.present && window.imu.gyro_valid,
        .at_rest = window.imu.gyro_dps_x10 < ST_GYRO_REST_DPS_X10 && window.imu.accel_mg >= ST_ACCEL_MIN_MG
            && window.imu.accel_mg <= ST_ACCEL_MAX_MG,
        .encoders_fresh = read_encoders(enc), .maintenance = motion.maintenance, .motion_owner = motion.owner,
    };
    skipped = st_motor_gate(&gate);
    if (skipped == ST_R_NONE) {
        for (int wheel = 0; wheel < 2 && abort_code == 0; ++wheel) {
            int delta[2];
            int code = pulse(wheel, 1, window.imu.accel_mg, delta);
            if (code < 0) {
                skipped = ST_R_BUSY;
                break;
            }
            forward[wheel] = delta[wheel];
            if (code == 0) {
                code = pulse(wheel, -1, window.imu.accel_mg, delta);
                if (code < 0) {
                    skipped = ST_R_BUSY;
                    break;
                }
                back[wheel] = delta[wheel];
            }
            if (code != 0) {
                abort_code = code;
                // carried or falling (IMU) is a warning, an encoder runaway is a fault
                result[wheel] = (code == ST_ABORT_OWN || code == ST_ABORT_OTHER) ? ST_FAIL : ST_WARN;
                reason[wheel] = ST_R_ABORTED;
                break;
            }
            st_wheel_verdict(forward[wheel], back[wheel], &result[wheel], &reason[wheel]);
        }
        if (skipped == ST_R_NONE) {
            for (int wheel = 0; wheel < 2; ++wheel) {
                if (result[wheel] == ST_SKIPPED) {
                    reason[wheel] = ST_R_ABORTED;  // the sequence stopped before this wheel
                }
            }
        } else {
            for (int wheel = 0; wheel < 2; ++wheel) {
                reason[wheel] = result[wheel] == ST_SKIPPED ? skipped : reason[wheel];
            }
        }
    } else {
        reason[0] = reason[1] = skipped;
    }
    MP_THREAD_GIL_ENTER();
    #else
    reason[0] = reason[1] = ST_R_OFF;
    #endif
    static const char *const names[2] = {"left", "right"};
    for (int wheel = 0; wheel < 2; ++wheel) {
        mp_obj_t items[4] = {MP_OBJ_NEW_SMALL_INT(result[wheel]), MP_OBJ_NEW_SMALL_INT(reason[wheel]),
            mp_obj_new_int(forward[wheel]), mp_obj_new_int(back[wheel])};
        put(dict, names[wheel], mp_obj_new_tuple(4, items));
    }
    put(dict, "skipped", MP_OBJ_NEW_SMALL_INT(skipped));
    put(dict, "abort", MP_OBJ_NEW_SMALL_INT(abort_code));
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(selftest_motor_obj, selftest_motor);

/* ---- record ---- */

// store(results, reasons, trigger, motors, running[, summary, severity]): publish the record (RTC-independent RAM
// copy for MAVLink); a summary becomes the one-shot STATUSTEXT.
static mp_obj_t selftest_store(size_t n_args, const mp_obj_t *args) {
    mp_buffer_info_t results, reasons;
    mp_get_buffer_raise(args[0], &results, MP_BUFFER_READ);
    mp_get_buffer_raise(args[1], &reasons, MP_BUFFER_READ);
    if (results.len != ST_SLOTS || reasons.len != ST_SLOTS) {
        mp_raise_ValueError(MP_ERROR_TEXT("16 results and reasons"));
    }
    boot_init();
    portENTER_CRITICAL(&lock);
    if (!record.valid || !record.running) {
        ++rtc.seq;
    }
    record.valid = true;
    record.running = mp_obj_is_true(args[4]);
    record.trigger = (uint8_t)mp_obj_get_int(args[2]);
    record.motors = mp_obj_is_true(args[3]);
    record.seq = rtc.seq;
    record.time_ms = (uint32_t)(esp_timer_get_time() / 1000);
    memcpy(record.result, results.buf, ST_SLOTS);
    memcpy(record.reason, reasons.buf, ST_SLOTS);
    record.outcome = (uint8_t)st_aggregate(record.result, ST_CHECK_COUNT, &record.counts);
    if (n_args > 5 && args[5] != mp_const_none && !record.running) {
        size_t length;
        const char *summary = mp_obj_str_get_data(args[5], &length);
        length = length > 50 ? 50 : length;
        memcpy(text, summary, length);
        text[length] = 0;
        text_severity = (uint8_t)(n_args > 6 ? mp_obj_get_int(args[6]) : 6);
        text_pending = true;
    }
    portEXIT_CRITICAL(&lock);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(selftest_store_obj, 5, 7, selftest_store);

// The record as a dict (health()['post'] and native_selftest.record()), None before the first run.
mp_obj_t openmbot_selftest_health_dict(void) {
    selftest_record_t r;
    if (!openmbot_selftest_record(&r)) {
        return mp_const_none;
    }
    mp_obj_t dict = mp_obj_new_dict(0);
    put(dict, "outcome", mp_obj_new_str(st_outcome_name(r.outcome), strlen(st_outcome_name(r.outcome))));
    put(dict, "trigger", mp_obj_new_str(st_trigger_name(r.trigger), strlen(st_trigger_name(r.trigger))));
    put(dict, "motors", mp_obj_new_bool(r.motors));
    put(dict, "running", mp_obj_new_bool(r.running));
    put(dict, "seq", MP_OBJ_NEW_SMALL_INT(r.seq));
    put(dict, "time_ms", mp_obj_new_int_from_uint(r.time_ms));
    mp_obj_t counts = mp_obj_new_dict(0);
    put(counts, "ok", MP_OBJ_NEW_SMALL_INT(r.counts.ok));
    put(counts, "warn", MP_OBJ_NEW_SMALL_INT(r.counts.warn));
    put(counts, "fail", MP_OBJ_NEW_SMALL_INT(r.counts.fail));
    put(counts, "skipped", MP_OBJ_NEW_SMALL_INT(r.counts.skipped));
    put(dict, "counts", counts);
    mp_obj_t checks = mp_obj_new_dict(0);
    for (unsigned i = 0; i < ST_CHECK_COUNT; ++i) {
        mp_obj_t entry = mp_obj_new_dict(0);
        put(entry, "result", mp_obj_new_str(st_result_name(r.result[i]), strlen(st_result_name(r.result[i]))));
        put(entry, "reason", mp_obj_new_str(st_reason_name(r.reason[i]), strlen(st_reason_name(r.reason[i]))));
        put(checks, st_check_name(i), entry);
    }
    put(dict, "checks", checks);
    return dict;
}
static mp_obj_t selftest_get_record(void) {
    return openmbot_selftest_health_dict();
}
static MP_DEFINE_CONST_FUN_OBJ_0(selftest_record_obj, selftest_get_record);

// request() -> None | 1 (rerun without motors) | 2 (rerun with the motor twitch); consumes the request.
static mp_obj_t selftest_take_request(void) {
    portENTER_CRITICAL(&lock);
    const bool pending = request_pending;
    const bool motors = request_motors;
    request_pending = false;
    portEXIT_CRITICAL(&lock);
    return pending ? MP_OBJ_NEW_SMALL_INT(motors ? 2 : 1) : mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(selftest_request_obj, selftest_take_request);

static const mp_rom_map_elem_t selftest_globals[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_native_selftest) },
    { MP_ROM_QSTR(MP_QSTR_boot), MP_ROM_PTR(&selftest_boot_obj) },
    { MP_ROM_QSTR(MP_QSTR_plan), MP_ROM_PTR(&selftest_plan_obj) },
    { MP_ROM_QSTR(MP_QSTR_hw), MP_ROM_PTR(&selftest_hw_obj) },
    { MP_ROM_QSTR(MP_QSTR_motor), MP_ROM_PTR(&selftest_motor_obj) },
    { MP_ROM_QSTR(MP_QSTR_store), MP_ROM_PTR(&selftest_store_obj) },
    { MP_ROM_QSTR(MP_QSTR_record), MP_ROM_PTR(&selftest_record_obj) },
    { MP_ROM_QSTR(MP_QSTR_request), MP_ROM_PTR(&selftest_request_obj) },
};
static MP_DEFINE_CONST_DICT(selftest_dict, selftest_globals);
const mp_obj_module_t selftest_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&selftest_dict,
};
MP_REGISTER_MODULE(MP_QSTR_native_selftest, selftest_module);
