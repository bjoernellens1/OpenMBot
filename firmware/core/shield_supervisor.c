/* SPDX-License-Identifier: MIT */
#include "shield_supervisor.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "chassis_sense.h"
#include "core_state.h"
#include "drivers.h"
#include "motion.h"

#define STEP_PERIOD_US 250000

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static shield_recovery_t recovery;
static shield_status_t published = {.reply_age_ms = UINT32_MAX, .chassis_mv = -1};
static int64_t last_step_us;
static bool initialised;
static int32_t last_battery = -1;
static uint32_t last_battery_change_ms;
static volatile bool modules_ever_seen;
static volatile uint8_t modules_now;

void openmbot_shield_note_enumeration(uint8_t modules) {
    modules_now = modules;
    if (modules > 0) {
        modules_ever_seen = true;
    }
}

shield_action_t openmbot_shield_step(int64_t now_us) {
    if (initialised && now_us - last_step_us < STEP_PERIOD_US) {
        return SHIELD_ACT_NONE;
    }
    last_step_us = now_us;
    const uint32_t now_ms = (uint32_t)(now_us / 1000);
    if (!initialised) {
        initialised = true;
        shield_recovery_init(&recovery, now_ms);
        last_battery_change_ms = now_ms;
    }
    shield_inputs_t in = {.now_ms = now_ms, .chassis_mv = -1};
    const driver_health_t battery = drivers_get(DRV_BATTERY);
    const driver_health_t encoders = drivers_get(DRV_ENCODERS);
    const int64_t last_us = battery.last_us > encoders.last_us ? battery.last_us : encoders.last_us;
    in.reply_age_ms = last_us == 0 ? UINT32_MAX : (uint32_t)((now_us - last_us) / 1000);
    core_sample_t sample;
    openmbot_core_snapshot(MBUILD_BATTERY, 1, &sample);
    if (sample.result == MBUILD_SAMPLE && sample.wire_value != last_battery) {
        last_battery = sample.wire_value;
        last_battery_change_ms = now_ms;
    }
    const bool answering = in.reply_age_ms != UINT32_MAX && in.reply_age_ms <= SHIELD_ALIVE_MS;
    in.battery_constant_ms = answering ? now_ms - last_battery_change_ms : 0;
    const chassis_sense_t sense = openmbot_chassis_sense();
    const bool use_sense = sense.use && sense.valid;
    in.chassis_mv = use_sense ? sense.mv : -1;
    in.chassis_threshold_mv = sense.threshold_mv;
    in.chassis_high_is_on = sense.high_is_on;
    in.modules_ever_seen = modules_ever_seen;
    in.modules_now = modules_now;
    uint32_t stalls[16] = {0};
    openmbot_motion_stop_counts(stalls);
    in.motor_stage_dead = stalls[MOTION_WHEEL_STALLED] >= 2 && in.battery_constant_ms >= SHIELD_FROZEN_MS;
    const shield_state_t state = shield_classify(&in);
    shield_action_t action;
    portENTER_CRITICAL(&lock);
    action = shield_recovery_step(&recovery, state, now_ms);
    published.state = recovery.state;
    published.needs_power_cycle = recovery.needs_power_cycle;
    published.attempts = recovery.attempts;
    published.since_ms = recovery.since_ms;
    published.recoveries = recovery.recoveries;
    published.reply_age_ms = in.reply_age_ms;
    published.battery_constant_ms = in.battery_constant_ms;
    published.chassis_mv = sense.valid ? sense.mv : -1;
    published.chassis_used = use_sense;
    published.modules_ever_seen = modules_ever_seen;
    published.modules_now = modules_now;
    portEXIT_CRITICAL(&lock);
    return action;
}

shield_status_t openmbot_shield_status(void) {
    shield_status_t copy;
    portENTER_CRITICAL(&lock);
    copy = published;
    portEXIT_CRITICAL(&lock);
    return copy;
}
