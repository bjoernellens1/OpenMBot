/* SPDX-License-Identifier: MIT */
#include "power_state.h"

#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "chassis_sense.h"
#include "core_state.h"
#include "drivers/mbuild.h"
#include "native_link.h"
#include "shield_supervisor.h"

#define STEP_PERIOD_US 250000
#define MESSAGE_STABLE_MS 2000  // an operating state must hold this long before a STATUSTEXT announces it
enum { QUEUE_LENGTH = 4, TEXT_MAX = 50 };

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static ps_state_t logic;
static ps_config_t config;
static openmbot_power_state_t published;
static int64_t last_step_us;
static bool initialised;
static ps_op_t announced_op;
static ps_chassis_t announced_chassis;
static ps_op_t candidate_op = PS_OP_UNKNOWN;
static uint32_t candidate_since_ms;
static uint32_t critical_since_ms;
static struct {
    char text[QUEUE_LENGTH][TEXT_MAX];
    int8_t severity[QUEUE_LENGTH];
    uint8_t head, count;
} queue;

static void enqueue(const char *text, int severity) {
    // Called with the lock held. A full queue drops the oldest entry.
    if (queue.count == QUEUE_LENGTH) {
        queue.head = (uint8_t)((queue.head + 1) % QUEUE_LENGTH);
        --queue.count;
    }
    const unsigned slot = (queue.head + queue.count) % QUEUE_LENGTH;
    strncpy(queue.text[slot], text, TEXT_MAX - 1);
    queue.text[slot][TEXT_MAX - 1] = 0;
    queue.severity[slot] = (int8_t)severity;
    ++queue.count;
}

static ps_getter_t as_getter(const mbuild_power_getter_t *raw, int64_t now_us) {
    ps_getter_t out = {.value = -1, .age_ms = UINT32_MAX};
    if (raw->receipt_us != 0) {
        out.value = raw->value[0];
        out.age_ms = (uint32_t)((now_us - raw->receipt_us) / 1000);
    }
    return out;
}

void openmbot_power_state_step(int64_t now_us) {
    if (initialised && now_us - last_step_us < STEP_PERIOD_US) {
        return;
    }
    last_step_us = now_us;
    const uint32_t now_ms = (uint32_t)(now_us / 1000);
    if (!initialised) {
        initialised = true;
        ps_config_default(&config);
        ps_state_init(&logic);
    }
    mbuild_power_raw_t raw;
    mbuild_power_raw(&raw);
    core_sample_t battery;
    openmbot_core_snapshot(MBUILD_BATTERY, 1, &battery);
    const shield_status_t shield = openmbot_shield_status();
    const chassis_sense_t sense = openmbot_chassis_sense();
    ps_inputs_t in = {
        .now_ms = now_ms,
        .battery_mv = -1,
        .battery_age_ms = UINT32_MAX,
        .g117 = as_getter(&raw.getter[0], now_us), .g118 = as_getter(&raw.getter[1], now_us),
        .g119 = as_getter(&raw.getter[2], now_us), .g120 = as_getter(&raw.getter[3], now_us),
        .g121 = as_getter(&raw.getter[4], now_us),
        .g123_age_ms = raw.getter[5].receipt_us ? (uint32_t)((now_us - raw.getter[5].receipt_us) / 1000) : UINT32_MAX,
        .chassis_mv = sense.valid ? sense.mv : -1,
        .chassis_threshold_mv = sense.threshold_mv,
        .chassis_high_is_on = sense.high_is_on,
        .modules_ever_seen = shield.modules_ever_seen,
        .modules_now = shield.modules_now,
        .shield_needs_power_cycle = shield.needs_power_cycle,
        .usb_link_age_ms = openmbot_link_usb_frame_age_ms(),
    };
    memcpy(in.g123, raw.getter[5].value, sizeof(in.g123));
    if (battery.result == MBUILD_SAMPLE && battery.receipt_us != 0) {
        in.battery_mv = battery.wire_value;
        in.battery_age_ms = (uint32_t)((now_us - battery.receipt_us) / 1000);
    }
    ps_result_t result;
    ps_step(&logic, &config, &in, &result);

    if (result.level == PS_LEVEL_CRITICAL && result.op == PS_OP_BATTERY_CRITICAL) {
        if (critical_since_ms == 0) {
            critical_since_ms = now_ms ? now_ms : 1;
        }
    } else {
        critical_since_ms = 0;
    }
    char text[TEXT_MAX];
    int severity = -1;
    if (result.op != candidate_op) {
        candidate_op = result.op;
        candidate_since_ms = now_ms;
    }
    const bool stable = now_ms - candidate_since_ms >= MESSAGE_STABLE_MS;

    portENTER_CRITICAL(&lock);
    openmbot_power_state_t next = {
        .valid = true, .result = result, .updated_ms = now_ms,
        .since_ms = published.valid && published.result.op == result.op ? published.since_ms : now_ms,
        .changes = published.changes + (published.valid && published.result.op != result.op ? 1u : 0u),
        .critical_ms = critical_since_ms ? now_ms - critical_since_ms + 1 : 0,
        .battery_raw_mv = in.battery_mv, .battery_age_ms = in.battery_age_ms,
        .chassis_mv = in.chassis_mv, .usb_link_age_ms = in.usb_link_age_ms,
    };
    const ps_getter_t order[5] = {in.g117, in.g118, in.g119, in.g120, in.g121};
    for (unsigned i = 0; i < 5; ++i) {
        next.getter[i] = order[i].value;
        next.getter_age_ms[i] = order[i].age_ms;
    }
    next.getter[5] = raw.getter[5].receipt_us ? in.g123[0] : -1;
    next.getter_age_ms[5] = in.g123_age_ms;
    memcpy(next.getter123, in.g123, sizeof(next.getter123));
    published = next;
    if (stable && result.op != PS_OP_UNKNOWN) {
        severity = ps_transition_text(announced_op, announced_chassis, &result, text, sizeof(text));
        if (severity >= 0) {
            enqueue(text, severity);
            announced_op = result.op;
            announced_chassis = result.chassis;
        }
    }
    portEXIT_CRITICAL(&lock);
}

openmbot_power_state_t openmbot_power_state(void) {
    openmbot_power_state_t copy;
    portENTER_CRITICAL(&lock);
    copy = published;
    portEXIT_CRITICAL(&lock);
    return copy;
}

bool openmbot_power_chassis_off(void) {
    return published.valid && published.result.chassis == PS_CHASSIS_OFF;
}

ps_motion_block_t openmbot_power_motion_block(void) {
    portENTER_CRITICAL(&lock);
    const ps_motion_block_t block = published.valid ? ps_motion_block(&published.result) : PS_MOTION_OK;
    portEXIT_CRITICAL(&lock);
    return block;
}

int openmbot_power_take_message(char *text, size_t size) {
    int severity = -1;
    portENTER_CRITICAL(&lock);
    if (queue.count > 0) {
        strncpy(text, queue.text[queue.head], size - 1);
        text[size - 1] = 0;
        severity = queue.severity[queue.head];
        queue.head = (uint8_t)((queue.head + 1) % QUEUE_LENGTH);
        --queue.count;
    }
    portEXIT_CRITICAL(&lock);
    return severity;
}
