/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "drivers.h"
#include "ultrasonic.h"
#include "../stamp.h"

ultrasonic_t g_ultrasonic;

void ultrasonic_init(ultrasonic_t *u) {
    memset(u, 0, sizeof(*u));
    u->mode = MBUILD_REPORT_PERIODIC;
    u->period_ms = ULTRASONIC_DEFAULT_PERIOD_MS;
}

void ultrasonic_set_block(ultrasonic_t *u, uint8_t block) {
    drivers_lock();
    u->block = block;
    u->configured = false;
    u->last_push_us = 0;
    u->pending = false;
    u->pushing = false;
    drivers_unlock();
}

void ultrasonic_configure(ultrasonic_t *u, uint8_t mode, uint32_t period_ms) {
    drivers_lock();
    u->mode = mode;
    u->period_ms = period_ms < 10 ? 10 : period_ms > 5000 ? 5000 : period_ms;
    u->configured = false;
    u->last_push_us = 0;
    u->pushing = false;
    drivers_unlock();
}

size_t ultrasonic_config_frame(ultrasonic_t *u, int64_t now_us, uint8_t *out) {
    drivers_lock();
    const uint8_t block = u->block;
    const uint8_t mode = u->mode;
    const uint32_t period_ms = u->period_ms;
    const bool configured = u->configured;
    const int64_t last_config_us = u->last_config_us;
    const int64_t last_push_us = u->last_push_us;
    if (block == 0) {
        drivers_unlock();
        return 0;  // not enumerated: keep the proven polling at block 1
    }
    bool retry = configured && mode != MBUILD_REPORT_OFF
        && now_us - last_config_us >= ULTRASONIC_RECONFIGURE_US
        && (last_push_us == 0 || now_us - last_push_us >= 2 * (int64_t)period_ms * 1000);
    if (configured && !retry) {
        drivers_unlock();
        return 0;
    }
    u->configured = true;
    u->configured_us = now_us;
    u->last_config_us = now_us;
    drivers_unlock();
    return mbuild_frame_report_mode(out, block, MBUILD_TYPE_LED_ULTRASONIC,
        MBUILD_CMD_ULTRASONIC_REPORT, mode,
        mode == MBUILD_REPORT_OFF ? 0 : period_ms);
}

bool ultrasonic_on_frame(ultrasonic_t *u, const uint8_t *body, size_t length, int64_t now_us,
                         int64_t first_byte_us) {
    // block, 0x63, 0x0f, 0x01 (get_centimeter), five float groups, checksum.
    if (u->block == 0 || length != 10 || body[0] != u->block || body[1] != 0x63
            || body[2] != 0x0f || body[3] != 0x01) {
        return false;
    }
    int32_t mm = 0;
    mbuild_result_t result = mbuild_decode_sonar(body + 4, &mm);
    drivers_lock();
    if (result == MBUILD_MISSED) {
        ++u->bad_frames;
    } else {
        u->pending = true;
        u->result = result;
        u->millimeters = mm;
        u->receipt_us = now_us;
        u->stamp_us = stamp_echo_us(first_byte_us, mm);
        u->last_push_us = now_us;
        ++u->push_rx;
        u->no_echo += result == MBUILD_NO_ECHO;
    }
    drivers_unlock();
    return true;
}

bool ultrasonic_push_active(ultrasonic_t *u, int64_t now_us) {
    drivers_lock();
    bool active = u->block != 0 && u->mode != MBUILD_REPORT_OFF && u->configured
        && u->last_push_us != 0 && now_us - u->last_push_us < 2 * (int64_t)u->period_ms * 1000;
    if (u->pushing && !active) {
        ++u->fallbacks;
    }
    u->pushing = active;
    drivers_unlock();
    return active;
}

bool ultrasonic_take(ultrasonic_t *u, mbuild_result_t *result, int32_t *millimeters, int64_t *receipt_us,
                     int64_t *stamp_us) {
    drivers_lock();
    bool had = u->pending;
    if (had) {
        *result = u->result;
        *millimeters = u->millimeters;
        *receipt_us = u->receipt_us;
        *stamp_us = u->stamp_us;
        u->pending = false;
    }
    drivers_unlock();
    return had;
}
