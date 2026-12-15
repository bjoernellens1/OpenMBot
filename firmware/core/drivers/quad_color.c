/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "drivers.h"
#include "quad_color.h"

quad_color_t g_quad_color;

void quad_color_init(quad_color_t *q) {
    memset(q, 0, sizeof(*q));
    q->mode = MBUILD_REPORT_ON_CHANGE;
    q->period_ms = QUAD_COLOR_DEFAULT_PERIOD_MS;
}

void quad_color_set_block(quad_color_t *q, uint8_t block) {
    drivers_lock();
    q->block = block;
    q->configured = false;
    q->last_push_us = 0;
    q->last_frame_us = 0;
    q->missed_changes = 0;
    q->poll_pending = false;
    q->pushing = false;
    drivers_unlock();
}

void quad_color_configure(quad_color_t *q, uint8_t mode, uint32_t period_ms) {
    drivers_lock();
    q->mode = mode;
    q->period_ms = period_ms < 10 ? 10 : period_ms > 5000 ? 5000 : period_ms;
    q->configured = false;
    q->last_push_us = 0;
    q->last_frame_us = 0;
    q->missed_changes = 0;
    q->pushing = false;
    drivers_unlock();
}

static bool push_fresh(const quad_color_t *q, int64_t now_us) {
    if (q->mode == MBUILD_REPORT_ON_CHANGE) {
        // Quiet is normal: the module is alive while pushes or keep-alive replies keep arriving.
        return q->last_frame_us != 0 && now_us - q->last_frame_us < 2 * QUAD_COLOR_KEEPALIVE_US;
    }
    return q->last_push_us != 0 && now_us - q->last_push_us < 2 * (int64_t)q->period_ms * 1000;
}

int64_t quad_color_fresh_us(const quad_color_t *q) {
    return q->mode == MBUILD_REPORT_ON_CHANGE ? 2 * QUAD_COLOR_KEEPALIVE_US : QUAD_COLOR_FRESH_PERIODIC_US;
}

size_t quad_color_next_frame(quad_color_t *q, int64_t now_us, uint8_t *out) {
    if (q->block == 0) {
        return 0;
    }
    if (q->poll_pending && now_us - q->last_poll_us >= 50000) {
        q->poll_pending = false;  // no reply: a later frame is a push, not that reply
    }
    bool fresh = q->mode != MBUILD_REPORT_OFF && push_fresh(q, now_us);
    if (q->pushing && !fresh) {
        ++q->fallbacks;
    }
    q->pushing = fresh;
    if (q->mode != MBUILD_REPORT_OFF
            && (!q->configured
                || (!fresh && now_us - q->last_config_us >= QUAD_COLOR_RECONFIGURE_US))) {
        q->configured = true;
        q->last_config_us = now_us;
        return mbuild_frame_report_mode(out, q->block, MBUILD_TYPE_QUAD_COLOR,
            MBUILD_CMD_QUAD_COLOR_REPORT, q->mode, q->period_ms);
    }
    if (q->mode == MBUILD_REPORT_OFF && q->configured == false) {
        // Switched off: tell the module once, then poll.
        q->configured = true;
        q->last_config_us = now_us;
        return mbuild_frame_report_mode(out, q->block, MBUILD_TYPE_QUAD_COLOR,
            MBUILD_CMD_QUAD_COLOR_REPORT, MBUILD_REPORT_OFF, 0);
    }
    if (q->mode == MBUILD_REPORT_ON_CHANGE && fresh && !q->poll_pending
            && now_us - (q->last_frame_us > q->last_poll_us ? q->last_frame_us : q->last_poll_us) >= QUAD_COLOR_KEEPALIVE_US) {
        q->last_poll_us = now_us;  // keep-alive: one query, its reply proves the module is alive
        q->poll_pending = true;
        ++q->keepalives;
        return mbuild_frame_query(out, q->block, MBUILD_TYPE_QUAD_COLOR, MBUILD_CMD_QUAD_GET_COLOR);
    }
    if (!fresh && now_us - q->last_poll_us >= QUAD_COLOR_POLL_US) {
        q->last_poll_us = now_us;
        q->poll_pending = true;
        return mbuild_frame_query(out, q->block, MBUILD_TYPE_QUAD_COLOR, MBUILD_CMD_QUAD_GET_COLOR);
    }
    return 0;
}

bool quad_color_on_frame(quad_color_t *q, const uint8_t *body, size_t length, int64_t now_us,
                         int64_t first_byte_us) {
    // block, 0x63, 0x20, 0x06 (get_color), four BYTE values, checksum.
    if (q->block == 0 || length != 9 || body[0] != q->block || body[1] != 0x63
            || body[2] != 0x20 || body[3] != MBUILD_CMD_QUAD_GET_COLOR) {
        return false;
    }
    drivers_lock();
    const bool changed = q->receipt_us != 0 && memcmp(q->values, body + 4, 4) != 0;
    memcpy(q->values, body + 4, 4);
    q->receipt_us = now_us;
    q->stamp_us = first_byte_us;
    q->last_frame_us = now_us;
    ++q->sequence;
    if (q->poll_pending) {
        q->poll_pending = false;
        ++q->poll_rx;
        if (q->mode == MBUILD_REPORT_ON_CHANGE && q->last_push_us != 0 && changed) {
            // The module pushed before, yet a value changed without a push: on-change reporting is not reliable.
            if (++q->missed_changes >= QUAD_COLOR_MISSED_CHANGES) {
                q->mode = MBUILD_REPORT_PERIODIC;
                q->configured = false;
                q->last_push_us = 0;
                q->missed_changes = 0;
                ++q->demotions;
            }
        } else if (q->mode == MBUILD_REPORT_ON_CHANGE && !changed) {
            q->missed_changes = 0;
        }
    } else {
        q->last_push_us = now_us;
        ++q->push_rx;
    }
    drivers_unlock();
    return true;
}

bool quad_color_read(const quad_color_t *q, uint8_t values[4], int64_t *receipt_us, uint32_t *sequence) {
    drivers_lock();
    bool any = q->receipt_us != 0;
    memcpy(values, q->values, 4);
    *receipt_us = q->receipt_us;
    *sequence = q->sequence;
    drivers_unlock();
    return any;
}
