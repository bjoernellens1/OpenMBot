/* SPDX-License-Identifier: MIT */

/* Pure gamepad teleoperation logic: stick-to-twist mapping and the arm/disarm
 * state machine. No ESP-IDF, Bluepad32 or heap dependency, so the host test compiles this
 * header with gcc and checks it against a Python mirror (tests/test_gamepad.py). */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define GP_AXIS_FULL 512          /* Bluepad32 stick range -512..511 */
#define GP_TRIGGER_FULL 1023      /* Bluepad32 trigger range 0..1023 */
#define GP_DEADZONE_PM 120        /* 0.12 of full deflection, in per mille */
#define GP_NORMAL_LINEAR_MM_S 400
#define GP_NORMAL_ANGULAR_MRAD_S 1600
#define GP_MAX_LINEAR_MM_S 850    /* equals MAX_LINEAR_MM_S in motion.c */
#define GP_MAX_ANGULAR_MRAD_S 4000
#define GP_ARM_HOLD_MS 1000
#define GP_STALE_MS 250
#define GP_LEASE_MS 300           /* renewed at the controller report rate */
#define GP_PRECISION_PERCENT 25
#define GP_STANDARD_PERCENT 50
#define GP_FULL_PERCENT 100

/* Bluetooth airtime switches (docs/GAMEPAD.md "Cost and coexistence"); each is one constant. */
#define GP_DS4_POLL_MS 10          /* DS4 input report interval; 0 keeps Bluepad32's 4 ms (250 Hz) */
#define GP_SNIFF_ENABLE 1          /* request sniff mode on the ACL link once the controller is ready */
#define GP_SNIFF_MIN_SLOTS 16      /* 0.625 ms slots, even: 10 ms */
#define GP_SNIFF_MAX_SLOTS 24      /* 15 ms: at most this much added input latency */
#define GP_SNIFF_ATTEMPT 2
#define GP_SNIFF_TIMEOUT 1
#define GP_SNIFF_MAX_REQUESTS 3    /* sniff requests per connection before giving up */
#define GP_COEX_SNIFF_WIFI 1       /* 1: prefer Wi-Fi while connected and sniffing; 0: balance */

/* Byte 2 of DS4 output report 0x11: 0xC0 (HID alone, CRC) plus the poll interval in ms (1..62).
 * 0 or an out-of-range request keeps the controller default as sent by Bluepad32 (0xC4, 4 ms). */
static inline uint8_t gp_ds4_poll_flags(uint32_t interval_ms) {
    return (interval_ms >= 1 && interval_ms <= 62) ? (uint8_t)(0xC0 | interval_ms) : 0xC4;
}

typedef enum { GP_DISCONNECTED, GP_DISARMED, GP_ARMED } gp_mode_t;
typedef enum { GP_ACT_NONE, GP_ACT_ARMED, GP_ACT_DRIVE, GP_ACT_STOP, GP_ACT_DISARM } gp_action_t;

static inline uint32_t gp_lightbar_rgb(gp_mode_t mode) {
    return mode == GP_ARMED ? 0x00ff00 : (mode == GP_DISARMED ? 0xff7800 : 0);
}

typedef struct {
    gp_mode_t mode;
    bool holding;       /* L1+R1 held since hold_start_ms */
    bool need_release;  /* L1+R1 must be released before a new arm hold counts */
    bool driving;       /* the previous step requested a nonzero twist */
    bool speed_held;    /* one speed change per D-pad press */
    uint8_t speed_percent;
    uint32_t hold_start_ms;
    uint32_t last_report_ms;
} gp_machine_t;

typedef struct {
    uint32_t now_ms;
    int32_t ly, rx, r2;  /* left stick Y (up is negative), right stick X, R2 analog */
    bool l1, r1, circle, ps;
    bool speed_up, speed_down;
} gp_input_t;

typedef struct {
    gp_action_t action;
    int32_t linear_mm_s, angular_mrad_s;
} gp_output_t;

/* Deflection in per mille 0..1000 after the deadzone, rescaled so the edge of the deadzone is 0. */
static inline int32_t gp_axis_pm(int32_t axis) {
    int32_t magnitude = axis < 0 ? -axis : axis;
    if (magnitude > GP_AXIS_FULL) {
        magnitude = GP_AXIS_FULL;
    }
    int32_t pm = magnitude * 1000 / GP_AXIS_FULL;
    if (pm <= GP_DEADZONE_PM) {
        return 0;
    }
    pm = (pm - GP_DEADZONE_PM) * 1000 / (1000 - GP_DEADZONE_PM);
    return axis < 0 ? -pm : pm;
}

/* Left stick forward and right stick left are positive (angular positive turns left, as in Link). */
static inline void gp_twist(int32_t ly, int32_t rx, int32_t r2, int32_t *linear, int32_t *angular) {
    int32_t boost = r2 < 0 ? 0 : (r2 > GP_TRIGGER_FULL ? GP_TRIGGER_FULL : r2);
    int32_t boost_pm = boost * 1000 / GP_TRIGGER_FULL;
    int32_t linear_cap = GP_NORMAL_LINEAR_MM_S
        + (GP_MAX_LINEAR_MM_S - GP_NORMAL_LINEAR_MM_S) * boost_pm / 1000;
    int32_t angular_cap = GP_NORMAL_ANGULAR_MRAD_S
        + (GP_MAX_ANGULAR_MRAD_S - GP_NORMAL_ANGULAR_MRAD_S) * boost_pm / 1000;
    *linear = -gp_axis_pm(ly) * linear_cap / 1000;
    *angular = -gp_axis_pm(rx) * angular_cap / 1000;
}

static inline void gp_connect(gp_machine_t *m, uint32_t now_ms) {
    m->mode = GP_DISARMED;
    m->holding = false;
    m->need_release = true;  /* buttons held while connecting never arm */
    m->driving = false;
    m->speed_held = true;  /* ignore direction held during reconnect */
    m->speed_percent = GP_STANDARD_PERCENT;
    m->last_report_ms = now_ms;
}

static inline void gp_disconnect(gp_machine_t *m) {
    m->mode = GP_DISCONNECTED;
    m->holding = false;
    m->driving = false;
}

static inline void gp_disarm(gp_machine_t *m) {
    m->mode = GP_DISARMED;
    m->holding = false;
    m->need_release = true;
    m->driving = false;
}

/* One controller report. GP_ACT_ARMED reports the transition only; GP_ACT_STOP means the twist
 * returned to zero and the motion lease should be released. */
static inline gp_output_t gp_step(gp_machine_t *m, const gp_input_t *in) {
    gp_output_t out = {GP_ACT_NONE, 0, 0};
    if (m->mode == GP_DISCONNECTED) {
        return out;
    }
    m->last_report_ms = in->now_ms;
    bool speed_pressed = in->speed_up || in->speed_down;
    bool speed_edge = speed_pressed && !m->speed_held;
    m->speed_held = speed_pressed;
    if (in->circle || in->ps) {
        if (m->mode == GP_ARMED) {
            out.action = GP_ACT_DISARM;
        }
        gp_disarm(m);
        return out;
    }
    if (m->mode == GP_DISARMED) {
        if (speed_edge && !in->l1 && !in->r1 && in->speed_up != in->speed_down) {
            if (in->speed_up && m->speed_percent < GP_FULL_PERCENT) {
                m->speed_percent *= 2;
            } else if (in->speed_down && m->speed_percent > GP_PRECISION_PERCENT) {
                m->speed_percent /= 2;
            }
        }
        if (!(in->l1 && in->r1)) {
            m->holding = false;
            m->need_release = false;
        } else if (!m->need_release) {
            if (!m->holding) {
                m->holding = true;
                m->hold_start_ms = in->now_ms;
            } else if (in->now_ms - m->hold_start_ms >= GP_ARM_HOLD_MS) {
                int32_t linear, angular;
                gp_twist(in->ly, in->rx, 0, &linear, &angular);
                /* Arm only with centred sticks so the robot never starts moving on arming. */
                if (linear == 0 && angular == 0) {
                    m->mode = GP_ARMED;
                    m->holding = false;
                    out.action = GP_ACT_ARMED;
                }
            }
        }
        return out;
    }
    gp_twist(in->ly, in->rx, in->r2, &out.linear_mm_s, &out.angular_mrad_s);
    out.linear_mm_s = out.linear_mm_s * m->speed_percent / 100;
    out.angular_mrad_s = out.angular_mrad_s * m->speed_percent / 100;
    if (out.linear_mm_s == 0 && out.angular_mrad_s == 0) {
        out.action = m->driving ? GP_ACT_STOP : GP_ACT_NONE;
        m->driving = false;
    } else {
        out.action = GP_ACT_DRIVE;
        m->driving = true;
    }
    return out;
}

/* Watchdog: true when an armed controller was silent for more than GP_STALE_MS (now disarmed). */
static inline bool gp_timeout(gp_machine_t *m, uint32_t now_ms) {
    if (m->mode == GP_ARMED && now_ms - m->last_report_ms > GP_STALE_MS) {
        gp_disarm(m);
        return true;
    }
    return false;
}
