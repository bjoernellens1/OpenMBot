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
#define GP_NORMAL_ANGULAR_MRAD_S 3200
#define GP_MAX_LINEAR_MM_S 850    /* equals MAX_LINEAR_MM_S in motion.c */
#define GP_MAX_ANGULAR_MRAD_S 4000
#define GP_TURN_SLOWDOWN_PM 300
#define GP_ARM_HOLD_MS 1000
#define GP_STALE_MS 250
#define GP_LEASE_MS 300           /* renewed at the controller report rate */
#define GP_IDLE_OFF_MS 300000     /* 5 min of connected-controller inactivity -> deactivate Bluetooth */
#define GP_ACTIVE_COEX_MS 10000   /* prioritize BT while armed or active within 10 s; yield to Wi-Fi when idle */
#define GP_TRIGGER_IDLE_MIN 32    /* ~3% analog trigger noise floor for idle detection */
#define GP_POLL_INTERVAL_MS 5000  /* periodic BT auto-wake cycle period when BT is otherwise off */
#define GP_POLL_WINDOW_MS 600     /* interlaced page-scan listen burst per cycle (~12% duty) */
#define GP_POLL_CONNECT_GRACE_MS 3000 /* hold HCI on while an incoming ACL handshake finishes */
#define GP_PRECISION_PERCENT 25
#define GP_STANDARD_PERCENT 50
#define GP_FULL_PERCENT 100
#define GP_PANEL_DEBOUNCE_MS 35
#define GP_PANEL_HOLD_MS 1500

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
enum { GP_ONE_STICK = 1, GP_TWO_STICKS = 2 };
enum { GP_PANEL_A = 1, GP_PANEL_B = 2 };
typedef enum { GP_PANEL_NONE, GP_PANEL_ON, GP_PANEL_PAIR, GP_PANEL_OFF } gp_panel_action_t;
typedef struct {
    uint8_t sample, held;
    bool ready;
    uint32_t sample_ms, press_ms;
} gp_panel_t;

/* Wait for a released panel after boot, read failure or a chord. Act once on release so a
 * cold-start pairing reboot cannot repeat while the button is still down. */
static inline gp_panel_action_t gp_panel_step(gp_panel_t *p, bool valid, uint8_t buttons, uint32_t now_ms) {
    if (!valid) {
        p->sample = UINT8_MAX;
        p->held = 0;
        p->ready = false;
        return GP_PANEL_NONE;
    }
    if (p->sample != buttons) {
        p->sample = buttons;
        p->sample_ms = now_ms;
        return GP_PANEL_NONE;
    }
    if (now_ms - p->sample_ms < GP_PANEL_DEBOUNCE_MS) {
        return GP_PANEL_NONE;
    }
    if (!p->ready || (buttons && p->held && buttons != p->held) || buttons == (GP_PANEL_A | GP_PANEL_B)) {
        p->ready = buttons == 0;
        p->held = 0;
        return GP_PANEL_NONE;
    }
    if (buttons) {
        if (!p->held) {
            p->held = buttons;
            p->press_ms = p->sample_ms;
        }
        return GP_PANEL_NONE;
    }
    uint8_t released = p->held;
    p->held = 0;
    bool long_press = p->sample_ms - p->press_ms >= GP_PANEL_HOLD_MS;
    if (released == GP_PANEL_B) {
        return long_press ? GP_PANEL_PAIR : GP_PANEL_ON;
    }
    return released == GP_PANEL_A && long_press ? GP_PANEL_OFF : GP_PANEL_NONE;
}

static inline uint32_t gp_lightbar_rgb(gp_mode_t mode) {
    return mode == GP_ARMED ? 0x00ff00 : (mode == GP_DISARMED ? 0xff7800 : 0);
}

typedef struct {
    gp_mode_t mode;
    bool holding;       /* L1+R1 held since hold_start_ms */
    bool need_release;  /* L1+R1 must be released before a new arm hold counts */
    bool driving;       /* the previous step requested a nonzero twist */
    bool select_held;   /* one settings change per D-pad press */
    uint8_t speed_percent;
    uint8_t steering_sticks;
    uint32_t hold_start_ms;
    uint32_t last_report_ms;
    uint32_t last_activity_ms;
} gp_machine_t;

typedef struct {
    uint32_t now_ms;
    int32_t lx, ly, rx, r2;  /* left stick X/Y (up is negative), right stick X, R2 analog */
    bool l1, r1, circle, ps;
    bool speed_up, speed_down;
    bool one_stick, two_sticks;
    bool extra_buttons;      /* face/L2/ry activity that resets controller idle timeout */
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
    int32_t turn = -gp_axis_pm(rx);
    const int32_t magnitude = turn < 0 ? -turn : turn;
    const int32_t travel_pm = 1000 - GP_TURN_SLOWDOWN_PM * magnitude / 1000;
    *linear = (-gp_axis_pm(ly) * linear_cap / 1000) * travel_pm / 1000;
    *angular = turn * angular_cap / 1000;
}

static inline void gp_connect(gp_machine_t *m, uint32_t now_ms) {
    m->mode = GP_DISARMED;
    m->holding = false;
    m->need_release = true;  /* buttons held while connecting never arm */
    m->driving = false;
    m->select_held = true;  /* ignore direction held during reconnect */
    m->speed_percent = GP_STANDARD_PERCENT;
    m->steering_sticks = GP_ONE_STICK;
    m->last_report_ms = now_ms;
    m->last_activity_ms = now_ms;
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

/* True when any stick leaves deadzone, a trigger exceeds noise floor, or any button is pressed. */
static inline bool gp_input_active(const gp_input_t *in) {
    return gp_axis_pm(in->lx) != 0 || gp_axis_pm(in->ly) != 0 || gp_axis_pm(in->rx) != 0
        || in->r2 > GP_TRIGGER_IDLE_MIN
        || in->l1 || in->r1 || in->circle || in->ps
        || in->speed_up || in->speed_down || in->one_stick || in->two_sticks
        || in->extra_buttons;
}

/* One controller report. GP_ACT_ARMED reports the transition only; GP_ACT_STOP means the twist
 * returned to zero and the motion lease should be released. */
static inline gp_output_t gp_step(gp_machine_t *m, const gp_input_t *in) {
    gp_output_t out = {GP_ACT_NONE, 0, 0};
    if (m->mode == GP_DISCONNECTED) {
        return out;
    }
    m->last_report_ms = in->now_ms;
    if (gp_input_active(in)) {
        m->last_activity_ms = in->now_ms;
    }
    enum { UP = 1, DOWN = 2, LEFT = 4, RIGHT = 8 };
    unsigned direction = (in->speed_up ? UP : 0) | (in->speed_down ? DOWN : 0)
        | (in->one_stick ? LEFT : 0) | (in->two_sticks ? RIGHT : 0);
    bool select_edge = direction != 0 && !m->select_held;
    m->select_held = direction != 0;
    if (in->circle || in->ps) {
        if (m->mode == GP_ARMED) {
            out.action = GP_ACT_DISARM;
        }
        gp_disarm(m);
        return out;
    }
    const bool centred = gp_axis_pm(in->ly) == 0 && gp_axis_pm(in->lx) == 0 && gp_axis_pm(in->rx) == 0;
    if (select_edge && !in->l1 && !in->r1
            && (m->mode == GP_DISARMED || (centred && in->r2 <= 0))) {
        if (direction == UP && m->speed_percent < GP_FULL_PERCENT) {
            m->speed_percent *= 2;
        } else if (direction == DOWN && m->speed_percent > GP_PRECISION_PERCENT) {
            m->speed_percent /= 2;
        } else if (direction == LEFT) {
            m->steering_sticks = GP_ONE_STICK;
        } else if (direction == RIGHT) {
            m->steering_sticks = GP_TWO_STICKS;
        }
    }
    if (m->mode == GP_DISARMED) {
        if (!(in->l1 && in->r1)) {
            m->holding = false;
            m->need_release = false;
        } else if (!m->need_release) {
            if (!m->holding) {
                m->holding = true;
                m->hold_start_ms = in->now_ms;
            } else if (in->now_ms - m->hold_start_ms >= GP_ARM_HOLD_MS) {
                /* Arm only with centred sticks so the robot never starts moving on arming. */
                if (centred) {
                    m->mode = GP_ARMED;
                    m->holding = false;
                    out.action = GP_ACT_ARMED;
                }
            }
        }
        return out;
    }
    const int32_t steering = m->steering_sticks == GP_ONE_STICK ? in->lx : in->rx;
    gp_twist(in->ly, steering, in->r2, &out.linear_mm_s, &out.angular_mrad_s);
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

/* Controller idle timeout: true when a connected controller had zero input activity for GP_IDLE_OFF_MS. */
static inline bool gp_idle_expired(const gp_machine_t *m, uint32_t now_ms) {
    return m->mode != GP_DISCONNECTED && (uint32_t)(now_ms - m->last_activity_ms) >= GP_IDLE_OFF_MS;
}

typedef enum { GP_COEX_WIFI = 0, GP_COEX_BALANCE = 1, GP_COEX_BT = 2 } gp_coex_mode_t;

/* True while a connected controller is armed or had stick/trigger/button input within GP_ACTIVE_COEX_MS. */
static inline bool gp_is_active(const gp_machine_t *m, uint32_t now_ms) {
    if (m->mode == GP_DISCONNECTED) {
        return false;
    }
    if (m->mode == GP_ARMED) {
        return true;
    }
    return (uint32_t)(now_ms - m->last_activity_ms) < GP_ACTIVE_COEX_MS;
}

/* Coexistence preference for a connected controller: prioritize Bluetooth while active or armed;
 * yield to Wi-Fi (when sniffing) or balance once idle for GP_ACTIVE_COEX_MS. */
static inline gp_coex_mode_t gp_connected_coex(const gp_machine_t *m, bool sniff_active, uint32_t now_ms) {
    if (gp_is_active(m, now_ms)) {
        return GP_COEX_BT;
    }
    return (GP_COEX_SNIFF_WIFI && sniff_active) ? GP_COEX_WIFI : GP_COEX_BALANCE;
}

/* Periodic Bluetooth auto-wake state machine: briefly wakes HCI for GP_POLL_WINDOW_MS every
 * GP_POLL_INTERVAL_MS to catch a paging PS controller (which pages for ~10-15 s), while pausing
 * completely during active Wi-Fi teleop/OTA/SoftAP, non-gamepad motion, or low-power standby. */
typedef enum { GP_POLL_HOLD = 0, GP_POLL_WAKE = 1, GP_POLL_SLEEP = 2 } gp_poll_act_t;

typedef struct {
    bool window_open;      /* true while a periodic listen window wants HCI ON */
    bool connecting;       /* incoming ACL handshake in progress -> extend window */
    uint32_t phase_ms;     /* timestamp of last window open or close */
    uint32_t wake_cycles;  /* total wake bursts since boot (for soak telemetry) */
} gp_poll_t;

typedef struct {
    uint32_t now_ms;
    bool enabled;          /* auto-wake policy enabled */
    bool mode_on;          /* continuous gamepad mode already ON */
    bool connected;        /* controller currently connected */
    bool bonded;           /* at least one bonded controller in allowlist */
    bool connecting;       /* incoming ACL connection currently handshaking */
    bool wifi_busy;        /* Link TCP session open, OTA active, or SoftAP active */
    bool motion_busy;      /* another motion owner armed or maintenance active */
    bool low_power;        /* power level STANDBY / DEEP */
} gp_poll_in_t;

static inline void gp_poll_reset(gp_poll_t *p, uint32_t now_ms) {
    p->window_open = false;
    p->connecting = false;
    p->phase_ms = now_ms;
}

static inline gp_poll_act_t gp_poll_step(gp_poll_t *p, const gp_poll_in_t *in) {
    if (in->mode_on || in->connected) {
        gp_poll_reset(p, in->now_ms);
        return GP_POLL_HOLD;
    }
    const bool allowed = in->enabled && in->bonded && !in->wifi_busy && !in->motion_busy && !in->low_power;
    if (!allowed) {
        if (p->window_open) {
            gp_poll_reset(p, in->now_ms);
            return GP_POLL_SLEEP;
        }
        p->connecting = false;
        p->phase_ms = in->now_ms;
        return GP_POLL_HOLD;
    }
    if (!p->window_open) {
        const uint32_t off_ms = GP_POLL_INTERVAL_MS - GP_POLL_WINDOW_MS;
        if ((uint32_t)(in->now_ms - p->phase_ms) >= off_ms) {
            p->window_open = true;
            p->connecting = in->connecting;
            p->phase_ms = in->now_ms;
            ++p->wake_cycles;
            return GP_POLL_WAKE;
        }
        return GP_POLL_HOLD;
    }
    if (in->connecting && !p->connecting) {
        p->connecting = true;
        p->phase_ms = in->now_ms;
    }
    const uint32_t limit = p->connecting ? GP_POLL_CONNECT_GRACE_MS : GP_POLL_WINDOW_MS;
    if ((uint32_t)(in->now_ms - p->phase_ms) >= limit) {
        gp_poll_reset(p, in->now_ms);
        return GP_POLL_SLEEP;
    }
    return GP_POLL_HOLD;
}
