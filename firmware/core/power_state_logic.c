/* SPDX-License-Identifier: MIT */
#include "power_state_logic.h"

#include <stdio.h>

void ps_config_default(ps_config_t *c) {
    // Tentative (docs/POWER.md): measured chassis off + USB reads 2 on both getters, chassis on + USB reads 1.
    c->map119 = (ps_charge_map_t){.charging = 2, .not_charging = 1};
    c->map120 = (ps_charge_map_t){.charging = 2, .not_charging = 1};
    c->low_mv = 3600;
    c->critical_mv = 3400;
    c->full_mv = 4150;
    c->above_full_mv = 4230;
    c->hysteresis_mv = 40;
    c->trend_rise_mv_min = 2;
    c->trend_fall_mv_min = -2;
    c->getter_max_age_ms = 5000;
    c->battery_max_age_ms = 2500;
    c->usb_host_window_ms = 10000;
    c->plausible_min_mv = PS_PLAUSIBLE_MIN_MV;
    c->plausible_max_mv = PS_PLAUSIBLE_MAX_MV;
}

void ps_state_init(ps_state_t *s) {
    *s = (ps_state_t){0};
    s->level = PS_LEVEL_UNKNOWN;
    s->last_op = PS_OP_UNKNOWN;
    s->last_chassis = PS_CHASSIS_UNKNOWN;
}

int ps_percent(int32_t mv) {
    if (mv <= 3300) {
        return 0;
    }
    if (mv >= 4200) {
        return 100;
    }
    return (mv - 3300) * 100 / 900;
}

bool ps_battery_plausible(const ps_config_t *c, int32_t mv) {
    return mv >= c->plausible_min_mv && mv <= c->plausible_max_mv;
}

bool ps_source_available(ps_chassis_t chassis, ps_source_t source) {
    // With the chassis off the shield MCU is back-fed from USB and still answers, but the motor stage and the
    // mBuild chain (sonar, colour) are unpowered: what they "answer" is frozen data.
    return source == PS_SRC_BATTERY || chassis != PS_CHASSIS_OFF;
}

ps_motion_block_t ps_motion_block(const ps_result_t *r) {
    if (r->chassis == PS_CHASSIS_OFF) {
        return PS_MOTION_CHASSIS_OFF;
    }
    if (r->op == PS_OP_BATTERY_CRITICAL) {
        return PS_MOTION_BATTERY_CRITICAL;
    }
    return PS_MOTION_OK;
}

static bool getter_ok(const ps_config_t *c, ps_getter_t g) {
    return g.value >= 0 && g.age_ms <= c->getter_max_age_ms;
}

static int popcount(uint32_t v) {
    int n = 0;
    for (; v; v &= v - 1) {
        ++n;
    }
    return n;
}

// Trend over the stored window, mV per minute; false until the samples span PS_TREND_MIN_SPAN_MS.
static bool trend(const ps_state_t *s, int16_t *out) {
    if (s->count < 2) {
        return false;
    }
    const unsigned newest = (s->head + PS_TREND_SAMPLES - 1) % PS_TREND_SAMPLES;
    const unsigned oldest = (s->head + PS_TREND_SAMPLES - s->count) % PS_TREND_SAMPLES;
    const uint32_t span = s->t_ms[newest] - s->t_ms[oldest];
    if (span < PS_TREND_MIN_SPAN_MS) {
        return false;
    }
    const int64_t delta = (int64_t)s->mv[newest] - s->mv[oldest];
    int64_t per_min = delta * 60000 / (int64_t)span;
    if (per_min > 32767) {
        per_min = 32767;
    } else if (per_min < -32768) {
        per_min = -32768;
    }
    *out = (int16_t)per_min;
    return true;
}

static void note_sample(ps_state_t *s, uint32_t now_ms, int32_t mv) {
    if (s->count > 0) {
        const unsigned newest = (s->head + PS_TREND_SAMPLES - 1) % PS_TREND_SAMPLES;
        const uint32_t since = now_ms - s->t_ms[newest];
        if (since < PS_TREND_SAMPLE_MS) {
            return;
        }
        if (since > 4 * PS_TREND_SAMPLE_MS) {
            s->count = 0;  // a gap: old samples would give a meaningless slope
        }
    }
    s->t_ms[s->head] = now_ms;
    s->mv[s->head] = mv;
    s->head = (uint8_t)((s->head + 1) % PS_TREND_SAMPLES);
    if (s->count < PS_TREND_SAMPLES) {
        ++s->count;
    }
}

static ps_level_t classify_level(const ps_state_t *s, const ps_config_t *c, int32_t mv, ps_supply_t supply) {
    if (mv < 0) {
        return PS_LEVEL_UNKNOWN;
    }
    const int32_t h = c->hysteresis_mv;
    const ps_level_t prev = (ps_level_t)s->level;
    ps_level_t level;
    if (mv < c->critical_mv) {
        level = PS_LEVEL_CRITICAL;
    } else if (mv < c->low_mv) {
        level = PS_LEVEL_LOW;
    } else if (supply == PS_SUPPLY_USB_FULL || (mv >= c->full_mv && supply != PS_SUPPLY_USB_CHARGING)) {
        level = PS_LEVEL_FULL;
    } else {
        level = PS_LEVEL_OK;
    }
    // No flapping around a threshold: leave CRITICAL / LOW only with margin.
    if (prev == PS_LEVEL_CRITICAL && level != PS_LEVEL_CRITICAL && mv < c->critical_mv + h) {
        level = PS_LEVEL_CRITICAL;
    } else if (prev == PS_LEVEL_LOW && (level == PS_LEVEL_OK || level == PS_LEVEL_FULL) && mv < c->low_mv + h) {
        level = PS_LEVEL_LOW;
    }
    return level;
}

void ps_step(ps_state_t *s, const ps_config_t *c, const ps_inputs_t *in, ps_result_t *out) {
    *out = (ps_result_t){.battery_mv = -1, .battery_percent = -1, .usb = PS_USB_UNKNOWN};
    uint32_t evidence = 0, conflicts = 0;

    // ---- battery voltage: fresh only when the reply is new AND plausible
    int32_t mv = -1;
    if (in->battery_mv >= 0 && in->battery_age_ms <= c->battery_max_age_ms && ps_battery_plausible(c, in->battery_mv)) {
        mv = in->battery_mv;
        evidence |= PS_EV_BATT_FRESH;
        note_sample(s, in->now_ms, mv);
    }
    int16_t trend_mv_min = 0;
    const bool trend_valid = trend(s, &trend_mv_min);
    const bool rising = trend_valid && trend_mv_min >= c->trend_rise_mv_min;
    const bool falling = trend_valid && trend_mv_min <= c->trend_fall_mv_min;
    out->trend_valid = trend_valid;
    out->trend_mv_min = trend_mv_min;

    // ---- chassis: agreement scoring
    int on_votes = 0, off_votes = 0;
    uint32_t on_bits = 0, off_bits = 0;
    if (in->chassis_mv >= 0) {
        const bool high = in->chassis_mv >= in->chassis_threshold_mv;
        const bool on = in->chassis_high_is_on ? high : !high;
        *(on ? &on_bits : &off_bits) |= PS_EV_GPIO33;
    }
    if (getter_ok(c, in->g117)) {
        *(in->g117.value ? &on_bits : &off_bits) |= PS_EV_G117;
    }
    if (getter_ok(c, in->g118)) {
        *(in->g118.value ? &on_bits : &off_bits) |= PS_EV_G118;
    }
    if (in->modules_ever_seen) {
        *(in->modules_now > 0 ? &on_bits : &off_bits) |= PS_EV_MODULES;
    }
    on_votes = popcount(on_bits);
    off_votes = popcount(off_bits);
    ps_chassis_t chassis = PS_CHASSIS_UNKNOWN;
    // Module presence decides when it is known: the mBuild chain (sonar, colour) is powered only by the
    // chassis rail. Hardware 2026-12-15: GPIO33 and getters 117/118 read "off"-like values with the chassis
    // on and USB unplugged, so they only vote when no module evidence exists.
    if (in->modules_ever_seen) {
        const bool modules_on = in->modules_now > 0;
        chassis = modules_on ? PS_CHASSIS_ON : PS_CHASSIS_OFF;
        evidence |= PS_EV_MODULES | (modules_on ? on_bits : off_bits);
        conflicts |= (modules_on ? off_bits : on_bits) & ~PS_EV_MODULES;
    } else if (on_votes > off_votes) {
        chassis = PS_CHASSIS_ON;
        evidence |= on_bits;
        conflicts |= off_bits;
    } else if (off_votes > on_votes) {
        chassis = PS_CHASSIS_OFF;
        evidence |= off_bits;
        conflicts |= on_bits;
    } else {
        conflicts |= on_bits | off_bits;  // a tie (or no signal at all)
    }
    out->chassis_conflict = on_votes > 0 && off_votes > 0;
    out->chassis = chassis;

    // ---- supply: charge getters (tentative table) cross-checked with the voltage trend
    int charge_votes = 0, rest_votes = 0;
    uint32_t charge_bits = 0, rest_bits = 0;
    if (getter_ok(c, in->g119)) {
        if (in->g119.value == c->map119.charging) { ++charge_votes; charge_bits |= PS_EV_G119; }
        else if (in->g119.value == c->map119.not_charging) { ++rest_votes; rest_bits |= PS_EV_G119; }
    }
    if (getter_ok(c, in->g120)) {
        if (in->g120.value == c->map120.charging) { ++charge_votes; charge_bits |= PS_EV_G120; }
        else if (in->g120.value == c->map120.not_charging) { ++rest_votes; rest_bits |= PS_EV_G120; }
    }
    const bool usb_proven = chassis == PS_CHASSIS_OFF;  // the CyberPi is running: only USB can supply it
    const bool above_full = mv >= 0 && mv >= c->above_full_mv;
    ps_supply_t supply = PS_SUPPLY_UNKNOWN;
    if (usb_proven) {
        evidence |= PS_EV_RUNNING_ON_USB;
    }
    if (charge_votes > 0 && rest_votes > 0) {
        conflicts |= PS_CF_CHARGE | charge_bits | rest_bits;
        if (rising) { supply = PS_SUPPLY_USB_CHARGING; evidence |= PS_EV_TREND_RISING; }
        else if (above_full) { supply = PS_SUPPLY_USB_FULL; evidence |= PS_EV_VOLT_ABOVE_FULL; }
    } else if (charge_votes > 0) {
        if (falling && !usb_proven) {
            conflicts |= PS_CF_CHARGE | charge_bits | PS_EV_TREND_FALLING;  // claim not supported
        } else {
            supply = PS_SUPPLY_USB_CHARGING;
            evidence |= charge_bits | (rising ? PS_EV_TREND_RISING : 0);
        }
    } else if (rest_votes > 0) {
        if (above_full) {
            supply = PS_SUPPLY_USB_FULL;
            evidence |= rest_bits | PS_EV_VOLT_ABOVE_FULL;
        } else if (usb_proven) {
            supply = PS_SUPPLY_USB_FULL;  // supplied by USB and the charger reports "not charging"
            evidence |= rest_bits;
        } else if (rising) {
            supply = PS_SUPPLY_USB_CHARGING;  // voltage rises although the getter says "not charging"
            conflicts |= PS_CF_CHARGE | rest_bits;
            evidence |= PS_EV_TREND_RISING;
        } else {
            supply = PS_SUPPLY_BATTERY;
            evidence |= rest_bits | (falling ? PS_EV_TREND_FALLING : 0);
        }
    } else if (rising) {
        supply = PS_SUPPLY_USB_CHARGING;  // trend only; never from nothing
        evidence |= PS_EV_TREND_RISING;
    } else if (above_full) {
        supply = PS_SUPPLY_USB_FULL;
        evidence |= PS_EV_VOLT_ABOVE_FULL;
    }
    out->supply = supply;

    // ---- USB: no VBUS/D+ sense. A computer counts only while Link traffic arrives on UART0.
    const bool host = in->usb_link_age_ms != UINT32_MAX && in->usb_link_age_ms <= c->usb_host_window_ms;
    if (host) {
        out->usb = PS_USB_HOST_ACTIVE;
        evidence |= PS_EV_USB_LINK;
    } else if (supply == PS_SUPPLY_USB_CHARGING || supply == PS_SUPPLY_USB_FULL || usb_proven) {
        out->usb = PS_USB_POWER_ONLY;  // a charger or an idle computer: indistinguishable
    } else if (supply == PS_SUPPLY_BATTERY) {
        out->usb = PS_USB_NONE;
    }

    // ---- battery level
    out->battery_mv = mv;
    out->battery_percent = mv >= 0 ? (int8_t)ps_percent(mv) : -1;
    const ps_level_t level = classify_level(s, c, mv, supply);
    out->level = level;
    s->level = (uint8_t)level;

    // ---- operating state
    ps_op_t op = PS_OP_UNKNOWN;
    if (in->shield_needs_power_cycle) {
        op = PS_OP_SHIELD_FAULT;
        evidence |= PS_EV_SHIELD_FAULT;
    } else if (chassis == PS_CHASSIS_OFF) {
        op = PS_OP_USB_ONLY_CHASSIS_OFF;
    } else if (supply == PS_SUPPLY_USB_CHARGING) {
        op = PS_OP_ON_USB_CHARGING;
    } else if (supply == PS_SUPPLY_USB_FULL) {
        op = PS_OP_ON_USB_FULL;
    } else if (level == PS_LEVEL_CRITICAL) {
        op = PS_OP_BATTERY_CRITICAL;
    } else if (level == PS_LEVEL_LOW) {
        op = PS_OP_BATTERY_LOW;
    } else if (supply == PS_SUPPLY_BATTERY) {
        op = PS_OP_ON_BATTERY;
    }
    out->op = op;
    out->evidence = evidence;
    out->conflicts = conflicts;
    int confidence = popcount(evidence & ~(PS_EV_BATT_FRESH | PS_EV_USB_LINK)) * 20;
    confidence = (confidence > 100 ? 100 : confidence) - popcount(conflicts) * 30;
    out->confidence = (uint8_t)(confidence < 0 ? 0 : confidence > 100 ? 100 : confidence);
}

const char *ps_op_name(ps_op_t op) {
    static const char *const names[PS_OP_COUNT] = {"unknown", "usb_only_chassis_off", "on_battery", "on_usb_charging",
        "on_usb_full", "battery_low", "battery_critical", "shield_fault"};
    return (unsigned)op < PS_OP_COUNT ? names[op] : "?";
}
const char *ps_supply_name(ps_supply_t v) {
    static const char *const names[] = {"unknown", "battery", "usb_charging", "usb_full"};
    return (unsigned)v < 4 ? names[v] : "?";
}
const char *ps_chassis_name(ps_chassis_t v) {
    static const char *const names[] = {"unknown", "on", "off"};
    return (unsigned)v < 3 ? names[v] : "?";
}
const char *ps_level_name(ps_level_t v) {
    static const char *const names[] = {"unknown", "full", "ok", "low", "critical"};
    return (unsigned)v < 5 ? names[v] : "?";
}
const char *ps_usb_name(ps_usb_t v) {
    static const char *const names[] = {"none", "power_only", "host_active", "unknown"};
    return (unsigned)v < 4 ? names[v] : "?";
}

int ps_transition_text(ps_op_t prev_op, ps_chassis_t prev_chassis, const ps_result_t *now, char *text, size_t size) {
    if (now->op == prev_op && now->chassis == prev_chassis) {
        return -1;
    }
    const unsigned mv = now->battery_mv >= 0 ? (unsigned)now->battery_mv : 0;
    int severity = 6;
    if (now->chassis != prev_chassis && now->chassis == PS_CHASSIS_ON && now->op != PS_OP_BATTERY_CRITICAL
            && now->op != PS_OP_BATTERY_LOW) {
        snprintf(text, size, "power: chassis on, battery %u.%02u V", mv / 1000, mv % 1000 / 10);
    } else if (now->chassis != prev_chassis && now->chassis == PS_CHASSIS_OFF) {
        snprintf(text, size, "power: chassis off, USB power");
    } else {
        switch (now->op) {
        case PS_OP_ON_USB_CHARGING: snprintf(text, size, "power: charging"); break;
        case PS_OP_ON_USB_FULL: snprintf(text, size, "power: charge complete"); break;
        case PS_OP_ON_BATTERY: snprintf(text, size, "power: on battery %u.%02u V", mv / 1000, mv % 1000 / 10); break;
        case PS_OP_BATTERY_LOW: snprintf(text, size, "power: battery low"); severity = 4; break;
        case PS_OP_BATTERY_CRITICAL: snprintf(text, size, "power: battery critical"); severity = 2; break;
        case PS_OP_SHIELD_FAULT: snprintf(text, size, "power: shield fault"); severity = 3; break;
        case PS_OP_USB_ONLY_CHASSIS_OFF: snprintf(text, size, "power: chassis off, USB power"); break;
        default: snprintf(text, size, "power: state unknown"); break;
        }
    }
    return severity;
}
