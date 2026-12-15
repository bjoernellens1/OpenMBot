/* SPDX-License-Identifier: MIT */
// Host harness for firmware/core/power_state_logic.c: flat int32 arrays in and out, loaded through ctypes by
// tests/test_power_state.py. Input order: now_ms, battery_mv, battery_age_ms, then (value, age_ms) for g117, g118,
// g119, g120, g121, chassis_mv, chassis_threshold_mv, high_is_on, modules_ever_seen, modules_now,
// needs_power_cycle, usb_link_age_ms, g123 b0 b1 b2, g123_age_ms. A negative age means "never" (UINT32_MAX).
#include <string.h>

#include "power_state_logic.h"

static ps_state_t state;
static ps_config_t config;

void t_reset(void) {
    ps_config_default(&config);
    ps_state_init(&state);
}
void t_charge_map(int c119, int n119, int c120, int n120) {
    config.map119 = (ps_charge_map_t){(uint8_t)c119, (uint8_t)n119};
    config.map120 = (ps_charge_map_t){(uint8_t)c120, (uint8_t)n120};
}
static uint32_t age(int32_t v) { return v < 0 ? UINT32_MAX : (uint32_t)v; }
static ps_getter_t getter(int32_t value, int32_t a) { return (ps_getter_t){(int16_t)value, age(a)}; }

// out: op, supply, chassis, usb, level, battery_mv, percent, trend_valid, trend, evidence, conflicts, confidence,
// chassis_conflict, motion_block, transition_severity(prev=unknown), source flags
void t_step(const int32_t *in, int32_t *out) {
    ps_inputs_t i = {
        .now_ms = (uint32_t)in[0], .battery_mv = in[1], .battery_age_ms = age(in[2]),
        .g117 = getter(in[3], in[4]), .g118 = getter(in[5], in[6]), .g119 = getter(in[7], in[8]),
        .g120 = getter(in[9], in[10]), .g121 = getter(in[11], in[12]),
        .chassis_mv = in[13], .chassis_threshold_mv = in[14], .chassis_high_is_on = in[15] != 0,
        .modules_ever_seen = in[16] != 0, .modules_now = (uint8_t)in[17], .shield_needs_power_cycle = in[18] != 0,
        .usb_link_age_ms = age(in[19]), .g123 = {(uint8_t)in[20], (uint8_t)in[21], (uint8_t)in[22]},
        .g123_age_ms = age(in[23]),
    };
    ps_result_t r;
    ps_step(&state, &config, &i, &r);
    out[0] = r.op; out[1] = r.supply; out[2] = r.chassis; out[3] = r.usb; out[4] = r.level;
    out[5] = r.battery_mv; out[6] = r.battery_percent; out[7] = r.trend_valid; out[8] = r.trend_mv_min;
    out[9] = (int32_t)r.evidence; out[10] = (int32_t)r.conflicts; out[11] = r.confidence;
    out[12] = r.chassis_conflict; out[13] = ps_motion_block(&r);
    char text[64];
    out[14] = ps_transition_text(PS_OP_UNKNOWN, PS_CHASSIS_UNKNOWN, &r, text, sizeof(text));
    out[15] = (ps_source_available(r.chassis, PS_SRC_ENCODERS) ? 1 : 0) | (ps_source_available(r.chassis, PS_SRC_SONAR) ? 2 : 0)
        | (ps_source_available(r.chassis, PS_SRC_COLOUR) ? 4 : 0) | (ps_source_available(r.chassis, PS_SRC_BATTERY) ? 8 : 0);
}
const char *t_op_name(int op) { return ps_op_name((ps_op_t)op); }
void t_transition(int prev_op, int prev_chassis, int op, int chassis, int mv, char *text, int size, int *severity) {
    ps_result_t r = {.op = (ps_op_t)op, .chassis = (ps_chassis_t)chassis, .battery_mv = mv};
    *severity = ps_transition_text((ps_op_t)prev_op, (ps_chassis_t)prev_chassis, &r, text, (size_t)size);
}
