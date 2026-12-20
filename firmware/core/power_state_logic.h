/* SPDX-License-Identifier: MIT */
// Pure power-state derivation (docs/POWER.md "Power state"): turns every power signal the robot has (shield
// getters, chassis-rail ADC, battery voltage and its trend, module presence, USB Link traffic) into one model.
// No ESP-IDF calls, no allocation: host-compiled by tests/test_power_state.py and linked into the firmware by
// power_state.c. The meaning of shield getters 119/120/121/123 is NOT confirmed on hardware; the 119/120 mapping is
// a configurable table (ps_config_t) and the battery-voltage trend is used as a cross-check.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { PS_SUPPLY_UNKNOWN = 0, PS_SUPPLY_BATTERY = 1, PS_SUPPLY_USB_CHARGING = 2, PS_SUPPLY_USB_FULL = 3 } ps_supply_t;
typedef enum { PS_CHASSIS_UNKNOWN = 0, PS_CHASSIS_ON = 1, PS_CHASSIS_OFF = 2 } ps_chassis_t;
typedef enum { PS_LEVEL_UNKNOWN = 0, PS_LEVEL_FULL = 1, PS_LEVEL_OK = 2, PS_LEVEL_LOW = 3, PS_LEVEL_CRITICAL = 4 } ps_level_t;
// USB (the one USB-C port on the CyberPi powers it and charges the chassis battery). There is no VBUS or D+ sense:
// a computer only counts as connected while there is traffic on UART0 (a Link USB session).
typedef enum { PS_USB_NONE = 0, PS_USB_POWER_ONLY = 1, PS_USB_HOST_ACTIVE = 2, PS_USB_UNKNOWN = 3 } ps_usb_t;
typedef enum {
    PS_OP_UNKNOWN = 0,
    PS_OP_USB_ONLY_CHASSIS_OFF = 1,
    PS_OP_ON_BATTERY = 2,
    PS_OP_ON_USB_CHARGING = 3,
    PS_OP_ON_USB_FULL = 4,
    PS_OP_BATTERY_LOW = 5,
    PS_OP_BATTERY_CRITICAL = 6,
    PS_OP_SHIELD_FAULT = 7,
    PS_OP_COUNT
} ps_op_t;

// Evidence bits: signals that support the reported chassis / supply / battery values.
enum {
    PS_EV_GPIO33 = 1u << 0,       // chassis-rail ADC agrees with the chassis verdict
    PS_EV_G117 = 1u << 1,         // shield getter 117 (power switch / motor rail)
    PS_EV_G118 = 1u << 2,         // shield getter 118 (motor stage)
    PS_EV_MODULES = 1u << 3,      // mBuild modules answered (on) / vanished (off)
    PS_EV_G119 = 1u << 4,         // charge state getter 119 (tentative mapping)
    PS_EV_G120 = 1u << 5,         // charge state getter 120 (tentative mapping)
    PS_EV_BATT_FRESH = 1u << 6,   // battery voltage reply is new and plausible
    PS_EV_TREND_RISING = 1u << 7, // battery voltage rises: confirms charging
    PS_EV_TREND_FALLING = 1u << 8,
    PS_EV_VOLT_ABOVE_FULL = 1u << 9,  // above 4.2 V: only a charger holds a cell there
    PS_EV_RUNNING_ON_USB = 1u << 10,  // CyberPi runs with the chassis off: USB must supply it
    PS_EV_USB_LINK = 1u << 11,    // USB Link traffic on UART0
    PS_EV_SHIELD_FAULT = 1u << 12,
    PS_CF_CHARGE = 1u << 16,      // conflict: charge getters disagree with each other or with the voltage trend
};
#define PS_CONFLICT_CHASSIS_MASK (PS_EV_GPIO33 | PS_EV_G117 | PS_EV_G118 | PS_EV_MODULES)

typedef struct {
    int16_t value;        // reply payload byte, -1 = no reply yet
    uint32_t age_ms;      // since the reply; UINT32_MAX = never
} ps_getter_t;

typedef struct {
    uint32_t now_ms;
    int32_t battery_mv;          // shield getter 113, < 0 = none
    uint32_t battery_age_ms;     // UINT32_MAX = never
    ps_getter_t g117, g118, g119, g120, g121;
    uint8_t g123[3];
    uint32_t g123_age_ms;        // UINT32_MAX = never
    int32_t chassis_mv;          // chassis-rail sense (GPIO33), < 0 = unknown
    int32_t chassis_threshold_mv;
    bool chassis_high_is_on;
    bool modules_ever_seen;      // an mBuild module answered enumeration since boot
    uint8_t modules_now;         // modules of the latest enumeration
    bool shield_needs_power_cycle;
    uint32_t usb_link_age_ms;    // since the last Link frame on UART0; UINT32_MAX = never
} ps_inputs_t;

#define PS_PLAUSIBLE_MIN_MV 2800  // a Li-ion cell reading outside this is not a battery voltage
#define PS_PLAUSIBLE_MAX_MV 4600

typedef struct {
    uint8_t charging, not_charging;  // getter byte meaning "charging" / "not charging or charged"; 255 = none
} ps_charge_map_t;

typedef struct {
    ps_charge_map_t map119, map120;
    int32_t low_mv, critical_mv, full_mv, above_full_mv;
    int32_t hysteresis_mv;
    int32_t trend_rise_mv_min, trend_fall_mv_min;
    uint32_t getter_max_age_ms, battery_max_age_ms, usb_host_window_ms;
    int32_t plausible_min_mv, plausible_max_mv;
} ps_config_t;

enum { PS_TREND_SAMPLES = 8, PS_TREND_SAMPLE_MS = 15000, PS_TREND_MIN_SPAN_MS = 30000 };
typedef struct {
    uint32_t t_ms[PS_TREND_SAMPLES];
    int32_t mv[PS_TREND_SAMPLES];
    uint8_t count, head;
    uint8_t level;               // ps_level_t of the last step (hysteresis)
    ps_op_t last_op;
    ps_chassis_t last_chassis;
} ps_state_t;

typedef struct {
    ps_supply_t supply;
    ps_chassis_t chassis;
    ps_usb_t usb;
    ps_level_t level;
    ps_op_t op;
    int32_t battery_mv;          // fresh and plausible only, else -1
    int8_t battery_percent;      // -1 = unknown
    bool trend_valid;
    int16_t trend_mv_min;        // mV per minute over the window
    uint32_t evidence, conflicts;
    uint8_t confidence;          // 0..100
    bool chassis_conflict;       // chassis signals disagree
} ps_result_t;

void ps_config_default(ps_config_t *config);
void ps_state_init(ps_state_t *state);
void ps_step(ps_state_t *state, const ps_config_t *config, const ps_inputs_t *in, ps_result_t *out);

int ps_percent(int32_t mv);  // 3.3 V = 0 %, 4.2 V = 100 %
bool ps_battery_plausible(const ps_config_t *config, int32_t mv);
const char *ps_op_name(ps_op_t op);
const char *ps_supply_name(ps_supply_t supply);
const char *ps_chassis_name(ps_chassis_t chassis);
const char *ps_level_name(ps_level_t level);
const char *ps_usb_name(ps_usb_t usb);

// What a source can deliver: false = unavailable (its module is unpowered), never "stale but fresh".
typedef enum { PS_SRC_ENCODERS, PS_SRC_SONAR, PS_SRC_COLOUR, PS_SRC_BATTERY } ps_source_t;
bool ps_source_available(ps_chassis_t chassis, ps_source_t source);

// Motion gate: 0 allowed, 1 chassis off, 2 battery critical.
typedef enum { PS_MOTION_OK = 0, PS_MOTION_CHASSIS_OFF = 1, PS_MOTION_BATTERY_CRITICAL = 2 } ps_motion_block_t;
ps_motion_block_t ps_motion_block(const ps_result_t *result);

// STATUSTEXT for a change of operating state or chassis; returns the MAVLink severity (2 critical, 4 warning,
// 6 info) and writes the text (at most 50 bytes incl. NUL), or -1 when nothing changed.
int ps_transition_text(ps_op_t prev_op, ps_chassis_t prev_chassis, const ps_result_t *now, char *text, size_t size);
