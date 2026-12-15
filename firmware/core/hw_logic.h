/* SPDX-License-Identifier: MIT */
// Pure decision logic of the hardware reset / peripheral power work (docs/POWER.md "Full reset",
// "Shield recovery", "Peripheral power"). No ESP-IDF calls: host-compiled by tests/test_hw_logic.py
// and linked into the firmware by hw_reset.c, peripherals.c and shield_supervisor.c.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "power_policy.h"

/* ---- shield state (field incident: stuck half-powered shield after a chassis-switch toggle) ---- */

typedef enum {
    SHIELD_OK = 0,
    SHIELD_SILENT = 1,       // no reply and the chassis rail is not known to be off
    SHIELD_UNPOWERED = 2,    // answering_but_unpowered: replies arrive but motors / mBuild power are gone
    SHIELD_CHASSIS_OFF = 3,  // silent and the chassis-rail sense says the switch is off
} shield_state_t;

enum {
    SHIELD_ALIVE_MS = 2500,       // a good shield reply within this window means "answering"
    SHIELD_BOOT_GRACE_MS = 4000,  // before this uptime nothing is classified bad
    SHIELD_FROZEN_MS = 20000,     // battery mV unchanged this long (while answering) counts as frozen data
    SHIELD_GIVEUP_MS = 30000,     // bad this long after at least SHIELD_GIVEUP_ATTEMPTS attempts: needs_power_cycle
    SHIELD_GIVEUP_ATTEMPTS = 4,
    SHIELD_CHASSIS_DEFAULT_MV = 300,
};

typedef struct {
    uint32_t now_ms;
    uint32_t reply_age_ms;         // since the last good shield reply (battery or encoder); UINT32_MAX = never
    uint32_t battery_constant_ms;  // battery mV unchanged this long while replies arrive (0 = changing)
    int32_t chassis_mv;            // chassis-rail sense; < 0 = unknown or not used by the classifier
    int32_t chassis_threshold_mv;  // boundary between "off" and "on" (configurable)
    bool chassis_high_is_on;       // polarity of the sense: higher voltage means chassis on
    bool modules_ever_seen;        // an mBuild module answered enumeration since boot
    uint8_t modules_now;           // modules found by the latest enumeration
    bool motor_stage_dead;         // motors were driven and the wheel stall detector fired
} shield_inputs_t;

shield_state_t shield_classify(const shield_inputs_t *in);
const char *shield_state_name(shield_state_t state);

typedef enum { SHIELD_ACT_NONE = 0, SHIELD_ACT_ENUMERATE, SHIELD_ACT_REENGAGE } shield_action_t;

typedef struct {
    shield_state_t state;
    uint32_t since_ms;            // when the current state began
    uint32_t next_attempt_ms;
    uint8_t attempts;             // enumeration attempts since the state went bad
    bool needs_power_cycle;
    bool had_failure;             // a bad state was seen since the last OK
    uint32_t recoveries;          // OK again after a bad state
} shield_recovery_t;

// Enumeration backoff after each attempt: 1, 2, 5, 10 s, then 10 s (not 60 s).
uint32_t shield_backoff_ms(unsigned attempt);
void shield_recovery_init(shield_recovery_t *r, uint32_t now_ms);
// ENUMERATE: re-run enumeration (UART flushed, re-baud) now. REENGAGE: the shield is back, send speed 0
// to both motor ports again. CHASSIS_OFF waits (an expected state): no enumeration, no power-cycle claim.
shield_action_t shield_recovery_step(shield_recovery_t *r, shield_state_t state, uint32_t now_ms);

#define SHIELD_POWER_CYCLE_TEXT "Power cycle: unplug USB, chassis off 10 s, on"

/* ---- full reset sequencing ---- */

typedef enum {
    HW_RESET_NONE = 0,
    HW_RESET_REBOOT = 1,  // MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN param1 = 1: disarm and restart
    HW_RESET_FULL = 3,    // param1 = 3: reset every peripheral that has a reset, then a deep-sleep wake
} hw_reset_level_t;

// Step order is the execution order. There is deliberately no motor-release step: encoder_motor_release
// (command 21) left the wheels disengaged after the reboot (docs/POWER.md); the motors only get speed 0.
typedef enum {
    HW_STEP_MOTORS_STOP = 0,   // disarm; car stop and encoder speed 0 on both ports
    HW_STEP_MBUILD,            // flush UART2, re-baud, enumerate from scratch
    HW_STEP_MOTORS_ENGAGE,     // speed 0 on both ports again (shield re-engaged after the chain restarted)
    HW_STEP_IMU,               // PWR_MGMT_1 = 0x80 device reset, wait, reconfigure
    HW_STEP_EXPANDER_58,       // AW9523B 0x58: reg 0x7F = 0 software reset, reinit
    HW_STEP_EXPANDER_5B,       // AW9523B 0x5B
    HW_STEP_LCD,               // ST7789 hardware reset pulse on RESET (0x58 P1_5)
    HW_STEP_AUDIO,             // I2S speaker/microphone channels deinit
    HW_STEP_MIC_ADC,           // microphone / chassis-sense ADC unit released
    HW_STEP_RADIO,             // Wi-Fi and Bluetooth stopped
    HW_STEP_RESTART,           // deep-sleep wake after 100 ms (esp_restart as fallback)
    HW_STEP_COUNT
} hw_step_t;

typedef enum { HW_RES_NOT_RUN = 0, HW_RES_OK = 1, HW_RES_FAILED = 2, HW_RES_SKIPPED = 3 } hw_result_t;

#define HW_RESET_MAGIC 0x4F4D5253u  // "OMRS"
typedef struct {
    uint32_t magic;
    uint8_t level;
    uint8_t seq;                    // reset number since power-on (survives restarts in RTC memory)
    uint8_t source;                 // 0 python/USB, 1 MAVLink, 2 Link
    uint8_t finished;               // the sequence ran to the restart step
    uint8_t result[HW_STEP_COUNT];  // hw_result_t per step
} hw_reset_record_t;

typedef struct {
    // Runs one step; false = failed (the sequence continues, best effort). Must never block forever.
    bool (*run)(void *ctx, hw_step_t step);
    // Persists the record (RTC memory) before the restart step; called once after the last non-restart step.
    void (*persist)(void *ctx, const hw_reset_record_t *record);
} hw_reset_ops_t;

const char *hw_step_name(hw_step_t step);
// Steps of a level in execution order; returns the count (0 for an unknown level).
size_t hw_reset_plan(hw_reset_level_t level, hw_step_t *out, size_t capacity);
// Runs the plan: every step is attempted even after a failure, the record is persisted, and the restart
// step (always last) runs after the persist. Returns the number of steps that failed.
unsigned hw_reset_execute(const hw_reset_ops_t *ops, void *ctx, hw_reset_level_t level, uint8_t source,
                          hw_reset_record_t *record);
// Bit per step that completed OK / failed, for health and MAVLink.
uint32_t hw_reset_mask(const hw_reset_record_t *record, hw_result_t result);

/* ---- peripheral power ---- */

typedef enum {
    PERIPH_LCD_BACKLIGHT = 0,
    PERIPH_LCD_PANEL,    // ST7789 SLPIN / SLPOUT
    PERIPH_LEDS,
    PERIPH_IMU,          // gyro standby only while the estimator is explicitly paused
    PERIPH_SONAR,        // ultrasonic report mode and eye LEDs
    PERIPH_COLOR,        // quad colour report mode and light
    PERIPH_AUDIO,        // speaker I2S and amplifier
    PERIPH_MIC,
    PERIPH_BLUETOOTH,
    PERIPH_WIFI,         // OFF = radio stopped (never over MAVLink), REDUCED = modem sleep
    PERIPH_CPU,          // value = max CPU MHz (80/160/240)
    PERIPH_COUNT
} periph_id_t;

typedef enum { PERIPH_MODE_AUTO = 0, PERIPH_MODE_ON = 1, PERIPH_MODE_OFF = 2 } periph_mode_t;
typedef enum { PERIPH_OFF = 0, PERIPH_ON = 1, PERIPH_REDUCED = 2, PERIPH_UNKNOWN = 3 } periph_state_t;

typedef struct {
    power_level_t level;
    bool attention;         // the robot must show something (needs_power_cycle): display and LEDs stay on
    bool gamepad_mode;      // Bluetooth is wanted
    bool estimator_paused;  // explicitly paused: the IMU may enter gyro standby
    bool in_motion;         // armed or driving: sensors must stay on
} periph_context_t;

const char *periph_name(periph_id_t id);
// -1 when the name is unknown.
int periph_id_from_name(const char *name);
// What auto mode wants of `id` at this power level (PERIPH_ON / PERIPH_OFF / PERIPH_REDUCED).
periph_state_t periph_auto_want(periph_id_t id, const periph_context_t *ctx);
// What to apply: explicit modes win over auto; the IMU stays on unless the estimator is paused; the
// attention override keeps display and LEDs on; in_motion keeps sonar, colour and IMU on.
periph_state_t periph_want(periph_id_t id, periph_mode_t mode, const periph_context_t *ctx);

typedef struct {
    periph_mode_t mode[PERIPH_COUNT];
    periph_state_t applied_want[PERIPH_COUNT];  // last want handed to the driver (PERIPH_UNKNOWN = never)
    periph_state_t actual[PERIPH_COUNT];        // read back from the driver
} periph_table_t;

void periph_table_init(periph_table_t *t);
// Computes every want; returns a bitmask of peripherals whose want changed since the last apply and
// records the new wants. The caller applies those and then stores the read-back in t->actual.
uint32_t periph_table_step(periph_table_t *t, const periph_context_t *ctx);
// Forget what was applied (after a reset) so everything is applied again.
void periph_table_invalidate(periph_table_t *t);
