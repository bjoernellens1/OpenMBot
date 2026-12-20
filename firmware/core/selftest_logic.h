/* SPDX-License-Identifier: MIT */
// Pure decision logic of the power-on self-test (POST, docs/SELFTEST.md): result vocabulary, outcome
// aggregation, the rule for when the motor twitch may run, its safety gate, the direction verdict and the abort
// thresholds. No ESP-IDF calls: host-compiled by tests/test_selftest.py and linked into selftest.c.
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ---- vocabulary (the MAVLink OPENMBOT_POST message and the Python module use the same numbers) ---- */

typedef enum { ST_NOT_RUN = 0, ST_OK = 1, ST_WARN = 2, ST_FAIL = 3, ST_SKIPPED = 4 } st_result_t;

// Fixed check order = index into the per-check arrays of the record and of OPENMBOT_POST.
typedef enum {
    ST_CHECK_CPU = 0,
    ST_CHECK_I2C,
    ST_CHECK_IMU,
    ST_CHECK_WIFI,
    ST_CHECK_MAVLINK,
    ST_CHECK_SHIELD,
    ST_CHECK_BATTERY,
    ST_CHECK_SONAR,
    ST_CHECK_COLOR,
    ST_CHECK_LCD,
    ST_CHECK_LEDS,
    ST_CHECK_MOTOR_LEFT,
    ST_CHECK_MOTOR_RIGHT,
    ST_CHECK_AUDIO,
    ST_CHECK_COUNT,
    ST_SLOTS = 16,  // wire size of the per-check arrays
} st_check_t;

typedef enum {
    ST_R_NONE = 0,
    ST_R_ABSENT = 1,        // no reply / not present
    ST_R_RANGE = 2,         // value outside the plausible range
    ST_R_WRONG = 3,         // wrong identity (WHO_AM_I)
    ST_R_NO_MOVE = 4,       // motor pulse produced no encoder movement
    ST_R_DIRECTION = 5,     // encoder moved the wrong way (wiring)
    ST_R_ABORTED = 6,       // motor test aborted by the safety monitor
    ST_R_BUSY = 7,          // another motion owner holds the authority
    ST_R_PREREQ = 8,        // skipped: a prerequisite check failed or is not met (shield, chassis)
    ST_R_BATTERY = 9,       // battery too low
    ST_R_TILT = 10,         // not level
    ST_R_MOVING = 11,       // not at rest
    ST_R_OFF = 12,          // switched off by the setting
    ST_R_WEAK = 13,         // moved, but less than expected
    ST_R_NET = 14,          // net displacement after the back-and-forth too large
    ST_R_STALE = 15,        // no fresh data
    ST_R_OTHER = 16,
} st_reason_t;

typedef enum { ST_OUT_NONE = 0, ST_OUT_OK = 1, ST_OUT_WARN = 2, ST_OUT_FAIL = 3 } st_outcome_t;

typedef enum { ST_TRIGGER_POWER_ON = 0, ST_TRIGGER_INSTALL = 1, ST_TRIGGER_BOOT = 2, ST_TRIGGER_DEMAND = 3 } st_trigger_t;

typedef struct {
    uint8_t ok, warn, fail, skipped, not_run;
} st_counts_t;

// fail beats warn beats ok; skipped checks do not count against the outcome; nothing run = ST_OUT_NONE.
st_outcome_t st_aggregate(const uint8_t result[], unsigned count, st_counts_t *counts);
// Worse of two results: fail > warn > ok > skipped / not run (ties keep `a`).
uint8_t st_worse(uint8_t a, uint8_t b);

const char *st_check_name(unsigned check);
const char *st_result_name(unsigned result);
const char *st_reason_name(unsigned reason);
const char *st_outcome_name(unsigned outcome);
const char *st_trigger_name(unsigned trigger);

/* ---- thresholds (one place, tune on the robot) ---- */

enum {
    ST_BATTERY_WARN_MV = 3600,
    ST_BATTERY_FAIL_MV = 3400,
    ST_IMU_WHO_AM_I = 0x2E,
    ST_GYRO_REST_DPS_X10 = 30,       // |gyro| at rest below 3.0 dps
    ST_ACCEL_MIN_MG = 850,           // |accel| about 1 g
    ST_ACCEL_MAX_MG = 1150,
    ST_MOTOR_BATTERY_MIN_MV = 3600,
    ST_MOTOR_TILT_MAX_DEG_X10 = 150, // level: tilt < 15 degrees

    // Motor twitch (SECURITY.md "Power-on self-test"): wheel speed, pulse length, and the monitor limits.
    ST_TWITCH_WHEEL_MM_S = 30,       // 0.03 m/s at the wheel
    ST_TWITCH_LINEAR_MM_S = 15,      // chassis speed that makes ONE wheel run at 30 mm/s and the other stand still
    ST_TWITCH_ANGULAR_MRAD_S = 268,  // sign: negative for the left wheel, positive for the right (see selftest.c)
    ST_TWITCH_ACTIVE_MS = 140,       // drive time of one pulse, then explicit stop; the lease is 150 ms
    ST_TWITCH_LEASE_MS = 150,
    ST_TWITCH_SETTLE_MS = 200,       // observation after the stop, before the next pulse
    ST_TWITCH_OK_DEG = 3,            // movement in the commanded direction that counts as ok
    ST_TWITCH_WEAK_DEG = 1,          // at least this much is a warning (weak)
    ST_TWITCH_WRONG_DEG = 2,         // this much the wrong way is a wiring fault
    ST_TWITCH_NET_MAX_DEG = 6,       // |forward + back| above this warns
    ST_ABORT_ACCEL_MG = 300,         // |accel| away from the rest value: carried or falling
    ST_ABORT_GYRO_DPS_X10 = 600,     // one wheel at 30 mm/s turns the body at about 15 dps; 60 dps is not that
    ST_ABORT_OWN_DEG = 40,           // own wheel moved more than five times what was commanded
    ST_ABORT_OTHER_DEG = 15,         // the other wheel moved
    ST_ABORT_IMU_AGE_MS = 100,       // IMU samples arrive every 5 ms; older than this the monitor is blind
};

/* ---- derived values ---- */

// Tilt of the gravity vector from the board's z axis, tenths of a degree; -1 when the vector is too small.
int st_tilt_deg_x10(int ax_mg, int ay_mg, int az_mg);
// |v| in the same unit as the inputs.
int st_norm(int x, int y, int z);

/* ---- per-check evaluation (result and reason out) ---- */

void st_eval_battery(int mv, uint8_t *result, uint8_t *reason);  // mv <= 0: no reading
typedef struct {
    bool present;       // IMU task delivers samples
    uint8_t who_am_i;
    bool gyro_valid;
    int gyro_dps_x10;   // |mean gyro| over the window
    int accel_mg;       // |mean accel|
    int samples;
} st_imu_t;
void st_eval_imu(const st_imu_t *imu, uint8_t *result, uint8_t *reason);

/* ---- when may the motor twitch run ---- */

typedef struct {
    bool setting_on;       // /selftest.json "motor" is not "off"
    bool power_on_reset;   // esp_reset_reason() == power-on
    bool build_changed;    // the running image differs from the one the twitch last ran for (first boot after install)
    bool session_done;     // the twitch already ran in this power session (RTC memory, same image)
    bool on_demand;        // an explicit request (MAVLink command, selftest.run(demand=True))
    bool demand_motors;    // the on-demand request asks for the motor twitch (MAVLink param1 = 1)
} st_motor_plan_t;

// Boot: setting on, not yet done this session, and a real power-on or the first boot after an install. On demand:
// exactly what the request asks for, whatever the setting says. Deep-sleep wakes and software resets of the same image never qualify.
bool st_motors_wanted(const st_motor_plan_t *plan);
st_trigger_t st_trigger(bool power_on_reset, bool build_changed, bool on_demand);

typedef struct {
    bool shield_ok;        // shield_state is ok (answering and the chassis rail is on)
    int battery_mv;        // <= 0 unknown
    int tilt_deg_x10;      // < 0 unknown
    bool imu_ok;
    bool at_rest;          // gyro and accel quiet
    bool encoders_fresh;
    bool maintenance;
    uint8_t motion_owner;  // 0 = nobody holds the lease
} st_motor_gate_t;

// ST_R_NONE when the twitch may start, else the reason it is skipped (checked in this order).
uint8_t st_motor_gate(const st_motor_gate_t *gate);

/* ---- one pulse ---- */

// Verdict of a pulse: `sign` is the commanded direction (+1 forward, -1 back), `delta_deg` the encoder change
// measured from the start of the pulse until the end of the settle time.
void st_twitch_verdict(int sign, int delta_deg, uint8_t *result, uint8_t *reason);
// Whole wheel: worse of both pulses, plus the net-displacement warning.
void st_wheel_verdict(int forward_deg, int back_deg, uint8_t *result, uint8_t *reason);

typedef enum { ST_ABORT_NONE = 0, ST_ABORT_ACCEL, ST_ABORT_GYRO, ST_ABORT_OWN, ST_ABORT_OTHER, ST_ABORT_BLIND,
               ST_ABORT_LOST } st_abort_t;
typedef struct {
    int accel_dev_mg;      // | |accel| - rest value |
    int gyro_dps_x10;      // |gyro|
    int own_delta_deg;     // |encoder change| of the wheel under test since the pulse began
    int other_delta_deg;   // same for the other wheel
    int imu_age_ms;        // age of the newest IMU sample: a blind monitor stops the test
    bool owner_lost;       // the lease was taken away (maintenance, expiry, another stop)
} st_monitor_t;
st_abort_t st_twitch_abort(const st_monitor_t *m);

// Wheel speed command of one pulse. wheel 0 = left, 1 = right; sign +1 forward, -1 back.
void st_twitch_command(int wheel, int sign, int32_t *linear_mm_s, int32_t *angular_mrad_s);
