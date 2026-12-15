/* SPDX-License-Identifier: MIT */
#include "selftest_logic.h"

#include <math.h>
#include <stddef.h>

static int severity(uint8_t result) {
    return result == ST_OK ? 1 : result == ST_WARN ? 2 : result == ST_FAIL ? 3 : 0;  // not run and skipped: 0
}

uint8_t st_worse(uint8_t a, uint8_t b) {
    return severity(b) > severity(a) ? b : a;
}

st_outcome_t st_aggregate(const uint8_t result[], unsigned count, st_counts_t *counts) {
    st_counts_t c = {0};
    for (unsigned i = 0; i < count; ++i) {
        switch (result[i]) {
        case ST_OK: ++c.ok; break;
        case ST_WARN: ++c.warn; break;
        case ST_FAIL: ++c.fail; break;
        case ST_SKIPPED: ++c.skipped; break;
        default: ++c.not_run; break;
        }
    }
    if (counts != NULL) {
        *counts = c;
    }
    if (c.fail) {
        return ST_OUT_FAIL;
    }
    if (c.warn) {
        return ST_OUT_WARN;
    }
    return c.ok ? ST_OUT_OK : ST_OUT_NONE;
}

#define NAME(table, index) ((index) < sizeof(table) / sizeof((table)[0]) ? (table)[index] : "?")

const char *st_check_name(unsigned check) {
    static const char *const names[] = {"cpu", "i2c", "imu", "wifi", "mavlink", "shield", "battery", "sonar", "color",
        "lcd", "leds", "motor_left", "motor_right", "audio"};
    return NAME(names, check);
}

const char *st_result_name(unsigned result) {
    static const char *const names[] = {"not_run", "ok", "warn", "fail", "skipped"};
    return NAME(names, result);
}

const char *st_reason_name(unsigned reason) {
    static const char *const names[] = {"none", "absent", "range", "wrong_id", "no_movement", "wrong_direction",
        "aborted", "busy", "prerequisite", "battery", "tilt", "moving", "off", "weak", "net_displacement", "stale",
        "other"};
    return NAME(names, reason);
}

const char *st_outcome_name(unsigned outcome) {
    static const char *const names[] = {"none", "ok", "warn", "fail"};
    return NAME(names, outcome);
}

const char *st_trigger_name(unsigned trigger) {
    static const char *const names[] = {"power_on", "install", "boot", "demand"};
    return NAME(names, trigger);
}

int st_norm(int x, int y, int z) {
    return (int)lroundf(sqrtf((float)x * x + (float)y * y + (float)z * z));
}

int st_tilt_deg_x10(int ax_mg, int ay_mg, int az_mg) {
    if (st_norm(ax_mg, ay_mg, az_mg) < 300) {
        return -1;
    }
    const float horizontal = sqrtf((float)ax_mg * ax_mg + (float)ay_mg * ay_mg);
    return (int)lroundf(atan2f(horizontal, fabsf((float)az_mg)) * (1800.0f / 3.14159265f));
}

void st_eval_battery(int mv, uint8_t *result, uint8_t *reason) {
    *reason = ST_R_NONE;
    if (mv <= 0) {
        *result = ST_WARN;
        *reason = ST_R_STALE;
    } else if (mv < ST_BATTERY_FAIL_MV) {
        *result = ST_FAIL;
        *reason = ST_R_BATTERY;
    } else if (mv < ST_BATTERY_WARN_MV) {
        *result = ST_WARN;
        *reason = ST_R_BATTERY;
    } else {
        *result = ST_OK;
    }
}

void st_eval_imu(const st_imu_t *imu, uint8_t *result, uint8_t *reason) {
    *result = ST_OK;
    *reason = ST_R_NONE;
    if (!imu->present || imu->samples <= 0) {
        *result = ST_FAIL;
        *reason = ST_R_ABSENT;
    } else if (!imu->gyro_valid) {
        *result = ST_FAIL;
        *reason = ST_R_RANGE;
    } else if (imu->who_am_i != ST_IMU_WHO_AM_I) {
        *result = ST_WARN;
        *reason = ST_R_WRONG;
    } else if (imu->gyro_dps_x10 >= ST_GYRO_REST_DPS_X10) {
        *result = ST_WARN;
        *reason = ST_R_MOVING;
    } else if (imu->accel_mg < ST_ACCEL_MIN_MG || imu->accel_mg > ST_ACCEL_MAX_MG) {
        *result = ST_WARN;
        *reason = ST_R_RANGE;
    }
}

st_trigger_t st_trigger(bool power_on_reset, bool build_changed, bool on_demand) {
    if (on_demand) {
        return ST_TRIGGER_DEMAND;
    }
    if (power_on_reset) {
        return ST_TRIGGER_POWER_ON;
    }
    return build_changed ? ST_TRIGGER_INSTALL : ST_TRIGGER_BOOT;
}

bool st_motors_wanted(const st_motor_plan_t *plan) {
    if (plan->on_demand) {
        return plan->demand_motors;
    }
    return plan->setting_on && !plan->session_done && (plan->power_on_reset || plan->build_changed);
}

uint8_t st_motor_gate(const st_motor_gate_t *gate) {
    if (gate->motion_owner != 0 || gate->maintenance) {
        return ST_R_BUSY;
    }
    if (!gate->shield_ok) {
        return ST_R_PREREQ;
    }
    if (gate->battery_mv < ST_MOTOR_BATTERY_MIN_MV) {
        return ST_R_BATTERY;  // includes "unknown" (<= 0): never move on an unknown supply
    }
    if (!gate->imu_ok) {
        return ST_R_PREREQ;  // the IMU is the abort monitor: no IMU, no motion
    }
    if (gate->tilt_deg_x10 < 0 || gate->tilt_deg_x10 >= ST_MOTOR_TILT_MAX_DEG_X10) {
        return ST_R_TILT;
    }
    if (!gate->at_rest) {
        return ST_R_MOVING;
    }
    if (!gate->encoders_fresh) {
        return ST_R_STALE;
    }
    return ST_R_NONE;
}

void st_twitch_verdict(int sign, int delta_deg, uint8_t *result, uint8_t *reason) {
    const int along = delta_deg * (sign < 0 ? -1 : 1);
    *reason = ST_R_NONE;
    if (along >= ST_TWITCH_OK_DEG) {
        *result = ST_OK;
    } else if (along >= ST_TWITCH_WEAK_DEG) {
        *result = ST_WARN;
        *reason = ST_R_WEAK;
    } else if (along <= -ST_TWITCH_WRONG_DEG) {
        *result = ST_FAIL;
        *reason = ST_R_DIRECTION;
    } else {
        *result = ST_FAIL;
        *reason = ST_R_NO_MOVE;
    }
}

void st_wheel_verdict(int forward_deg, int back_deg, uint8_t *result, uint8_t *reason) {
    uint8_t r1, w1, r2, w2;
    st_twitch_verdict(1, forward_deg, &r1, &w1);
    st_twitch_verdict(-1, back_deg, &r2, &w2);
    *result = st_worse(r1, r2);
    *reason = r1 == *result ? w1 : w2;
    if (*result == ST_OK) {
        const int net = forward_deg + back_deg;
        if ((net < 0 ? -net : net) > ST_TWITCH_NET_MAX_DEG) {
            *result = ST_WARN;
            *reason = ST_R_NET;
        }
    }
}

st_abort_t st_twitch_abort(const st_monitor_t *m) {
    if (m->owner_lost) {
        return ST_ABORT_LOST;
    }
    if (m->imu_age_ms > ST_ABORT_IMU_AGE_MS) {
        return ST_ABORT_BLIND;
    }
    if (m->accel_dev_mg > ST_ABORT_ACCEL_MG) {
        return ST_ABORT_ACCEL;
    }
    if (m->gyro_dps_x10 > ST_ABORT_GYRO_DPS_X10) {
        return ST_ABORT_GYRO;
    }
    if (m->own_delta_deg > ST_ABORT_OWN_DEG) {
        return ST_ABORT_OWN;
    }
    if (m->other_delta_deg > ST_ABORT_OTHER_DEG) {
        return ST_ABORT_OTHER;
    }
    return ST_ABORT_NONE;
}

void st_twitch_command(int wheel, int sign, int32_t *linear_mm_s, int32_t *angular_mrad_s) {
    const int direction = sign < 0 ? -1 : 1;
    *linear_mm_s = direction * ST_TWITCH_LINEAR_MM_S;
    // left = linear - angular * half_track: the left wheel alone needs a negative angular rate.
    *angular_mrad_s = direction * (wheel == 0 ? -ST_TWITCH_ANGULAR_MRAD_S : ST_TWITCH_ANGULAR_MRAD_S);
}
