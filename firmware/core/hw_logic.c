/* SPDX-License-Identifier: MIT */
#include "hw_logic.h"

#include <string.h>

/* ---- shield state ---- */

shield_state_t shield_classify(const shield_inputs_t *in) {
    if (in->now_ms < SHIELD_BOOT_GRACE_MS) {
        return SHIELD_OK;  // the chain is still starting
    }
    const bool chassis_known = in->chassis_mv >= 0;
    const bool chassis_off = chassis_known
        && (in->chassis_high_is_on ? in->chassis_mv < in->chassis_threshold_mv
                                   : in->chassis_mv >= in->chassis_threshold_mv);
    const bool alive = in->reply_age_ms != UINT32_MAX && in->reply_age_ms <= SHIELD_ALIVE_MS;
    if (!alive) {
        return chassis_off ? SHIELD_CHASSIS_OFF : SHIELD_SILENT;
    }
    if (chassis_off || in->motor_stage_dead) {
        return SHIELD_UNPOWERED;
    }
    // Data that never changes while the mBuild chain that used to answer is gone: the shield MCU runs (USB
    // back-feed) but its motor stage and the module supply are off.
    if (in->battery_constant_ms >= SHIELD_FROZEN_MS && in->modules_ever_seen && in->modules_now == 0) {
        return SHIELD_UNPOWERED;
    }
    return SHIELD_OK;
}

const char *shield_state_name(shield_state_t state) {
    switch (state) {
    case SHIELD_OK: return "ok";
    case SHIELD_SILENT: return "silent";
    case SHIELD_UNPOWERED: return "answering_but_unpowered";
    case SHIELD_CHASSIS_OFF: return "chassis_off";
    }
    return "unknown";
}

uint32_t shield_backoff_ms(unsigned attempt) {
    static const uint32_t table[] = {1000, 2000, 5000, 10000};
    return attempt < 4 ? table[attempt] : 10000;
}

void shield_recovery_init(shield_recovery_t *r, uint32_t now_ms) {
    memset(r, 0, sizeof(*r));
    r->state = SHIELD_OK;
    r->since_ms = now_ms;
}

shield_action_t shield_recovery_step(shield_recovery_t *r, shield_state_t state, uint32_t now_ms) {
    if (state != r->state) {
        r->state = state;
        r->since_ms = now_ms;
        r->attempts = 0;
        r->next_attempt_ms = now_ms;  // the first attempt happens right away
        if (state == SHIELD_OK) {
            const bool was_bad = r->had_failure;
            r->had_failure = false;
            r->needs_power_cycle = false;
            if (was_bad) {
                ++r->recoveries;
                return SHIELD_ACT_REENGAGE;
            }
            return SHIELD_ACT_NONE;
        }
        r->had_failure = true;
        r->needs_power_cycle = false;  // a new state restarts the give-up clock
    }
    if (state == SHIELD_OK) {
        return SHIELD_ACT_NONE;
    }
    if (state == SHIELD_CHASSIS_OFF) {
        r->needs_power_cycle = false;
        return SHIELD_ACT_NONE;  // wait for the switch; the supervisor keeps classifying
    }
    shield_action_t action = SHIELD_ACT_NONE;
    if ((int32_t)(now_ms - r->next_attempt_ms) >= 0) {
        action = SHIELD_ACT_ENUMERATE;
        if (r->attempts < 255) {
            ++r->attempts;
        }
        r->next_attempt_ms = now_ms + shield_backoff_ms((unsigned)r->attempts - 1u);
    }
    if (r->attempts >= SHIELD_GIVEUP_ATTEMPTS && now_ms - r->since_ms >= SHIELD_GIVEUP_MS) {
        r->needs_power_cycle = true;
    }
    return action;
}

/* ---- full reset ---- */

static const char *const step_names[HW_STEP_COUNT] = {
    "motors_stop", "mbuild", "motors_engage", "imu", "expander_58", "expander_5b", "lcd", "audio",
    "mic_adc", "radio", "restart",
};

const char *hw_step_name(hw_step_t step) {
    return (unsigned)step < HW_STEP_COUNT ? step_names[step] : "?";
}

size_t hw_reset_plan(hw_reset_level_t level, hw_step_t *out, size_t capacity) {
    size_t count = 0;
    if (level == HW_RESET_REBOOT) {
        if (capacity >= 2) {
            out[count++] = HW_STEP_MOTORS_STOP;
            out[count++] = HW_STEP_RESTART;
        }
        return count;
    }
    if (level != HW_RESET_FULL || capacity < HW_STEP_COUNT) {
        return 0;
    }
    for (unsigned step = 0; step < HW_STEP_COUNT; ++step) {
        out[count++] = (hw_step_t)step;
    }
    return count;
}

unsigned hw_reset_execute(const hw_reset_ops_t *ops, void *ctx, hw_reset_level_t level, uint8_t source,
                          hw_reset_record_t *record) {
    hw_step_t plan[HW_STEP_COUNT];
    const size_t count = hw_reset_plan(level, plan, HW_STEP_COUNT);
    unsigned failed = 0;
    memset(record, 0, sizeof(*record));
    record->magic = HW_RESET_MAGIC;
    record->level = (uint8_t)level;
    record->source = source;
    for (size_t i = 0; i < count; ++i) {
        if (plan[i] == HW_STEP_RESTART) {
            continue;  // after the persist
        }
        const bool ok = ops->run(ctx, plan[i]);
        record->result[plan[i]] = ok ? HW_RES_OK : HW_RES_FAILED;
        failed += ok ? 0u : 1u;
    }
    for (unsigned step = 0; step < HW_STEP_COUNT; ++step) {
        if (record->result[step] == HW_RES_NOT_RUN && step != HW_STEP_RESTART) {
            record->result[step] = HW_RES_SKIPPED;
        }
    }
    record->finished = 1;
    if (ops->persist != NULL) {
        ops->persist(ctx, record);
    }
    if (count > 0 && plan[count - 1] == HW_STEP_RESTART) {
        record->result[HW_STEP_RESTART] = ops->run(ctx, HW_STEP_RESTART) ? HW_RES_OK : HW_RES_FAILED;
    }
    return failed;
}

uint32_t hw_reset_mask(const hw_reset_record_t *record, hw_result_t result) {
    uint32_t mask = 0;
    for (unsigned step = 0; step < HW_STEP_COUNT; ++step) {
        if (record->result[step] == result) {
            mask |= 1u << step;
        }
    }
    return mask;
}

/* ---- peripheral power ---- */

static const char *const periph_names[PERIPH_COUNT] = {
    "lcd_backlight", "lcd_panel", "leds", "imu", "sonar", "color", "audio", "mic", "bluetooth", "wifi", "cpu",
};

const char *periph_name(periph_id_t id) {
    return (unsigned)id < PERIPH_COUNT ? periph_names[id] : "?";
}

int periph_id_from_name(const char *name) {
    for (int i = 0; i < PERIPH_COUNT; ++i) {
        if (strcmp(name, periph_names[i]) == 0) {
            return i;
        }
    }
    return -1;
}

periph_state_t periph_auto_want(periph_id_t id, const periph_context_t *ctx) {
    const bool standby = ctx->level == POWER_STANDBY || ctx->level == POWER_DEEP;
    const bool idle = ctx->level == POWER_IDLE || standby;
    switch (id) {
    case PERIPH_LCD_BACKLIGHT:
    case PERIPH_LCD_PANEL:
    case PERIPH_LEDS:
        return standby ? PERIPH_OFF : PERIPH_ON;
    case PERIPH_IMU:
        return PERIPH_ON;  // always-on estimation: the estimator keeps the gyro
    case PERIPH_SONAR:
        return standby ? PERIPH_REDUCED : PERIPH_ON;  // STANDBY: on-change reporting at 200 ms
    case PERIPH_COLOR:
        return standby ? PERIPH_OFF : PERIPH_ON;
    case PERIPH_AUDIO:
    case PERIPH_MIC:
        return idle ? PERIPH_OFF : PERIPH_ON;  // on demand: a tone or capture request brings them back
    case PERIPH_BLUETOOTH:
        return ctx->gamepad_mode ? PERIPH_ON : PERIPH_OFF;
    case PERIPH_WIFI:
        return idle ? PERIPH_REDUCED : PERIPH_ON;  // modem sleep; the radio stays associated
    case PERIPH_CPU:
        return PERIPH_ON;  // frequency is the power manager's (DFS); the value is explicit-only
    default:
        return PERIPH_UNKNOWN;
    }
}

periph_state_t periph_want(periph_id_t id, periph_mode_t mode, const periph_context_t *ctx) {
    periph_state_t want = mode == PERIPH_MODE_ON ? PERIPH_ON
        : mode == PERIPH_MODE_OFF ? PERIPH_OFF : periph_auto_want(id, ctx);
    if (id == PERIPH_IMU && !ctx->estimator_paused) {
        want = PERIPH_ON;  // always-on estimation rule
    }
    if (ctx->attention && (id == PERIPH_LCD_BACKLIGHT || id == PERIPH_LCD_PANEL || id == PERIPH_LEDS)) {
        want = PERIPH_ON;
    }
    if (ctx->in_motion && (id == PERIPH_SONAR || id == PERIPH_COLOR || id == PERIPH_IMU)
            && mode != PERIPH_MODE_OFF) {
        want = PERIPH_ON;
    }
    if (id == PERIPH_BLUETOOTH && ctx->gamepad_mode && mode == PERIPH_MODE_AUTO) {
        want = PERIPH_ON;
    }
    return want;
}

void periph_table_init(periph_table_t *t) {
    memset(t, 0, sizeof(*t));
    for (int i = 0; i < PERIPH_COUNT; ++i) {
        t->mode[i] = PERIPH_MODE_AUTO;
        t->applied_want[i] = PERIPH_UNKNOWN;
        t->actual[i] = PERIPH_UNKNOWN;
    }
}

uint32_t periph_table_step(periph_table_t *t, const periph_context_t *ctx) {
    uint32_t changed = 0;
    for (int i = 0; i < PERIPH_COUNT; ++i) {
        const periph_state_t want = periph_want((periph_id_t)i, t->mode[i], ctx);
        if (want != t->applied_want[i]) {
            t->applied_want[i] = want;
            changed |= 1u << i;
        }
    }
    return changed;
}

void periph_table_invalidate(periph_table_t *t) {
    for (int i = 0; i < PERIPH_COUNT; ++i) {
        t->applied_want[i] = PERIPH_UNKNOWN;
        t->actual[i] = PERIPH_UNKNOWN;
    }
}
