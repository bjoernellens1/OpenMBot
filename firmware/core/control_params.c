/* SPDX-License-Identifier: MIT */

#include <stddef.h>
#include <string.h>

#include "control_params.h"

#define F(field) offsetof(ctl_params_t, field)

static const struct {
    char name[17];
    uint16_t offset;
    float min, max;
} table[CTL_PARAM_COUNT] = {
    {"CTL_MODE", F(mode), 0, 63},
    {"CTL_GAIN_L", F(gain_l), 0.3f, 2.0f},
    {"CTL_GAIN_R", F(gain_r), 0.3f, 2.0f},
    {"CTL_RADIUS_M", F(radius_m), 0.02f, 0.05f},
    {"CTL_HTRACK_M", F(half_track_m), 0.03f, 0.09f},
    {"CTL_RPM_MIN", F(rpm_min), 0, 40},
    {"CTL_LAG_S", F(lag_s), 0, 0.5f},
    {"CTL_A_LIN", F(a_lin), 0.05f, 3},
    {"CTL_A_LIN_DEC", F(a_lin_dec), 0.05f, 4},
    {"CTL_J_LIN", F(j_lin), 0.5f, 100},
    {"CTL_A_ANG", F(a_ang), 0.2f, 20},
    {"CTL_A_ANG_DEC", F(a_ang_dec), 0.2f, 30},
    {"CTL_J_ANG", F(j_ang), 1, 400},
    {"CTL_KP_W", F(kp_w), 0, 5},
    {"CTL_KI_W", F(ki_w), 0, 20},
    {"CTL_KH", F(kh), 0, 10},
    {"CTL_W_CORR_MAX", F(w_corr_max), 0, 2},
    {"CTL_H_ERR_MAX", F(h_err_max), 0.02f, 1},
    {"CTL_KP_V", F(kp_v), 0, 5},
    {"CTL_KI_V", F(ki_v), 0, 20},
    {"CTL_V_CORR_MAX", F(v_corr_max), 0, 0.2f},
    {"CTL_FIT_N", F(fit_n), 2, CTL_FIT_MAX},
    {"CTL_SLOPE_K", F(slope_k), 0, 2},
    {"CTL_TIP_P_SOFT", F(tip_pitch_soft), 0.02f, 1},
    {"CTL_TIP_P_HARD", F(tip_pitch_hard), 0.03f, 1.2f},
    {"CTL_TIP_R_SOFT", F(tip_roll_soft), 0.02f, 1},
    {"CTL_TIP_R_HARD", F(tip_roll_hard), 0.03f, 1.2f},
    {"CTL_TIP_MIN", F(tip_min_scale), 0.1f, 1},
};

static const char live_names[CTL_LIVE_COUNT][17] = {
    "CTL_V_L", "CTL_V_R", "CTL_V_WHEEL", "CTL_W_WHEEL", "CTL_V_PROF", "CTL_W_PROF", "CTL_TIP", "CTL_STATE",
};

static ctl_params_t params;
static bool params_ready;
static ctl_live_t live;

static void ensure(void) {
    if (!params_ready) {
        ctl_params_default(&params);
        params_ready = true;
    }
}

const ctl_params_t *openmbot_control_params(void) {
    ensure();
    return &params;
}

void openmbot_control_params_reset(void) {
    ctl_params_default(&params);
    params_ready = true;
}

unsigned openmbot_control_param_total(void) {
    return CTL_PARAM_COUNT + CTL_LIVE_COUNT;
}

int openmbot_control_param_index(const char *name) {
    for (unsigned i = 0; i < CTL_PARAM_COUNT; ++i) {
        if (strncmp(name, table[i].name, 16) == 0 && table[i].max > table[i].min) {
            return (int)i;
        }
    }
    for (unsigned i = 0; i < CTL_LIVE_COUNT; ++i) {
        if (strncmp(name, live_names[i], 16) == 0) {
            return (int)(CTL_PARAM_COUNT + i);
        }
    }
    return -1;
}

bool openmbot_control_param_name(unsigned index, char name[17]) {
    if (index < CTL_PARAM_COUNT) {
        memcpy(name, table[index].name, 17);
        return table[index].max > table[index].min;
    }
    if (index < CTL_PARAM_COUNT + CTL_LIVE_COUNT) {
        memcpy(name, live_names[index - CTL_PARAM_COUNT], 17);
        return true;
    }
    return false;
}

bool openmbot_control_param_get(unsigned index, float *value) {
    ensure();
    if (index < CTL_PARAM_COUNT) {
        if (!(table[index].max > table[index].min)) {
            return false;
        }
        memcpy(value, (const char *)&params + table[index].offset, sizeof(float));
        return true;
    }
    if (index < CTL_PARAM_COUNT + CTL_LIVE_COUNT) {
        const float *fields = &live.v_left;
        *value = fields[index - CTL_PARAM_COUNT];
        return true;
    }
    return false;
}

bool openmbot_control_param_set(unsigned index, float value) {
    ensure();
    if (index >= CTL_PARAM_COUNT || !(table[index].max > table[index].min)
            || !(value >= table[index].min && value <= table[index].max)) {  // false for NaN as well
        return false;
    }
    ctl_params_t next = params;
    memcpy((char *)&next + table[index].offset, &value, sizeof(float));
    if (!ctl_params_sane(&next)) {  // cross-field rules (soft < hard)
        return false;
    }
    params = next;
    return true;
}

void openmbot_control_live_set(const ctl_live_t *value) {
    live = *value;
}
