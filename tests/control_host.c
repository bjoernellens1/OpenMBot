/* SPDX-License-Identifier: MIT */
// Host wrapper around firmware/core/control_logic.c, motion_profile.c and control_params.c: flat functions
// for ctypes (openmbot/control_sim.py, tests/test_control_*.py). The firmware sources are compiled
// unchanged; nothing here is part of the image.
#include <stdint.h>
#include <string.h>
#include <time.h>

#include "control_logic.h"
#include "control_params.h"

static ctl_t g;
static ctl_input_t in;

bool openmbot_control_params_load(void) { return false; }
bool openmbot_control_params_save(void) { return true; }

void ch_init(void) {
    openmbot_control_params_reset();
    ctl_reset(&g);
    memset(&in, 0, sizeof(in));
}
void ch_reset(void) { ctl_reset(&g); }
int ch_param_set(const char *name, float value) {
    int index = openmbot_control_param_index(name);
    return index >= 0 && openmbot_control_param_set((unsigned)index, value);
}
float ch_param_get(const char *name) {
    float value = -1e30f;
    int index = openmbot_control_param_index(name);
    if (index >= 0) {
        openmbot_control_param_get((unsigned)index, &value);
    }
    return value;
}
int ch_push(unsigned wheel, int64_t t_us, int32_t deg) { return ctl_wheel_push(&g, wheel, t_us, deg); }
void ch_update_speeds(void) { ctl_update_speeds(&g, openmbot_control_params()); }
// out: left_rpm right_rpm v_out w_out v_prof w_prof limited | diag: v_left v_right v_wheel w_wheel tip slope iw w_corr
void ch_step(float dt, int active, float vt, float wt, int w_valid, float w_meas, float yaw_meas, int v_valid,
             float v_meas, int att_valid, float pitch, float roll, int inhibit, float *out) {
    in = (ctl_input_t){.active = active, .v_target = vt, .w_target = wt, .w_valid = w_valid, .w_meas = w_meas,
                       .yaw_meas = yaw_meas, .v_valid = v_valid, .v_meas = v_meas, .att_valid = att_valid,
                       .pitch_rad = pitch, .roll_rad = roll, .inhibit = inhibit};
    ctl_output_t o;
    ctl_step(&g, openmbot_control_params(), &in, dt, &o);
    float r[] = {o.left_rpm, o.right_rpm, o.v_out, o.w_out, o.v_prof, o.w_prof, (float)o.limited,
                 g.v_left, g.v_right, g.v_wheel, g.w_wheel, g.tip_scale, g.slope_ff, g.iw, g.w_corr, g.v_corr};
    memcpy(out, r, sizeof(r));
}
// Profile only (motion_profile.c): one global instance.
static mprof_t profile;
void chp_reset(void) { mprof_reset(&profile); }
float chp_step(float target, float a_acc, float a_dec, float jerk, float dt, float *accel) {
    const mprof_limits_t limits = {a_acc, a_dec, jerk};
    const float v = mprof_step(&profile, target, &limits, dt);
    *accel = profile.a;
    return v;
}
int ch_slope(unsigned wheel, unsigned n, float *dps) { return ctl_wheel_slope(&g.wheel[wheel & 1u], n, dps); }
// Per-step cost of the control tick (wheel pushes, speed fit, ctl_step) in nanoseconds, host CPU.
double ch_bench(int steps) {
    ch_init();
    struct timespec a, b;
    float out[16];
    clock_gettime(CLOCK_MONOTONIC, &a);
    for (int i = 0; i < steps; ++i) {
        const int64_t t = (int64_t)i * 10000;
        ctl_wheel_push(&g, 0, t, i * 3);
        ctl_wheel_push(&g, 1, t + 5000, i * 3);
        ctl_update_speeds(&g, openmbot_control_params());
        ch_step(0.01f, 1, 0.12f, (i & 255) < 128 ? 0.0f : 0.5f, 1, 0.01f, 0.001f * (float)(i & 1023), 1, g.v_wheel,
                1, 0.05f, 0.02f, 0, out);
    }
    clock_gettime(CLOCK_MONOTONIC, &b);
    return ((b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec)) / steps;
}
