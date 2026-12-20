/* SPDX-License-Identifier: MIT */
// Continuous wheel-only odometry plus gyro-only and fused estimates from the onboard IMU
// (imu.c) and a RAM history of the estimates (docs/MAVLINK.md, firmware/core/README.md). Without
// the IMU (OPENMBOT_IMU off or chip absent) gyro-only and fused stay None instead of being faked.

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "py/objint.h"
#include "py/runtime.h"

#include "core_state.h"
#include "debug_gates.h"
#include "attitude_logic.h"
#include "estimation.h"
#include "imu.h"
#if OPENMBOT_MAVLINK
#include "native_mavlink.h"
#endif
#if OPENMBOT_SLAM
#include "slam_feed.h"
#endif
#if OPENMBOT_IMPACT_H0
#include "virtual_bumper.h"
#endif
#if OPENMBOT_IMU
#include "stuck.h"
#endif

enum {
    WAIT_MS = 15,  // notification timeout; the old 10 ms poll cadence is only the fallback
    MAX_PAIR_SKEW_US = 25000,
    MAX_RATE_GAP_US = 160000,
    FRESHNESS_US = 80000,
    HISTORY_RECORDS = 2048,
    HISTORY_PAGE = 8,
    STACK_BYTES = 3584,
    GYRO_FRESH_US = 100000,
    IDLE_WINDOW_US = 100000,  // rest window step while the encoders are stale
};

// Uncalibrated nominal mBot2 geometry. The right encoder is already negated by the mBuild
// decoder, so forward motion is positive on both wheels.
#define WHEEL_RADIUS_M 0.0325f
#define HALF_TRACK_M (0.0005f * (float)OPENMBOT_ODOMETRY_TRACK_MM)
#define DEG_TO_RAD 0.017453292519943295f

// Prior until a rest measurement exists: this unit's stock /flash/_config.py offset, -0.177 dps.
#define GYRO_BIAS_PRIOR_RPS (-0.177f * DEG_TO_RAD)
#define BIAS_CLAMP_RPS (5.0f * DEG_TO_RAD)
#define REST_GYRO_RPS (3.0f * DEG_TO_RAD)   // |gyro - bias| and |gx|,|gy| below this at rest
#define REST_ACCEL_BAND_G 0.06f             // |accel| within 1 g +/- this
#define REST_ACCEL_SPREAD_G 0.04f           // max-min of pair-mean |accel| over the window
#define REST_WINDOW_S 1.0f
#define BIAS_TAU_S 2.0f
#define FUSE_GYRO_WEIGHT 0.98f              // yaw-rate complementary weight of the gyro
#define SLIP_ABS_RPS 0.3f
#define SLIP_REL 0.25f
#define SLIP_PAIRS 3

// 64-byte little-endian history record v2: <Q5fI4f4f = time_us, wheel x y yaw v w, flags,
// gyro-only x y yaw w, fused x y yaw w. Flags: bit0 rate valid, bit1 gyro fresh, bit2 bias valid,
// bit3 slip, bit4 stationary.
typedef struct {
    uint64_t time_us;
    float x_m, y_m, yaw_rad, v_mps, w_rps;
    uint32_t flags;
    float gx_m, gy_m, gyaw_rad, gw_rps;
    float fx_m, fy_m, fyaw_rad, fw_rps;
} history_t;
_Static_assert(sizeof(history_t) == 64, "estimation history format v2");

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static openmbot_estimation_t published;
static openmbot_fusion_t published_fusion;
static openmbot_pose_fixed_t published_fixed;
static openmbot_attitude_t published_attitude;
static openmbot_attitude_t published_pose_attitude;
static history_t *history;
static uint64_t history_written;
static StackType_t stack[STACK_BYTES / sizeof(StackType_t)];
static StaticTask_t task;
static volatile TaskHandle_t task_handle;
// Latency instrumentation, written only by the estimator task (32-bit stores, read racily).
static volatile uint32_t stat_wakeups, stat_pair_age_max_us, stat_pair_age_mean_us, stat_imu_age_max_us;

// Integration step shared with the host mirror (tests/test_estimation.py). Increments are
// signed wheel rotations in degrees since the previous pair; dt_us is the pair spacing.
static void wheel_increments(int32_t left_deg, int32_t right_deg, float *ds, float *dyaw) {
    const float dl = (float)left_deg * DEG_TO_RAD * WHEEL_RADIUS_M;
    const float dr = (float)right_deg * DEG_TO_RAD * WHEEL_RADIUS_M;
    *ds = 0.5f * (dl + dr);
    *dyaw = (dr - dl) / (2.0f * HALF_TRACK_M);
}

static void integrate(openmbot_estimation_t *state, int32_t left_deg, int32_t right_deg, int64_t dt_us) {
    float ds, dyaw;
    wheel_increments(left_deg, right_deg, &ds, &dyaw);
    const float mid = state->yaw_rad + 0.5f * dyaw;
    state->x_m += ds * cosf(mid);
    state->y_m += ds * sinf(mid);
    state->yaw_rad += dyaw;
    state->rate_valid = dt_us > 0 && dt_us <= MAX_RATE_GAP_US;
    state->v_mps = state->rate_valid ? ds * 1e6f / (float)dt_us : 0.0f;
    state->w_rps = state->rate_valid ? dyaw * 1e6f / (float)dt_us : 0.0f;
}

static float clampf(float value, float limit) {
    return value > limit ? limit : (value < -limit ? -limit : value);
}

static void advance(float *x, float *y, float *yaw, float ds, float dyaw) {
    const float mid = *yaw + 0.5f * dyaw;
    *x += ds * cosf(mid);
    *y += ds * sinf(mid);
    *yaw += dyaw;
}

// Rest window + bias estimation (host-tested through tests/test_estimation.py). Rest = wheels_still
// (both encoders unchanged, or no encoder data at all: the caller passes true then and the accel
// rest alone decides) AND accel at 1 g and steady AND gyro quiet. dt_s = window length.
static void rest_step(openmbot_fusion_t *f, bool wheels_still, float dt_s, float gyro_mean_rps,
    float accel_g, float gxy_rps) {
    const bool quiet = wheels_still && fabsf(accel_g - 1.0f) < REST_ACCEL_BAND_G
        && fabsf(gyro_mean_rps - f->bias_rps) < REST_GYRO_RPS && gxy_rps < REST_GYRO_RPS;
    if (quiet) {
        if (f->still_s <= 0.0f) {
            f->rest_min_g = f->rest_max_g = accel_g;
        } else {
            f->rest_min_g = fminf(f->rest_min_g, accel_g);
            f->rest_max_g = fmaxf(f->rest_max_g, accel_g);
        }
        if (f->rest_max_g - f->rest_min_g > REST_ACCEL_SPREAD_G) {  // not steady: restart
            f->still_s = 0.0f;
            f->still_rate_s = 0.0f;
            f->rest_min_g = f->rest_max_g = accel_g;
        }
        f->still_s += dt_s;
        f->still_rate_s += gyro_mean_rps * dt_s;
    } else {
        f->still_s = 0.0f;
        f->still_rate_s = 0.0f;
    }
    f->stationary = f->still_s > REST_WINDOW_S;
    if (f->stationary) {
        if (!f->bias_valid) {
            const float candidate = f->still_rate_s / f->still_s;
            if (fabsf(candidate) <= BIAS_CLAMP_RPS) {
                f->bias_rps = candidate;
                f->bias_valid = true;
                f->hold = false;  // bias re-measured after a gyro loss: trust the gyro again
            } else {
                f->still_s = 0.0f;
                f->still_rate_s = 0.0f;
            }
        } else {
            const float k = dt_s >= BIAS_TAU_S ? 1.0f : dt_s / BIAS_TAU_S;
            f->bias_rps = clampf(f->bias_rps + k * (gyro_mean_rps - f->bias_rps), BIAS_CLAMP_RPS);
        }
    }
}

// The gyro was off, stuck or saturated: stop integrating it (yaw follows the wheels) and demand a
// fresh rest measurement of the bias before it is trusted again.
static void fusion_gyro_lost(openmbot_fusion_t *f) {
    f->hold = true;
    f->bias_valid = false;
    f->stationary = false;
    f->still_s = 0.0f;
    f->still_rate_s = 0.0f;
}

// Gyro-only + fused step (host-tested through tests/test_estimation.py). ds / dyaw_w are the
// wheel increments of one pair, dt_s the pair spacing (0 across a gap: rates withheld),
// wheels_still = both encoders unchanged. The gyro window is gyro_dt_s long (samples / rate) with
// mean raw rate gyro_mean_rps (sign applied, bias NOT subtracted); gyro_dt_s <= 0 = no gyro.
// accel_g = mean |accel| in g, gxy_rps = mean |gx|,|gy| rate over the window.
static void fuse_step(openmbot_fusion_t *f, float ds, float dyaw_w, float dt_s, bool wheels_still,
    float gyro_dt_s, float gyro_mean_rps, float accel_g, float gxy_rps) {
    const bool have = gyro_dt_s > 0.0f;
    f->accel_g = have ? accel_g : 0.0f;
    float dyaw_g = dyaw_w;
    if (have && dt_s > 0.0f) {
        rest_step(f, wheels_still, dt_s, gyro_mean_rps, accel_g, gxy_rps);
    } else {
        f->still_s = 0.0f;
        f->still_rate_s = 0.0f;
        f->stationary = false;
    }
    const bool use = have && !f->hold;  // hold: bias unknown after a gyro loss, yaw follows the wheels
    f->gyro_fresh = use;
    float gyro_rate = 0.0f;
    if (use) {
        gyro_rate = (gyro_mean_rps - f->bias_rps) * (float)OPENMBOT_GYRO_YAW_SCALE;
        dyaw_g = gyro_rate * gyro_dt_s;
        f->gyro_valid = true;
        if (dt_s > 0.0f) {
            const float wheel_rate = dyaw_w / dt_s;
            if (fabsf(wheel_rate - gyro_rate) > SLIP_ABS_RPS + SLIP_REL * fabsf(gyro_rate)) {
                if (f->slip_pairs < 255) {
                    ++f->slip_pairs;
                }
            } else if (f->slip_pairs > 0) {
                --f->slip_pairs;
            }
            f->slip = f->slip_pairs >= SLIP_PAIRS || (f->slip && f->slip_pairs > 0);
        }
    }
    const float weight = use && !f->slip ? FUSE_GYRO_WEIGHT : (use ? 1.0f : 0.0f);
    const float dyaw_f = weight * dyaw_g + (1.0f - weight) * dyaw_w;
    advance(&f->gx_m, &f->gy_m, &f->gyaw_rad, ds, dyaw_g);
    advance(&f->fx_m, &f->fy_m, &f->fyaw_rad, ds, dyaw_f);
    f->gw_rps = dt_s > 0.0f ? dyaw_g / dt_s : 0.0f;
    f->fw_rps = dt_s > 0.0f ? dyaw_f / dt_s : 0.0f;
}

#if OPENMBOT_IMU
// Mean of the IMU samples between two snapshots. Returns 1 = usable window, 0 = no fresh data,
// -1 = the gyro was invalid (off, stuck, saturated) now or inside the window.
typedef struct {
    float dt_s, gyro_rps, accel_g, gxy_rps, ax_g, ay_g, az_g;
} imu_window_t;

static int imu_window(const openmbot_imu_t *imu, const openmbot_imu_t *base, int64_t now, imu_window_t *w) {
    const uint32_t n = imu->count - base->count;
    if (!(imu->ok && n > 0 && now - imu->last_us <= GYRO_FRESH_US && imu->rate_hz > 0.0f
            && imu->gyro_lsb_per_dps > 0.0f && imu->accel_lsb_per_g > 0.0f)) {
        return 0;
    }
    if (!imu->gyro_valid || imu->gyro_bad != base->gyro_bad) {
        return -1;
    }
    const float inv = 1.0f / (float)n;
    const float to_rps = DEG_TO_RAD / imu->gyro_lsb_per_dps;
    const float ax = (float)(imu->sum_ax - base->sum_ax) * inv / imu->accel_lsb_per_g;
    const float ay = (float)(imu->sum_ay - base->sum_ay) * inv / imu->accel_lsb_per_g;
    const float az = (float)(imu->sum_az - base->sum_az) * inv / imu->accel_lsb_per_g;
    w->ax_g = ax;
    w->ay_g = ay;
    w->az_g = az;
    w->accel_g = sqrtf(ax * ax + ay * ay + az * az);
    w->gyro_rps = GYRO_Z_SIGN * (float)(imu->sum_gz - base->sum_gz) * inv * to_rps;
    w->gxy_rps = fmaxf(fabsf((float)(imu->sum_gx - base->sum_gx)),
        fabsf((float)(imu->sum_gy - base->sum_gy))) * inv * to_rps;
    w->dt_s = (float)n / imu->rate_hz;
    return 1;
}

// Encoders stale or the chassis off: no pairs, so no yaw integration, but the bias is still
// re-estimated from the accelerometer rest alone (steady 1 g and a quiet gyro for ~1 s).
static void idle_rest(openmbot_fusion_t *fusion, openmbot_imu_t *base, int64_t *since_us, int64_t now) {
    if (*since_us == 0) {
        *base = openmbot_imu_read();
        *since_us = now;
        return;
    }
    if (now - *since_us < IDLE_WINDOW_US) {
        return;
    }
    const openmbot_imu_t imu = openmbot_imu_read();
    imu_window_t w;
    const int result = imu_window(&imu, base, now, &w);
    if (result > 0) {
        fusion->accel_g = w.accel_g;
        rest_step(fusion, true, w.dt_s, w.gyro_rps, w.accel_g, w.gxy_rps);
        fusion->gyro_fresh = !fusion->hold;
    } else {
        if (result < 0) {
            fusion_gyro_lost(fusion);
        }
        fusion->gyro_fresh = false;
        fusion->stationary = false;
        fusion->still_s = fusion->still_rate_s = 0.0f;
    }
    *base = imu;
    *since_us = now;
    portENTER_CRITICAL(&lock);
    published_fusion = *fusion;
    portEXIT_CRITICAL(&lock);
}
#endif

// Round to nearest and saturate: the history stores int32 fixed point.
static int32_t to_fixed(float value, float scale) {
    float scaled = value * scale;
    if (!(scaled < 2.0e9f)) {
        scaled = 2.0e9f;
    } else if (scaled < -2.0e9f) {
        scaled = -2.0e9f;
    }
    return (int32_t)(scaled + (scaled < 0.0f ? -0.5f : 0.5f));
}

#if OPENMBOT_IMU
// Attitude hook (attitude_logic.c): one filter step per >= ATT_MIN_SAMPLES fresh IMU samples,
// independent of the encoder pairs so the tilt keeps running while the chassis is off.
#define ATT_MIN_SAMPLES 4
static void attitude_pass(attitude_t *att, openmbot_imu_t *base, const openmbot_estimation_t *wheel,
    bool encoders_current, const openmbot_fusion_t *fusion, int64_t now) {
    const openmbot_imu_t imu = openmbot_imu_read();
    const bool healthy = imu.ok && now - imu.last_us <= GYRO_FRESH_US && imu.rate_hz > 0.0f
        && imu.gyro_lsb_per_dps > 0.0f && imu.accel_lsb_per_g > 0.0f && imu.gyro_valid
        && imu.gyro_bad == base->gyro_bad;
    if (!healthy) {
        if (att->valid || published_attitude.valid) {
            attitude_reset(att);
            const openmbot_attitude_t none = {0};
            portENTER_CRITICAL(&lock);
            memcpy(&published_attitude, &none, offsetof(openmbot_attitude_t, x_m));
            portEXIT_CRITICAL(&lock);
        }
        *base = imu;
        return;
    }
    const uint32_t n = imu.count - base->count;
    if (n < ATT_MIN_SAMPLES) {
        return;
    }
    const float inv = 1.0f / (float)n;
    const float ag = inv / imu.accel_lsb_per_g;
    const float to_rps = DEG_TO_RAD / imu.gyro_lsb_per_dps * inv;
    const attitude_in_t in = {
        .dt_s = (float)n / imu.rate_hz,
        .ax_g = (float)(imu.sum_ax - base->sum_ax) * ag, .ay_g = (float)(imu.sum_ay - base->sum_ay) * ag,
        .az_g = (float)(imu.sum_az - base->sum_az) * ag,
        .gx_rps = (float)(imu.sum_gx - base->sum_gx) * to_rps, .gy_rps = (float)(imu.sum_gy - base->sum_gy) * to_rps,
        .gz_rps = (GYRO_Z_SIGN * (float)(imu.sum_gz - base->sum_gz) * to_rps - fusion->bias_rps)
            * (float)OPENMBOT_GYRO_YAW_SCALE,
        .v_mps = wheel->v_mps, .v_valid = encoders_current && wheel->valid && wheel->rate_valid,
        .still = fusion->stationary,
    };
    *base = imu;
    attitude_step(att, &in);
    if (fusion->gyro_valid && in.v_valid && !fusion->hold) {
        attitude_align_heading(att, fusion->fyaw_rad, in.dt_s);
    }
    const openmbot_attitude_t out = {
        .valid = att->valid, .roll_rad = att->roll_rad, .pitch_rad = att->pitch_rad,
        .weight = att->weight,
        .time_us = imu.sample_us, .up_x = att->valid ? att->gx : 0.0f,
        .roll_rate_rps = in.gx_rps - att->bx, .pitch_rate_rps = in.gy_rps - att->by,
        .q = {att->q[0], att->q[1], att->q[2], att->q[3]},
    };
    portENTER_CRITICAL(&lock);  // keep the position block the pair step owns
    memcpy(&published_attitude, &out, offsetof(openmbot_attitude_t, x_m));
    portEXIT_CRITICAL(&lock);
    #if OPENMBOT_IMPACT_H0
    {
        const impact_h0_sample_t vb_sample = {
            .accel_imu = {in.ax_g * ATT_G_MPS2, in.ay_g * ATT_G_MPS2, in.az_g * ATT_G_MPS2},
            .gyro = {in.gx_rps, in.gy_rps, in.gz_rps},
            .up = {
                att->valid ? att->gx : 0.0f,
                att->valid ? att->gy : 0.0f,
                att->valid ? att->gz : 1.0f,
            },
            .cmd_v_mps = in.v_valid ? wheel->v_mps : 0.0f,
            .cmd_w_rads = in.v_valid ? wheel->w_rps : 0.0f,
            .wheel_v_mps = wheel->v_mps,
            .wheel_w_rads = wheel->w_rps,
            .acoustic_bands = {0.0f, 0.0f, 0.0f, 0.0f},
            .imu_valid = 1u,
            .encoder_valid = in.v_valid ? 1u : 0u,
            /* Microphone acoustic stream awaits mid-Jan I2S calibration; kept explicitly masked. */
            .mic_valid = 0u,
            .map_valid = 0u,
        };
        virtual_bumper_event_t vb_ev;
        if (openmbot_virtual_bumper_step((uint64_t)imu.sample_us, &vb_sample, &vb_ev)) {
            #if OPENMBOT_SLAM
            uint8_t slam_act = (uint8_t)SLAM_IMPACT_NONE;
            if (vb_ev.slam_action == (uint8_t)IMPACT_SLAM_UPDATE_MAP_AND_UNCERTAINTY) {
                slam_act = (uint8_t)SLAM_IMPACT_ADD_OBSTACLE;
            } else if (vb_ev.slam_action == (uint8_t)IMPACT_SLAM_INFLATE_UNCERTAINTY) {
                slam_act = (uint8_t)SLAM_IMPACT_INFLATE_ONLY;
            }
            if (slam_act != (uint8_t)SLAM_IMPACT_NONE) {
                slam_feed_impact(imu.sample_us, slam_act, vb_ev.bumper_zone, vb_ev.height_band,
                                 vb_ev.confidence, vb_ev.contact_xyz_m, vb_ev.contact_normal_xy);
            }
            #endif
        }
    }
    #endif
}
#endif

#if OPENMBOT_SLAM
// SLAM test release (docs/SLAM.md): hand the newest sonar sample to the wait-free feed with its own device-clock stamp. The pairing with the
// bracketing fused poses happens inside slam_feed_sonar(). Disabled: one atomic load, nothing else.
static void slam_sonar_tick(uint32_t *last_sequence, int64_t now) {
    if (!slam_ctl_enabled()) {
        return;
    }
    core_sample_t sonar;
    openmbot_core_snapshot(MBUILD_SONAR, 1, &sonar);
    if (sonar.sequence == *last_sequence) {
        return;
    }
    *last_sequence = sonar.sequence;
    if (sonar.result != MBUILD_SAMPLE || !openmbot_core_sample_current(MBUILD_SONAR, &sonar, now)) {
        return;
    }
    const float range_m = sonar.wire_value > 0 && sonar.wire_value <= 4000 ? (float)sonar.wire_value * 0.001f : 0.0f;  // wire value: mm; 0 = no echo
    slam_feed_sonar(sonar.stamp_us, range_m);
}
#endif

static void estimate(void *arg) {
    openmbot_estimation_t next = {0};
    openmbot_fusion_t fusion = {.bias_rps = GYRO_BIAS_PRIOR_RPS};
    attitude_t att;
    attitude_reset(&att);
    attitude_pose_t pose6 = {0};
    #if OPENMBOT_IMU
    openmbot_imu_t base = {0}, idle_base = {0}, att_base = {0};
    int64_t idle_since_us = 0;
    #endif
    uint32_t sequences[2] = {0};
    int32_t last_deg[2] = {0};
    uint64_t pair_age_sum_us = 0;
    #if OPENMBOT_SLAM
    uint32_t slam_sonar_sequence = 0;
    #endif
    for (;;) {
        // Woken by the acquisition task after each encoder completion; the timeout is the fallback.
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(WAIT_MS));
        ++stat_wakeups;
        core_sample_t wheels[2];
        openmbot_core_snapshot(MBUILD_LEFT_ENCODER, 2, wheels);
        const int64_t now = esp_timer_get_time();
        const bool gate = debug_gate_open(DEBUG_GATE_ESTIMATION);
        bool usable = gate;
        bool encoders_current = true;
        for (unsigned i = 0; i < 2; ++i) {
            const bool current = wheels[i].result == MBUILD_SAMPLE
                && openmbot_core_sample_current(MBUILD_LEFT_ENCODER + i, &wheels[i], now);
            encoders_current = encoders_current && current;
            usable = usable && wheels[i].sequence != sequences[i] && current;
        }
        #if OPENMBOT_SLAM
        slam_sonar_tick(&slam_sonar_sequence, now);
        #endif
        #if OPENMBOT_IMU
        if (gate && !encoders_current) {
            idle_rest(&fusion, &idle_base, &idle_since_us, now);
        } else {
            idle_since_us = 0;
        }
        #endif
        #if OPENMBOT_IMU
        if (gate) {
            attitude_pass(&att, &att_base, &next, encoders_current, &fusion, now);
        }
        #endif
        if (usable) {
            const int64_t left = wheels[0].receipt_us;
            const int64_t right = wheels[1].receipt_us;
            const int64_t oldest = left < right ? left : right;
            const int64_t newest = left > right ? left : right;
            if (newest - oldest <= MAX_PAIR_SKEW_US && newest > next.time_us) {
                #if OPENMBOT_IMU
                const openmbot_imu_t imu = openmbot_imu_read();
                if (imu.last_us != 0 && now >= imu.last_us && (uint64_t)(now - imu.last_us) > stat_imu_age_max_us) {
                    stat_imu_age_max_us = (uint32_t)(now - imu.last_us);
                }
                #endif
                if (next.valid) {
                    // Counters wrap modulo 2^32: unsigned subtraction keeps the signed delta.
                    const int32_t left_deg = (int32_t)((uint32_t)wheels[0].wire_value - (uint32_t)last_deg[0]);
                    const int32_t right_deg = (int32_t)((uint32_t)wheels[1].wire_value - (uint32_t)last_deg[1]);
                    const int64_t dt_us = newest - next.time_us;
                    integrate(&next, left_deg, right_deg, dt_us);
                    float ds, dyaw_w, gyro_dt_s = 0.0f, gyro_rps = 0.0f, accel_g = 0.0f, gxy_rps = 0.0f;
                    wheel_increments(left_deg, right_deg, &ds, &dyaw_w);
                    #if OPENMBOT_IMU
                    imu_window_t window = {0};
                    const int have_window = imu_window(&imu, &base, now, &window);
                    if (have_window > 0) {
                        gyro_dt_s = window.dt_s;
                        gyro_rps = window.gyro_rps;
                        accel_g = window.accel_g;
                        gxy_rps = window.gxy_rps;
                    } else if (have_window < 0) {
                        fusion_gyro_lost(&fusion);
                    }
                    #endif
                    const float fx_before = fusion.fx_m, fy_before = fusion.fy_m;
                    #if OPENMBOT_IMU
                    // Stuck / lifted detector (stuck.c): while it reports STUCK or LIFTED the fused and gyro
                    // poses hold their position (no wheel distance), the wheel-only pose is unchanged.
                    if (openmbot_stuck_pair(left_deg, right_deg, next.rate_valid ? (float)dt_us * 1e-6f : 0.0f,
                            have_window > 0 && !fusion.hold, gyro_rps - fusion.bias_rps, fusion.slip, have_window > 0,
                            window.ax_g, window.ay_g, window.az_g, now)) {
                        ds = 0.0f;
                    }
                    #endif
                    fuse_step(&fusion, ds, dyaw_w, next.rate_valid ? (float)dt_us * 1e-6f : 0.0f,
                        left_deg == 0 && right_deg == 0, gyro_dt_s, gyro_rps, accel_g, gxy_rps);
                    attitude_pose_advance(&pose6, ds, fusion.fx_m - fx_before, fusion.fy_m - fy_before, att.valid ? att.gx : 0.0f);
                }
                #if OPENMBOT_IMU
                base = imu;
                #endif
                next.valid = true;
                next.time_us = newest;
                next.oldest_receipt_us = oldest;
                ++next.pairs;
                for (unsigned i = 0; i < 2; ++i) {
                    sequences[i] = wheels[i].sequence;
                    last_deg[i] = wheels[i].wire_value;
                }
                {
                    const int64_t age = esp_timer_get_time() - oldest;
                    const uint32_t age_us = age > 0 ? (uint32_t)age : 0;
                    pair_age_sum_us += age_us;
                    if (age_us > stat_pair_age_max_us) {
                        stat_pair_age_max_us = age_us;
                    }
                    stat_pair_age_mean_us = (uint32_t)(pair_age_sum_us / next.pairs);
                }
                const history_t record = {
                    .time_us = (uint64_t)newest, .x_m = next.x_m, .y_m = next.y_m,
                    .yaw_rad = next.yaw_rad, .v_mps = next.v_mps, .w_rps = next.w_rps,
                    .flags = (uint32_t)next.rate_valid | (uint32_t)fusion.gyro_fresh << 1
                        | (uint32_t)fusion.bias_valid << 2 | (uint32_t)fusion.slip << 3
                        | (uint32_t)fusion.stationary << 4,
                    .gx_m = fusion.gx_m, .gy_m = fusion.gy_m, .gyaw_rad = fusion.gyaw_rad, .gw_rps = fusion.gw_rps,
                    .fx_m = fusion.fx_m, .fy_m = fusion.fy_m, .fyaw_rad = fusion.fyaw_rad, .fw_rps = fusion.fw_rps,
                };
                const openmbot_pose_fixed_t fixed = {
                    .valid = true, .pairs = next.pairs,
                    .field = {
                        to_fixed(next.x_m, 1000.0f), to_fixed(next.y_m, 1000.0f),
                        to_fixed(next.yaw_rad, 10000.0f), to_fixed(next.v_mps, 1000.0f),
                        to_fixed(next.w_rps, 1000.0f),
                        to_fixed(fusion.fx_m, 1000.0f), to_fixed(fusion.fy_m, 1000.0f),
                        to_fixed(fusion.fyaw_rad, 10000.0f), to_fixed(fusion.fw_rps, 1000.0f),
                        (int32_t)record.flags,
                    },
                };
                const float pos6[4] = {fusion.fx_m + pose6.corr_x_m, fusion.fy_m + pose6.corr_y_m, pose6.z_m, pose6.path_m};
                portENTER_CRITICAL(&lock);
                published = next;
                published_fixed = fixed;
                published_fusion = fusion;
                memcpy(&published_attitude.x_m, pos6, sizeof(pos6));  // x y z path: contiguous tail
                published_pose_attitude = published_attitude;
                if (history != NULL) {
                    history[history_written++ % HISTORY_RECORDS] = record;
                }
                portEXIT_CRITICAL(&lock);
                #if OPENMBOT_MAVLINK
                openmbot_mavlink_pose_ready();
                #endif
                #if OPENMBOT_SLAM
                if (slam_ctl_enabled()) {
                    // Same position and orientation as the ODOMETRY stream (6D fused x y z, attitude quaternion FLU); yaw-only while the tilt filter is off.
                    const float half = 0.5f * fusion.fyaw_rad;
                    const float yaw_q[4] = {cosf(half), 0.0f, 0.0f, sinf(half)};
                    slam_feed_pose(newest, pos6[0], pos6[1], pos6[2], att.valid ? att.q : yaw_q);
                }
                #endif
            }
        }
    }
}

void openmbot_estimation_start(void) {
    history = heap_caps_malloc(HISTORY_RECORDS * sizeof(history_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    task_handle = xTaskCreateStaticPinnedToCore(estimate, "core_est", sizeof(stack), NULL, 4, stack, &task, 0);
}

void openmbot_estimation_notify(void) {
    const TaskHandle_t handle = task_handle;
    if (handle != NULL) {
        xTaskNotifyGive(handle);
    }
}

openmbot_estimation_stats_t openmbot_estimation_stats(void) {
    return (openmbot_estimation_stats_t){
        .wakeups = stat_wakeups, .pair_age_max_us = stat_pair_age_max_us,
        .pair_age_mean_us = stat_pair_age_mean_us, .imu_age_max_us = stat_imu_age_max_us,
    };
}

openmbot_estimation_t openmbot_estimation_read(void) {
    portENTER_CRITICAL(&lock);
    const openmbot_estimation_t copy = published;
    portEXIT_CRITICAL(&lock);
    return copy;
}

openmbot_attitude_t openmbot_attitude_read(void) {
    portENTER_CRITICAL(&lock);
    const openmbot_attitude_t copy = published_attitude;
    portEXIT_CRITICAL(&lock);
    return copy;
}

openmbot_pose_fixed_t openmbot_estimation_pose_fixed(void) {
    portENTER_CRITICAL(&lock);
    const openmbot_pose_fixed_t copy = published_fixed;
    portEXIT_CRITICAL(&lock);
    return copy;
}

openmbot_fusion_t openmbot_fusion_read(void) {
    portENTER_CRITICAL(&lock);
    const openmbot_fusion_t copy = published_fusion;
    portEXIT_CRITICAL(&lock);
    return copy;
}

// One critical section for both published structs (they are written together): callers that need a
// consistent wheel/fusion pair get one atomic snapshot.
void openmbot_estimation_fusion_read(openmbot_estimation_t *state, openmbot_fusion_t *fusion) {
    portENTER_CRITICAL(&lock);
    *state = published;
    *fusion = published_fusion;
    portEXIT_CRITICAL(&lock);
}

void openmbot_estimation_pose_read(openmbot_estimation_t *state, openmbot_fusion_t *fusion, openmbot_attitude_t *att) {
    portENTER_CRITICAL(&lock);
    *state = published;
    *fusion = published_fusion;
    *att = published_pose_attitude;
    portEXIT_CRITICAL(&lock);
}

// native_core.odometry(): None before the first pair, else a dict. Only the wheel-only
// estimate always exists; gyro_only / fused are (x, y, yaw, v, w) tuples once the gyro has
// contributed (else None), and imu is a dict of stats ("stationary" included).
static mp_obj_t read_odometry(void) {
    const openmbot_estimation_t state = openmbot_estimation_read();
    if (!state.valid) {
        return mp_const_none;
    }
    const int64_t age_us = esp_timer_get_time() - state.oldest_receipt_us;
    const bool fresh = age_us <= FRESHNESS_US;
    mp_obj_t pose[] = {
        mp_obj_new_float(state.x_m), mp_obj_new_float(state.y_m), mp_obj_new_float(state.yaw_rad),
    };
    mp_obj_t wheel_only[] = {
        mp_obj_new_float(state.x_m), mp_obj_new_float(state.y_m), mp_obj_new_float(state.yaw_rad),
        mp_obj_new_float(state.v_mps), mp_obj_new_float(state.w_rps),
    };
    const openmbot_fusion_t f = openmbot_fusion_read();
    mp_obj_t gyro_only = mp_const_none, fused = mp_const_none, imu_stats = mp_const_none;
    if (f.gyro_valid) {
        mp_obj_t g[] = {mp_obj_new_float(f.gx_m), mp_obj_new_float(f.gy_m), mp_obj_new_float(f.gyaw_rad),
            mp_obj_new_float(state.v_mps), mp_obj_new_float(f.gw_rps)};
        mp_obj_t u[] = {mp_obj_new_float(f.fx_m), mp_obj_new_float(f.fy_m), mp_obj_new_float(f.fyaw_rad),
            mp_obj_new_float(state.v_mps), mp_obj_new_float(f.fw_rps)};
        gyro_only = mp_obj_new_tuple(5, g);
        fused = mp_obj_new_tuple(5, u);
    }
    #if OPENMBOT_IMU
    {
        const openmbot_imu_t imu = openmbot_imu_read();
        mp_obj_t stats = mp_obj_new_dict(16);
        #define IMU(key, value) mp_obj_dict_store(stats, MP_OBJ_NEW_QSTR(key), (value))
        IMU(MP_QSTR_ok, mp_obj_new_bool(imu.ok));
        IMU(MP_QSTR_who_am_i, MP_OBJ_NEW_SMALL_INT(imu.who_am_i));
        IMU(MP_QSTR_mode, MP_OBJ_NEW_SMALL_INT(imu.mode));
        IMU(MP_QSTR_rate_hz, mp_obj_new_float(imu.rate_hz));
        IMU(MP_QSTR_fifo_overflows, mp_obj_new_int_from_uint(imu.fifo_overflows));
        IMU(MP_QSTR_bias_dps, mp_obj_new_float(f.bias_rps / DEG_TO_RAD));
        IMU(MP_QSTR_bias_valid, mp_obj_new_bool(f.bias_valid));
        IMU(MP_QSTR_stationary, mp_obj_new_bool(f.stationary));
        IMU(MP_QSTR_slip, mp_obj_new_bool(f.slip));
        IMU(MP_QSTR_gyro_fresh, mp_obj_new_bool(f.gyro_fresh));
        IMU(MP_QSTR_gyro_ok, mp_obj_new_bool(imu.gyro_valid && !f.hold));
        IMU(MP_QSTR_gyro_bad, mp_obj_new_int_from_uint(imu.gyro_bad));
        IMU(MP_QSTR_accel_g, mp_obj_new_float(f.accel_g));
        const float gs = imu.gyro_lsb_per_dps > 0.0f ? 1.0f / imu.gyro_lsb_per_dps : 0.0f;
        mp_obj_t gyro_dps[] = {mp_obj_new_float(imu.gx * gs), mp_obj_new_float(imu.gy * gs),
            mp_obj_new_float(imu.gz * gs)};
        IMU(MP_QSTR_gyro_dps, mp_obj_new_tuple(3, gyro_dps));
        #undef IMU
        imu_stats = stats;
    }
    #endif
    mp_obj_t dict = mp_obj_new_dict(11);
    #define STORE(key, value) mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(key), (value))
    STORE(MP_QSTR_time_us, mp_obj_new_int_from_ull(state.time_us));
    STORE(MP_QSTR_age_us, mp_obj_new_int_from_ull(age_us));
    STORE(MP_QSTR_pose, mp_obj_new_tuple(3, pose));
    STORE(MP_QSTR_v, state.rate_valid && fresh ? mp_obj_new_float(state.v_mps) : mp_const_none);
    STORE(MP_QSTR_w, state.rate_valid && fresh ? mp_obj_new_float(state.w_rps) : mp_const_none);
    STORE(MP_QSTR_pairs, mp_obj_new_int_from_uint(state.pairs));
    STORE(MP_QSTR_quality, MP_OBJ_NEW_QSTR(fresh ? MP_QSTR_wheel_only : MP_QSTR_stale));
    STORE(MP_QSTR_wheel_only, mp_obj_new_tuple(5, wheel_only));
    STORE(MP_QSTR_gyro_only, gyro_only);
    STORE(MP_QSTR_fused, fused);
    STORE(MP_QSTR_imu, imu_stats);
    STORE(MP_QSTR_stationary, mp_obj_new_bool(f.stationary));
    #undef STORE
    return dict;
}
MP_DEFINE_CONST_FUN_OBJ_0(openmbot_estimation_odometry_obj, read_odometry);

// native_core.odometry_history(first) -> (cursor, bytes): up to 8 records of 64 bytes,
// <Q5fI4f4f (64 bytes, see history_t). Cursor is the first record actually returned.
static mp_obj_t read_history(mp_obj_t first_obj) {
    if (history == NULL) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("estimation history is unavailable"));
    }
    if (!mp_obj_is_int(first_obj)) {
        mp_raise_ValueError(MP_ERROR_TEXT("expected an unsigned cursor"));
    }
    uint64_t first;
    mp_obj_int_to_bytes(first_obj, sizeof(first), (byte *)&first, false, false, true);
    history_t page[HISTORY_PAGE];
    portENTER_CRITICAL(&lock);
    const uint64_t end = history_written;
    const uint64_t oldest = end > HISTORY_RECORDS ? end - HISTORY_RECORDS : 0;
    const uint64_t actual = first < oldest ? oldest : first;
    size_t copied = 0;
    while (copied < HISTORY_PAGE && actual + copied < end) {
        page[copied] = history[(actual + copied) % HISTORY_RECORDS];
        ++copied;
    }
    portEXIT_CRITICAL(&lock);
    if (first > end) {
        mp_raise_ValueError(MP_ERROR_TEXT("cursor is ahead of history"));
    }
    mp_obj_t items[] = {
        mp_obj_new_int_from_ull(actual),
        mp_obj_new_bytes((byte *)page, copied * sizeof(history_t)),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(items), items);
}
MP_DEFINE_CONST_FUN_OBJ_1(openmbot_estimation_history_obj, read_history);
