/* SPDX-License-Identifier: MIT */
// "Wheels turn but the robot does not move" detector (docs/STUCK.md). Pure float C with fixed state, no
// allocation, no clock and no RTOS: the estimator task feeds one encoder pair per call (~50 Hz) and the
// same file is compiled on the host by tests/test_stuck.py against sim-generated and synthetic traces.
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    STUCK_OK = 0,
    STUCK_SLIPPING,  // partial evidence: traction is reduced, the robot still moves or the evidence is weak
    STUCK_STUCK,     // wheels turn, the body does not move (obstacle, wheel spin)
    STUCK_LIFTED,    // wheels turn in the air (picked up, on a stand, dropped)
} stuck_state_t;

// Evidence bits (stuck_t.evidence): which channels contribute right now.
enum {
    STUCK_EV_VIB = 1,     // IMU 5-25 Hz vibration is at the rest level while the wheels roll straight
    STUCK_EV_LINEAR = 2,  // wheel acceleration without the matching IMU acceleration
    STUCK_EV_SONAR = 4,   // wheels travelled > 10 cm, the forward range did not change
    STUCK_EV_ROT = 8,     // yaw slip flag, or the wheels turn the robot but the gyro does not
    STUCK_EV_QUIET = 16,  // lifted: wheels spin, the IMU is completely quiet at 1 g
    STUCK_EV_TILT = 32,   // lifted: gravity direction left the level reference while the wheels spin
    STUCK_EV_FALL = 64,   // lifted: free-fall signature
    STUCK_EV_MOVING = 128 // veto: the robot demonstrably moves (sonar range, IMU response, gyro)
};

// Thresholds. Tuned in the simulator (openmbot/sim_stuck.py); the IMU vibration levels are an ASSUMPTION
// until measured on the robot (docs/STUCK.md "Hardware verification"). Each can be overridden with -D.
#ifndef STUCK_TRACK_M
#define STUCK_TRACK_M 0.112f           // wheel track (2 * HALF_TRACK_M of estimation.c)
#endif
#ifndef STUCK_V_SPIN_MPS
#define STUCK_V_SPIN_MPS 0.08f         // wheels count as turning above this ground speed ...
#endif
#ifndef STUCK_W_SPIN_RPS
#define STUCK_W_SPIN_RPS 0.6f          // ... or this yaw rate
#endif
#ifndef STUCK_VIB_STILL_G
#define STUCK_VIB_STILL_G 0.009f       // excess vibration RMS (g, above the sensor floor) below this: no driving signature
#endif
#ifndef STUCK_VIB_QUIET_G
#define STUCK_VIB_QUIET_G 0.0040f      // excess vibration below this: the IMU is completely quiet (lifted)
#endif
#ifndef STUCK_SONAR_MAX_M
#define STUCK_SONAR_MAX_M 1.5f         // the range channel only works with a target closer than this
#endif
#ifndef STUCK_SONAR_TRAVEL_M
#define STUCK_SONAR_TRAVEL_M 0.10f     // wheel travel after which an unchanged range is strong evidence
#endif
#ifndef STUCK_SONAR_SAME_M
#define STUCK_SONAR_SAME_M 0.02f       // range change below this is "unchanged"
#endif
#ifndef STUCK_MIN_ON_S
#define STUCK_MIN_ON_S 0.4f            // confidence >= C_ON for this long (0.2 s when it is >= 0.85)
#endif
#ifndef STUCK_VIB_SOLO
#define STUCK_VIB_SOLO 1               // vibration may add its solo bonus once a driving reference was learned
#endif

enum { STUCK_SPEED_RING = 40, STUCK_SONAR_RING = 48 };

typedef struct {
    float dt_s;                       // pair spacing; <= 0 across a gap or on the first pair: nothing is advanced
    float dl_m, dr_m;                 // wheel travel of this pair, forward positive (left, right)
    bool gyro_ok;                     // gyro_rps is a fresh, valid, bias-corrected yaw rate (counter-clockwise)
    float gyro_rps;
    bool slip;                        // the yaw-rate slip flag of the fusion (estimation.c)
    bool accel_ok;                    // the accel means below are fresh
    float ax_g, ay_g, az_g;           // mean accelerometer over the pair window, chip axes, g (+x forward)
    bool sonar_new;                   // a new sonar sample arrived since the previous call
    float sonar_m;                    // its range; <= 0 or beyond STUCK_SONAR_MAX_M: no usable echo
} stuck_in_t;

typedef struct {
    // Outputs.
    stuck_state_t state;
    float state_s;                    // time in the current state
    float conf, lift_conf;            // fused stuck and lifted confidence, 0..1
    float fp32_probs[4];              // distilled FP32 [p_ok, p_slip, p_stuck, p_lifted]
    float slip_prob;                  // continuous wheel-slip probability for SLAM odometry weighting (0..1)
    uint8_t evidence;                 // STUCK_EV_* bits
    float vib_g, floor_g, ref_g;      // vibration RMS above the sensor floor, learned rest floor (RMS), learned driving reference
    uint32_t transitions;             // state changes since reset
    // Internal state (opaque to callers).
    float clock_s, cum_travel_m, cum_yaw_rad;
    float v_s, w_s, g_s, spin_s, idle_s, straight_s;
    float speed_t[STUCK_SPEED_RING], speed_v[STUCK_SPEED_RING], speed_i[STUCK_SPEED_RING], cum_imu_mps;
    uint8_t speed_head, speed_n;
    bool imu_init, vib_on, quiet_on, ground_confirmed;
    float slow[3], gref[3], vib_sq, vib_raw_g, mag_g, fwd_base;
    float imp_cand_s, imp_cand_v, blank_s, ref_s, fall_s, fall_hold_s, rest_s;
    float lin_s, lin_hold_s, lin_conf;
    float sonar_t[STUCK_SONAR_RING], sonar_travel[STUCK_SONAR_RING], sonar_yaw[STUCK_SONAR_RING],
        sonar_range[STUCK_SONAR_RING];
    uint8_t sonar_head, sonar_n;
    float sonar_conf, sonar_hold_s;
    float moving_hold_s, hit_hold_s, impact_hold_s;
    float slip_s, rot_s, rot_conf;
    float on_s, off_s, slip_on_s, slip_off_s, lift_on_s;
} stuck_t;

void stuck_reset(stuck_t *s);
// Advance by one encoder pair. Returns the state after the step. Bounded, allocation free.
stuck_state_t stuck_step(stuck_t *s, const stuck_in_t *in);
const char *stuck_state_name(stuck_state_t state);

// Reaction policy of the motion authority (motion.c). held_us = time in the current state, fresh = the
// estimator reported recently. Returns 0 (no reaction), 1 (stop: stuck) or 2 (stop: lifted).
typedef struct {
    uint32_t grace_ms;                // STUCK for this long stops the wheels (default 1000)
    bool enabled;                     // false: report only, never stop
} stuck_policy_t;
#define STUCK_POLICY_DEFAULT { .grace_ms = 1000, .enabled = true }

static inline int stuck_reaction(stuck_state_t state, int64_t held_us, bool fresh, const stuck_policy_t *policy) {
    if (!policy->enabled || !fresh) {
        return 0;
    }
    if (state == STUCK_LIFTED) {
        return 2;  // wheels spinning in the air are a hazard: no grace
    }
    if (state == STUCK_STUCK && held_us >= (int64_t)policy->grace_ms * 1000) {
        return 1;
    }
    return 0;
}
