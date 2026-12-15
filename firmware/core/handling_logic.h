/* SPDX-License-Identifier: MIT */
// Handling detection (picked up / carried / put down) and simple gestures (tilt-to-wake, shake, double
// tap), docs/HANDLING.md. Pure float C with fixed state, no allocation, no clock and no RTOS: the estimator
// task feeds one IMU window (a few samples, 10-40 ms) per call and the same file is compiled on the host by
// tests/test_handling.py against the traces of openmbot/sim_handling.py.
//
// It is independent of whether the wheels are driven: the evidence is the fused up vector, the accelerometer
// (vertical lift signature, hand tremor, landing impact) and the gyro. The wheel speeds only raise the
// thresholds while the robot drives (its own vibration is then not a hand), and feat/stuck-detect's
// LIFTED-while-the-wheels-spin logic stays where it is: `wheels_free` carries its verdict in (a robot on a stand).
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define HANDLING_MEDIAN 9

typedef enum {
    HANDLING_ON_GROUND = 0,
    HANDLING_PICKED_UP,   // lift-off confirmed (vertical signature / tilt change / hand tremor)
    HANDLING_CARRIED,     // handled for longer than HANDLING_CARRIED_S: free orientation changes, no wheel contact
    HANDLING_PUT_DOWN,    // landed and stable; the relocalize event fired; odometry resumes when the hold ends
} handling_state_t;

// One-shot event bits of handling_t.events (valid for the step that produced them).
enum {
    HANDLING_EV_PICKED_UP = 1,
    HANDLING_EV_CARRIED = 2,
    HANDLING_EV_PUT_DOWN = 4,    // = "relocalize"
    HANDLING_EV_SETTLED = 8,     // PUT_DOWN hold over, back to ON_GROUND
    HANDLING_EV_TILT_WAKE = 16,
    HANDLING_EV_SHAKE = 32,
    HANDLING_EV_TAP2 = 64,
};

// Thresholds. Tuned in the simulator (openmbot/sim_handling.py); the hand levels are an ASSUMPTION until
// measured on the robot (docs/HANDLING.md "Hardware verification"). Each can be overridden with -D.
#ifndef HANDLING_VIB_ON_G
#define HANDLING_VIB_ON_G 0.015f        // median accelerometer high-pass magnitude (g) of a hand
#endif
#ifndef HANDLING_VIB_OFF_G
#define HANDLING_VIB_OFF_G 0.008f      // below this the robot is at rest
#endif
#ifndef HANDLING_RATE_ON_RPS
#define HANDLING_RATE_ON_RPS 0.012f     // median gyro magnitude (rad/s, ~0.7 dps) of a hand
#endif
#ifndef HANDLING_RATE_OFF_RPS
#define HANDLING_RATE_OFF_RPS 0.006f
#endif
#ifndef HANDLING_VERT_G
#define HANDLING_VERT_G 0.07f           // smoothed vertical acceleration of a lift (g)
#endif
#ifndef HANDLING_TILT_OFF_RAD
#define HANDLING_TILT_OFF_RAD 0.44f     // 25 degrees away from the learned ground reference
#endif
#ifndef HANDLING_SCORE_ON
#define HANDLING_SCORE_ON 1.5f          // evidence-seconds to confirm a pick-up
#endif
#ifndef HANDLING_CARRIED_S
#define HANDLING_CARRIED_S 1.0f
#endif
#ifndef HANDLING_SETTLE_S
#define HANDLING_SETTLE_S 0.8f          // quiet at 1 g for this long = put down
#endif
#ifndef HANDLING_SETTLE_FAST_S
#define HANDLING_SETTLE_FAST_S 0.35f    // ... when a landing impact was seen within the last second
#endif
#ifndef HANDLING_PUT_DOWN_HOLD_S
#define HANDLING_PUT_DOWN_HOLD_S 0.6f   // PUT_DOWN lasts this long (odometry still frozen), then ON_GROUND
#endif
#ifndef HANDLING_UNRELIABLE_S
#define HANDLING_UNRELIABLE_S 60.0f     // pose_unreliable clears by itself this long after the put-down
#endif
#ifndef HANDLING_SHAKE_G
#define HANDLING_SHAKE_G 0.8f           // strong alternating acceleration (high-passed, g)
#endif
#ifndef HANDLING_TAP_G
#define HANDLING_TAP_G 0.15f            // sharp impulse of a tap on the shell (high-passed magnitude, g)
#endif
#ifndef HANDLING_TILT_WAKE_RAD
#define HANDLING_TILT_WAKE_RAD 0.5236f  // 30 degrees
#endif

typedef struct {
    float dt_s;                  // window length; <= 0 or > 0.25 s: the filters restart (nothing is advanced)
    bool accel_ok;               // the accelerometer means below are fresh
    float ax_g, ay_g, az_g;      // mean accelerometer over the window, chip axes (x forward, y left, z up), g
    bool gyro_ok;
    float gx_rps, gy_rps, gz_rps;  // mean gyro, bias corrected
    bool up_ok;                  // ux..uz is the fused unit up vector in the body frame (attitude_logic.h)
    float ux, uy, uz;
    bool wheel_ok;               // the wheel speeds are fresh
    float wheel_v_mps, wheel_w_rps;
    bool driving;                // a drive setpoint is published
    bool armed;                  // a motion owner holds the lease
    bool wheels_free;            // feat/stuck-detect says LIFTED: wheels spin in the air (robot on a stand)
    bool gestures;               // opt-in: evaluate tilt-to-wake, shake and double tap
} handling_in_t;

typedef struct {
    // Outputs.
    handling_state_t state;
    float state_s;               // time in the current state
    float handled_s;             // time since the pick-up was confirmed (also kept through PUT_DOWN)
    float score;                 // pick-up evidence, 0..HANDLING_SCORE_MAX
    bool pose_unreliable;        // kidnapped: from PICKED_UP until handling_relocalized() or HANDLING_UNRELIABLE_S
    bool on_stand;               // ON_GROUND, quiet, wheels spin freely (stuck-detect LIFTED)
    float sigma_xy_m, sigma_yaw_rad;   // displacement / heading uncertainty of the held pose after this handling
    float ref_change_rad;        // angle between the ground reference before the pick-up and after the put-down
    float tilt_rad;              // angle of the up vector to the ground reference
    float vib_g, rate_rps, vert_g;     // the filtered features (diagnostics)
    uint32_t events;             // HANDLING_EV_* of the last step
    uint32_t picks, put_downs, tilt_wakes, shakes, taps;
    // Internals.
    bool primed;
    float med_a[HANDLING_MEDIAN], med_g[HANDLING_MEDIAN];
    uint8_t med_pos_a, med_pos_g;
    float t_s, lp_x, lp_y, lp_z, pa_x, pa_y, pa_z, vib2, rate, vert, ref_x, ref_y, ref_z, pre_x, pre_y, pre_z;
    float settle_s, quiet_s, impact_s, unreliable_s, up_x, up_y, up_z;
    uint8_t tw_phase;
    float tw_s;
    bool tw_peak;
    int8_t sk_sign[3];
    uint8_t sk_n[3];
    float sk_first[3], sk_last[3], sk_refractory_s;
    float tap_prev, tap_dur_s, tap_first_s, tap_since_s, tap_edge_s;
    uint8_t tap_n;
    bool tap_open, tap_valid;
} handling_t;

#define HANDLING_SCORE_MAX 4.0f

void handling_reset(handling_t *h);
// One window; returns the one-shot event bits (also in h->events).
uint32_t handling_step(handling_t *h, const handling_in_t *in);
// The SLAM relocalized after a put-down: the pose is reliable again.
void handling_relocalized(handling_t *h);
// True while the odometry integration must stay frozen and no drive may run (PICKED_UP, CARRIED, PUT_DOWN hold).
bool handling_hold(const handling_t *h);
// True for PICKED_UP and CARRIED: the robot is in a hand.
bool handling_handled(const handling_t *h);
const char *handling_state_name(handling_state_t state);
