/* SPDX-License-Identifier: MIT */
// Passive IMU contact detector (docs/CONTACT.md): "the robot hit something the sonar did not report".
// Pure float C with fixed state (a 32-sample ring), no allocation, no clock, no RTOS, no logging: the
// caller feeds one IMU sample per call at the IMU rate (200 Hz) and tests/test_contact.py compiles the
// same file on the host. It only reports; nothing in the motion path reads it (OPENMBOT_CONTACT, off by default).
//
// A contact is a deceleration pulse opposite to the direction of travel that the command does not
// explain: the pulse integrates to a velocity loss (dv) of at least max(DV_ABS, DV_REL * speed) plus
// whatever the command itself took away over the last COMMAND_WINDOW_S, while the wheels are still
// asked to drive on. Floor seams (vertical-dominant, small dv), braking and reversal (explained by the
// command), pickup (tilt, vertical acceleration) and turning in place (no travel direction) are rejected.
#pragma once

#include <stdbool.h>
#include <stdint.h>

// Where the contact is, from the travel direction and the yaw kick of an off-centre hit.
typedef enum {
    CONTACT_DIR_NONE = 0,
    CONTACT_DIR_FRONT,
    CONTACT_DIR_FRONT_LEFT,
    CONTACT_DIR_FRONT_RIGHT,
    CONTACT_DIR_REAR,
    CONTACT_DIR_REAR_LEFT,
    CONTACT_DIR_REAR_RIGHT,
} contact_dir_t;

// What the forward sonar reported at the event (rear contacts: n/a, the sonar looks forward).
typedef enum {
    CONTACT_SONAR_ABSENT = 0,  // no sample, or no echo (range <= 0 or beyond CONTACT_SONAR_MAX_M)
    CONTACT_SONAR_STALE,       // the last sample is older than CONTACT_SONAR_STALE_S
    CONTACT_SONAR_NEAR,        // valid and <= CONTACT_SONAR_NEAR_M: the obstacle was expected
    CONTACT_SONAR_FAR,         // valid and farther: the sonar missed it
    CONTACT_SONAR_NA,
} contact_sonar_t;

// Rejection reasons, counted for diagnostics (contact_stats_t.rejected).
enum {
    CONTACT_REJ_LIFT = 0,   // pickup / drop / tilt in progress
    CONTACT_REJ_VERTICAL,   // vertical-dominant pulse: floor seam, bump
    CONTACT_REJ_DV,         // too short or too small a velocity loss
    CONTACT_REJ_COMMAND,    // the deceleration is explained by the command (counted with REJ_DV when both)
    CONTACT_REJ_COUNT
};

#ifndef CONTACT_V_MIN_MPS
#define CONTACT_V_MIN_MPS 0.06f        // wheel speed below this: no travel direction, nothing to hit
#endif
#ifndef CONTACT_A_MIN
#define CONTACT_A_MIN 2.0f             // m/s^2: smallest opposing deceleration that starts a pulse
#endif
#ifndef CONTACT_VIB_K
#define CONTACT_VIB_K 5.0f             // threshold = max(A_MIN, VIB_K * running vibration RMS of the travel axis)
#endif
#ifndef CONTACT_SAT_MS2
#define CONTACT_SAT_MS2 18.0f          // a sample at the +/-2 g range of the chip (19.6 m/s^2) is clipped: its true area is larger
#endif
#ifndef CONTACT_SAT_WEIGHT
#define CONTACT_SAT_WEIGHT 2.0f        // a clipped sample counts this many times in the velocity loss (a lower bound, not a measurement)
#endif
#ifndef CONTACT_PERSIST
#define CONTACT_PERSIST 3              // consecutive samples at or above the threshold (15 ms at 200 Hz)
#endif
#ifndef CONTACT_DV_ABS
#define CONTACT_DV_ABS 0.05f          // m/s lost in the pulse, at least
#endif
#ifndef CONTACT_DV_REL
#define CONTACT_DV_REL 0.50f           // ... and this fraction of the speed before the pulse
#endif
#ifndef CONTACT_PULSE_MAX_S
#define CONTACT_PULSE_MAX_S 0.30f      // a pulse that has not reached its dv by now is not a contact
#endif
#ifndef CONTACT_COMMAND_WINDOW_S
#define CONTACT_COMMAND_WINDOW_S 0.5f  // command reductions in this window explain deceleration (motor lag)
#endif
#ifndef CONTACT_EXPLAIN_GAIN
#define CONTACT_EXPLAIN_GAIN 1.5f      // the body lags and overshoots the command: weigh a command reduction this much
#endif
#ifndef CONTACT_VERTICAL_RATIO
#define CONTACT_VERTICAL_RATIO 0.8f    // vertical peak above this fraction of the travel-axis peak: floor, not wall
#endif
#ifndef CONTACT_LIFT_TILT_RAD
#define CONTACT_LIFT_TILT_RAD 0.14f    // 8 degrees from the slow gravity reference
#endif
// 1 - cos(CONTACT_LIFT_TILT_RAD), series to the fourth order (exact to 1e-6 below 0.3 rad): no libm in the tick.
#define CONTACT_LIFT_TILT_1MCOS (0.5f * CONTACT_LIFT_TILT_RAD * CONTACT_LIFT_TILT_RAD - CONTACT_LIFT_TILT_RAD * CONTACT_LIFT_TILT_RAD * CONTACT_LIFT_TILT_RAD * CONTACT_LIFT_TILT_RAD / 24.0f)
#ifndef CONTACT_LIFT_TILT_S
#define CONTACT_LIFT_TILT_S 0.06f      // the tilt has to persist this long
#endif
#ifndef CONTACT_LIFT_AZ
#define CONTACT_LIFT_AZ 2.5f           // m/s^2: sustained (50 ms low-pass) vertical acceleration = lifted or dropped
#endif
#ifndef CONTACT_LIFT_AZ_HOLD_S
#define CONTACT_LIFT_AZ_HOLD_S 0.2f
#endif
#ifndef CONTACT_LIFT_HOLD_S
#define CONTACT_LIFT_HOLD_S 0.5f
#endif
#ifndef CONTACT_CONFIRM_S
#define CONTACT_CONFIRM_S 0.0f         // hold a confirmed event this long and drop it if a lift follows (a hand grab precedes the lift)
#endif
#ifndef CONTACT_REFRACTORY_S
#define CONTACT_REFRACTORY_S 0.5f      // one event per contact
#endif
#ifndef CONTACT_YAW_KICK_RPS
#define CONTACT_YAW_KICK_RPS 0.25f     // yaw-rate excursion (against the wheel yaw rate) that marks an off-centre hit
#endif
#ifndef CONTACT_SONAR_NEAR_M
#define CONTACT_SONAR_NEAR_M 0.30f
#endif
#ifndef CONTACT_SONAR_MAX_M
#define CONTACT_SONAR_MAX_M 2.9f
#endif
#ifndef CONTACT_SONAR_STALE_S
#define CONTACT_SONAR_STALE_S 0.30f
#endif

enum { CONTACT_RING = 32 };

typedef struct {
    int64_t t_us;                 // sample time, monotonic microseconds
    float ax, ay, az;             // linear acceleration in the body FLU frame, gravity removed, m/s^2
    float gz_rps;                 // yaw rate, counter-clockwise, bias-corrected
    float up_x, up_y, up_z;       // unit gravity-up vector in the body frame (attitude_t gx, gy, gz)
    bool up_valid;
    float cmd_v_mps, cmd_w_rps;   // commanded linear and angular velocity
    float wheel_v_mps, wheel_w_rps;  // wheel-measured velocity (body forward positive, counter-clockwise)
    bool wheel_fresh;             // the wheel values are from the current encoder pair
    float sonar_m;                // last forward range, <= 0 when there is no echo
    float sonar_age_s;            // age of that sample
    bool clipped;                 // a raw accelerometer axis of this sample sits at the chip's full-scale code
} contact_in_t;

// contact_event_t.flags
enum {
    CONTACT_FLAG_CLIPPED = 1,     // a clipped (or saturation-level) sample was seen in or just before the pulse: dv is a lower bound
    CONTACT_FLAG_AFTER_LIFT = 2,  // a lift/tilt hold ended less than 1 s before the detection (the detector was masked just before)
};

typedef struct {
    int64_t onset_us;             // start of the pulse (truth-comparable contact time)
    int64_t detect_us;            // time the detector confirmed it
    contact_dir_t dir;
    contact_sonar_t sonar;
    float peak_decel;             // m/s^2, opposing the travel direction
    float jerk;                   // m/s^3, steepest rise of the filtered pulse
    float dv;                     // m/s velocity lost in the pulse up to detection
    float speed_mps;              // wheel speed before the pulse
    float yaw_kick_rps;           // signed yaw-rate excursion in the pulse
    float confidence;             // 0..1
    float sonar_m;                // the range the sonar showed (<= 0 none)
    uint32_t flags;               // CONTACT_FLAG_*
} contact_event_t;

typedef struct {
    uint32_t events;              // events since reset (the telemetry counter)
    uint32_t rejected[CONTACT_REJ_COUNT];
    contact_event_t last;         // valid when events > 0
} contact_stats_t;

typedef struct {
    // Public.
    contact_stats_t stats;
    // Internal state: fixed size, never allocated.
    int64_t last_us, refractory_until_us, lift_until_us;
    float ring_ad[CONTACT_RING], ring_az[CONTACT_RING], ring_gz[CONTACT_RING];
    int64_t ring_t[CONTACT_RING];
    uint8_t head, filled;
    float a_f, vib, v_lag, az_lp, az_ref, gz_ref, tilt_s;
    float dt_s, inv_dt, k_vib, k_vlag, k_azref, k_azlp, k_gzref, k_upref;  // cached one-pole gains for the current sample period
    float up_ref[3];
    bool have_ref;
    float cmd_hist[10];           // |command| toward the travel direction, signed by travel, every 50 ms
    uint8_t cmd_head;
    float cmd_tick_s;
    int8_t dir_sign;              // +1 forward, -1 reverse, 0 none
    // Pulse in progress.
    bool pulsing;
    int64_t onset_us;
    float dv, peak, peak_vert, jerk, prev_f, thr, speed0, cmd_red0, yaw_min, yaw_max;
    uint8_t below, hi;
    float sat_ms2;                // runtime saturation level (contact_set_range); CONTACT_SAT_MS2 by default
    int64_t clip_until_us, lift_last_us;
    float confirm_s;              // runtime copy of CONTACT_CONFIRM_S (the replay qualification sweeps it)
    bool pending;                 // a confirmed event waits for its confirm delay
    int64_t pending_due_us;
    contact_event_t pending_event;
} contact_t;

void contact_reset(contact_t *c);
// Full-scale range of the accelerometer in m/s^2 (19.6 at +/-2 g, 78.5 at +/-8 g): samples above 92 % of it count as saturated.
void contact_set_range(contact_t *c, float full_scale_ms2);
// One IMU sample. Returns true and fills *out when a contact was confirmed on this sample.
bool contact_step(contact_t *c, const contact_in_t *in, contact_event_t *out);
