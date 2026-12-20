/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>

// Edge / cliff protection (docs/EDGE.md): pure float32 logic, no allocation, no ESP-IDF. edge.c feeds it
// one snapshot of the colour sensor, the 6D pose, the accelerometer and the wheel speed per control tick
// (10 ms); tests/test_edge.py compiles it on the host.
//
// Evidence, strongest first:
//   FALL     free fall: the accelerometer magnitude stays far below 1 g.
//   AT       nose-down pitch of the fused pose that the floor does not explain: the pitch fell by more than
//            a threshold against its slow baseline, and fast (a ramp changes the pitch slowly, a bump comes
//            back to the baseline, a dropping caster dips within tens of milliseconds).
//   PRE      the quad colour sensor (4 spots just ahead of the caster) lost the surface: a spot reads
//            "no surface" (near zero while its running floor baseline is clearly above) for a confirm time.
//            Dark tape and darker floors still reflect and never count at normal sensitivity.
// The colour bytes are treated as a 7-bit reflectance-like level (UNVERIFIED on hardware, docs/EDGE.md).

#define EDGE_SPOTS 4

typedef enum {
    EDGE_NONE = 0,
    EDGE_PRE,    // surface lost ahead (colour sensor)
    EDGE_AT,     // nose dip (6D pose)
    EDGE_FALL,   // free fall (accelerometer)
} edge_event_t;

typedef enum { EDGE_CAUSE_NONE = 0, EDGE_CAUSE_PRE, EDGE_CAUSE_POSE } edge_cause_t;

enum { EDGE_SENS_LOW = 0, EDGE_SENS_NORMAL = 1, EDGE_SENS_HIGH = 2 };

typedef struct {
    int64_t now_us;
    bool color_valid;            // the colour driver's sample is fresh and the chain is powered
    uint8_t color[4];            // latest held values (on-change reporting: unchanged = no new push)
    bool pose_valid;             // fused attitude valid and fresh
    float pitch_rad;             // FRD: negative = nose down
    float pitch_rate_rps;
    bool accel_valid;            // an IMU window with data
    float accel_g;               // |accel| of the latest window
    bool v_valid;
    float v_mps;                 // wheel speed, forward positive
    bool driving;                // a drive setpoint is active
    float cmd_linear_mps;        // its forward component (negative = reverse)
} edge_in_t;

typedef struct {
    bool enabled;
    uint8_t sensitivity;         // EDGE_SENS_*
    // State.
    int64_t last_us;
    bool base_valid[EDGE_SPOTS];
    float base[EDGE_SPOTS];
    float low_s[EDGE_SPOTS];     // time the spot has been "no surface"
    float dark_m[EDGE_SPOTS];    // travel while dark (high sensitivity only)
    float pitch_base, rate_hold;
    bool pitch_init;
    int64_t rate_hold_until_us;
    float fall_s, dip_s;
    edge_cause_t latch;          // forward refused
    float back_m;                // reverse travel since the latch
    float calm_s;                // stationary time with the floor visible
    int64_t override_until_us;
    // Counters.
    uint32_t n_pre, n_at, n_fall;
    int64_t last_event_us;
    edge_event_t last_event;
    float fp32_cliff_prob;       // distilled FP32 cliff-vs-dark-carpet probability (0..1)
} edge_t;

void edge_reset(edge_t *e);
void edge_set_policy(edge_t *e, bool enabled, uint8_t sensitivity);
// Ignore the colour evidence until `until_us` and clear a colour latch (pose and free-fall still stop).
void edge_override(edge_t *e, int64_t until_us);
// One tick; returns the event present on this tick (EDGE_NONE almost always). It is counted once (n_*) when
// it sets the latch and returned again while the evidence persists. The caller stops a driving robot on
// EDGE_FALL, and on EDGE_PRE / EDGE_AT when the drive has a forward component.
edge_event_t edge_step(edge_t *e, const edge_in_t *in);
// Forward motion is refused (latched).
bool edge_forward_blocked(const edge_t *e);
// At least one spot has a floor baseline: the colour evidence can fire.
bool edge_armed(const edge_t *e);
