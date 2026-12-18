/* SPDX-License-Identifier: MIT */
// Glue between the IMU FIFO batch loop and the passive contact detector (docs/CONTACT.md "Firmware wiring"). Pure C (stdint, C11 builtins), so
// tests/test_contact_feed.py compiles it on the host. Opt-in: only built with OPENMBOT_CONTACT=1, nothing in the motion path reads it.
//
// Threads: the estimator task is the only writer of the context snapshot, the IMU task the only caller of begin/sample and the only
// writer of the event slot, the MAVLink task only reads the event slot. Both snapshots are seqlocks: no lock, no blocking, no allocation;
// a reader that loses the race retries a bounded number of times and then uses its previous copy / reports nothing.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "contact_capture.h"
#include "contact_logic.h"

// What the estimator publishes for the per-sample path (about every estimator pass, 15 ms or faster).
typedef struct {
    bool up_valid;                // attitude filter running on a healthy gyro
    bool wheel_valid;             // wheel speed from a current encoder pair with a rate
    float up[3];                  // unit gravity-up vector in the body frame (attitude_t gx gy gz)
    float bias_rps;               // gyro z bias
    float wheel_v_mps, wheel_w_rps;
    int64_t wheel_us;             // esp_timer receipt time of the newer encoder sample of that pair
    float sonar_m;                // last forward range, 0 = no echo
    int64_t sonar_us;             // esp_timer stamp of that sample, 0 = none yet
} contact_ctx_t;

// One confirmed event as the MAVLink sender reads it (OPENMBOT_CONTACT_EVENT).
typedef struct {
    uint32_t seq;                 // events since boot, 1 for the first; 0 = none yet
    int64_t time_us;              // device time of the pulse onset
    int64_t detect_us;            // device time of the detection
    uint8_t direction, sonar_state, flags;
    float peak_decel, jerk, dv, confidence, sonar_range, speed;
} contact_wire_event_t;

typedef struct {
    uint32_t samples;             // samples fed to the detector
    uint32_t skipped_no_up;       // samples skipped: no valid attitude
    uint32_t resyncs;             // detector resets by a timing gap or jump
    uint32_t ctx_misses;          // context reads that lost the seqlock race on every try
    uint32_t clipped;             // samples with a raw axis at the full-scale code
} contact_feed_stats_t;

void contact_feed_init(void);
// Estimator task.
void contact_feed_ctx_publish(const contact_ctx_t *ctx);
// IMU task, once per FIFO burst before its samples. newest_us = acquisition time of the newest sample of the burst (esp_timer),
// period_ns = tracked sample period, cmd_word = the motion authority's setpoint word (int16 mm/s | int16 mrad/s << 16, 0 = none).
void contact_feed_begin(int64_t newest_us, int32_t period_ns, uint32_t samples, float accel_lsb_per_g, float gyro_lsb_per_dps,
    uint32_t cmd_word);
// IMU task, per sample of the burst, in order. Raw chip counts.
void contact_feed_sample(const int16_t a[3], const int16_t g[3]);
// IMU task, direct (non-FIFO) register read mode, one call per read. t_us = the ACTUAL acquisition time of that read on the device clock (esp_timer,
// not a grid): the detector uses the real interval between reads (contact_step takes dt from the stamps) and the capture record carries
// CAP_F_DIRECT. Late or lost reads show as gaps in contact_feed_source(); nothing is interpolated or resampled. A change between FIFO and direct
// restarts the detector and counts a mode switch. Raw chip counts.
void contact_feed_direct_sample(int64_t t_us, float accel_lsb_per_g, float gyro_lsb_per_dps, uint32_t cmd_word, const int16_t a[3],
    const int16_t g[3]);
// MAVLink task: copy of the latest event; false when none or the producer overwrote it on every try.
bool contact_feed_event_read(contact_wire_event_t *out);
contact_feed_stats_t contact_feed_stats(void);
// Burst timing evidence for the capture info (arrival interval and stamp error against the sample grid, microseconds).
void contact_feed_timing(cap_timing_t *t);
// Acquisition source evidence for the capture info (docs/CONTACT.md "Direct mode").
void contact_feed_source(cap_source_t *s);
