/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>

// Edge / cliff guard glue (docs/EDGE.md): reads the published snapshots of the colour sensor, the 6D pose, the
// fusion and the wheel speed, runs edge_logic.c and tells the motion authority when to stop. Built with
// OPENMBOT_EDGE (physical profile with estimation); no I/O, no allocation.

typedef struct {
    bool enabled;
    uint8_t sensitivity;      // 0 low, 1 normal, 2 high
    bool armed;               // at least one colour spot has a floor baseline
    bool blocked;             // forward motion refused (latched)
    bool color_ok;            // the colour sample is fresh
    bool override_active;
    uint32_t n_pre, n_at, n_fall;
    uint8_t last_event;       // edge_event_t
    int64_t last_event_us;
    uint8_t base[4];          // floor baseline per spot (counts)
} openmbot_edge_health_t;

// One control tick (10 ms) of the motion task. Returns true when the drive in progress must stop now
// (MOTION_EDGE): free fall, or a drop ahead while the drive has a forward component.
bool openmbot_edge_tick(int64_t now_us, bool driving, int32_t linear_mm_s);
// Drive filter: forward motion is refused while latched. Reverse and turning stay allowed: linear is
// clamped to 0 and the drive is rejected only when nothing is left (returns false).
bool openmbot_edge_filter_drive(int32_t *linear_mm_s, int32_t *angular_mrad_s);
bool openmbot_edge_blocked(void);
void openmbot_edge_set_policy(bool enabled, uint8_t sensitivity);
// Ignore the colour evidence for `ms` (at most 5000) and clear a colour latch; pose and free-fall stops stay.
void openmbot_edge_override(uint32_t ms);
void openmbot_edge_health(openmbot_edge_health_t *out);
