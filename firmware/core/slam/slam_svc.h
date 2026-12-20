// Worker side of the opt-in SLAM test release (docs/SLAM.md, "Firmware test release"). Portable C11.
// slam_svc_iter() is the whole body of the SLAM task: it drains the feed ring into the pipeline, runs one bounded slam_step(), and publishes a
// snapshot (state + wall list) through a triple buffer with one pinned reader slot. All SLAM state and every slam_get_* call live in this one task;
// only the single telemetry consumer reads the snapshot (slam_svc_read) and never calls into the SLAM state.
#ifndef SLAM_SVC_H
#define SLAM_SVC_H

#include <stdint.h>
#include "slam_feed.h"

#define SLAM_SVC_MAX_WALLS 64
#define SLAM_FRAME_ID 1                    // "SLAM map frame of map_generation"

enum { SLAM_FLAG_ENABLED = 1, SLAM_FLAG_SWEEP = 2, SLAM_FLAG_WANTED = 4, SLAM_FLAG_POSE = 8, SLAM_FLAG_RING_FULL = 16, SLAM_FLAG_AUTO_END = 64 };

typedef struct { float x0, y0, x1, y1; uint16_t obs; uint8_t k; uint64_t last_obs_us; } slam_snap_wall_t;
typedef struct {
    uint32_t serial;                       // publish counter, equal to serial_tail in every consistent copy (tests)
    uint64_t time_us, pose_time_us;
    float x, y, yaw, cov_x, cov_y, cov_yaw, wheel_scale, gyro_bias;
    uint32_t cpu_us_per_s, sweeps, closures, rejected, ring_drops, bracket_rejects;
    uint16_t map_generation, walls, wall_cycle, stack_free_bytes;
    uint8_t frame_id, flags;
    slam_snap_wall_t wall[SLAM_SVC_MAX_WALLS];
    uint32_t serial_tail;
} slam_snap_t;

void slam_svc_init(void);                                           // boot only, after slam_feed_init()
// One pass of the worker. now_us = device clock; busy_us = wall time the previous pass took (for cpu_us_per_s); stack_free = task high-water.
// Returns 1 when more work is pending (call again at once), 0 when idle (sleep a tick).
int slam_svc_iter(int64_t now_us, uint32_t busy_us, uint16_t stack_free_bytes);
int slam_svc_read(slam_snap_t *out);                                // 1 = a consistent snapshot copied (0 = none yet or a writer collided: try later)
uint32_t slam_svc_snapshots(void);                                  // snapshots published (tests)

#endif
