// Wall-line EKF SLAM pipeline (C port of openmbot/slam_lines.py LineSlam), float32, fixed memory, math.h only.
// One instance (static state). See docs/SLAM.md "C API". Producers (slam_add_*, slam_sweep_*) and the consumer (slam_step) may run in
// different tasks if SLAM_LOCK()/SLAM_UNLOCK() (a short critical section, default: none) protect the ring; slam_get_* read the state
// and must be called from the slam_step task (or while it is idle).
#ifndef SLAM_H
#define SLAM_H

#include <stdint.h>
#include "slam_core.h"

// Where the static state lives. Default: ordinary .bss. The on-device bench image (internal DRAM has no room for the ~60 kB of state) defines
// SLAM_STATE_IN_PSRAM (the OPENMBOT_SLAM image) and enables CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY, so the state is in PSRAM (slower: the bench measures that case).
#ifdef SLAM_STATE_IN_PSRAM
#include "esp_attr.h"
#include "sdkconfig.h"
#if !CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY
#error "SLAM PSRAM build requires CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY"
#endif
#define SLAM_BSS EXT_RAM_BSS_ATTR
#else
#define SLAM_BSS
#endif

#ifndef SLAM_LOCK
#define SLAM_LOCK() ((void)0)
#define SLAM_UNLOCK() ((void)0)
#endif

#define SLAM_RING 128              // queued sonar samples + sweep markers (about 4 s at 32 Hz)
#define SLAM_MAX_SAMPLES 320       // samples per sweep (a 7 s turn at 32 Hz gives about 230)
#define SLAM_MAX_TACTILE 16        // bounded deduplicated world-frame tactile obstacles (virtual bumper)

#ifndef SLAM_IMPACT_ENUM_DEFINED
#define SLAM_IMPACT_ENUM_DEFINED
enum {
    SLAM_IMPACT_NONE = 0,
    SLAM_IMPACT_INFLATE_ONLY = 1,  // external strike / sustained push: inflate pose covariance + sweep; NEVER add obstacle
    SLAM_IMPACT_ADD_OBSTACLE = 2   // static obstacle hit: mild covariance inflate + deduplicated tactile obstacle
};
#endif

typedef struct {
    float x, y;                    // building-frame contact point [m]
    float nx, ny;                  // building-frame unit outward normal
    float confidence;              // calibrated confidence [0, 1]
    uint32_t last_t_us;            // device timestamp [us, low 32 bits]
    uint16_t hits;                 // deduplicated confirmation count
    uint8_t bumper_zone;           // virtual bumper zone (0..7)
    uint8_t height_band;           // virtual bumper height band (0=low, 1=mid, 2=top)
} slam_tactile_obs_t;

typedef struct { float rate_rps, angle_rad; int dir; } slam_turn_t;                   // in-place turn the motion side should execute
typedef struct { float x0, y0, x1, y1; int k, obs; } slam_wall_t;                     // wall segment in the building frame, normal = k * 90 deg
typedef struct {
    int lines, sweeps, closures, rejected, merged, skipped, fwd_updates, gated, floor_rejects, dropped, overflow, full;
    float last_shift_m, last_dyaw_deg;                                                // of the last loop closure
} slam_stats_t;

void slam_init(void);

// Latest fused odometry: time [us, wraps], position [m], z [m above the start], attitude quaternion (w, x, y, z; ZYX, yaw CCW), jolt flag.
// O(1), only stores the latest pose.
void slam_add_odometry(uint32_t t_us, float x, float y, float z, const float quat[4], int jolt);
// A sonar sample taken at t_us with the latest odometry pose. range_m <= 0, NaN or inf = no echo (the pose still predicts). O(1): queues it.
void slam_add_sonar(uint32_t t_us, float range_m);
// The motion side started / finished the in-place turn requested by slam_sweep_request() (queued in order with the samples).
void slam_sweep_begin(void);
void slam_sweep_end(void);
// Virtual bumper 6D impact event (H0.4): queued in order with sonar/sweep records.
void slam_add_impact(uint32_t t_us, uint8_t action, uint8_t bumper_zone, uint8_t height_band,
                     float confidence, const float contact_xyz_m[3], const float normal_xy[2]);

// Does at most one bounded unit of work (a few predicts / one fit chunk of <= SLAM_STEP_BUDGET sample visits / one EKF update).
// Returns 1 while more work is pending (call again soon), 0 when idle.
int slam_step(void);

void slam_get_pose(float *x, float *y, float *yaw);                                   // building frame, origin at the start position
void slam_spread(float *pos_std_m, float *yaw_std_rad);
int slam_get_walls(slam_wall_t *out, int max, int min_obs);                           // returns the count
int slam_get_tactile_obstacles(slam_tactile_obs_t *out, int max);                     // returns deduplicated virtual-bumper obstacle count
void slam_impact_counts(uint32_t *static_obs, uint32_t *external_inflates, uint32_t *ignored);
int slam_pose_stamp(uint32_t *t_us);   // low bits of the odometry instant actually processed
void slam_get_cov(float *var_x, float *var_y, float *var_yaw);                       // diagonal of the pose covariance [m^2, m^2, rad^2]
void slam_calibration(float *wheel_scale, float *gyro_bias_rps);
int slam_sweep_request(slam_turn_t *out);                                             // 1 while a sweep is due (until slam_sweep_begin)
void slam_stats(slam_stats_t *out);
int slam_lines(float *c, int *k, float *ext, int max);                                // landmarks (offset, side, extent lo/hi), for tests
int slam_phase(void);                                                                 // phase the next slam_step works on (0 = idle), for profiling

#endif
