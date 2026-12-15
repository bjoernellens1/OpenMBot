// Opt-in on-device benchmark of the SLAM pipeline (docs/SLAM.md, "On-device bench"): replays the frozen input slam_bench_data.h through
// slam_add_odometry / slam_add_sonar / slam_step and times every call in CPU cycles (esp_cpu_get_cycle_count; clock_gettime nanoseconds on
// the host). One owner: nothing else may call slam_* while it runs. No allocation, no printing; the timing buffer is static and the
// statistics are computed after the run. Not part of the normal runtime: only the OPENMBOT_SLAM_BENCH image compiles the device part.
#ifndef SLAM_BENCH_H
#define SLAM_BENCH_H

#include <stdint.h>
#include "slam.h"

#define SLAM_BENCH_MAGIC 0x31424c53u     // "SLB1" little endian
#define SLAM_BENCH_PHASES 9              // slam_phase(): idle asm starts fit select frame head integ merge (integ = EKF update)
#define SLAM_BENCH_WALLS 12
#define SLAM_BENCH_SWEEPS 3
#define SLAM_BENCH_TIMING_MAX 4096       // timed slam_step calls kept for the percentiles (further calls only count; timing_dropped)
#define SLAM_BENCH_EMPTY 256             // samples of the empty timed region (timer overhead)

typedef struct { int16_t x_mm, y_mm, yaw_e4; uint16_t range_mm; } slam_bench_rec_t;

typedef struct { uint32_t count, median, p95, max, mean; } slam_bench_stat_t;     // cycles, timer overhead subtracted

typedef struct {
    uint32_t magic, version, done, reps;
    uint32_t cpu_hz, core, atomic, overhead_cycles;           // atomic = 1: every timed call ran with interrupts masked (no preemption)
    uint32_t records, step_calls, steps_recorded, timing_dropped;
    uint32_t add_max_cycles;                                  // slowest slam_add_odometry / slam_add_sonar call
    uint32_t sweep_cycles[SLAM_BENCH_SWEEPS], drive_cycles, total_cycles;   // summed timed calls of the last repetition, per sweep / outside sweeps
    uint32_t ring_overflow, ring_dropped, ring_full;          // slam_stats(): input the pipeline did not take
    uint32_t sweeps, closures, rejected, merged, lines, fwd_updates, walls;
    uint32_t digest;                                          // FNV-1a over the wall list in mm (k, obs included)
    float x, y, yaw;                                          // final pose, building frame
    uint32_t heap_largest_before, heap_largest_after;         // heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL), 0 on the host
    uint32_t stack_total, stack_hwm_before, stack_hwm_after;  // bytes of the bench task: size, free minimum before / after the run
    slam_bench_stat_t all, phase[SLAM_BENCH_PHASES];          // slam_step calls: all, and per phase the step started in (PH_FIT = time spent in
                                                              // that phase of slam_step, not slam_fit_run alone); the first SLAM_BENCH_TIMING_MAX calls
    slam_wall_t wall[SLAM_BENCH_WALLS];
} slam_bench_result_t;

// Replays the data reps times (slam_init before each), fills *out. reps < 1 counts as 1.
void slam_bench_run(int reps, slam_bench_result_t *out);

#endif
