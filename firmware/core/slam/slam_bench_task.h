// Boot-time runner of the SLAM bench, see slam_bench_task.c. Only compiled with OPENMBOT_SLAM_BENCH.
#ifndef SLAM_BENCH_TASK_H
#define SLAM_BENCH_TASK_H

#include <stdint.h>
#include "slam_bench.h"

enum { OPENMBOT_SLAM_BENCH_WAITING = 0, OPENMBOT_SLAM_BENCH_RUNNING = 1, OPENMBOT_SLAM_BENCH_DONE = 2, OPENMBOT_SLAM_BENCH_SKIPPED = 3 };

void openmbot_slam_bench_start(void);
uint8_t openmbot_slam_bench_state(void);                      // OPENMBOT_SLAM_BENCH_*; SKIPPED = this boot is not pending verification
const slam_bench_result_t *openmbot_slam_bench_result(void);  // valid when the state is DONE

#endif
