// State of the host-only cost attribution (firmware/core/slam/slam_attr.h); linked into tests/slam_attr_host.c and, for the state parity
// runs, into tests/slam_pipeline_harness.c. Build with -DSLAM_ATTR.
#include "slam_attr.h"

int slam_attr_bucket, slam_attr_time, slam_attr_sp, slam_attr_stack[16];
uint64_t slam_attr_cyc[ATTR_NB][A_N], slam_attr_calls[ATTR_NB][A_N], slam_attr_c[ATTR_NB][C_N], slam_attr_l[ATTR_NB][A_N][L_N];
uint64_t slam_attr_last, slam_attr_ovh;
