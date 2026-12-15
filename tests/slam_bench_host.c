// Host driver of firmware/core/slam/slam_bench.c (tests/test_slam_bench_c.py): runs the bench and writes the raw result struct to stdout.
#include "slam_bench.h"
#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv) {
    static slam_bench_result_t r;
    slam_bench_run(argc > 1 ? atoi(argv[1]) : 1, &r);
    fwrite(&r, sizeof r, 1, stdout);
    return 0;
}
