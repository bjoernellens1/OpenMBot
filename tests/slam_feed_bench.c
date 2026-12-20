// Micro-benchmark of the estimator-tick side of the SLAM feed (tests/test_slam_firmware.py, performance pass): nanoseconds per call of
// slam_feed_pose() and slam_feed_sonar() (enabled, with the interpolation and the ring write; the sonar figure is the pose+sonar pair minus the pose alone) and of the disabled check.
#include <stdio.h>
#include <time.h>
#include "slam_feed.h"

static double now_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double)t.tv_sec * 1e9 + (double)t.tv_nsec; }

int main(void) {
    enum { CHUNK = 32, ROUNDS = 40000 };
    const float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    slam_feed_init();
    double pose_ns = 0, sonar_ns = 0, off_ns = 0;
    int64_t t = 1000000;
    for (int r = 0; r < ROUNDS; r++) {                                // disabled
        double a = now_ns();
        for (int i = 0; i < CHUNK; i++) { slam_feed_pose(t, 0.0f, 0.0f, 0.0f, q); slam_feed_sonar(t, 1.0f); t += 20000; }
        off_ns += now_ns() - a;
    }
    slam_ctl_request(SLAM_ACT_ENABLE, 0);
    slam_feed_rec_t rec;
    slam_feed_pose(t, 0.0f, 0.0f, 0.0f, q);
    while (slam_feed_pop(&rec)) {}
    double pair_ns = 0;
    for (int r = 0; r < ROUNDS; r++) {
        double a = now_ns();
        for (int i = 0; i < CHUNK; i++) { t += 20000; slam_feed_pose(t, (float)i, 0.0f, 0.0f, q); }
        pose_ns += now_ns() - a;
        while (slam_feed_pop(&rec)) {}
        a = now_ns();
        for (int i = 0; i < CHUNK; i++) { t += 20000; slam_feed_pose(t, (float)i, 0.0f, 0.0f, q); slam_feed_sonar(t - 10000, 1.0f); }  // a sonar sample bracketed by the poses
        pair_ns += now_ns() - a;
        while (slam_feed_pop(&rec)) {}
    }
    sonar_ns = pair_ns - pose_ns;
    printf("DISABLED_PAIR_NS %.1f\nPOSE_NS %.1f\nSONAR_NS %.1f\nDROPS %u BRACKET %u\n", off_ns / ((double)ROUNDS * CHUNK) / 2.0,
        pose_ns / ((double)ROUNDS * CHUNK), sonar_ns / ((double)ROUNDS * CHUNK), slam_feed_drops(), slam_feed_bracket_rejects());
    return 0;
}
