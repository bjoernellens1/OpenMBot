// Host harness for firmware/core/slam (tests/test_slam_pipeline_c.py, scripts/slam_c_qualify.py): replays a text stream on stdin
// through the C pipeline and prints the resulting state. Not part of the firmware.
//   B                              slam_sweep_begin()
//   E                              slam_sweep_end()   (prints "AFTER lines x y yaw" once the sweep has been processed)
//   O t_us x y z qw qx qy qz jolt  slam_add_odometry()
//   Q                              prints "REQ due rate_rps angle_rad" (slam_sweep_request())
//   S t_us range                   slam_add_sonar()   (range <= 0: no echo)
// A leading '+' on a line skips the drain after it (to overflow the ring). After every other line the pipeline is drained with slam_step() (at most 1e6 calls, then the harness aborts).
#include "slam.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef SLAM_ATTR
int slam_attr_state(float *x, float *P);                                    // slam_pipeline.c, SLAM_ATTR builds only
#endif

static long drain(void) {                                                    // returns the number of slam_step() calls that did work
    long i = 0;
    for (; slam_step(); i++)
        if (i > 1000000) { fputs("slam_step did not go idle\n", stderr); exit(2); }
    return i;
}

int main(void) {
    char line[256];
    long max_steps = 0;
    slam_init();
    while (fgets(line, sizeof line, stdin)) {
        int nodrain = line[0] == '+';
        if (nodrain) memmove(line, line + 1, strlen(line));
        if (line[0] == 'B') slam_sweep_begin();
        else if (line[0] == 'Q') {
            slam_turn_t turn = {0.0f, 0.0f, 0};
            int due = slam_sweep_request(&turn);
            printf("REQ %d %.9g %.9g\n", due, (double)turn.rate_rps, (double)turn.angle_rad);
        } else if (line[0] == 'E') {
            slam_sweep_end();
            long steps = drain();
            if (steps > max_steps) max_steps = steps;
            float x, y, yaw;
            slam_stats_t st;
            slam_get_pose(&x, &y, &yaw);
            slam_stats(&st);
            printf("AFTER %d %.9g %.9g %.9g\n", st.lines, (double)x, (double)y, (double)yaw);
            continue;
        } else if (line[0] == 'O') {
            unsigned long t;
            double v[7];
            int jolt;
            if (sscanf(line + 1, "%lu %lf %lf %lf %lf %lf %lf %lf %d", &t, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &jolt) != 9) return 3;
            float q[4] = {(float)v[3], (float)v[4], (float)v[5], (float)v[6]};
            slam_add_odometry((uint32_t)t, (float)v[0], (float)v[1], (float)v[2], q, jolt);
        } else if (line[0] == 'S') {
            unsigned long t;
            double r;
            if (sscanf(line + 1, "%lu %lf", &t, &r) != 2) return 3;
            slam_add_sonar((uint32_t)t, (float)r);
        }
        if (!nodrain) drain();
    }
    drain();
    float x, y, yaw, ps, ys, sc, gb;
    slam_get_pose(&x, &y, &yaw);
    slam_spread(&ps, &ys);
    slam_calibration(&sc, &gb);
    slam_stats_t st;
    slam_stats(&st);
    printf("POSE %.9g %.9g %.9g\nSPREAD %.9g %.9g\nCAL %.9g %.9g\n", (double)x, (double)y, (double)yaw, (double)ps, (double)ys, (double)sc, (double)gb);
    printf("STATS %d %d %d %d %d %d %d %d %d %d %d %d %.9g %.9g\n", st.lines, st.sweeps, st.closures, st.rejected, st.merged, st.skipped,
           st.fwd_updates, st.gated, st.floor_rejects, st.dropped, st.overflow, st.full, (double)st.last_shift_m, (double)st.last_dyaw_deg);
    float c[SLAM_MAX_LINES], ext[2 * SLAM_MAX_LINES];
    int k[SLAM_MAX_LINES];
    int n = slam_lines(c, k, ext, SLAM_MAX_LINES);
    slam_wall_t w[SLAM_MAX_LINES];
    int nw = slam_get_walls(w, SLAM_MAX_LINES, 1);
    for (int i = 0; i < n; i++) printf("LINE %d %.9g %d %.9g %.9g\n", i, (double)c[i], k[i], (double)ext[2 * i], (double)ext[2 * i + 1]);
    printf("SIZES %zu %zu %zu %zu\nWALLS %d\nSTEPS %ld\n", sizeof(slam_stats_t), sizeof(slam_wall_t), sizeof(slam_turn_t), sizeof(slam_fit_t), nw, max_steps);
#ifdef SLAM_ATTR
    {   // full-state parity runs: FNV-1a of the bits of x and of the whole P block, and the raw floats into $SLAM_STATE_DUMP when set
        static float sx[SLAM_MAX_N], sp[SLAM_MAX_N * SLAM_MAX_N];
        int N = slam_attr_state(sx, sp);
        unsigned long hx = 2166136261ul, hp = 2166136261ul;
        const unsigned char *bx = (const unsigned char *)sx, *bp = (const unsigned char *)sp;
        for (size_t i = 0; i < sizeof(float) * (size_t)N; i++) hx = (hx ^ bx[i]) * 16777619ul & 0xFFFFFFFFul;
        for (size_t i = 0; i < sizeof(float) * (size_t)N * (size_t)N; i++) hp = (hp ^ bp[i]) * 16777619ul & 0xFFFFFFFFul;
        printf("STATE %d %08lx %08lx\n", N, hx, hp);
        const char *dump = getenv("SLAM_STATE_DUMP");
        FILE *f = dump ? fopen(dump, "wb") : NULL;
        if (f) { fwrite(&N, sizeof N, 1, f); fwrite(sx, sizeof(float), (size_t)N, f); fwrite(sp, sizeof(float), (size_t)N * (size_t)N, f); fclose(f); }
    }
#endif
    return 0;
}
