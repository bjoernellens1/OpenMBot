// Host simulation of the SLAM test release feed path (tests/test_slam_firmware.py): an estimator-like producer pushes fused poses at 50 Hz
// and sonar samples at the fixture rate into the lock-free feed (slam_feed.c) in simulated device time (compressed by argv[1]), while the
// worker (slam_svc.c) runs in its own thread and a reader thread polls the published snapshot like the MAVLink sender. Prints the
// final pose / walls / counters in the format of tests/slam_pipeline_harness.c plus FEED and READER lines.
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "slam.h"
#include "slam_feed.h"
#include "slam_svc.h"

typedef struct { int16_t x_mm, y_mm, yaw_e4; uint16_t range_mm; } slam_bench_rec_t;
#include "slam_bench_data.h"
#define NREC (sizeof slam_bench_data / sizeof slam_bench_data[0])
#define MARK 0xFFFFu
#define POSE_US 20000
#define PI 3.14159265358979323846

static atomic_llong vnow;
static atomic_int producer_done, consumer_stop;
static double compress = 20.0;

static void nap(double virtual_us) {
    if (compress <= 0.0) return;
    struct timespec ts = {0, (long)(virtual_us * 1000.0 / compress)};
    if (ts.tv_nsec > 0) nanosleep(&ts, NULL);
}

static void *consumer(void *arg) {
    (void)arg;
    int idle = 0;
    while (!atomic_load(&consumer_stop)) {
        int more = slam_svc_iter(atomic_load(&vnow), 0, 6000);
        if (!more) {
            if (atomic_load(&producer_done) && slam_feed_pending() == 0 && ++idle > 3) break;
            struct timespec ts = {0, 50000};
            nanosleep(&ts, NULL);
        } else idle = 0;
    }
    return NULL;
}

static atomic_int reader_stop;
static long reads, fails, torn, nonmono;
static void *reader(void *arg) {
    (void)arg;
    static slam_snap_t s;
    uint32_t last_serial = 0;
    uint64_t last_time = 0;
    while (!atomic_load(&reader_stop)) {
        if (slam_svc_read(&s)) {
            reads++;
            if (s.serial != s.serial_tail) torn++;
            if (s.serial < last_serial || s.time_us < last_time) nonmono++;
            last_serial = s.serial; last_time = s.time_us;
        } else fails++;
    }
    return NULL;
}

// Pose of the sample sequence at device time t (linear between the samples; yaw along the shortest way).
static void pose_at(const double *tx, const double *ty, const double *tyaw, const double *tt, int n, double t, double *x, double *y, double *yaw) {
    int j = 0;
    while (j + 2 < n && tt[j + 1] <= t) j++;
    double f = (t - tt[j]) / (tt[j + 1] - tt[j]);
    if (f < 0.0) f = 0.0;
    if (f > 1.0) f = 1.0;
    double dy = tyaw[j + 1] - tyaw[j];
    dy -= 2.0 * PI * floor((dy + PI) / (2.0 * PI));
    *x = tx[j] + f * (tx[j + 1] - tx[j]); *y = ty[j] + f * (ty[j + 1] - ty[j]); *yaw = tyaw[j] + f * dy;
}

int main(int argc, char **argv) {
    if (argc > 1) compress = atof(argv[1]);
    int sonar_hz_div = argc > 2 ? atoi(argv[2]) : 1;               // keep every n-th fixture sample (1 = 32 Hz)
    static double tx[NREC], ty[NREC], tyaw[NREC], tt[NREC];
    static int kind[NREC], sample_of[NREC];                           // kind: 0 sample, 1 begin, 2 end
    int ns = 0;
    for (unsigned i = 0; i < NREC; i++) {
        const slam_bench_rec_t *r = &slam_bench_data[i];
        if (r->range_mm == MARK) { kind[i] = r->x_mm == 1 ? 1 : 2; sample_of[i] = -1; continue; }
        kind[i] = 0; sample_of[i] = ns;
        tt[ns] = (double)SLAM_BENCH_T0_US + (double)ns * SLAM_BENCH_DT_US;
        tx[ns] = r->x_mm * 0.001; ty[ns] = r->y_mm * 0.001; tyaw[ns] = r->yaw_e4 * 1e-4;
        ns++;
    }
    slam_feed_init();
    slam_svc_init();
    slam_ctl_request(SLAM_ACT_ENABLE, 0);
    pthread_t c, rd;
    pthread_create(&c, NULL, consumer, NULL);
    pthread_create(&rd, NULL, reader, NULL);
    double tp = tt[0], last = tt[0];
    unsigned i = 0;
    int sample_count = 0;
    while (i < NREC || tp <= tt[ns - 1] + 2.0 * POSE_US) {
        double next_event = tp;
        int emit_record = 0;
        if (i < NREC) {
            if (kind[i] != 0) emit_record = 1;                        // markers go out when they are due: right before the next sample
            else if (tt[sample_of[i]] <= tp) emit_record = 1;
        }
        if (emit_record) {
            if (kind[i] == 1) slam_ctl_request(SLAM_ACT_SWEEP_BEGIN, 0);
            else if (kind[i] == 2) slam_ctl_request(SLAM_ACT_SWEEP_END, 0);
            else {
                double ts = tt[sample_of[i]];
                if (sample_count++ % sonar_hz_div == 0) {
                    slam_feed_sonar((int64_t)ts, slam_bench_data[i].range_mm ? (float)slam_bench_data[i].range_mm * 0.001f : 0.0f);
                }
                next_event = ts;
            }
            i++;
        } else {
            double x, y, yaw;
            pose_at(tx, ty, tyaw, tt, ns, tp, &x, &y, &yaw);
            const float q[4] = {(float)cos(0.5 * yaw), 0.0f, 0.0f, (float)sin(0.5 * yaw)};
            slam_feed_pose((int64_t)tp, (float)x, (float)y, 0.0f, q);
            tp += POSE_US;
        }
        if (next_event > last) { nap(next_event - last); last = next_event; }
        atomic_store(&vnow, (long long)next_event);
    }
    atomic_store(&producer_done, 1);
    pthread_join(c, NULL);
    atomic_store(&reader_stop, 1);
    pthread_join(rd, NULL);
    float x, y, yaw;
    slam_stats_t st;
    slam_get_pose(&x, &y, &yaw);
    slam_stats(&st);
    slam_wall_t w[SLAM_MAX_LINES];
    int nw = slam_get_walls(w, SLAM_MAX_LINES, 1);
    printf("POSE %.9g %.9g %.9g\n", (double)x, (double)y, (double)yaw);
    printf("STATS %d %d %d %d %d %d %d %d %d %d %d %d\n", st.lines, st.sweeps, st.closures, st.rejected, st.merged, st.skipped,
        st.fwd_updates, st.gated, st.floor_rejects, st.dropped, st.overflow, st.full);
    printf("WALLS %d\n", nw);
    for (int k = 0; k < nw; k++) printf("WALL %d %d %.6g %.6g %.6g %.6g\n", k, w[k].k, (double)w[k].x0, (double)w[k].y0, (double)w[k].x1, (double)w[k].y1);
    printf("FEED %u %u %u %u\n", slam_feed_drops(), slam_feed_bracket_rejects(), slam_feed_session_resets(), slam_svc_snapshots());
    printf("READER %ld %ld %ld %ld\n", reads, fails, torn, nonmono);
    return 0;
}
