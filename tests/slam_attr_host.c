// Host cost attribution of the SLAM pipeline (docs/SLAM.md "Host cost attribution", scripts/slam_attr.py). Replays the frozen bench fixture
// (firmware/core/slam/slam_bench_data.h) through slam_add_* / slam_step like the on-device bench, N times, with the SLAM_ATTR sections of
// slam_attr.h: exclusive time (rdtsc, overhead subtracted), operation counts and libm calls per section, per sweep bucket and per idle-step
// category. argv: reps [time 0|1]. Prints one JSON document. Build with -DSLAM_ATTR; not part of the firmware.
#define _POSIX_C_SOURCE 199309L
#include "slam.h"
#include "slam_attr.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef SLAM_ATTR
#error "build with -DSLAM_ATTR"
#endif
#ifndef SLAM_BENCH_H
typedef struct { int16_t x_mm, y_mm, yaw_e4; uint16_t range_mm; } slam_bench_rec_t;
#endif
#include "slam_bench_data.h"
#define NREC (sizeof slam_bench_data / sizeof slam_bench_data[0])
#define MARKER 0xFFFFu

static const char *const SEC[A_N] = {"outside", "step_self", "pop_hit", "pop_miss", "consume_self", "quat_ypr", "odo_self", "predict_self", "cross_mirror",
    "planner", "forward_self", "update_idle", "update_other", "ph_asm", "ph_starts", "ph_fit_self", "fit_run", "ph_select", "ph_frame", "ph_head",
    "ph_integ", "ph_merge"};
static const char *const CNT[C_N] = {"rec_sonar", "rec_marker", "poll_hit", "poll_miss", "sweep_sample", "fwd_call", "fwd_scan", "fwd_landmark_tests",
    "fwd_update", "pred_call", "pred_row_iter", "pred_col_iter", "mirror_elems", "upd_call", "upd_gated", "upd_mac", "upd_p_elems", "asm_pts",
    "starts_add", "starts_visit", "hough_pts", "hough_bins", "median_call", "median_elems", "sort_moves", "fit_begin", "fit_run_call", "fit_iter",
    "fit_pts", "fit_pts_final", "fit_fail", "fit_inliers", "contig_call", "contig_pts", "refit", "cand_test", "cand_ok", "sel_step", "sel_dup_tests",
    "sel_wall", "head_upd", "integ_wall", "assoc_test", "assoc_mac", "lm_init", "merge_test"};
static const char *const LIB[L_N] = {"sinf", "cosf", "atan2f", "asinf", "floorf", "ceilf", "rintf", "sqrtf", "hypotf"};
enum { K_EMPTY, K_MARKER, K_NOECHO, K_GATED, K_SWEEP, K_FWD_UPD, K_FWD_SCAN, K_FWD_EARLY, K_NOLINES, K_PH, K_N = K_PH + 9 };
static const char *const KN[K_N] = {"idle_empty_poll", "idle_marker", "idle_sonar_noecho", "idle_sonar_gated", "idle_sonar_sweep_sample",
    "idle_sonar_fwd_update", "idle_sonar_fwd_scan_noupdate", "idle_sonar_fwd_early_gate", "idle_sonar_no_lines", "ph_idle", "ph_asm", "ph_starts",
    "ph_fit", "ph_select", "ph_frame", "ph_head", "ph_integ", "ph_merge"};

static double tsc_per_ns;
static uint64_t now_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC_RAW, &t); return (uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec; }
static int cmpu(const void *a, const void *b) { uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b; return x < y ? -1 : x > y; }
static uint64_t median_u(uint64_t *v, size_t n) { if (!n) return 0; qsort(v, n, sizeof *v, cmpu); return v[n / 2]; }

static void calibrate(void) {
    uint64_t t0 = now_ns(), c0 = attr_now();
    while (now_ns() - t0 < 200000000u) {}
    tsc_per_ns = (double)(attr_now() - c0) / (double)(now_ns() - t0);
    enum { N = 20001 };
    static uint64_t d[N];                                                       // mark overhead: an empty open/close pair, charged to one section
    slam_attr_time = 1; slam_attr_ovh = 0; slam_attr_sp = 0; slam_attr_bucket = 3;
    for (int i = 0; i < N; i++) {
        attr_in(A_STEP);
        uint64_t before = slam_attr_cyc[3][A_STEP];
        attr_out();
        d[i] = slam_attr_cyc[3][A_STEP] - before;
    }
    slam_attr_ovh = getenv("SLAM_ATTR_NOOVH") ? 0 : median_u(d, N);                                              // one charged interval = work + one mark
    memset(slam_attr_cyc, 0, sizeof slam_attr_cyc); memset(slam_attr_calls, 0, sizeof slam_attr_calls); memset(slam_attr_l, 0, sizeof slam_attr_l);
    slam_attr_sp = 0;
}

typedef struct { uint64_t *v; size_t n, cap; } vec_t;
static void push_u(vec_t *s, uint64_t x) { if (s->n == s->cap) { s->cap = s->cap ? 2 * s->cap : 4096; s->v = realloc(s->v, s->cap * sizeof *s->v); } s->v[s->n++] = x; }

static vec_t incl[K_N];                                                        // inclusive step cycles per category, all reps
static uint64_t kcyc[K_N][A_N], kcalls[K_N][A_N], kn[K_N], kl[K_N][A_N][L_N], kc[K_N][C_N];   // summed over all reps (means = / kn)
static uint64_t bcyc_reps[ATTR_NB][A_N][512];                                   // per bucket and section: total exclusive cycles of each rep
static int nreps;

// One slam_step with its attribution; returns slam_step()'s result. range_mm: the sonar record just pushed (0 = no echo), used only to name the category.
static int step_once(uint16_t range_mm) {
    int b = slam_attr_bucket, ph = slam_phase();
    uint64_t c0[C_N], cy0[A_N], ca0[A_N], l0[A_N][L_N];
    memcpy(c0, slam_attr_c[b], sizeof c0); memcpy(cy0, slam_attr_cyc[b], sizeof cy0); memcpy(ca0, slam_attr_calls[b], sizeof ca0); memcpy(l0, slam_attr_l[b], sizeof l0);
    slam_stats_t st0, st1;
    slam_stats(&st0);
    attr_charge();                                                              // the time since the last section goes to "outside"
    uint64_t t0 = attr_now();
    int more = slam_step();
    uint64_t t1 = attr_now();
    slam_stats(&st1);
    int k;
#define D(id) (slam_attr_c[b][id] - c0[id])
    if (ph != 0) k = K_PH + ph;
    else if (D(C_REC_MARK)) k = K_MARKER;
    else if (!D(C_REC_SONAR)) k = K_EMPTY;
    else if (range_mm == 0) k = K_NOECHO;
    else if (st1.gated != st0.gated || st1.floor_rejects != st0.floor_rejects) k = K_GATED;
    else if (D(C_SWSAMPLE)) k = K_SWEEP;
    else if (D(C_FWD_UPD)) k = K_FWD_UPD;
    else if (D(C_FWD_SCAN)) k = K_FWD_SCAN;
    else if (D(C_FWD_CALL)) k = K_FWD_EARLY;
    else k = K_NOLINES;
#undef D
    slam_attr_last = attr_now();
    push_u(&incl[k], t1 - t0);
    {
        kn[k]++;
        for (int i = 0; i < A_N; i++) {
            kcyc[k][i] += slam_attr_cyc[b][i] - cy0[i]; kcalls[k][i] += slam_attr_calls[b][i] - ca0[i];
            for (int j = 0; j < L_N; j++) kl[k][i][j] += slam_attr_l[b][i][j] - l0[i][j];
        }
        for (int i = 0; i < C_N; i++) kc[k][i] += slam_attr_c[b][i] - c0[i];
    }
    return more;
}

static void drain(uint16_t range_mm) {
    for (int i = 0; i < 200000; i++)
        if (!step_once(i ? 0xFFFFu : range_mm)) return;
    fputs("slam_step did not go idle\n", stderr);
    exit(2);
}

static void replay(int rep) {
    slam_init();
    memset(slam_attr_cyc, 0, sizeof slam_attr_cyc); memset(slam_attr_calls, 0, sizeof slam_attr_calls);
    memset(slam_attr_c, 0, sizeof slam_attr_c); memset(slam_attr_l, 0, sizeof slam_attr_l);
    slam_attr_sp = 0;
    uint32_t t_us = SLAM_BENCH_T0_US;
    int sweep = -1, in_sweep = 0;
    slam_attr_last = attr_now();
    for (uint32_t i = 0; i < NREC; i++) {
        const slam_bench_rec_t *r = &slam_bench_data[i];
        if (r->range_mm == MARKER && r->x_mm == 1) { sweep++; in_sweep = 1; }
        slam_attr_bucket = in_sweep && sweep < 3 ? sweep : 3;
        if (r->range_mm == MARKER) {
            if (r->x_mm == 1) slam_sweep_begin(); else slam_sweep_end();
        } else {
            float yaw = (float)r->yaw_e4 * 1e-4f, q[4] = {cosf(0.5f * yaw), 0.0f, 0.0f, sinf(0.5f * yaw)};
            slam_add_odometry(t_us, (float)r->x_mm * 0.001f, (float)r->y_mm * 0.001f, 0.0f, q, 0);
            slam_add_sonar(t_us, (float)r->range_mm * 0.001f);
            t_us += SLAM_BENCH_DT_US;
        }
        drain(r->range_mm);
        if (r->range_mm == MARKER && r->x_mm != 1) in_sweep = 0;
    }
    for (int b = 0; b < ATTR_NB; b++) for (int i = 0; i < A_N; i++) bcyc_reps[b][i][rep] = slam_attr_cyc[b][i];
}

static double ns(uint64_t c) { return (double)c / tsc_per_ns; }

int main(int argc, char **argv) {
    nreps = argc > 1 ? atoi(argv[1]) : 20;
    slam_attr_time = argc > 2 ? atoi(argv[2]) : 1;
    if (nreps < 1 || nreps > 512) return 2;
    calibrate();
    for (int rep = 0; rep < nreps; rep++) replay(rep);
    float x, y, yaw;
    slam_get_pose(&x, &y, &yaw);
    slam_stats_t st;
    slam_stats(&st);
    printf("{\"reps\":%d,\"timed\":%d,\"tsc_per_ns\":%.4f,\"mark_overhead_tsc\":%llu,\"records\":%zu,\"pose\":[%.9g,%.9g,%.9g],\"sweeps\":%d,\"lines\":%d,\"fwd_updates\":%d,\n",
           nreps, slam_attr_time, tsc_per_ns, (unsigned long long)slam_attr_ovh, NREC, (double)x, (double)y, (double)yaw, st.sweeps, st.lines, st.fwd_updates);
    printf(" \"buckets\":[");
    for (int b = 0; b < ATTR_NB; b++) {
        printf("%s{\"name\":\"%s\",\"sections\":{", b ? "," : "", b < 3 ? (b == 0 ? "sweep0" : b == 1 ? "sweep1" : "sweep2") : "drive");
        int first = 1;
        for (int i = 0; i < A_N; i++) {
            uint64_t tmp[512];
            memcpy(tmp, bcyc_reps[b][i], sizeof(uint64_t) * (size_t)nreps);
            uint64_t med = median_u(tmp, (size_t)nreps);
            if (!med && !slam_attr_calls[b][i]) continue;
            printf("%s\"%s\":{\"ns\":%.0f,\"calls\":%llu,\"lib\":{", first ? "" : ",", SEC[i], ns(med), (unsigned long long)slam_attr_calls[b][i]);
            first = 0;
            int f2 = 1;
            for (int j = 0; j < L_N; j++) if (slam_attr_l[b][i][j]) { printf("%s\"%s\":%llu", f2 ? "" : ",", LIB[j], (unsigned long long)slam_attr_l[b][i][j]); f2 = 0; }
            printf("}}");
        }
        printf("},\"counters\":{");
        first = 1;
        for (int i = 0; i < C_N; i++) if (slam_attr_c[b][i]) { printf("%s\"%s\":%llu", first ? "" : ",", CNT[i], (unsigned long long)slam_attr_c[b][i]); first = 0; }
        printf("}}");
    }
    printf("],\n \"categories\":{");
    for (int k = 0, f = 1; k < K_N; k++) {
        if (!incl[k].n) continue;
        printf("%s\"%s\":{\"steps\":%llu,\"incl_median_ns\":%.0f,\"sections_mean_ns\":{", f ? "" : ",\n  ", KN[k], (unsigned long long)(kn[k] / (uint64_t)nreps),
               ns(median_u(incl[k].v, incl[k].n)));
        f = 0;
        int f1 = 1;
        for (int i = 0; i < A_N; i++) if (kcalls[k][i]) {
            printf("%s\"%s\":{\"ns\":%.0f,\"calls\":%.3f,\"lib\":{", f1 ? "" : ",", SEC[i], ns(kcyc[k][i]) / (double)kn[k], (double)kcalls[k][i] / (double)kn[k]);
            f1 = 0;
            int f2 = 1;
            for (int j = 0; j < L_N; j++) if (kl[k][i][j]) { printf("%s\"%s\":%.3f", f2 ? "" : ",", LIB[j], (double)kl[k][i][j] / (double)kn[k]); f2 = 0; }
            printf("}}");
        }
        printf("},\"counters_mean\":{");
        f1 = 1;
        for (int i = 0; i < C_N; i++) if (kc[k][i]) { printf("%s\"%s\":%.3f", f1 ? "" : ",", CNT[i], (double)kc[k][i] / (double)kn[k]); f1 = 0; }
        printf("}}");
    }
    printf("}}\n");
    return 0;
}
