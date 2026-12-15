// On-device SLAM bench, see slam_bench.h. Host builds (no SLAM_BENCH_ESP, which the OPENMBOT_SLAM_BENCH image defines; IDF does not define ESP_PLATFORM for user modules) time with clock_gettime so the same file runs in the host test.
#ifndef SLAM_BENCH_ESP
#define _POSIX_C_SOURCE 199309L
#endif
#include "slam_bench.h"
#include <math.h>
#include <string.h>

#ifdef SLAM_BENCH_ESP
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_pm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_private/esp_clk.h"
static portMUX_TYPE bench_mux = portMUX_INITIALIZER_UNLOCKED;
#define NOW() ((uint32_t)esp_cpu_get_cycle_count())
#define TIMED_ENTER() portENTER_CRITICAL(&bench_mux)      // no preemption or interrupt inside a timed call (each call is bounded)
#define TIMED_LEAVE() portEXIT_CRITICAL(&bench_mux)
#define ATOMIC 1
#define YIELD() vTaskDelay(1)                              // keeps the idle task (task watchdog) fed; outside every timed region
#else
#include <time.h>
static uint32_t now_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint32_t)((uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec); }
#define NOW() now_ns()
#define TIMED_ENTER() ((void)0)
#define TIMED_LEAVE() ((void)0)
#define ATOMIC 0
#define YIELD() ((void)0)
#endif

#include "slam_bench_data.h"
#define NREC (sizeof slam_bench_data / sizeof slam_bench_data[0])
#define MARKER 0xFFFFu
#define CYC_MAX 0x0FFFFFFFu            // timing entries are cycles (28 bits, saturated) + phase (4 bits)
#define DRAIN_MAX 200000

static SLAM_BSS uint32_t tbuf[SLAM_BENCH_TIMING_MAX];
static uint32_t empty_buf[SLAM_BENCH_EMPTY];
static uint32_t ntbuf, tdropped, overhead;

static void shell_sort(uint32_t *a, uint32_t n) {
    for (uint32_t gap = n / 2; gap > 0; gap /= 2)
        for (uint32_t i = gap; i < n; i++) {
            uint32_t v = a[i], j = i;
            for (; j >= gap && a[j - gap] > v; j -= gap) a[j] = a[j - gap];
            a[j] = v;
        }
}

static uint32_t sat(uint64_t v) { return v > 0xFFFFFFFFu ? 0xFFFFFFFFu : (uint32_t)v; }

// Statistics of the sorted cycle values v[0..n) (index i of a key is key >> shift or key & mask, see callers).
static void stat_from_sorted(slam_bench_stat_t *s, const uint32_t *v, uint32_t n, uint32_t shift, uint32_t mask) {
    memset(s, 0, sizeof *s);
    if (!n) return;
    uint64_t sum = 0;
    for (uint32_t i = 0; i < n; i++) sum += (v[i] >> shift) & mask;
    s->count = n;
    s->median = (v[n / 2] >> shift) & mask;
    s->p95 = (v[(uint32_t)(((uint64_t)n * 95u + 99u) / 100u) - 1u] >> shift) & mask;
    s->max = (v[n - 1] >> shift) & mask;
    s->mean = (uint32_t)(sum / n);
}

static void compute_stats(slam_bench_result_t *r) {
    uint32_t n = ntbuf;
    for (uint32_t i = 0; i < n; i++) tbuf[i] = (tbuf[i] & CYC_MAX) << 4 | (tbuf[i] >> 28);   // key = cycles << 4 | phase
    shell_sort(tbuf, n);
    stat_from_sorted(&r->all, tbuf, n, 4, CYC_MAX);
    for (uint32_t i = 0; i < n; i++) tbuf[i] = (tbuf[i] & 15u) << 28 | (tbuf[i] >> 4);       // key = phase << 28 | cycles
    shell_sort(tbuf, n);
    for (uint32_t p = 0, i = 0; p < SLAM_BENCH_PHASES; p++) {
        uint32_t j = i;
        while (j < n && (tbuf[j] >> 28) == p) j++;
        stat_from_sorted(&r->phase[p], tbuf + i, j - i, 0, CYC_MAX);
        i = j;
    }
}

static void measure_overhead(void) {
    for (uint32_t i = 0; i < SLAM_BENCH_EMPTY; i++) {
        TIMED_ENTER();
        uint32_t t0 = NOW();
        uint32_t t1 = NOW();
        TIMED_LEAVE();
        empty_buf[i] = t1 - t0;
    }
    shell_sort(empty_buf, SLAM_BENCH_EMPTY);
    overhead = empty_buf[SLAM_BENCH_EMPTY / 2];
}

static uint32_t net(uint32_t raw) { return raw > overhead ? raw - overhead : 0; }

static uint32_t fnv(uint32_t h, int32_t v) {
    for (int i = 0; i < 4; i++) { h ^= ((uint32_t)v >> (8 * i)) & 0xFFu; h *= 16777619u; }
    return h;
}

typedef struct { uint32_t add_max, calls, total, bucket[SLAM_BENCH_SWEEPS + 1]; } run_t;

static void drain(run_t *run, int bucket) {
    for (int i = 0; i < DRAIN_MAX; i++) {
        uint32_t ph = (uint32_t)slam_phase();
        TIMED_ENTER();
        uint32_t t0 = NOW();
        int more = slam_step();
        uint32_t t1 = NOW();
        TIMED_LEAVE();
        uint32_t c = net(t1 - t0);
        run->calls++;
        run->total = sat((uint64_t)run->total + c);
        run->bucket[bucket] = sat((uint64_t)run->bucket[bucket] + c);
        if (ntbuf < SLAM_BENCH_TIMING_MAX) tbuf[ntbuf++] = (c > CYC_MAX ? CYC_MAX : c) | ph << 28;
        else tdropped++;
        if (!more) return;
    }
}

static void timed_add(run_t *run, int bucket, uint32_t t_us, const slam_bench_rec_t *r) {
    float yaw = (float)r->yaw_e4 * 1e-4f, q[4] = {cosf(0.5f * yaw), 0.0f, 0.0f, sinf(0.5f * yaw)};
    TIMED_ENTER();
    uint32_t t0 = NOW();
    slam_add_odometry(t_us, (float)r->x_mm * 0.001f, (float)r->y_mm * 0.001f, 0.0f, q, 0);
    uint32_t t1 = NOW();
    slam_add_sonar(t_us, (float)r->range_mm * 0.001f);
    uint32_t t2 = NOW();
    TIMED_LEAVE();
    uint32_t a = net(t1 - t0), b = net(t2 - t1);
    if (a > run->add_max) run->add_max = a;
    if (b > run->add_max) run->add_max = b;
    run->bucket[bucket] = sat((uint64_t)run->bucket[bucket] + a + b);
    run->total = sat((uint64_t)run->total + a + b);
}

static void replay(run_t *run) {
    memset(run, 0, sizeof *run);
    slam_init();
    uint32_t t_us = SLAM_BENCH_T0_US;
    int sweep = -1, in_sweep = 0;
    for (uint32_t i = 0; i < NREC; i++) {
        const slam_bench_rec_t *r = &slam_bench_data[i];
        if (r->range_mm == MARKER && r->x_mm == 1) { sweep++; in_sweep = 1; slam_sweep_begin(); }
        else if (r->range_mm == MARKER) slam_sweep_end();
        int bucket = in_sweep && sweep < SLAM_BENCH_SWEEPS ? sweep : SLAM_BENCH_SWEEPS;
        if (r->range_mm != MARKER) { timed_add(run, bucket, t_us, r); t_us += SLAM_BENCH_DT_US; }
        drain(run, bucket);
        if (r->range_mm == MARKER && r->x_mm != 1) in_sweep = 0;
        if ((i & 15u) == 15u) YIELD();
    }
}

void slam_bench_run(int reps, slam_bench_result_t *out) {
    if (reps < 1) reps = 1;
    memset(out, 0, sizeof *out);
    out->magic = SLAM_BENCH_MAGIC;
    out->version = 1;
    out->reps = (uint32_t)reps;
    out->atomic = ATOMIC;
    out->records = (uint32_t)NREC;
#ifdef SLAM_BENCH_ESP
    esp_pm_lock_handle_t lock = NULL;
#if CONFIG_PM_ENABLE
    if (esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "slam_bench", &lock) == ESP_OK) esp_pm_lock_acquire(lock);   // hold the maximum frequency
#endif
    out->cpu_hz = (uint32_t)esp_clk_cpu_freq();
    out->core = (uint32_t)xPortGetCoreID();
    out->heap_largest_before = (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    out->stack_hwm_before = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
#else
    out->cpu_hz = 1000000000u;                         // the host "cycles" are nanoseconds
#endif
    ntbuf = tdropped = 0;
    measure_overhead();
    out->overhead_cycles = overhead;
    run_t run;
    for (int i = 0; i < reps; i++) replay(&run);
    out->step_calls = run.calls * (uint32_t)reps;
    out->add_max_cycles = run.add_max;
    for (int i = 0; i < SLAM_BENCH_SWEEPS; i++) out->sweep_cycles[i] = run.bucket[i];
    out->drive_cycles = run.bucket[SLAM_BENCH_SWEEPS];
    out->total_cycles = run.total;
    out->steps_recorded = ntbuf;
    out->timing_dropped = tdropped;
    slam_stats_t st;
    slam_stats(&st);
    out->ring_overflow = (uint32_t)st.overflow; out->ring_dropped = (uint32_t)st.dropped; out->ring_full = (uint32_t)st.full;
    out->sweeps = (uint32_t)st.sweeps; out->closures = (uint32_t)st.closures; out->rejected = (uint32_t)st.rejected;
    out->merged = (uint32_t)st.merged; out->lines = (uint32_t)st.lines; out->fwd_updates = (uint32_t)st.fwd_updates;
    slam_get_pose(&out->x, &out->y, &out->yaw);
    slam_wall_t w[SLAM_MAX_LINES];
    int n = slam_get_walls(w, SLAM_MAX_LINES, 1);
    out->walls = (uint32_t)n;
    uint32_t h = 2166136261u;
    for (int i = 0; i < n; i++) {
        h = fnv(h, (int32_t)lrintf(w[i].x0 * 1000.0f)); h = fnv(h, (int32_t)lrintf(w[i].y0 * 1000.0f));
        h = fnv(h, (int32_t)lrintf(w[i].x1 * 1000.0f)); h = fnv(h, (int32_t)lrintf(w[i].y1 * 1000.0f));
        h = fnv(h, w[i].k); h = fnv(h, w[i].obs);
        if (i < SLAM_BENCH_WALLS) out->wall[i] = w[i];
    }
    out->digest = h;
    compute_stats(out);
#ifdef SLAM_BENCH_ESP
    out->heap_largest_after = (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    out->stack_hwm_after = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
    if (lock) { esp_pm_lock_release(lock); esp_pm_lock_delete(lock); }
#endif
    out->done = 1;
}
