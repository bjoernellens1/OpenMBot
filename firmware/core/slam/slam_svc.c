// Worker side of the SLAM test release, see slam_svc.h.
#include "slam_svc.h"
#include <math.h>
#include <stddef.h>
#include <stdatomic.h>
#include <string.h>
#include "slam.h"

#ifndef SLAM_SVC_PUBLISH_US
#define SLAM_SVC_PUBLISH_US 250000          // idle publish period (state 2 Hz needs a fresh snapshot at least this often)
#endif
#ifndef SLAM_SVC_MIN_PUBLISH_US
#define SLAM_SVC_MIN_PUBLISH_US 50000       // fastest republish after a control change or sweep result
#endif
#define PUBLISH_US SLAM_SVC_PUBLISH_US
#define MIN_PUBLISH_US SLAM_SVC_MIN_PUBLISH_US
#define POP_PER_ITER 4
#define SWEEP_SAMPLE_CAP (SLAM_MAX_SAMPLES - 8)

enum { SNAPSHOT_SLOTS = 3, NO_SLOT = SNAPSHOT_SLOTS };
static SLAM_BSS slam_snap_t buf[SNAPSHOT_SLOTS];
static atomic_uint cur, reading, nsnap;

// Worker-private state.
static slam_snap_wall_t prev[SLAM_SVC_MAX_WALLS];
static int nprev;
static uint16_t gen, cycle;
static int sweep_active, auto_end, dirty;
static int sweep_samples;
static uint64_t last_enqueued_us, last_pub_us, win_start_us;
static uint32_t win_busy_us, cpu_us_per_s;
static uint32_t last_sweeps;
static int64_t ring_full_until_us;
static int was_enabled;

void slam_svc_init(void) {
    slam_init();
    atomic_store(&cur, NO_SLOT); atomic_store(&reading, NO_SLOT); atomic_store(&nsnap, 0);
    nprev = 0; gen = 1; cycle = 0;
    sweep_active = auto_end = 0; dirty = 1; sweep_samples = 0;
    last_enqueued_us = last_pub_us = win_start_us = 0; win_busy_us = cpu_us_per_s = 0; last_sweeps = 0; ring_full_until_us = 0; was_enabled = 0;
}

static void apply(const slam_feed_rec_t *r) {
    switch (r->type) {
    case SLAM_FREC_SONAR: {
        slam_add_odometry((uint32_t)r->t_us, r->x, r->y, r->z, r->q, 0);
        slam_add_sonar((uint32_t)r->t_us, r->range_m);
        last_enqueued_us = r->t_us;
        if (sweep_active && ++sweep_samples >= SWEEP_SAMPLE_CAP) {   // the pipeline buffer is full: close the sweep, tell the operator
            slam_sweep_end(); sweep_active = 0; auto_end = 1; dirty = 1;
        }
        break;
    }
    case SLAM_FREC_BEGIN:
        slam_sweep_begin(); sweep_active = 1; auto_end = 0; sweep_samples = 0; dirty = 1;
        break;
    case SLAM_FREC_END:
        if (sweep_active) slam_sweep_end();                          // after an automatic end the operator's END only clears the flag
        sweep_active = 0; dirty = 1;
        break;
    case SLAM_FREC_IMPACT: {
        const float xyz[3] = {r->x, r->y, r->z};
        const float nxy[2] = {r->q[0], r->q[1]};
        slam_add_impact((uint32_t)r->t_us, r->impact_action, r->bumper_zone, r->height_band, r->range_m, xyz, nxy);
        dirty = 1;
        break;
    }
    default:                                                         // SLAM_FREC_RESET: a new map generation
        slam_init();
        gen = r->gen; nprev = 0; cycle++; sweep_active = auto_end = 0; sweep_samples = 0; last_sweeps = 0;
        last_enqueued_us = 0; dirty = 1;
        break;
    }
}

static float wall_offset(const slam_wall_t *w) {
    float a = (float)w->k * 1.5707963267948966f;
    return w->x0 * cosf(a) + w->y0 * sinf(a);
}

static void publish(int64_t now_us, uint16_t stack_free_bytes) {
    const unsigned current = atomic_load(&cur), held = atomic_load(&reading);
    unsigned i = 0;
    while (i == current || i == held) ++i;
    slam_snap_t *s = &buf[i];
    memset(s, 0, offsetof(slam_snap_t, wall));
    s->serial = atomic_load_explicit(&nsnap, memory_order_relaxed) + 1u;
    s->time_us = (uint64_t)now_us;
    uint32_t processed_us;
    const int pose_valid = slam_pose_stamp(&processed_us);
    if (pose_valid) s->pose_time_us = last_enqueued_us - (uint32_t)((uint32_t)last_enqueued_us - processed_us);
    slam_get_pose(&s->x, &s->y, &s->yaw);
    slam_get_cov(&s->cov_x, &s->cov_y, &s->cov_yaw);
    slam_calibration(&s->wheel_scale, &s->gyro_bias);
    slam_stats_t st;
    slam_stats(&st);
    s->cpu_us_per_s = cpu_us_per_s; s->sweeps = (uint32_t)st.sweeps; s->closures = (uint32_t)st.closures; s->rejected = (uint32_t)st.rejected;
    s->ring_drops = slam_feed_drops(); s->bracket_rejects = slam_feed_bracket_rejects();
    s->map_generation = gen; s->stack_free_bytes = stack_free_bytes; s->frame_id = SLAM_FRAME_ID;
    slam_turn_t turn;
    s->flags = (uint8_t)((slam_ctl_enabled() ? SLAM_FLAG_ENABLED : 0) | (sweep_active ? SLAM_FLAG_SWEEP : 0)
        | (slam_sweep_request(&turn) ? SLAM_FLAG_WANTED : 0) | (pose_valid ? SLAM_FLAG_POSE : 0)
        | (now_us < ring_full_until_us ? SLAM_FLAG_RING_FULL : 0) | (auto_end ? SLAM_FLAG_AUTO_END : 0));
    slam_wall_t w[SLAM_SVC_MAX_WALLS];
    int n = slam_get_walls(w, SLAM_SVC_MAX_WALLS, 1);
    for (int j = 0; j < n; j++) {
        slam_snap_wall_t *o = &s->wall[j];
        o->x0 = w[j].x0; o->y0 = w[j].y0; o->x1 = w[j].x1; o->y1 = w[j].y1; o->k = (uint8_t)w[j].k;
        o->obs = (uint16_t)(w[j].obs > 65535 ? 65535 : w[j].obs);
        o->last_obs_us = (uint64_t)now_us;                           // new wall: created now
        float off = wall_offset(&w[j]);
        for (int m = 0; m < nprev; m++) {
            if (prev[m].k != o->k) continue;
            slam_wall_t pw = {prev[m].x0, prev[m].y0, 0, 0, prev[m].k, 0};
            if (fabsf(wall_offset(&pw) - off) > 0.05f) continue;
            o->last_obs_us = o->obs > prev[m].obs ? (uint64_t)now_us : prev[m].last_obs_us;
            break;
        }
    }
    s->walls = (uint16_t)n;
    s->serial_tail = s->serial;
    cycle++;                                                       // every snapshot is its own cycle: a cycle number never recurs with other contents (empty maps too)
    s->wall_cycle = cycle;
    memcpy(prev, s->wall, (size_t)n * sizeof prev[0]);
    nprev = n;
    atomic_store(&cur, i);                   // publish the copy with release ordering
    atomic_fetch_add_explicit(&nsnap, 1u, memory_order_relaxed);
    last_pub_us = (uint64_t)now_us; dirty = 0;
}

int slam_svc_iter(int64_t now_us, uint32_t busy_us, uint16_t stack_free_bytes) {
    if (win_start_us == 0) win_start_us = (uint64_t)now_us;
    win_busy_us += busy_us;
    if ((uint64_t)now_us - win_start_us >= 1000000u) { cpu_us_per_s = win_busy_us; win_busy_us = 0; win_start_us = (uint64_t)now_us; dirty = 1; }
    int more = 0;
    int enabled = slam_ctl_enabled();
    if (enabled != was_enabled) { was_enabled = enabled; dirty = 1; }
    slam_feed_rec_t r;
    if (!enabled) {
        while (slam_feed_pop(&r)) {}                                 // nothing is processed while disabled; the map stays frozen
    } else {
        if (slam_feed_pending() >= SLAM_FEED_RING - SLAM_FEED_RESERVE) ring_full_until_us = now_us + 1000000;
        if (slam_phase() == 0)                                       // feed the pipeline only while it is idle: its own ring never fills
            for (int i = 0; i < POP_PER_ITER && slam_feed_pop(&r); i++) apply(&r);
        more = slam_step() || slam_feed_pending() > 0;
        slam_stats_t st;
        slam_stats(&st);
        if ((uint32_t)st.sweeps != last_sweeps) { last_sweeps = (uint32_t)st.sweeps; dirty = 1; }
    }
    if ((dirty && (uint64_t)now_us - last_pub_us >= MIN_PUBLISH_US) || (uint64_t)now_us - last_pub_us >= PUBLISH_US) publish(now_us, stack_free_bytes);
    return more;
}

int slam_svc_read(slam_snap_t *out) {
    for (int tries = 0; tries < 3; tries++) {
        const unsigned i = atomic_load(&cur);
        if (i == NO_SLOT) return 0;
        atomic_store(&reading, i);
        // If publication advanced before we pinned the slot, retry without reading it.
        const int pinned = atomic_load(&cur) == i;
        if (pinned) memcpy(out, &buf[i], sizeof *out);
        atomic_store(&reading, NO_SLOT);
        if (pinned) return 1;
    }
    return 0;                                                       // telemetry skips a contended tick

}

uint32_t slam_svc_snapshots(void) { return atomic_load_explicit(&nsnap, memory_order_relaxed); }
