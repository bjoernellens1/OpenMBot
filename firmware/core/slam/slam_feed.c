// Producer / control side of the SLAM test release, see slam_feed.h. Compiled for the host tests and (OPENMBOT_SLAM=1) into the firmware.
#include "slam_feed.h"
#include <math.h>
#include <stdatomic.h>
#include <string.h>
#include "slam.h"                                                   // SLAM_BSS

#define TRACK 8
#define PENDING 4
#define MASK (SLAM_FEED_RING - 1u)

typedef struct { int64_t t; float x, y, z, q[4]; } pose_t;
typedef struct { int64_t t; float range; } pend_t;

// Control words: written by the command task (and ctl_gen also by the producer for an automatic reset), read by the producer.
static atomic_int ctl_enabled, ctl_want_sweep;
static atomic_uint ctl_gen;
// Ordered command mailbox (single writer: the command task, single reader: the producer): resets and sweep markers stay in the order requested.
#define CTLQ 8u
static uint8_t ctl_q[CTLQ];
static atomic_uint ctl_qh, ctl_qt;

// Ring: head is written only by the producer, tail only by the consumer.
static SLAM_BSS slam_feed_rec_t ring[SLAM_FEED_RING];
static atomic_uint head, tail;
static atomic_uint n_drops, n_bracket, n_auto;

// Producer-private state.
static pose_t track[TRACK];
static unsigned n_track, track_pos;                                  // n_track valid entries, newest at (track_pos - 1)
static pend_t pend[PENDING];
static unsigned n_pend;
static int was_enabled;
static int64_t last_pose_t;

static int ctl_post(int action) {                                     // command side: queue one ordered request, 0 = mailbox full
    unsigned h = atomic_load_explicit(&ctl_qh, memory_order_relaxed);
    if (h - atomic_load_explicit(&ctl_qt, memory_order_acquire) >= CTLQ) return 0;
    ctl_q[h % CTLQ] = (uint8_t)action;
    if (action == SLAM_ACT_ENABLE || action == SLAM_ACT_RESET) {
        atomic_store(&ctl_want_sweep, 0);
        atomic_fetch_add(&ctl_gen, 1u);
    }
    atomic_store_explicit(&ctl_qh, h + 1u, memory_order_release);
    return 1;
}

uint16_t slam_ctl_generation(void) { return (uint16_t)(atomic_load_explicit(&ctl_gen, memory_order_acquire) % 65535u + 1u); }
int slam_ctl_enabled(void) { return atomic_load_explicit(&ctl_enabled, memory_order_acquire); }

int slam_ctl_request(int action, unsigned guard) {
    int enabled = atomic_load_explicit(&ctl_enabled, memory_order_acquire);
    switch (action) {
    case SLAM_ACT_ENABLE:
        if (enabled) return SLAM_CTL_DUPLICATE;
        if (!ctl_post(action)) return SLAM_CTL_BUSY;
        atomic_store_explicit(&ctl_enabled, 1, memory_order_release);
        return SLAM_CTL_OK;
    case SLAM_ACT_DISABLE:
        if (!enabled) return SLAM_CTL_DUPLICATE;
        atomic_store(&ctl_want_sweep, 0);
        atomic_store_explicit(&ctl_enabled, 0, memory_order_release);
        return SLAM_CTL_OK;
    case SLAM_ACT_RESET:
        if (!enabled) return SLAM_CTL_NOT_ENABLED;
        if (!ctl_post(action)) return SLAM_CTL_BUSY;
        return SLAM_CTL_OK;
    case SLAM_ACT_SWEEP_BEGIN:
    case SLAM_ACT_SWEEP_END:
        if (!enabled) return SLAM_CTL_NOT_ENABLED;
        if (guard != 0 && guard != slam_ctl_generation()) return SLAM_CTL_GENERATION;
        if (action == SLAM_ACT_SWEEP_BEGIN) {
            if (atomic_load(&ctl_want_sweep)) return SLAM_CTL_DUPLICATE;
            if (!ctl_post(action)) return SLAM_CTL_BUSY;
            atomic_store(&ctl_want_sweep, 1);
        } else {
            if (!atomic_load(&ctl_want_sweep)) return SLAM_CTL_DUPLICATE;
            if (!ctl_post(action)) return SLAM_CTL_BUSY;
            atomic_store(&ctl_want_sweep, 0);
        }
        return SLAM_CTL_OK;
    default:
        return SLAM_CTL_BAD_PARAMS;
    }
}

void slam_feed_init(void) {
    atomic_store(&ctl_enabled, 0); atomic_store(&ctl_want_sweep, 0);
    atomic_store(&ctl_gen, 0); atomic_store(&ctl_qh, 0); atomic_store(&ctl_qt, 0);
    atomic_store(&head, 0); atomic_store(&tail, 0);
    atomic_store(&n_drops, 0); atomic_store(&n_bracket, 0); atomic_store(&n_auto, 0);
    n_track = track_pos = n_pend = 0;
    was_enabled = 0;
    last_pose_t = 0;
}

// -- ring --------------------------------------------------------------------------------------------------------------------------
static void push(const slam_feed_rec_t *r, int control) {
    unsigned h = atomic_load_explicit(&head, memory_order_relaxed);
    unsigned t = atomic_load_explicit(&tail, memory_order_acquire);
    unsigned used = h - t, limit = control ? SLAM_FEED_RING : SLAM_FEED_RING - SLAM_FEED_RESERVE;
    if (used >= limit) {                                             // drop-new: the record the worker may be reading is never touched
        atomic_fetch_add_explicit(&n_drops, 1u, memory_order_relaxed);
        return;
    }
    ring[h & MASK] = *r;
    atomic_store_explicit(&head, h + 1u, memory_order_release);
}

int slam_feed_pop(slam_feed_rec_t *out) {
    unsigned t = atomic_load_explicit(&tail, memory_order_relaxed);
    unsigned h = atomic_load_explicit(&head, memory_order_acquire);
    if (t == h) return 0;
    *out = ring[t & MASK];
    atomic_store_explicit(&tail, t + 1u, memory_order_release);
    return 1;
}

uint32_t slam_feed_drops(void) { return atomic_load_explicit(&n_drops, memory_order_relaxed); }
uint32_t slam_feed_bracket_rejects(void) { return atomic_load_explicit(&n_bracket, memory_order_relaxed); }
uint32_t slam_feed_session_resets(void) { return atomic_load_explicit(&n_auto, memory_order_relaxed); }
uint32_t slam_feed_pending(void) { return atomic_load_explicit(&head, memory_order_acquire) - atomic_load_explicit(&tail, memory_order_acquire); }

// -- control -> ordered records ------------------------------------------------------------------------------------------------------
static void clear_pairing(void) { n_track = track_pos = n_pend = 0; last_pose_t = 0; }

static void reset_record(void) {
    clear_pairing();
    slam_feed_rec_t r;
    memset(&r, 0, sizeof r);
    r.type = SLAM_FREC_RESET; r.gen = slam_ctl_generation();
    push(&r, 1);
}

// Returns 1 when the producer may feed samples. Applies the queued requests in the order they were made.
static int sync_control(void) {
    int enabled = atomic_load_explicit(&ctl_enabled, memory_order_acquire);
    if (!enabled) {
        if (was_enabled) clear_pairing();
        was_enabled = 0;
        return 0;
    }
    was_enabled = 1;
    for (int guard = 0; guard < (int)CTLQ; guard++) {
        unsigned t = atomic_load_explicit(&ctl_qt, memory_order_relaxed);
        if (t == atomic_load_explicit(&ctl_qh, memory_order_acquire)) break;
        int action = ctl_q[t % CTLQ];
        if ((action == SLAM_ACT_SWEEP_BEGIN || action == SLAM_ACT_SWEEP_END) && n_pend != 0) break;   // a marker never overtakes an older sonar sample
        if (slam_feed_pending() >= SLAM_FEED_RING) return 0;           // leave the accepted request queued until it can enter the ring
        atomic_store_explicit(&ctl_qt, t + 1u, memory_order_release);
        if (action == SLAM_ACT_ENABLE || action == SLAM_ACT_RESET) {
            reset_record();
        } else {
            slam_feed_rec_t r;
            memset(&r, 0, sizeof r);
            r.type = action == SLAM_ACT_SWEEP_BEGIN ? SLAM_FREC_BEGIN : SLAM_FREC_END;
            push(&r, 1);
        }
    }
    return 1;
}

// -- pairing -----------------------------------------------------------------------------------------------------------------------
static const pose_t *at(unsigned back) { return &track[(track_pos + TRACK - 1u - back) % TRACK]; }   // back = 0: newest

static void emit(int64_t ts, float range, const pose_t *a, const pose_t *b) {
    float u = b->t > a->t ? (float)(ts - a->t) / (float)(b->t - a->t) : 0.0f;
    float dot = a->q[0] * b->q[0] + a->q[1] * b->q[1] + a->q[2] * b->q[2] + a->q[3] * b->q[3];
    float sgn = dot < 0.0f ? -1.0f : 1.0f, n2 = 0.0f;
    slam_feed_rec_t r;
    memset(&r, 0, sizeof r);
    r.type = SLAM_FREC_SONAR; r.t_us = (uint64_t)ts; r.range_m = range;
    r.x = a->x + u * (b->x - a->x); r.y = a->y + u * (b->y - a->y); r.z = a->z + u * (b->z - a->z);
    for (int i = 0; i < 4; i++) { r.q[i] = a->q[i] + u * (sgn * b->q[i] - a->q[i]); n2 += r.q[i] * r.q[i]; }
    float inv = n2 > 1e-12f ? 1.0f / sqrtf(n2) : 1.0f;
    for (int i = 0; i < 4; i++) r.q[i] *= inv;
    push(&r, 0);
}

// Pairs one sample with the poses around ts. Returns 1 = done (emitted or rejected), 0 = wait for a later pose.
static int resolve(int64_t ts, float range) {
    if (n_track == 0) return 0;
    const pose_t *newest = at(0);
    if (ts > newest->t) {
        if (ts - newest->t > SLAM_FEED_BRACKET_US) { atomic_fetch_add_explicit(&n_bracket, 1u, memory_order_relaxed); return 1; }
        return 0;
    }
    for (unsigned back = 1; back < n_track; back++) {
        const pose_t *a = at(back);
        if (a->t <= ts) {
            const pose_t *b = at(back - 1u);
            if (b->t - a->t > SLAM_FEED_BRACKET_US) break;
            emit(ts, range, a, b);
            return 1;
        }
    }
    if (n_track >= 1 && at(0)->t == ts) { emit(ts, range, at(0), at(0)); return 1; }
    atomic_fetch_add_explicit(&n_bracket, 1u, memory_order_relaxed);   // older than every stored pose or across a gap
    return 1;
}

static void settle_pending(void) {
    unsigned keep = 0;
    for (unsigned i = 0; i < n_pend; i++)
        if (!resolve(pend[i].t, pend[i].range)) pend[keep++] = pend[i];
    n_pend = keep;
}

void slam_feed_pose(int64_t t_us, float x, float y, float z, const float q[4]) {
    if (!sync_control()) return;
    if (last_pose_t != 0 && (t_us < last_pose_t || t_us - last_pose_t > SLAM_FEED_SESSION_GAP_US)) {
        if (slam_feed_pending() >= SLAM_FEED_RING) return;             // retry the reset with the next pose
        atomic_fetch_add(&ctl_gen, 1u);                              // estimator reset, sleep or wake: the old map does not continue
        atomic_fetch_add_explicit(&n_auto, 1u, memory_order_relaxed);
        reset_record();
    }
    if (t_us == last_pose_t) return;
    pose_t *p = &track[track_pos];
    p->t = t_us; p->x = x; p->y = y; p->z = z;
    for (int i = 0; i < 4; i++) p->q[i] = q[i];
    track_pos = (track_pos + 1u) % TRACK;
    if (n_track < TRACK) n_track++;
    last_pose_t = t_us;
    settle_pending();
}

void slam_feed_sonar(int64_t t_us, float range_m) {
    if (!sync_control()) return;
    if (resolve(t_us, range_m)) return;
    if (n_pend == PENDING) {                                         // overflow: the oldest waits no longer
        atomic_fetch_add_explicit(&n_bracket, 1u, memory_order_relaxed);
        for (unsigned i = 1; i < PENDING; i++) pend[i - 1u] = pend[i];
        n_pend--;
    }
    pend[n_pend].t = t_us; pend[n_pend].range = range_m; n_pend++;
}

void slam_feed_impact(int64_t t_us, uint8_t impact_action, uint8_t bumper_zone, uint8_t height_band,
                      float confidence, const float contact_xyz_m[3], const float normal_xy[2]) {
    if (!sync_control()) return;
    if (impact_action != (uint8_t)SLAM_IMPACT_INFLATE_ONLY && impact_action != (uint8_t)SLAM_IMPACT_ADD_OBSTACLE) return;
    if (!isfinite(confidence) || confidence < 0.0f || confidence > 1.0f) return;
    float cx = 0.0f, cy = 0.0f, cz = 0.0f, nx = 1.0f, ny = 0.0f;
    if (contact_xyz_m != NULL) {
        if (!isfinite(contact_xyz_m[0]) || !isfinite(contact_xyz_m[1]) || !isfinite(contact_xyz_m[2])) return;
        cx = contact_xyz_m[0]; cy = contact_xyz_m[1]; cz = contact_xyz_m[2];
    }
    if (normal_xy != NULL) {
        if (!isfinite(normal_xy[0]) || !isfinite(normal_xy[1])) return;
        nx = normal_xy[0]; ny = normal_xy[1];
    }
    slam_feed_rec_t r;
    memset(&r, 0, sizeof r);
    r.type = (uint8_t)SLAM_FREC_IMPACT;
    r.t_us = (uint64_t)t_us;
    r.x = cx; r.y = cy; r.z = cz;
    r.q[0] = nx; r.q[1] = ny;
    r.range_m = confidence;
    r.impact_action = impact_action;
    r.bumper_zone = bumper_zone;
    r.height_band = height_band;
    push(&r, 0);
}
