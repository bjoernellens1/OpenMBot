// C port of openmbot/slam_lines.py LineSlam (sweep assembly, extract_walls, data association, duplicate merge, sweep scheduler).
// float32, static memory, math.h + string.h only, no recursion; every loop is bounded by a compile-time maximum.
#include "slam.h"
#include "mbot2_sonar_geometry.h"
#include "../sonar_filter_fp32.h"
#include <math.h>
#include <string.h>
#include "slam_attr.h"

#define POSE SLAM_POSE
#define S SLAM_MAX_N
#define NL SLAM_MAX_LINES
#define PI_F 3.14159265358979f
#define HP 1.5707963267948966f
#define D2R(a) ((a) * 0.017453292519943295f)
#define HALF D2R(15.0f)
#define SPARSE_SWEEP_STEP D2R(3.5f)
#ifndef SLAM_SONAR_FORWARD_M
#define SLAM_SONAR_FORWARD_M MBOT2_SONAR_FORWARD_M
#endif
#ifndef SLAM_SONAR_HEIGHT_M
#define SLAM_SONAR_HEIGHT_M MBOT2_SONAR_HEIGHT_M
#endif
#define MAX_STARTS 72
#define MAX_CAND 72
#define MAX_WALLS 16
#define MAX_BINS 256
#define STEP_BUDGET 256            // sample visits per slam_step in the fit / assembly phases
#define RECS_PER_STEP 4            // sonar records consumed per slam_step while idle
#define NBITS ((SLAM_MAX_SAMPLES + 31) / 32)

enum { PH_IDLE, PH_ASM, PH_STARTS, PH_FIT, PH_SELECT, PH_FRAME, PH_HEAD, PH_INTEG, PH_MERGE };
enum { REC_SONAR, REC_BEGIN, REC_END, REC_IMPACT };
enum { R_SKIP, R_REJECT, R_NEW, R_FULL, R_OK, R_REVISIT };

typedef struct {
    uint32_t t_us;
    float x, y, z, q[4], range;
    uint8_t type, jolt, impact_action, bumper_zone, height_band;
} rec_t;
typedef struct { float a0, d0, tol; } start_t;                           // tol 0 = none
typedef struct { float al, d, va, vd; int n; uint32_t bits[NBITS]; } cand_t;
typedef struct { float al, d, va, vd, t0, t1; int n; uint8_t edge; } wall_t;

static SLAM_BSS struct {
    float x[S], P[S * S];
    slam_noise_t q;
    int n, frame_set, odo_ok, z0_set, sweeping, joint;
    signed char k[NL];
    float ext[NL][2], last_path[NL];
    int obs[NL];
    float path, z0, theta0;
    float ox, oy, yaw, yaw_rel;                                            // last processed odometry: position, wrapped yaw, yaw since start
    uint32_t t_us;
    // latest odometry (producer side)
    int lo_ok, lo_jolt;
    uint32_t lo_t;
    float lo_x, lo_y, lo_z, lo_q[4];
    // ring
    rec_t ring[SLAM_RING];
    unsigned head, tail;
    int begin_pending;
    // sweep buffer
    int nsw;
    float sweep_step, previous_sweep_yaw;
    uint32_t sw_t0;
    float sw_yaw0;
    // planner
    float travelled, pl_x, pl_y;
    int pl_ok, req;
    // extraction state machine
    int ph, xs, si, nst, ncand, nwall, cur, nr, rf, revisits;
    float al, d, va, vd, pose_before[3];
    int hd_n, hd_cur, ord[MAX_CAND];
    float hd_med, hd_ry[MAX_WALLS];
    int hd_idx[MAX_WALLS];
    // virtual bumper 6D impact tactile map & jolt gate (all in SLAM_BSS / PSRAM)
    slam_tactile_obs_t tactile[SLAM_MAX_TACTILE];
    int ntactile;
    uint32_t imp_static, imp_ext, imp_ign, last_impact_us, jolt_until_us;
    int has_last_impact, jolt_active;
    // causal sonar FP32 outlier / floor-echo / multipath filter state (in SLAM_BSS)
    float fwd_hist[2];
    uint32_t fwd_hist_us[2];
    float fwd_last_pitch, fwd_last_yaw, fwd_last_ox, fwd_last_oy;
    int fwd_hist_n;
    slam_stats_t st;
} G;

static SLAM_BSS float sw_t[SLAM_MAX_SAMPLES], sw_ox[SLAM_MAX_SAMPLES], sw_oy[SLAM_MAX_SAMPLES], sw_yaw[SLAM_MAX_SAMPLES],
    sw_r[SLAM_MAX_SAMPLES], sw_cp[SLAM_MAX_SAMPLES];                       // raw samples; assembled in place: sw_t = beta, sw_ox/sw_oy = px/py
static SLAM_BSS float cb[SLAM_MAX_SAMPLES], cr[SLAM_MAX_SAMPLES], cx[SLAM_MAX_SAMPLES], cy[SLAM_MAX_SAMPLES];   // compacted run for the refit
static SLAM_BSS uint16_t cmap[SLAM_MAX_SAMPLES], cg_id[SLAM_MAX_SAMPLES];
static SLAM_BSS float cg_off[SLAM_MAX_SAMPLES], tmpf[SLAM_MAX_SAMPLES];
static SLAM_BSS uint8_t inl[SLAM_MAX_SAMPLES], inl2[SLAM_MAX_SAMPLES], run[SLAM_MAX_SAMPLES], used[SLAM_MAX_SAMPLES];
static SLAM_BSS start_t starts[MAX_STARTS];
static SLAM_BSS cand_t cand[MAX_CAND];
static SLAM_BSS wall_t walls[MAX_WALLS];
static SLAM_BSS slam_fit_t fit;

#ifdef SLAM_ATTR
static int attr_fit_run(slam_fit_t *f, int budget) { ATTR_IN(A_FITRUN); int r = slam_fit_run(f, budget); ATTR_OUT(); return r; }
#define slam_fit_run attr_fit_run
#endif

static float wrapf(float a) { return a - 2.0f * PI_F * floorf((a + PI_F) / (2.0f * PI_F)); }
static float sigma_range(float r) { return 0.004f + 0.006f * r; }
static float maxf(float a, float b) { return a > b ? a : b; }
static float minf(float a, float b) { return a < b ? a : b; }
static int kof(float v) {                                                    // side index of a bearing in quarter turns; NaN-safe (fmaxf/fminf drop a NaN operand)
    int k = (int)rintf(fminf(1e6f, fmaxf(-1e6f, v))) % 4;
    return k < 0 ? k + 4 : k;
}

static void fsort(float *a, int n) {
    for (int i = 1; i < n; i++) {
        float v = a[i];
        int j = i - 1;
        while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; ATTR_CNT(C_SORT_MOVE, 1); }
        a[j + 1] = v;
    }
}

static float median(float *a, int n) {                                      // like np.median; sorts a
    ATTR_CNT(C_MEDIAN_CALL, 1); ATTR_CNT(C_MEDIAN_ELEMS, n);
    fsort(a, n);
    return (n & 1) ? a[n / 2] : 0.5f * (a[n / 2 - 1] + a[n / 2]);
}

void slam_init(void) {
    memset(&G, 0, sizeof G);
    G.q = (slam_noise_t){0.01f, 0.002f, 0.02f, 0.003f, 0.003f, 3e-4f};
    G.P[2 * S + 2] = D2R(5.0f) * D2R(5.0f);
    G.P[3 * S + 3] = 0.05f * 0.05f;
    G.P[4 * S + 4] = 0.004f * 0.004f;
    G.joint = 1;
    G.travelled = 1.0f;                                                     // a fresh robot sweeps first
}

// -- producer side -------------------------------------------------------------------------------------------------------------
void slam_add_odometry(uint32_t t_us, float x, float y, float z, const float quat[4], int jolt) {
    int ok = fabsf(x) < 1e5f && fabsf(y) < 1e5f && fabsf(z) < 1e5f;       // false for NaN too; a corrupt pose is ignored (the previous one stays)
    for (int i = 0; i < 4; i++) ok = ok && fabsf(quat[i]) < 1e5f;
    if (!ok) { SLAM_LOCK(); G.st.gated++; SLAM_UNLOCK(); return; }
    SLAM_LOCK();
    G.lo_ok = 1; G.lo_t = t_us; G.lo_x = x; G.lo_y = y; G.lo_z = z; G.lo_jolt = jolt;
    for (int i = 0; i < 4; i++) G.lo_q[i] = quat[i];
    SLAM_UNLOCK();
}

static void push(const rec_t *r) {                                          // caller holds the lock
    if (G.head - G.tail >= SLAM_RING) {                                     // full: drop the oldest; a dropped BEGIN must not stay pending
        if (G.ring[G.tail % SLAM_RING].type == REC_BEGIN && G.begin_pending > 0) G.begin_pending--;
        G.tail++; G.st.dropped++;
    }
    G.ring[G.head % SLAM_RING] = *r;
    G.head++;
}

void slam_add_sonar(uint32_t t_us, float range_m) {
    rec_t r;
    memset(&r, 0, sizeof r);
    SLAM_LOCK();
    if (G.lo_ok) {
        r.t_us = t_us; r.x = G.lo_x; r.y = G.lo_y; r.z = G.lo_z; r.jolt = (uint8_t)G.lo_jolt;
        for (int i = 0; i < 4; i++) r.q[i] = G.lo_q[i];
        r.range = range_m; r.type = REC_SONAR;
        push(&r);
    }
    SLAM_UNLOCK();
}

static void push_marker(int type) {
    rec_t r;
    memset(&r, 0, sizeof r);
    r.type = (uint8_t)type;
    SLAM_LOCK();
    if (type == REC_BEGIN) { G.begin_pending++; G.req = 0; }
    push(&r);
    SLAM_UNLOCK();
}

void slam_sweep_begin(void) { push_marker(REC_BEGIN); }
void slam_sweep_end(void) { push_marker(REC_END); }

void slam_add_impact(uint32_t t_us, uint8_t action, uint8_t bumper_zone, uint8_t height_band,
                     float confidence, const float contact_xyz_m[3], const float normal_xy[2]) {
    rec_t r;
    memset(&r, 0, sizeof r);
    r.type = (uint8_t)REC_IMPACT;
    r.t_us = t_us;
    r.impact_action = action;
    r.bumper_zone = bumper_zone;
    r.height_band = height_band;
    r.range = confidence;
    if (contact_xyz_m != NULL) {
        r.x = contact_xyz_m[0]; r.y = contact_xyz_m[1]; r.z = contact_xyz_m[2];
    }
    if (normal_xy != NULL) {
        r.q[0] = normal_xy[0]; r.q[1] = normal_xy[1];
    } else {
        r.q[0] = 1.0f; r.q[1] = 0.0f;
    }
    SLAM_LOCK();
    push(&r);
    SLAM_UNLOCK();
}

int slam_get_tactile_obstacles(slam_tactile_obs_t *out, int max) {
    int n = G.ntactile;
    if (out == NULL || max <= 0) return n;
    if (n > max) n = max;
    for (int i = 0; i < n; i++) out[i] = G.tactile[i];
    return n;
}

void slam_impact_counts(uint32_t *static_obs, uint32_t *external_inflates, uint32_t *ignored) {
    if (static_obs != NULL) *static_obs = G.imp_static;
    if (external_inflates != NULL) *external_inflates = G.imp_ext;
    if (ignored != NULL) *ignored = G.imp_ign;
}

// -- accessors ------------------------------------------------------------------------------------------------------------------
void slam_get_pose(float *x, float *y, float *yaw) { *x = G.x[0]; *y = G.x[1]; *yaw = G.x[2]; }

void slam_spread(float *pos, float *yaw) {
    float a = G.P[0], b = G.P[1], c = G.P[S + 1];
    float m = 0.5f * (a + c), h = 0.5f * (a - c), w = m + sqrtf(h * h + b * b);
    *pos = sqrtf(maxf(w, 0.0f));
    *yaw = sqrtf(maxf(G.P[2 * S + 2], 0.0f));
}

int slam_pose_stamp(uint32_t *t_us) {
    if (!G.odo_ok) return 0;
    *t_us = G.t_us;
    return 1;
}

void slam_get_cov(float *vx, float *vy, float *vyaw) { *vx = G.P[0]; *vy = G.P[S + 1]; *vyaw = G.P[2 * S + 2]; }

void slam_calibration(float *wheel_scale, float *gyro_bias_rps) { *wheel_scale = 1.0f + G.x[3]; *gyro_bias_rps = G.x[4]; }

int slam_get_walls(slam_wall_t *out, int max, int min_obs) {
    int m = 0;
    for (int i = 0; i < G.n && m < max; i++) {
        if (G.obs[i] < min_obs || G.ext[i][1] - G.ext[i][0] < 0.04f) continue;
        float a = (float)G.k[i] * HP, ca = cosf(a), sa = sinf(a), c = G.x[POSE + i];
        slam_wall_t *w = &out[m++];
        w->x0 = c * ca - G.ext[i][0] * sa; w->y0 = c * sa + G.ext[i][0] * ca;
        w->x1 = c * ca - G.ext[i][1] * sa; w->y1 = c * sa + G.ext[i][1] * ca;
        w->k = G.k[i]; w->obs = G.obs[i];
    }
    return m;
}

int slam_lines(float *c, int *k, float *ext, int max) {
    int m = G.n < max ? G.n : max;
    for (int i = 0; i < m; i++) { c[i] = G.x[POSE + i]; k[i] = G.k[i]; ext[2 * i] = G.ext[i][0]; ext[2 * i + 1] = G.ext[i][1]; }
    return m;
}

void slam_stats(slam_stats_t *out) { *out = G.st; out->lines = G.n; }
int slam_phase(void) { return G.ph; }
#ifdef SLAM_ATTR
int slam_attr_state(float *x, float *P) {                                   // full state for the parity runs: x[0..N), P[0..N*N) row-major, N returned
    int N = POSE + G.n;
    for (int i = 0; i < N; i++) {
        x[i] = G.x[i];
        for (int j = 0; j < N; j++) P[i * N + j] = G.P[i * S + j];
    }
    return N;
}
#endif

int slam_sweep_request(slam_turn_t *out) {
    if (!G.req) return 0;
    out->rate_rps = D2R(55.0f); out->angle_rad = 2.0f * PI_F + D2R(6.0f); out->dir = 1;
    return 1;
}

// -- EKF helpers ----------------------------------------------------------------------------------------------------------------
// Squared Mahalanobis distance of innovation y (m) with S = H P[idx,idx] H^T + R (the selection test of _integrate_wall).
static float mahal(const int *idx, int k, int m, const float *H, const float *y, const float *R) {
    float Sm[4];
    ATTR_CNT(C_ASSOC_TEST, 1); ATTR_CNT(C_ASSOC_MAC, m * m * k * k);
    for (int a = 0; a < m; a++)
        for (int b = 0; b < m; b++) {
            float v = R[a * m + b];
            for (int c = 0; c < k; c++)
                for (int e = 0; e < k; e++) v += H[a * k + c] * G.P[idx[c] * S + idx[e]] * H[b * k + e];
            Sm[a * m + b] = v;
        }
    if (m == 1) return (!isfinite(Sm[0]) || Sm[0] <= 1e-12f) ? 1e9f : (y[0] * y[0] / Sm[0]);
    float det = Sm[0] * Sm[3] - Sm[1] * Sm[2];
    if (!isfinite(det) || fabsf(det) <= 1e-12f) return 1e9f;
    float res = (y[0] * (Sm[3] * y[0] - Sm[1] * y[1]) + y[1] * (-Sm[2] * y[0] + Sm[0] * y[1])) / det;
    return isfinite(res) ? res : 1e9f;
}

static float upd(const int *idx, int k, int m, const float *H, const float *y, const float *R, float gate) {
    ATTR_IN(G.ph == PH_IDLE ? A_UPD_IDLE : A_UPD_OTHER);
    float r = slam_update(G.x, G.P, G.n, idx, k, m, H, y, R, gate);
    ATTR_OUT();
    return r;
}

// -- odometry, gates, forward range --------------------------------------------------------------------------------------------
static void odo_predict(uint32_t t_us, float x, float y, float yaw) {
    if (!G.odo_ok) {
        G.odo_ok = 1; G.ox = x; G.oy = y; G.t_us = t_us; G.yaw = yaw; G.yaw_rel = 0.0f;
        return;
    }
    float dyaw = wrapf(yaw - G.yaw), ym = G.yaw + 0.5f * dyaw;
    float fwd = (x - G.ox) * cosf(ym) + (y - G.oy) * sinf(ym);
    uint32_t du = t_us - G.t_us;
    float dt = du < 0x80000000u ? (float)du * 1e-6f : 1e-6f;
    if (dt < 1e-6f) dt = 1e-6f;
    ATTR_IN(A_PREDICT);
    slam_predict(G.x, G.P, G.n, fwd, dyaw, dt, &G.q);
    ATTR_OUT();
    G.path += fabsf(fwd);
    G.ox = x; G.oy = y; G.t_us = t_us; G.yaw = yaw; G.yaw_rel += dyaw;
}

static void forward(float r) {
    ATTR_CNT(C_FWD_CALL, 1);
    float th = G.x[2];
    int k0 = kof(th / HP);
    if (fabsf(wrapf(th - (float)k0 * HP)) > D2R(9.0f) || r < 0.1f) return;
    float a = (float)k0 * HP, ca = cosf(a), sa = sinf(a);
    float sx = G.x[0] + SLAM_SONAR_FORWARD_M * cosf(th), sy = G.x[1] + SLAM_SONAR_FORWARD_M * sinf(th), tau = -sa * sx + ca * sy;
    int bi = -1, si = -1;
    float by = 0.0f, sy2 = 0.0f;
    ATTR_CNT(C_FWD_SCAN, 1); ATTR_CNT(C_FWD_TEST, G.n);
    for (int i = 0; i < G.n; i++) {
        if (G.k[i] != k0 || !(G.ext[i][0] - 0.1f <= tau && tau <= G.ext[i][1] + 0.1f)) continue;
        float y = r - (G.x[POSE + i] - ca * sx - sa * sy);
        if (fabsf(y) < 0.3f && (bi < 0 || fabsf(y) < fabsf(by))) { si = bi; sy2 = by; bi = i; by = y; }
    }
    if (bi < 0 || (si >= 0 && fabsf(sy2) < 0.15f)) return;
    int idx[4] = {0, 1, 2, POSE + bi};
    float H[4] = {-ca, -sa, SLAM_SONAR_FORWARD_M * sinf(th - a), 1.0f}, sg = sigma_range(r), R = sg * sg;
    if (upd(idx, 4, 1, H, &by, &R, 9.0f) >= 0.0f) { ATTR_CNT(C_FWD_UPD, 1); G.st.fwd_updates++; G.last_path[bi] = G.path; }
}

static void quat_ypr(const float *q, float *yaw, float *pitch, float *roll) {
    float w = q[0], x = q[1], y = q[2], z = q[3];
    *yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
    *pitch = asinf(minf(1.0f, maxf(-1.0f, 2.0f * (w * y - z * x))));
    *roll = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
}

static void planner_update(void) {
    if (G.sweeping || G.begin_pending || G.ph != PH_IDLE) return;
    if (G.pl_ok) G.travelled += hypotf(G.ox - G.pl_x, G.oy - G.pl_y);
    G.pl_ok = 1; G.pl_x = G.ox; G.pl_y = G.oy;
    if (G.req) return;
    if (G.travelled >= 1.0f) { G.req = 1; return; }
    if (G.travelled >= 0.3f) {
        float p, h;
        slam_spread(&p, &h);
        if (p > 0.06f || h > D2R(3.0f)) G.req = 1;
    }
}

static void consume_sonar(const rec_t *r) {
    float yaw, pitch, roll;
    ATTR_IN(A_QUAT);
    quat_ypr(r->q, &yaw, &pitch, &roll);
    ATTR_OUT();
    ATTR_IN(A_ODO);
    odo_predict(r->t_us, r->x, r->y, yaw);
    ATTR_OUT();
    ATTR_IN(A_PLANNER);
    planner_update();
    ATTR_OUT();
    if (G.sweeping) {
        // Sample angular spacing before range rejection, so missed echoes do not inflate it.
        const float gap = fabsf(wrapf(yaw - G.previous_sweep_yaw));
        if (gap > 0.0f && gap < D2R(10.0f)) {
            G.sweep_step = G.sweep_step > 0.0f ? 0.9f * G.sweep_step + 0.1f * gap : gap;
        }
        G.previous_sweep_yaw = yaw;
    }
    if (!isfinite(r->range) || r->range < 0.03f || r->range > 4.0f) return;
    if (G.jolt_active) {
        if ((uint32_t)(G.jolt_until_us - r->t_us) < 0x80000000u) { G.st.gated++; return; }
        G.jolt_active = 0;
    }
    if (r->jolt) { G.st.gated++; return; }
    if (!G.z0_set) { G.z0 = r->z; G.z0_set = 1; }
    float low = pitch - D2R(0.5f);
    if (low < 0.0f && r->range * sinf(-low) >= SLAM_SONAR_HEIGHT_M - 0.01f) { G.st.floor_rejects++; return; }
    if (fabsf(roll) > D2R(3.0f) || fabsf(pitch) > D2R(3.0f) || fabsf(r->z - G.z0) > 0.05f) { G.st.gated++; return; }
    float cp = cosf(pitch);
    if (G.sweeping) {
        if (G.nsw >= SLAM_MAX_SAMPLES) { G.st.overflow++; return; }
        int i = G.nsw++;
        ATTR_CNT(C_SWSAMPLE, 1);
        sw_t[i] = (float)(uint32_t)(r->t_us - G.sw_t0) * 1e-6f; sw_ox[i] = G.ox; sw_oy[i] = G.oy; sw_yaw[i] = G.yaw_rel - G.sw_yaw0;
        sw_r[i] = r->range * cp; sw_cp[i] = cp;
    } else if (G.n) {
        float rc = r->range * cp;
        /* Distilled C99 FP32 sonar confidence filter (sonar_filter_fp32.h, 97p / 388 B .rodata):
         * rejects hard-brake floor echoes, oblique specular multipath spikes, and isolated glitches
         * while preserving clean forward wall updates and real doorway/jamb step transitions. */
        int spike = 0;
        if (G.fwd_hist_n >= 2
            && (uint32_t)(r->t_us - G.fwd_hist_us[1]) <= 250000u
            && (uint32_t)(G.fwd_hist_us[1] - G.fwd_hist_us[0]) <= 250000u) {
            float dt_s = (float)(uint32_t)(r->t_us - G.fwd_hist_us[1]) * 1e-6f;
            if (dt_s < 0.005f) dt_s = 0.005f;
            float dpitch_rps = (pitch - G.fwd_last_pitch) / dt_s;
            float dyaw_rps = wrapf(yaw - G.fwd_last_yaw) / dt_s;
            float dx = G.ox - G.fwd_last_ox;
            float dy = G.oy - G.fwd_last_oy;
            float v_fwd = (dx * cosf(yaw) + dy * sinf(yaw)) / dt_s;
            float p_valid = sonar_fp32_valid_prob(
                rc, G.fwd_hist[1], G.fwd_hist[0],
                v_fwd, dt_s, pitch, roll, dpitch_rps, dyaw_rps);
            if (p_valid < SONAR_FP32_THRESH) {
                spike = 1;
            }
        }
        if (G.fwd_hist_n == 0) {
            G.fwd_hist[0] = rc; G.fwd_hist_us[0] = r->t_us; G.fwd_hist_n = 1;
        } else {
            G.fwd_hist[0] = (G.fwd_hist_n == 1) ? G.fwd_hist[0] : G.fwd_hist[1];
            G.fwd_hist_us[0] = (G.fwd_hist_n == 1) ? G.fwd_hist_us[0] : G.fwd_hist_us[1];
            G.fwd_hist[1] = rc; G.fwd_hist_us[1] = r->t_us; G.fwd_hist_n = 2;
        }
        G.fwd_last_pitch = pitch;
        G.fwd_last_yaw = yaw;
        G.fwd_last_ox = G.ox;
        G.fwd_last_oy = G.oy;
        if (!spike) {
            ATTR_IN(A_FORWARD);
            forward(rc);
            ATTR_OUT();
        } else {
            G.st.gated++;
        }
    }
}

static void consume_impact(const rec_t *r) {
    /* Fail-closed validation on confidence, action, and finite geometry. */
    if (!isfinite(r->range) || r->range < 0.50f || r->range > 1.0f
        || !isfinite(r->x) || !isfinite(r->y) || !isfinite(r->z)
        || !isfinite(r->q[0]) || !isfinite(r->q[1])
        || (r->impact_action != (uint8_t)SLAM_IMPACT_INFLATE_ONLY
            && r->impact_action != (uint8_t)SLAM_IMPACT_ADD_OBSTACLE)) {
        G.imp_ign++;
        return;
    }
    /* 350 ms refractory guard prevents duplicate processing of one physical collision. */
    if (G.has_last_impact && (uint32_t)(r->t_us - G.last_impact_us) < 350000u) {
        G.imp_ign++;
        return;
    }
    G.last_impact_us = r->t_us;
    G.has_last_impact = 1;
    G.jolt_until_us = r->t_us + 300000u;
    G.jolt_active = 1;

    const float max_pos_var = 0.16f * 0.16f;
    const float max_yaw_var = 0.35f * 0.35f;

    if (r->impact_action == (uint8_t)SLAM_IMPACT_INFLATE_ONLY) {
        /* External strike / sustained push: inflate pose covariance + request sweep; NEVER stamp a wall. */
        G.P[0] = minf(G.P[0] + 0.07f * 0.07f, max_pos_var);
        G.P[S + 1] = minf(G.P[S + 1] + 0.07f * 0.07f, max_pos_var);
        G.P[2 * S + 2] = minf(G.P[2 * S + 2] + 0.14f * 0.14f, max_yaw_var);
        if (!G.sweeping && !G.begin_pending) G.req = 1;
        G.imp_ext++;
        return;
    }

    /* Static obstacle hit: mild covariance inflation + world-frame deduplicated tactile obstacle. */
    G.P[0] = minf(G.P[0] + 0.035f * 0.035f, max_pos_var);
    G.P[S + 1] = minf(G.P[S + 1] + 0.035f * 0.035f, max_pos_var);
    G.P[2 * S + 2] = minf(G.P[2 * S + 2] + 0.06f * 0.06f, max_yaw_var);

    float cos_y = cosf(G.x[2]), sin_y = sinf(G.x[2]);
    float wx = G.x[0] + cos_y * r->x - sin_y * r->y;
    float wy = G.x[1] + sin_y * r->x + cos_y * r->y;
    float wnx = cos_y * r->q[0] - sin_y * r->q[1];
    float wny = sin_y * r->q[0] + cos_y * r->q[1];
    float nrm = hypotf(wnx, wny);
    if (nrm > 1e-6f) { wnx /= nrm; wny /= nrm; } else { wnx = cos_y; wny = sin_y; }

    int merge_idx = -1;
    float best_d = 0.15f;
    for (int i = 0; i < G.ntactile; i++) {
        float d = hypotf(G.tactile[i].x - wx, G.tactile[i].y - wy);
        if (d < best_d) { best_d = d; merge_idx = i; }
    }
    if (merge_idx >= 0) {
        slam_tactile_obs_t *o = &G.tactile[merge_idx];
        float w_old = (float)o->hits;
        float w_new = w_old + 1.0f;
        o->x = (o->x * w_old + wx) / w_new;
        o->y = (o->y * w_old + wy) / w_new;
        float mx = o->nx * w_old + wnx;
        float my = o->ny * w_old + wny;
        float mn = hypotf(mx, my);
        if (mn > 1e-6f) { o->nx = mx / mn; o->ny = my / mn; }
        if (r->range > o->confidence) o->confidence = r->range;
        if (o->hits < 65535u) o->hits++;
        o->last_t_us = r->t_us;
        o->bumper_zone = r->bumper_zone;
        o->height_band = r->height_band;
    } else {
        int slot;
        if (G.ntactile < SLAM_MAX_TACTILE) {
            slot = G.ntactile++;
        } else {
            slot = 0;
            uint32_t oldest_age = 0u;
            for (int i = 0; i < SLAM_MAX_TACTILE; i++) {
                uint32_t age = (uint32_t)(r->t_us - G.tactile[i].last_t_us);
                if (age >= oldest_age) { oldest_age = age; slot = i; }
            }
        }
        G.tactile[slot] = (slam_tactile_obs_t){
            .x = wx, .y = wy, .nx = wnx, .ny = wny,
            .confidence = r->range, .last_t_us = r->t_us,
            .hits = 1u, .bumper_zone = r->bumper_zone, .height_band = r->height_band,
        };
    }
    G.imp_static++;
}

// -- extraction helpers --------------------------------------------------------------------------------------------------------
static int cnt_mask(const uint8_t *m, int n) { int c = 0; for (int i = 0; i < n; i++) c += m[i] != 0; return c; }

// Inliers forming an unbroken run in bearing around the normal (gaps <= 5 deg). out = mask; returns its size.
static int contiguous(const float *beta, int n, float al, const uint8_t *in, uint8_t *out) {
    int m = 0;
    if (n > SLAM_MAX_SAMPLES) n = SLAM_MAX_SAMPLES;
    if (n < 0) n = 0;
    ATTR_CNT(C_CONTIG_CALL, 1); ATTR_CNT(C_CONTIG_PTS, n);
    for (int i = 0; i < n; i++) if (in[i]) { cg_off[m] = wrapf(beta[i] - al); cg_id[m] = (uint16_t)i; m++; }
    memset(out, 0, (size_t)n);
    if (!m) return 0;
    for (int i = 1; i < m; i++) {                                          // stable insertion sort by offset (nearly sorted: sweep order)
        float v = cg_off[i];
        uint16_t id = cg_id[i];
        int j = i - 1;
        while (j >= 0 && cg_off[j] > v) { cg_off[j + 1] = cg_off[j]; cg_id[j + 1] = cg_id[j]; j--; ATTR_CNT(C_SORT_MOVE, 1); }
        cg_off[j + 1] = v; cg_id[j + 1] = id;
    }
    int c = 0;
    for (int i = 1; i < m; i++) if (fabsf(cg_off[i]) < fabsf(cg_off[c])) c = i;
    int lo = c, hi = c;
    const float gap = G.sweep_step > SPARSE_SWEEP_STEP ? minf(D2R(11.0f), 2.2f * G.sweep_step) : D2R(5.0f);
    while (hi + 1 < m && cg_off[hi + 1] - cg_off[hi] <= gap) hi++;
    while (lo > 0 && cg_off[lo] - cg_off[lo - 1] <= gap) lo--;
    for (int i = lo; i <= hi; i++) out[cg_id[i]] = 1;
    return hi - lo + 1;
}

static void start_add(float a0, float d0, float tol) {
    ATTR_CNT(C_STARTS_ADD, 1);
    if (G.nst < MAX_STARTS) { starts[G.nst].a0 = a0; starts[G.nst].d0 = d0; starts[G.nst].tol = tol; G.nst++; }
}

// Start values: a ring of bearings (no prior) or a Hough vote on D = r cos(offset past the cone edge) around the Manhattan bearings.
static void ph_starts(void) {
    int n = G.nsw;
    if (!G.frame_set) {
        int end = G.cur + 12 < 72 ? G.cur + 12 : 72;
        for (int b = G.cur; b < end; b++) {
            float a0 = D2R(-180.0f + 5.0f * (float)b);
            int m = 0;
            ATTR_CNT(C_STARTS_VISIT, n);
            for (int i = 0; i < n; i++) if (fabsf(wrapf(sw_t[i] - a0)) < D2R(12.0f)) tmpf[m++] = sw_r[i];
            if (m >= 5) start_add(a0, median(tmpf, m), 0.0f);
        }
        G.cur = end;
        if (G.cur < 72) return;
    } else {
        static SLAM_BSS float D[SLAM_MAX_SAMPLES];
        static int16_t cnt[MAX_BINS], sm[MAX_BINS];
        static uint8_t pk[MAX_BINS];
        float a0 = (float)G.cur * HP - G.x[2], ca = cosf(a0), sa = sinf(a0);
        G.cur++;
        int m = 0;
        float dmin = 1e30f, dmax = -1e30f;
        ATTR_CNT(C_STARTS_VISIT, n);
        for (int i = 0; i < n; i++) {
            float e = maxf(fabsf(wrapf(sw_t[i] - a0)) - HALF, 0.0f);
            if (e < D2R(40.0f)) {
                float v = sw_r[i] * cosf(e) + ca * sw_ox[i] + sa * sw_oy[i];
                D[m++] = v; dmin = minf(dmin, v); dmax = maxf(dmax, v);
            }
        }
        ATTR_CNT(C_HOUGH_PTS, m);
        if (m >= 8) {
            float st = dmin - 0.03f;
            float span = ceilf((dmax + 0.06f - st) / 0.03f) - 1.0f;           // bins of the numpy histogram; clamp before the cast (no float->int UB)
            int nb = 2;                                                       // NaN-safe: anything not >= 2 stays 2
            if (span >= 2.0f) nb = span < (float)MAX_BINS ? (int)span : MAX_BINS;
            ATTR_CNT(C_HOUGH_BINS, nb);
            memset(cnt, 0, sizeof cnt); memset(pk, 0, sizeof pk);
            for (int i = 0; i < m; i++) {
                float fb = floorf((D[i] - st) / 0.03f);                       // clamp both sides in float, then cast
                cnt[fb >= 0.0f ? (fb < (float)(nb - 1) ? (int)fb : nb - 1) : 0]++;
            }
            for (int j = 0; j < nb; j++) sm[j] = (int16_t)(cnt[j] + (j + 1 < nb ? cnt[j + 1] : 0) + (j > 0 ? cnt[j - 1] : 0));
            for (int pass = 0; pass < 6; pass++) {
                int j = -1;
                for (int b = 0; b < nb; b++) if (!pk[b] && (j < 0 || sm[b] > sm[j])) j = b;
                if (j < 0 || sm[j] < 8) break;
                pk[j] = 1;
                if ((j > 0 && sm[j - 1] > sm[j]) || (j + 1 < nb && sm[j + 1] > sm[j])) continue;
                float c = st + ((float)j + 0.5f) * 0.03f;
                int q = 0;
                for (int i = 0; i < m; i++) if (fabsf(D[i] - c) < 0.05f) tmpf[q++] = D[i];
                if (q) start_add(a0, median(tmpf, q), D2R(6.0f));
            }
        }
        if (G.cur < 4) return;
    }
    G.ph = G.nst ? PH_FIT : PH_SELECT; G.xs = 0; G.si = 0; G.cur = 0;
}

static void next_start(void) {
    G.si++; G.xs = 0;
    if (G.si >= G.nst) { G.ph = PH_SELECT; G.cur = 0; }
}

static void cand_finish(void) {
    int n = G.nsw;
    uint8_t *in = inl;
    ATTR_CNT(C_CAND_TEST, 1);
    if (cnt_mask(in, n)) { contiguous(sw_t, n, G.al, in, run); memcpy(inl, run, (size_t)n); }
    float ca = cosf(G.al), sa = sinf(G.al), ss = 0.0f;
    int npl = 0, nsh = 0, nin = 0;
    for (int i = 0; i < n; i++) {
        if (!in[i]) continue;
        float D = G.d - ca * sw_ox[i] - sa * sw_oy[i];
        float e = maxf(fabsf(wrapf(sw_t[i] - G.al)) - HALF, 0.0f);
        float res = (sw_r[i] - D / cosf(minf(e, 1.5f))) / sigma_range(sw_r[i]);
        ss += res * res; nin++;
        if (!(e > 0.0f)) npl++;                                            // on the plateau (no shoulder)
        if (e > D2R(3.0f)) nsh++;
    }
    int prior = G.frame_set;
    if (npl < 6 || !(nsh >= (prior ? 4 : 6) || (prior && nin >= 18))) return;
    if (sqrtf(ss / (float)nin) > 1.6f || G.ncand >= MAX_CAND) return;
    ATTR_CNT(C_CAND_OK, 1);
    cand_t *c = &cand[G.ncand++];
    c->al = G.al; c->d = G.d; c->va = G.va; c->vd = G.vd; c->n = nin;
    memset(c->bits, 0, sizeof c->bits);
    for (int i = 0; i < n; i++) if (in[i]) c->bits[i >> 5] |= 1u << (i & 31);
}

// One unit per call: a fit chunk, or one of the small steps between fits.
static void ph_fit(void) {
    int n = G.nsw;
    start_t *s = &starts[G.si];
    switch (G.xs) {
    case 0:
        memset(inl, 0, (size_t)n);
        slam_fit_begin(&fit, s->a0, s->d0, sw_t, sw_r, sw_ox, sw_oy, n, 10, inl);
        G.xs = 1;
        /* fall through */
    case 1:
        if (!slam_fit_run(&fit, STEP_BUDGET)) return;
        if (fit.result == 0) { next_start(); return; }
        G.al = wrapf(fit.al); G.d = fit.d; G.va = fit.cov[0]; G.vd = fit.cov[3];
        if (s->tol > 0.0f && fabsf(wrapf(G.al - s->a0)) > s->tol) { next_start(); return; }
        G.rf = 0; G.xs = 2;
        return;
    case 2:
        G.nr = contiguous(sw_t, n, G.al, inl, run);
        ATTR_CNT(C_REFIT, 1);
        if (G.nr < 8) { G.xs = 4; return; }
        for (int i = 0, m = 0; i < n; i++) if (run[i]) { cb[m] = sw_t[i]; cr[m] = sw_r[i]; cx[m] = sw_ox[i]; cy[m] = sw_oy[i]; cmap[m++] = (uint16_t)i; }
        slam_fit_begin(&fit, G.al, G.d, cb, cr, cx, cy, G.nr, 10, inl2);
        G.xs = 3;
        return;
    case 3:
        if (!slam_fit_run(&fit, STEP_BUDGET)) return;
        if (fit.result == 0) { G.xs = 4; return; }
        G.al = wrapf(fit.al); G.d = fit.d; G.va = fit.cov[0]; G.vd = fit.cov[3];
        memset(inl, 0, (size_t)n);
        for (int j = 0; j < G.nr; j++) if (inl2[j]) inl[cmap[j]] = 1;
        G.rf++;
        G.xs = G.rf < 2 ? 2 : 4;
        return;
    default:
        cand_finish();
        next_start();
    }
}

// Accept one candidate per call (largest support first): duplicate / overlap rejection, then the surface extent.
static void ph_select(void) {
    if (G.cur == 0) {
        for (int i = 0; i < G.ncand; i++) {                                // stable insertion sort of the order by support, descending
            int v = i, j = i - 1;
            while (j >= 0 && cand[G.ord[j]].n < cand[v].n) { G.ord[j + 1] = G.ord[j]; j--; }
            G.ord[j + 1] = v;
        }
        memset(used, 0, sizeof used);
    }
    if (G.cur >= G.ncand || G.nwall >= MAX_WALLS) { G.ph = PH_FRAME; G.cur = 0; return; }
    const cand_t *c = &cand[G.ord[G.cur++]];
    int n = G.nsw;
    ATTR_CNT(C_SEL_STEP, 1); ATTR_CNT(C_SEL_DUP, G.nwall);
    for (int i = 0; i < G.nwall; i++)
        if (fabsf(wrapf(c->al - walls[i].al)) < D2R(8.0f) && fabsf(c->d - walls[i].d) < 0.08f) return;
    int ov = 0;
    for (int i = 0; i < n; i++) {
        inl[i] = (c->bits[i >> 5] >> (i & 31)) & 1u;
        ov += inl[i] && used[i];
    }
    if ((float)ov > 0.5f * (float)c->n) return;
    float ca = cosf(c->al), sa = sinf(c->al), t0 = 1e30f, t1 = -1e30f;
    for (int i = 0; i < n; i++) {
        if (!inl[i]) continue;
        used[i] = 1;
        float wb = wrapf(c->al - sw_t[i]), ray = fabsf(wrapf(sw_t[i] - c->al)) <= HALF ? c->al : sw_t[i] + (wb > 0 ? 1.0f : (wb < 0 ? -1.0f : 0.0f)) * HALF;
        float hx = sw_ox[i] + sw_r[i] * cosf(ray), hy = sw_oy[i] + sw_r[i] * sinf(ray), tau = -sa * hx + ca * hy;
        t0 = minf(t0, tau); t1 = maxf(t1, tau);
    }
    ATTR_CNT(C_SEL_WALL, 1);
    wall_t *w = &walls[G.nwall++];
    w->al = c->al; w->d = c->d; w->va = c->va; w->vd = c->vd; w->n = c->n; w->t0 = t0; w->t1 = t1;
    w->edge = t0 > -0.05f || t1 < 0.05f;
}

// -- map update ---------------------------------------------------------------------------------------------------------------
static float ang_off(float v) { return wrapf(v - rintf(v / HP) * HP); }

static void set_frame(void) {                                              // first sweep fixes the Manhattan frame: weighted median offset
    G.frame_set = 1;
    if (!G.nwall) return;
    float o[MAX_WALLS] = {0}, tot = 0.0f;
    int nn[MAX_WALLS] = {0};
    for (int i = 0; i < G.nwall; i++) {
        float v = ang_off(G.x[2] + walls[i].al);
        int j = i - 1;
        while (j >= 0 && (o[j] > v || (!(o[j] < v) && nn[j] > walls[i].n))) { o[j + 1] = o[j]; nn[j + 1] = nn[j]; j--; }
        o[j + 1] = v; nn[j + 1] = walls[i].n;
        tot += (float)walls[i].n;
    }
    float acc = 0.0f, pick = o[G.nwall - 1];
    for (int i = 0; i < G.nwall; i++) { acc += (float)nn[i]; if (acc >= 0.5f * tot) { pick = o[i]; break; } }
    G.x[2] = wrapf(G.x[2] - pick);
    G.theta0 = G.x[2] - G.yaw_rel;
    G.P[2 * S + 2] = D2R(3.0f) * D2R(3.0f);
}

// Manhattan heading correction; computes the candidate list here, applies one wall per slam_step in ph_head().
static void heading_begin(void) {
    G.joint = 1; G.hd_n = G.hd_cur = 0;
    if (!G.nwall) return;
    float th = G.x[2], gate = minf(maxf(3.0f * sqrtf(maxf(G.P[2 * S + 2], 0.0f)), D2R(8.0f)), D2R(35.0f));
    if (gate <= D2R(8.0f)) return;
    G.joint = 0;
    float v[MAX_WALLS];
    for (int i = 0; i < G.nwall; i++) {
        G.hd_ry[i] = ang_off(th + walls[i].al);
        if (fabsf(G.hd_ry[i]) <= gate) { G.hd_idx[G.hd_n] = i; v[G.hd_n++] = G.hd_ry[i]; }
    }
    if (G.hd_n) G.hd_med = (fsort(v, G.hd_n), v[G.hd_n / 2]);
}

static void ph_head(void) {
    if (G.hd_cur >= G.hd_n) { G.ph = PH_INTEG; G.cur = 0; G.revisits = 0; return; }
    const wall_t *w = &walls[G.hd_idx[G.hd_cur++]];
    if (w->edge) return;
    float sig = maxf(sqrtf(w->va), D2R(0.8f)) * 1.3f;
    if (fabsf(G.hd_ry[(int)(w - walls)] - G.hd_med) > D2R(2.5f) + 3.0f * sig) return;
    ATTR_CNT(C_HEAD_UPD, 1);
    int idx[1] = {2};
    float H[1] = {-1.0f}, y = ang_off(G.x[2] + w->al), R = sig * sig;
    upd(idx, 1, 1, H, &y, &R, 25.0f);
}

static void map_extent(const wall_t *w, float a, float *lo, float *hi) {
    float c = cosf(G.x[2]), s = sinf(G.x[2]), ca = cosf(w->al), sa = sinf(w->al), p[2];
    for (int j = 0; j < 2; j++) {
        float tau = j ? w->t1 : w->t0, lx = w->d * ca - tau * sa, ly = w->d * sa + tau * ca;
        float mx = G.x[0] + c * lx - s * ly, my = G.x[1] + s * lx + c * ly;
        p[j] = -sinf(a) * mx + cosf(a) * my;
    }
    *lo = minf(p[0], p[1]); *hi = maxf(p[0], p[1]);
}

static int integrate_wall(const wall_t *w) {
    ATTR_CNT(C_INTEG_WALL, 1);
    float th = G.x[2];
    int k = kof((th + w->al) / HP);
    float a = (float)k * HP, ry = wrapf(th + w->al - a);
    float tol = !G.joint ? D2R(8.0f) : D2R(2.0f) + 3.0f * sqrtf(maxf(G.P[2 * S + 2], 0.0f) + D2R(1.0f) * D2R(1.0f));
    if (fabsf(ry) > minf(tol, D2R(8.0f))) { G.st.skipped++; return R_SKIP; }
    float ca = cosf(a), sa = sinf(a), px = G.x[0], py = G.x[1], e0, e1;
    map_extent(w, a, &e0, &e1);
    float sig_d = maxf(sqrtf(w->vd), 0.008f) * 1.3f, sig_a = w->edge ? D2R(6.0f) : maxf(sqrtf(w->va), D2R(0.8f)) * 1.3f;
    float R[4] = {sig_d * sig_d, 0.0f, 0.0f, 0.0f}, base = -ca * px - sa * py;
    if (G.joint) { R[0] = sig_a * sig_a; R[3] = sig_d * sig_d; }
    int bi = -1, bidx[4];
    float bm = 0.0f, bH[8], by[2], bad = 0.0f;
    for (int i = 0; i < G.n; i++) {
        if (G.k[i] != k || e1 < G.ext[i][0] - 0.3f || e0 > G.ext[i][1] + 0.3f) continue;
        float yd = w->d - (G.x[POSE + i] + base), H[8], y[2] = {0.0f, 0.0f};
        int idx[4], kk, m;
        if (G.joint) {
            kk = 4; m = 2;
            idx[0] = 0; idx[1] = 1; idx[2] = 2; idx[3] = POSE + i;
            H[0] = 0.0f; H[1] = 0.0f; H[2] = -1.0f; H[3] = 0.0f; H[4] = -ca; H[5] = -sa; H[6] = 0.0f; H[7] = 1.0f;
            y[0] = ry; y[1] = yd;
        } else {
            kk = 3; m = 1;
            idx[0] = 0; idx[1] = 1; idx[2] = POSE + i;
            H[0] = -ca; H[1] = -sa; H[2] = 1.0f;
            y[0] = yd;
        }
        float m2 = mahal(idx, kk, m, H, y, R);
        if (bi < 0 || m2 < bm) {
            bi = i; bm = m2; bad = fabsf(yd);
            for (int j = 0; j < kk; j++) bidx[j] = idx[j];
            for (int j = 0; j < kk * m; j++) bH[j] = H[j];
            by[0] = y[0]; by[1] = y[1];
        }
    }
    if (bi >= 0) {
        int old = G.path - G.last_path[bi] > 2.5f;
        int kk = G.joint ? 4 : 3, m = G.joint ? 2 : 1;
        if (bm <= 9.0f && upd(bidx, kk, m, bH, by, R, 9.0f) >= 0.0f) {
            G.ext[bi][0] = minf(G.ext[bi][0], e0); G.ext[bi][1] = maxf(G.ext[bi][1], e1);
            G.last_path[bi] = G.path; G.obs[bi]++;
            return old ? R_REVISIT : R_OK;
        }
        float sp, sh;
        slam_spread(&sp, &sh);
        if (sp > 0.12f || bad < 0.12f) { G.st.rejected++; return R_REJECT; }
    }
    if (G.n >= NL) { G.st.full++; return R_FULL; }
    int i = G.n, j = POSE + G.n, N = POSE + G.n;
    for (int c = 0; c < N; c++) { float v = ca * G.P[c] + sa * G.P[S + c]; G.P[j * S + c] = G.P[c * S + j] = v; }
    G.x[j] = ca * px + sa * py + w->d;
    G.P[j * S + j] = ca * G.P[j * S] + sa * G.P[j * S + 1] + sig_d * sig_d;
    G.k[i] = (signed char)k; G.ext[i][0] = e0; G.ext[i][1] = e1; G.last_path[i] = G.path; G.obs[i] = 1;
    G.n++;
    ATTR_CNT(C_LM_INIT, 1);
    return R_NEW;
}

static void ph_integ(void) {
    if (G.cur >= G.nwall) { G.ph = PH_MERGE; G.cur = 0; G.xs = 0; return; }
    int r = integrate_wall(&walls[G.cur++]);
    if (r == R_REVISIT) G.revisits++;
}

static void remove_line(int j) {
    int last = G.n - 1, sj = POSE + j, sl = POSE + last, N = POSE + G.n;
    if (j != last) {
        G.x[sj] = G.x[sl];
        for (int c = 0; c < N; c++) if (c != sj && c != sl) G.P[sj * S + c] = G.P[c * S + sj] = G.P[sl * S + c];
        G.P[sj * S + sj] = G.P[sl * S + sl];
        G.k[j] = G.k[last]; G.ext[j][0] = G.ext[last][0]; G.ext[j][1] = G.ext[last][1]; G.last_path[j] = G.last_path[last]; G.obs[j] = G.obs[last];
    }
    G.x[sl] = 0.0f;
    for (int c = 0; c < N; c++) G.P[sl * S + c] = G.P[c * S + sl] = 0.0f;
    G.n--;
}

// Merge one duplicate pair per call (G.cur = i); when none is left for i, advance i; done when i reaches n.
static void ph_merge(void) {
    for (; G.cur < G.n; G.cur++) {
        int i = G.cur;
        for (int j = i + 1; j < G.n; j++) {
            if (G.k[i] != G.k[j]) continue;
            ATTR_CNT(C_MERGE_TEST, 1);
            if (maxf(G.ext[i][0], G.ext[j][0]) - minf(G.ext[i][1], G.ext[j][1]) > 0.3f) continue;
            int si = POSE + i, sj = POSE + j;
            float diff = G.x[si] - G.x[sj], var = G.P[si * S + si] + G.P[sj * S + sj] - 2.0f * G.P[si * S + sj] + 0.02f * 0.02f;
            if (diff * diff > 9.0f * var) continue;
            int idx[2] = {si, sj};
            float H[2] = {1.0f, -1.0f}, R = 1e-6f;
            upd(idx, 2, 1, H, &diff, &R, -1.0f);
            G.ext[i][0] = minf(G.ext[i][0], G.ext[j][0]); G.ext[i][1] = maxf(G.ext[i][1], G.ext[j][1]);
            G.obs[i] += G.obs[j]; G.last_path[i] = maxf(G.last_path[i], G.last_path[j]);
            remove_line(j);
            G.st.merged++;
            return;
        }
    }
    float shift = hypotf(G.x[0] - G.pose_before[0], G.x[1] - G.pose_before[1]), dy = wrapf(G.x[2] - G.pose_before[2]);
    if (G.revisits && (shift > 0.02f || fabsf(dy) > D2R(0.7f))) {
        G.st.closures++; G.st.last_shift_m = shift; G.st.last_dyaw_deg = dy * 57.29577951308232f;
    }
    G.ph = PH_IDLE; G.pl_ok = 1; G.pl_x = G.ox; G.pl_y = G.oy;
}

// -- sweep assembly -------------------------------------------------------------------------------------------------------------
static void ph_asm(void) {
    int n = G.nsw, end = G.cur + STEP_BUDGET / 2 < n ? G.cur + STEP_BUDGET / 2 : n;
    float t1 = (float)(uint32_t)(G.t_us - G.sw_t0) * 1e-6f, yaw1 = G.yaw_rel - G.sw_yaw0, c1 = cosf(G.yaw), s1 = sinf(G.yaw);
    float bias = G.x[4], sc = 1.0f + G.x[3];
    ATTR_CNT(C_ASM_PTS, end - G.cur);
    for (int i = G.cur; i < end; i++) {
        float psi = (sw_yaw[i] - yaw1) + bias * (t1 - sw_t[i]), dx = sw_ox[i] - G.ox, dy = sw_oy[i] - G.oy;
        float px = ((dx * c1 + dy * s1) * sc) + SLAM_SONAR_FORWARD_M * sw_cp[i] * cosf(psi);
        float py = ((-dx * s1 + dy * c1) * sc) + SLAM_SONAR_FORWARD_M * sw_cp[i] * sinf(psi);
        sw_t[i] = psi; sw_ox[i] = px; sw_oy[i] = py;
    }
    G.cur = end;
    if (end < n) return;
    /* 3-point Hampel spike-only filter on sweep ranges (mirrors openmbot/slam_lines.py):
     * leaves clean plateaus and 1/cos shoulders untouched while healing isolated multipath spikes. */
    if (n >= 3) {
        for (int i = 0; i < n; i++) tmpf[i] = sw_r[i];
        for (int i = 1; i < n - 1; i++) {
            if (fabsf(wrapf(sw_t[i] - sw_t[i - 1])) > D2R(10.0f)
                || fabsf(wrapf(sw_t[i + 1] - sw_t[i])) > D2R(10.0f)) {
                continue;
            }
            float a = tmpf[i - 1], b = tmpf[i], c = tmpf[i + 1];
            float med = (a <= b) ? ((b <= c) ? b : ((a <= c) ? c : a))
                                 : ((a <= c) ? a : ((b <= c) ? c : b));
            float h_tol = maxf(0.10f, 0.08f * med);
            if (fabsf(b - med) > h_tol) sw_r[i] = med;
        }
    }
    G.nst = G.ncand = G.nwall = 0; G.cur = 0;
    G.ph = PH_STARTS;
}

static void ph_frame(void) {
    G.st.sweeps++;
    if (!G.frame_set) set_frame();
    G.pose_before[0] = G.x[0]; G.pose_before[1] = G.x[1]; G.pose_before[2] = G.x[2];
    heading_begin();
    G.ph = PH_HEAD;
}

// -- scheduler ------------------------------------------------------------------------------------------------------------------
static int idle_step(void) {
    for (int i = 0; i < RECS_PER_STEP && G.ph == PH_IDLE; i++) {
        rec_t r;
        int got = 0;
        ATTR_IN(A_POP_MISS);
        SLAM_LOCK();
        if (G.head != G.tail) { r = G.ring[G.tail % SLAM_RING]; G.tail++; got = 1; }
        SLAM_UNLOCK();
        ATTR_POP_DONE(got);
        ATTR_CNT(got ? C_POLL_HIT : C_POLL_MISS, 1);
        if (!got) return 0;
        ATTR_CNT(r.type == REC_SONAR ? C_REC_SONAR : C_REC_MARK, 1);
        if (r.type == REC_SONAR) {
            ATTR_IN(A_CONSUME);
            consume_sonar(&r);
            ATTR_OUT();
        } else if (r.type == REC_IMPACT) {
            consume_impact(&r);
        } else if (r.type == REC_BEGIN) {
            SLAM_LOCK(); G.begin_pending--; SLAM_UNLOCK();
            G.sweeping = 1; G.nsw = 0; G.sweep_step = 0.0f; G.previous_sweep_yaw = G.yaw;
            G.sw_t0 = G.t_us; G.sw_yaw0 = G.yaw_rel; G.travelled = 0.0f;
        } else if (G.sweeping) {
            G.sweeping = 0;
            if (G.nsw >= (G.sweep_step > SPARSE_SWEEP_STEP ? 45 : 60)) { G.ph = PH_ASM; G.cur = 0; }
            else { G.pl_ok = 1; G.pl_x = G.ox; G.pl_y = G.oy; }
        }
    }
    return 1;
}

#ifdef SLAM_ATTR
static int step_impl(void);
int slam_step(void) {
    ATTR_IN(A_STEP);
    int r = step_impl();
    ATTR_OUT();
    return r;
}
static int step_impl(void) {
#define PHASE(id, call) ATTR_IN(id); call; ATTR_OUT(); break
#else
#define PHASE(id, call) call; break
int slam_step(void) {
#endif
    switch (G.ph) {
    case PH_IDLE: return idle_step() || G.head != G.tail;
    case PH_ASM: PHASE(A_ASM, ph_asm());
    case PH_STARTS: PHASE(A_STARTS, ph_starts());
    case PH_FIT: PHASE(A_FIT, ph_fit());
    case PH_SELECT: PHASE(A_SELECT, ph_select());
    case PH_FRAME: PHASE(A_FRAME, ph_frame());
    case PH_HEAD: PHASE(A_HEAD, ph_head());
    case PH_INTEG: PHASE(A_INTEG, ph_integ());
    default: PHASE(A_MERGE, ph_merge());
    }
    return 1;
}
