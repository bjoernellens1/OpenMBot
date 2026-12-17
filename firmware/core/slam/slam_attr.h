// Host-only cost attribution for the SLAM pipeline (docs/SLAM.md, "Host cost attribution"). Compiled in only with -DSLAM_ATTR; every
// macro below is then empty, so the normal, bench and firmware objects are byte-identical to a tree without this header. The state
// (slam_attr_*) is defined by tests/slam_attr_host.c. Not for the device: it uses rdtsc and a nested-section stack.
#ifndef SLAM_ATTR_H
#define SLAM_ATTR_H

#ifdef SLAM_ATTR
#include <math.h>
#include <stdint.h>

// Exclusive-time sections (the innermost open section is charged; its parent resumes on close).
enum { A_OUT, A_STEP, A_POP_HIT, A_POP_MISS, A_CONSUME, A_QUAT, A_ODO, A_PREDICT, A_MIRROR, A_PLANNER, A_FORWARD, A_UPD_IDLE, A_UPD_OTHER,
       A_ASM, A_STARTS, A_FIT, A_FITRUN, A_SELECT, A_FRAME, A_HEAD, A_INTEG, A_MERGE, A_N };
// Operation counters.
enum { C_REC_SONAR, C_REC_MARK, C_POLL_HIT, C_POLL_MISS, C_SWSAMPLE, C_FWD_CALL, C_FWD_SCAN, C_FWD_TEST, C_FWD_UPD,
       C_PRED_CALL, C_PRED_ROWITER, C_PRED_COLITER, C_MIRROR_ELEMS,
       C_UPD_CALL, C_UPD_GATED, C_UPD_MAC, C_UPD_PELEMS,
       C_ASM_PTS, C_STARTS_ADD, C_STARTS_VISIT, C_HOUGH_PTS, C_HOUGH_BINS, C_MEDIAN_CALL, C_MEDIAN_ELEMS, C_SORT_MOVE,
       C_FIT_BEGIN, C_FIT_RUN, C_FIT_ITER, C_FIT_PTS, C_FIT_PTS_FINAL, C_FIT_FAIL, C_FIT_INL,
       C_CONTIG_CALL, C_CONTIG_PTS, C_REFIT, C_CAND_TEST, C_CAND_OK,
       C_SEL_STEP, C_SEL_DUP, C_SEL_WALL, C_HEAD_UPD, C_INTEG_WALL, C_ASSOC_TEST, C_ASSOC_MAC, C_LM_INIT, C_MERGE_TEST, C_N };
// libm calls (software routines on the ESP32).
enum { L_SIN, L_COS, L_ATAN2, L_ASIN, L_FLOOR, L_CEIL, L_RINT, L_SQRT, L_HYPOT, L_N };
#define ATTR_NB 4                                                              // buckets: sweep 0, 1, 2, everything outside a sweep

extern int slam_attr_bucket, slam_attr_time;                                   // the driver sets both
extern uint64_t slam_attr_cyc[ATTR_NB][A_N], slam_attr_calls[ATTR_NB][A_N], slam_attr_c[ATTR_NB][C_N], slam_attr_l[ATTR_NB][A_N][L_N];
extern int slam_attr_sp, slam_attr_stack[16];
extern uint64_t slam_attr_last, slam_attr_ovh;

static inline uint64_t attr_now(void) { __builtin_ia32_lfence(); uint64_t t = __builtin_ia32_rdtsc(); __builtin_ia32_lfence(); return t; }   // ordered: the section is not measured out of order
static inline void attr_charge(void) {
    if (slam_attr_time) {
        uint64_t t = attr_now(), d = t - slam_attr_last;
        slam_attr_cyc[slam_attr_bucket][slam_attr_stack[slam_attr_sp]] += d > slam_attr_ovh ? d - slam_attr_ovh : 0;
        slam_attr_last = attr_now();
    }
}
static inline void attr_in(int id) {
    attr_charge();
    slam_attr_stack[++slam_attr_sp] = id;
    slam_attr_calls[slam_attr_bucket][id]++;
}
static inline void attr_out(void) { attr_charge(); slam_attr_sp--; }
static inline void attr_out_as(int id) {                                         // close the section under another id (known only at the end)
    slam_attr_calls[slam_attr_bucket][slam_attr_stack[slam_attr_sp]]--;
    slam_attr_stack[slam_attr_sp] = id;
    slam_attr_calls[slam_attr_bucket][id]++;
    attr_out();
}
static inline void attr_lib(int fn) { slam_attr_l[slam_attr_bucket][slam_attr_stack[slam_attr_sp]][fn]++; }
static inline float attr_sinf(float x) { attr_lib(L_SIN); return sinf(x); }
static inline float attr_cosf(float x) { attr_lib(L_COS); return cosf(x); }
static inline float attr_atan2f(float y, float x) { attr_lib(L_ATAN2); return atan2f(y, x); }
static inline float attr_asinf(float x) { attr_lib(L_ASIN); return asinf(x); }
static inline float attr_floorf(float x) { attr_lib(L_FLOOR); return floorf(x); }
static inline float attr_ceilf(float x) { attr_lib(L_CEIL); return ceilf(x); }
static inline float attr_rintf(float x) { attr_lib(L_RINT); return rintf(x); }
static inline float attr_sqrtf(float x) { attr_lib(L_SQRT); return sqrtf(x); }
static inline float attr_hypotf(float x, float y) { attr_lib(L_HYPOT); return hypotf(x, y); }
#define sinf(x) attr_sinf(x)
#define cosf(x) attr_cosf(x)
#define atan2f(y, x) attr_atan2f(y, x)
#define asinf(x) attr_asinf(x)
#define floorf(x) attr_floorf(x)
#define ceilf(x) attr_ceilf(x)
#define rintf(x) attr_rintf(x)
#define sqrtf(x) attr_sqrtf(x)
#define hypotf(x, y) attr_hypotf(x, y)

#define ATTR_IN(id) attr_in(id)
#define ATTR_OUT() attr_out()
#define ATTR_POP_DONE(got) do { if (got) attr_out_as(A_POP_HIT); else attr_out(); } while (0)
#define ATTR_CNT(id, n) (slam_attr_c[slam_attr_bucket][id] += (uint64_t)(n))
#else
#define ATTR_IN(id)
#define ATTR_OUT()
#define ATTR_POP_DONE(got)
#define ATTR_CNT(id, n)
#endif
#endif
