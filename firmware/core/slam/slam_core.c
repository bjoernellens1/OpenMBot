#include "slam_core.h"
#include <math.h>
#include <string.h>
#include "slam_attr.h"

#define S SLAM_MAX_N
#define HALF 0.2617993877991494f      // 15 deg sonar cone half angle
#define MAX_INC 0.6632251157578453f   // 38 deg
#define PI_F 3.14159265358979f

static float wrapf(float a) { return a - 2.0f * PI_F * floorf((a + PI_F) / (2.0f * PI_F)); }

void slam_predict(float *x, float *P, int n, float fwd, float dyaw, float dt, const slam_noise_t *q) {
    int N = SLAM_POSE + n;
    ATTR_CNT(C_PRED_CALL, 1); ATTR_CNT(C_PRED_ROWITER, N); ATTR_CNT(C_PRED_COLITER, SLAM_POSE);
    float th = x[2], kap = x[3], b = x[4];
    float dth = dyaw - b * dt, thm = th + 0.5f * dth;
    float c = cosf(thm), s = sinf(thm), fe = fwd * (1.0f + kap);
    x[0] += fe * c; x[1] += fe * s; x[2] = wrapf(th + dth);
    // F = I + sparse entries: rows 0,1 depend on 2,3,4; row 2 on 4.
    float f02 = -fe * s, f12 = fe * c, f03 = fwd * c, f13 = fwd * s, f04 = fe * s * 0.5f * dt, f14 = -fe * c * 0.5f * dt, f24 = -dt;
    // P <- F P F^T on the pose block and F P on the cross block (apply row operations, then column operations)
    for (int j = 0; j < N; j++) {
        P[0 * S + j] += f02 * P[2 * S + j] + f03 * P[3 * S + j] + f04 * P[4 * S + j];
        P[1 * S + j] += f12 * P[2 * S + j] + f13 * P[3 * S + j] + f14 * P[4 * S + j];
        P[2 * S + j] += f24 * P[4 * S + j];
    }
    for (int i = 0; i < SLAM_POSE; i++) {
        P[i * S + 0] += f02 * P[i * S + 2] + f03 * P[i * S + 3] + f04 * P[i * S + 4];
        P[i * S + 1] += f12 * P[i * S + 2] + f13 * P[i * S + 3] + f14 * P[i * S + 4];
        P[i * S + 2] += f24 * P[i * S + 4];
    }
    ATTR_IN(A_MIRROR);
    for (int i = 0; i < SLAM_POSE; i++)
        for (int j = SLAM_POSE; j < N; j++) P[j * S + i] = P[i * S + j];
    ATTR_CNT(C_MIRROR_ELEMS, SLAM_POSE * n);
    ATTR_OUT();
    float d = fabsf(fwd), a = q->pos * d;
    float jt = q->jit * q->jit * dt;
    P[0 * S + 0] += a * a + jt;
    P[1 * S + 1] += a * a + jt;
    float r = q->rot * fabsf(dyaw);
    P[2 * S + 2] += r * r + q->yaw_rw * q->yaw_rw * dt;
    P[3 * S + 3] += q->kappa_rw * q->kappa_rw * d;
    P[4 * S + 4] += q->bias_rw * q->bias_rw * dt;
}

float slam_update(float *x, float *P, int n, const int *idx, int k, int m, const float *H, const float *y, const float *R, float gate) {
    int N = SLAM_POSE + n;
    static float A[S * 2], K[S * 2];
    ATTR_CNT(C_UPD_CALL, 1); ATTR_CNT(C_UPD_MAC, N * m * k + m * m * k);
    for (int i = 0; i < N; i++)
        for (int a = 0; a < m; a++) {
            float v = 0;
            for (int b = 0; b < k; b++) v += P[i * S + idx[b]] * H[a * k + b];
            A[i * 2 + a] = v;
        }
    float Sm[4], Si[4];
    for (int a = 0; a < m; a++)
        for (int b = 0; b < m; b++) {
            float v = R[a * m + b];
            for (int c = 0; c < k; c++) v += H[a * k + c] * A[idx[c] * 2 + b];
            Sm[a * m + b] = v;
        }
    float m2;
    if (m == 1) {
        if (!isfinite(Sm[0]) || Sm[0] <= 1e-12f) { ATTR_CNT(C_UPD_GATED, 1); return -1.0f; }
        Si[0] = 1.0f / Sm[0];
        m2 = y[0] * y[0] * Si[0];
    } else {
        float det = Sm[0] * Sm[3] - Sm[1] * Sm[2];
        if (!isfinite(det) || fabsf(det) <= 1e-12f) { ATTR_CNT(C_UPD_GATED, 1); return -1.0f; }
        Si[0] = Sm[3] / det; Si[1] = -Sm[1] / det; Si[2] = -Sm[2] / det; Si[3] = Sm[0] / det;
        m2 = y[0] * (Si[0] * y[0] + Si[1] * y[1]) + y[1] * (Si[2] * y[0] + Si[3] * y[1]);
    }
    if (!isfinite(m2) || (gate >= 0.0f && m2 > gate)) { ATTR_CNT(C_UPD_GATED, 1); return -1.0f; }
    ATTR_CNT(C_UPD_MAC, N * m * m + N * m + (N * (N + 1) / 2) * m); ATTR_CNT(C_UPD_PELEMS, N * (N + 1) / 2);
    for (int i = 0; i < N; i++)
        for (int b = 0; b < m; b++) {
            float v = 0;
            for (int a = 0; a < m; a++) v += A[i * 2 + a] * Si[a * m + b];
            K[i * 2 + b] = v;
        }
    for (int i = 0; i < N; i++)
        for (int b = 0; b < m; b++) x[i] += K[i * 2 + b] * y[b];
    for (int i = 0; i < N; i++)
        for (int j = i; j < N; j++) {
            float v = P[i * S + j];
            for (int b = 0; b < m; b++) v -= K[i * 2 + b] * A[j * 2 + b];
            P[i * S + j] = P[j * S + i] = v;
        }
    x[2] = wrapf(x[2]);
    return m2;
}

static float sigma_range(float r) { return 0.004f + 0.006f * r; }

void slam_fit_begin(slam_fit_t *f, float al, float d, const float *beta, const float *r, const float *px, const float *py, int n, int iters,
                    unsigned char *inl) {
    ATTR_CNT(C_FIT_BEGIN, 1);
    memset(f, 0, sizeof *f);
    f->al = al; f->d = d; f->beta = beta; f->r = r; f->px = px; f->py = py; f->n = n; f->iters = iters; f->inl = inl;
}

static float gate_of(float sig) { return 3.0f * sig > 0.012f ? 3.0f * sig : 0.012f; }

// Returns 1 when finished. stage 0: Gauss-Newton iterations, 1: final inlier mask at the converged wall, 2: done.
int slam_fit_run(slam_fit_t *f, int budget) {
    ATTR_CNT(C_FIT_RUN, 1);
    while (f->stage < 2 && budget > 0) {
        if (f->stage == 0) {
            if (f->i == 0) {
                if (f->it >= f->iters) { f->stage = 1; f->cnt = 0; continue; }
                f->ca = cosf(f->al); f->sa = sinf(f->al);
                f->a11 = f->a12 = f->a22 = f->g1 = f->g2 = 0.0f; f->cnt = 0;
            }
            float ca = f->ca, sa = f->sa, al = f->al;
            int end = f->i + budget < f->n ? f->i + budget : f->n;
            budget -= end - f->i;
            ATTR_CNT(C_FIT_PTS, end - f->i);
            for (int i = f->i; i < end; i++) {
                float D = f->d - ca * f->px[i] - sa * f->py[i];
                float wb = wrapf(f->beta[i] - al);
                float e = fabsf(wb) - HALF; if (e < 0) e = 0;
                f->inl[i] = 0;
                if (e >= MAX_INC) continue;
                float ec = e < 1.5f ? e : 1.5f, ce = cosf(ec);
                float res = f->r[i] - D / ce, sig = sigma_range(f->r[i]);
                if (fabsf(res) >= gate_of(sig)) continue;
                f->inl[i] = 1; f->cnt++;
                float sgn = -(wb > 0 ? 1.0f : (wb < 0 ? -1.0f : 0.0f));
                float Ja = (sa * f->px[i] - ca * f->py[i]) / ce + (e > 0 ? D * sinf(ec) / (ce * ce) * sgn : 0.0f);
                float Jd = 1.0f / ce, w = 1.0f / sig;
                /* Huber IRLS downweighting on borderline outliers above 2.5 sigma (mirrors slam_lines.py:fit_wall). */
                float u_hub = fabsf(res) / (2.5f * sig);
                if (u_hub > 1.0f) w /= sqrtf(u_hub);
                Ja *= w; Jd *= w; res *= w;
                f->a11 += Ja * Ja; f->a12 += Ja * Jd; f->a22 += Jd * Jd; f->g1 += Ja * res; f->g2 += Jd * res;
            }
            f->i = end;
            if (end < f->n) continue;
            f->i = 0;
            ATTR_CNT(C_FIT_ITER, 1); ATTR_CNT(C_FIT_INL, f->cnt);
            if (f->cnt < 8) { ATTR_CNT(C_FIT_FAIL, 1); f->result = 0; f->stage = 2; break; }
            float a11 = f->a11 + 1e-9f, a22 = f->a22 + 1e-9f, a12 = f->a12;
            float det = a11 * a22 - a12 * a12;
            if (!isfinite(det) || fabsf(det) <= 1e-12f) { ATTR_CNT(C_FIT_FAIL, 1); f->result = 0; f->stage = 2; break; }
            float s1 = (a22 * f->g1 - a12 * f->g2) / det, s2 = (-a12 * f->g1 + a11 * f->g2) / det;
            f->al += s1 < -0.1f ? -0.1f : (s1 > 0.1f ? 0.1f : s1);
            f->d += s2 < -0.3f ? -0.3f : (s2 > 0.3f ? 0.3f : s2);
            f->cov[0] = a22 / det; f->cov[1] = f->cov[2] = -a12 / det; f->cov[3] = a11 / det;
            f->it++;
            if (fabsf(s1) < 1e-4f && fabsf(s2) < 1e-4f) f->it = f->iters;
        } else {
            if (f->i == 0) { f->ca = cosf(f->al); f->sa = sinf(f->al); f->cnt = 0; }
            int end = f->i + budget < f->n ? f->i + budget : f->n;
            budget -= end - f->i;
            ATTR_CNT(C_FIT_PTS_FINAL, end - f->i);
            for (int i = f->i; i < end; i++) {
                float D = f->d - f->ca * f->px[i] - f->sa * f->py[i];
                float e = fabsf(wrapf(f->beta[i] - f->al)) - HALF; if (e < 0) e = 0;
                float sig = sigma_range(f->r[i]);
                f->inl[i] = e < MAX_INC && fabsf(f->r[i] - D / cosf(e < 1.5f ? e : 1.5f)) < gate_of(sig);
                f->cnt += f->inl[i];
            }
            f->i = end;
            if (end >= f->n) { f->result = f->cnt; f->stage = 2; }
        }
    }
    return f->stage >= 2;
}

int slam_fit_wall(float *al_io, float *d_io, const float *beta, const float *r, const float *px, const float *py, int ns, int iters,
                  float cov[4], unsigned char *inl) {
    slam_fit_t f;
    slam_fit_begin(&f, *al_io, *d_io, beta, r, px, py, ns, iters, inl);
    slam_fit_run(&f, 0x7fffffff);
    if (f.result == 0) return 0;
    *al_io = f.al; *d_io = f.d;
    for (int i = 0; i < 4; i++) cov[i] = f.cov[i];
    return f.result;
}
