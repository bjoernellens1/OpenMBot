#include "slam_core.h"
#include <math.h>
#include <string.h>

#define S SLAM_MAX_N
#define HALF 0.2617993877991494f      // 15 deg sonar cone half angle
#define MAX_INC 0.6632251157578453f   // 38 deg
#define PI_F 3.14159265358979f

static float wrapf(float a) { return a - 2.0f * PI_F * floorf((a + PI_F) / (2.0f * PI_F)); }

void slam_predict(float *x, float *P, int n, float fwd, float dyaw, float dt, const slam_noise_t *q) {
    int N = SLAM_POSE + n;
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
    for (int i = 0; i < SLAM_POSE; i++)
        for (int j = SLAM_POSE; j < N; j++) P[j * S + i] = P[i * S + j];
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
        Si[0] = 1.0f / Sm[0];
        m2 = y[0] * y[0] * Si[0];
    } else {
        float det = Sm[0] * Sm[3] - Sm[1] * Sm[2];
        Si[0] = Sm[3] / det; Si[1] = -Sm[1] / det; Si[2] = -Sm[2] / det; Si[3] = Sm[0] / det;
        m2 = y[0] * (Si[0] * y[0] + Si[1] * y[1]) + y[1] * (Si[2] * y[0] + Si[3] * y[1]);
    }
    if (gate >= 0.0f && m2 > gate) return -1.0f;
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

int slam_fit_wall(float *al_io, float *d_io, const float *beta, const float *r, const float *px, const float *py, int ns, int iters,
                  float cov[4], unsigned char *inl) {
    float al = *al_io, d = *d_io;
    int cnt = 0;
    for (int it = 0; it < iters; it++) {
        float ca = cosf(al), sa = sinf(al);
        float a11 = 0, a12 = 0, a22 = 0, g1 = 0, g2 = 0;
        cnt = 0;
        for (int i = 0; i < ns; i++) {
            float D = d - ca * px[i] - sa * py[i];
            float off = fabsf(wrapf(beta[i] - al));
            float e = off - HALF; if (e < 0) e = 0;
            inl[i] = 0;
            if (e >= MAX_INC) continue;
            float ec = e < 1.5f ? e : 1.5f, ce = cosf(ec);
            float res = r[i] - D / ce, sig = sigma_range(r[i]);
            float gate = 3.0f * sig > 0.012f ? 3.0f * sig : 0.012f;
            if (fabsf(res) >= gate) continue;
            inl[i] = 1; cnt++;
            float sgn = -(wrapf(beta[i] - al) > 0 ? 1.0f : (wrapf(beta[i] - al) < 0 ? -1.0f : 0.0f));
            float Ja = (sa * px[i] - ca * py[i]) / ce + (e > 0 ? D * sinf(ec) / (ce * ce) * sgn : 0.0f);
            float Jd = 1.0f / ce, w = 1.0f / sig;
            Ja *= w; Jd *= w; res *= w;
            a11 += Ja * Ja; a12 += Ja * Jd; a22 += Jd * Jd; g1 += Ja * res; g2 += Jd * res;
        }
        if (cnt < 8) return 0;
        a11 += 1e-9f; a22 += 1e-9f;
        float det = a11 * a22 - a12 * a12;
        float s1 = (a22 * g1 - a12 * g2) / det, s2 = (-a12 * g1 + a11 * g2) / det;
        al += s1 < -0.1f ? -0.1f : (s1 > 0.1f ? 0.1f : s1);
        d += s2 < -0.3f ? -0.3f : (s2 > 0.3f ? 0.3f : s2);
        cov[0] = a22 / det; cov[1] = cov[2] = -a12 / det; cov[3] = a11 / det;
        if (fabsf(s1) < 1e-4f && fabsf(s2) < 1e-4f) break;
    }
    // final inlier mask at the converged wall
    float ca = cosf(al), sa = sinf(al);
    cnt = 0;
    for (int i = 0; i < ns; i++) {
        float D = d - ca * px[i] - sa * py[i];
        float e = fabsf(wrapf(beta[i] - al)) - HALF; if (e < 0) e = 0;
        float sig = sigma_range(r[i]), gate = 3.0f * sig > 0.012f ? 3.0f * sig : 0.012f;
        inl[i] = e < MAX_INC && fabsf(r[i] - D / cosf(e < 1.5f ? e : 1.5f)) < gate;
        cnt += inl[i];
    }
    *al_io = al; *d_io = d;
    return cnt;
}
