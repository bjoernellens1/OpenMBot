// Portable float32 core of the wall-line EKF SLAM (mirrors openmbot/slam_lines.py: ekf_predict, ekf_update, fit_wall).
// Fixed arrays, no allocation, no libc beyond math.h. The state is [px py theta kappa bias c_0 .. c_{n-1}], N = 5 + n <= SLAM_MAX_N.
#ifndef SLAM_CORE_H
#define SLAM_CORE_H

#define SLAM_POSE 5
#define SLAM_MAX_LINES 64
#define SLAM_MAX_N (SLAM_POSE + SLAM_MAX_LINES)

typedef struct {
    float pos, jit, rot, yaw_rw, kappa_rw, bias_rw;   // process noise, see slam_lines.LineSlam.q
} slam_noise_t;

// Odometry step: measured forward distance fwd [m], yaw increment dyaw [rad], dt [s]. P is N x N row-major with stride SLAM_MAX_N.
void slam_predict(float *x, float *P, int n, float fwd, float dyaw, float dt, const slam_noise_t *q);

// EKF update of m (1 or 2) measurements touching the k state entries idx[0..k-1]: innovation y (m), Jacobian H (m x k, row-major), noise R (m x m).
// Returns the squared Mahalanobis distance, or -1 when it exceeds gate (gate < 0: no gate); the state is then untouched.
float slam_update(float *x, float *P, int n, const int *idx, int k, int m, const float *H, const float *y, const float *R, float gate);

// Resumable Gauss-Newton fit: slam_fit_begin() once, then slam_fit_run(f, budget) until it returns 1. One budget unit = one sample visit
// (<= 3 sinf/cosf), so a time-sliced caller bounds the work per call. On completion f->result is the inlier count (0 = no fit) and
// f->al, f->d, f->cov hold the wall (f->inl the inlier mask). slam_fit_wall() below is begin + run to completion.
typedef struct {
    float al, d, cov[4], ca, sa, a11, a12, a22, g1, g2;
    const float *beta, *r, *px, *py;
    unsigned char *inl;
    int n, iters, it, i, cnt, stage, result;
} slam_fit_t;
void slam_fit_begin(slam_fit_t *f, float al, float d, const float *beta, const float *r, const float *px, const float *py, int n, int iters,
                    unsigned char *inl);
int slam_fit_run(slam_fit_t *f, int budget);

// Gauss-Newton fit of one wall (al, d) to nsamp samples (sensor heading beta, range r, sensor position px, py), see slam_lines.fit_wall.
// Returns the number of inliers (0 = no fit) and the 2x2 covariance in cov (al, d). inl[] receives the inlier mask.
int slam_fit_wall(float *al, float *d, const float *beta, const float *r, const float *px, const float *py, int nsamp, int iters,
                  float cov[4], unsigned char *inl);

#endif
