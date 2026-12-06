/* kinematics.c - POE forward kinematics, augmented model and inverse kinematics.
 * Same maths as the MATLAB files kinematics/s4_fk.m, s4_ik.m. */
#include "kinematics.h"
#include "gmm_comp.h"
#include "scara4_calib_params.h"
#include <math.h>
#include <string.h>

static float wrapf(float x)
{
    const float tp = 6.28318530718f;
    x = fmodf(x + 3.14159265359f, tp);
    if (x < 0.0f) x += tp;
    return x - 3.14159265359f;
}

static void mul44(float A[4][4], float B[4][4], float C[4][4])
{
    float T[4][4];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            float s = 0.0f;
            for (int k = 0; k < 4; k++) s += A[i][k]*B[k][j];
            T[i][j] = s;
        }
    memcpy(C, T, sizeof(T));
}

void kin_exp6(const float xi[6], float T[4][4])
{
    const float *w = xi, *v = xi + 3;
    float th = sqrtf(w[0]*w[0] + w[1]*w[1] + w[2]*w[2]);
    memset(T, 0, 16*sizeof(float));
    T[0][0] = T[1][1] = T[2][2] = T[3][3] = 1.0f;
    if (th < 1e-9f) { T[0][3] = v[0]; T[1][3] = v[1]; T[2][3] = v[2]; return; }
    float A, B, C;
    if (th < 1e-3f) { A = 1.0f - th*th/6.0f; B = 0.5f - th*th/24.0f; C = 1.0f/6.0f - th*th/120.0f; }
    else { A = sinf(th)/th; B = (1.0f - cosf(th))/(th*th); C = (th - sinf(th))/(th*th*th); }
    float W[3][3] = { {0, -w[2], w[1]}, {w[2], 0, -w[0]}, {-w[1], w[0], 0} }, W2[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            float s = 0.0f;
            for (int k = 0; k < 3; k++) s += W[i][k]*W[k][j];
            W2[i][j] = s;
        }
    for (int i = 0; i < 3; i++) {
        float p = 0.0f;
        for (int j = 0; j < 3; j++) {
            T[i][j] = (i == j ? 1.0f : 0.0f) + A*W[i][j] + B*W2[i][j];
            p += ((i == j ? 1.0f : 0.0f) + B*W[i][j] + C*W2[i][j])*v[j];
        }
        T[i][3] = p;
    }
}

void kin_fk(const float q[4], int use_gmm, float g[4][4])
{
    float G[4][4], E[4][4], xi[6];
    memset(G, 0, sizeof(G)); G[0][0] = G[1][1] = G[2][2] = G[3][3] = 1.0f;
    for (int i = 0; i < 4; i++) {
        for (int k = 0; k < 6; k++) xi[k] = S4_XI[i][k]*q[i];
        kin_exp6(xi, E);
        mul44(G, E, G);
    }
    float Mloc[4][4];
    memcpy(Mloc, S4_M, sizeof(Mloc));
    mul44(G, Mloc, g);
    if (use_gmm && gmm_available()) {                 /* augmented model, Eq. (17) */
        gmm_predict(q, xi);
        kin_exp6(xi, E);
        mul44(E, g, g);
    }
}

int kin_ik_nominal(const float p[3], float yaw, float q[4])
{
    float c = cosf(yaw), s = sinf(yaw);
    float x = p[0] - (c*S4_TIP_X - s*S4_TIP_Y) - S4_PJ1_X;
    float y = p[1] - (s*S4_TIP_X + c*S4_TIP_Y) - S4_PJ1_Y;
    float c2 = (x*x + y*y - S4_L1*S4_L1 - S4_L2*S4_L2)/(2.0f*S4_L1*S4_L2);
    int ok = (c2 >= -1.0f && c2 <= 1.0f) ? 0 : -1;
    if (c2 > 1.0f) c2 = 1.0f;
    if (c2 < -1.0f) c2 = -1.0f;
    float g2 = (S4_Q0_2 < 0.0f ? -1.0f : 1.0f)*acosf(c2);
    float g1 = atan2f(y, x) - atan2f(S4_L2*sinf(g2), S4_L1 + S4_L2*cosf(g2));
    q[0] = wrapf(g1 - S4_Q0_1);
    q[1] = p[2] - S4_TIP_Z;
    q[2] = wrapf(g2 - S4_Q0_2);
    q[3] = wrapf(yaw - S4_YAW0 - q[0] - q[2]);
    return ok;
}

static void ik_res(const float q[4], const float p[3], float yaw, int use_gmm, float r[4])
{
    float g[4][4];
    kin_fk(q, use_gmm, g);
    r[0] = g[0][3] - p[0]; r[1] = g[1][3] - p[1]; r[2] = g[2][3] - p[2];
    r[3] = wrapf(atan2f(g[1][0], g[0][0]) - yaw);
}

static int solve4(float A[4][4], float b[4], float x[4])
{
    for (int c = 0; c < 4; c++) {                     /* Gauss with partial pivoting */
        int piv = c;
        for (int r = c + 1; r < 4; r++) if (fabsf(A[r][c]) > fabsf(A[piv][c])) piv = r;
        if (fabsf(A[piv][c]) < 1e-12f) return -1;
        if (piv != c) {
            for (int k = 0; k < 4; k++) { float t = A[c][k]; A[c][k] = A[piv][k]; A[piv][k] = t; }
            float t = b[c]; b[c] = b[piv]; b[piv] = t;
        }
        for (int r = c + 1; r < 4; r++) {
            float f = A[r][c]/A[c][c];
            for (int k = c; k < 4; k++) A[r][k] -= f*A[c][k];
            b[r] -= f*b[c];
        }
    }
    for (int r = 3; r >= 0; r--) {
        float s = b[r];
        for (int k = r + 1; k < 4; k++) s -= A[r][k]*x[k];
        x[r] = s/A[r][r];
    }
    return 0;
}

int kin_ik(const float p[3], float yaw, int use_gmm, float q[4])
{
    if (kin_ik_nominal(p, yaw, q) != 0) return -1;
    const float h = 1e-4f;
    for (int it = 0; it < 20; it++) {
        float r[4], J[4][4], dq[4];
        ik_res(q, p, yaw, use_gmm, r);
        if (fabsf(r[0]) + fabsf(r[1]) + fabsf(r[2]) < 1e-6f && fabsf(r[3]) < 5e-6f) return 0;
        for (int k = 0; k < 4; k++) {
            float qp[4], qm[4], rp[4], rm[4];
            memcpy(qp, q, sizeof(qp)); memcpy(qm, q, sizeof(qm));
            qp[k] += h; qm[k] -= h;
            ik_res(qp, p, yaw, use_gmm, rp); ik_res(qm, p, yaw, use_gmm, rm);
            for (int i = 0; i < 4; i++) J[i][k] = (rp[i] - rm[i])/(2.0f*h);
        }
        if (solve4(J, r, dq) != 0) return -2;
        for (int k = 0; k < 4; k++) q[k] -= dq[k];
    }
    float r[4];
    ik_res(q, p, yaw, use_gmm, r);
    return (fabsf(r[0]) + fabsf(r[1]) + fabsf(r[2]) < 1e-5f) ? 0 : -3;
}

int kin_in_limits(const float q[4])
{
    for (int i = 0; i < 4; i++) if (q[i] < S4_QMIN[i] || q[i] > S4_QMAX[i]) return 0;
    return 1;
}

int kin_self_test(float *max_err)
{
    float e = 0.0f, g[4][4];
    for (int j = 0; j < S4_NTEST; j++) {
        kin_fk(S4_TEST_Q[j], 1, g);
        for (int i = 0; i < 3; i++) { float d = fabsf(g[i][3] - S4_TEST_P[j][i]); if (d > e) e = d; }
        float dy = fabsf(wrapf(atan2f(g[1][0], g[0][0]) - S4_TEST_P[j][3]))*0.2f;  /* rad -> ~m at 0.2 m */
        if (dy > e) e = dy;
    }
    *max_err = e;
    return (e < 2e-6f) ? 0 : -1;
}
