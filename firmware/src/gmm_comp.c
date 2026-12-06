/* gmm_comp.c - xi_g(q) by Gaussian mixture regression (paper Eq. (23)-(24)).
 * All terms are precomputed by s4_export_firmware.m in standardised units. */
#include "gmm_comp.h"
#include "scara4_calib_params.h"
#include <math.h>

int gmm_available(void) { return S4_GMM_K > 0; }

void gmm_predict(const float q[4], float xi[6])
{
    for (int i = 0; i < 6; i++) xi[i] = 0.0f;
#if S4_GMM_K > 0
    float qs[4], lp[S4_GMM_K], mx = -1e30f, sum = 0.0f;
    for (int i = 0; i < 4; i++) qs[i] = (q[i] - S4_GMM_MUX[6 + i])/S4_GMM_SDX[6 + i];
    for (int k = 0; k < S4_GMM_K; k++) {                 /* log rho_k (unnormalised) */
        float d[4], m = 0.0f;
        for (int i = 0; i < 4; i++) d[i] = qs[i] - S4_GMM_MUQ[k][i];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++) m += d[i]*S4_GMM_SINV[k][i][j]*d[j];
        lp[k] = S4_GMM_LOGW[k] - 0.5f*m;
        if (lp[k] > mx) mx = lp[k];
    }
    for (int k = 0; k < S4_GMM_K; k++) { lp[k] = expf(lp[k] - mx); sum += lp[k]; }
    float y[6] = {0, 0, 0, 0, 0, 0};
    for (int k = 0; k < S4_GMM_K; k++) {
        float rho = lp[k]/sum;
        for (int r = 0; r < 6; r++) {
            float v = S4_GMM_A[k][r];
            for (int i = 0; i < 4; i++) v += S4_GMM_H[k][r][i]*qs[i];
            y[r] += rho*v;
        }
    }
    for (int r = 0; r < 6; r++) xi[r] = y[r]*S4_GMM_SDX[r] + S4_GMM_MUX[r];
#else
    (void)q;
#endif
}
