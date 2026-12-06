#ifndef S4_GMM_COMP_H
#define S4_GMM_COMP_H
/* Non-geometric error twist xi_g(q) by Gaussian mixture regression, paper Eq. (24). */
int  gmm_available(void);
void gmm_predict(const float q[4], float xi[6]);
#endif
