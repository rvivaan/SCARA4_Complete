#ifndef S4_KINEMATICS_H
#define S4_KINEMATICS_H
/* POE kinematics of the calibrated model (scara4_calib_params.h), paper Eq. (4)/(17). */
void kin_exp6(const float xi[6], float T[4][4]);
void kin_fk(const float q[4], int use_gmm, float g[4][4]);          /* tool pose       */
int  kin_ik_nominal(const float p[3], float yaw, float q[4]);       /* 0 = reachable   */
int  kin_ik(const float p[3], float yaw, int use_gmm, float q[4]);  /* 0 = converged   */
int  kin_self_test(float *max_err);                                 /* 0 = pass        */
int  kin_in_limits(const float q[4]);
#endif
