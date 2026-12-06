#ifndef S4_TRAJECTORY_H
#define S4_TRAJECTORY_H
/* Synchronised quintic joint moves (identical to s4_make_traj.m). */
void traj_reset(const float q[4]);
int  traj_push(const float q_target[4], float dwell);   /* 0 = queued           */
int  traj_busy(void);
void traj_set_speed(float scale);                       /* 0.1 .. 1             */
void traj_tick(float q_ref[4], float qd_ref[4]);        /* called at 1 kHz      */
void traj_last_target(float q[4]);
#endif
