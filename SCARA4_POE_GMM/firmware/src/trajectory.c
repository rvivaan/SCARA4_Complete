/* trajectory.c - synchronised quintic joint moves, evaluated at 1 kHz in ctrl_isr.
 * The main loop pushes moves into a single-producer/single-consumer queue. */
#include "trajectory.h"
#include "s4_config.h"
#include <math.h>
#include <string.h>

#define TQ 64
typedef struct { float q0[4], d[4], T, dwell; } seg_t;
static seg_t q_[TQ];
static volatile int head_ = 0, tail_ = 0;      /* main writes head, ISR writes tail */
static float last_[4];                         /* end point of the last queued move */
static float cur_[4];                          /* current reference (ISR)           */
static float t_ = 0.0f, speed_ = 1.0f;
static int active_ = 0;                        /* ISR: a segment is running          */

void traj_reset(const float q[4])
{
    memcpy(last_, q, sizeof(last_)); memcpy(cur_, q, sizeof(cur_));
    head_ = tail_ = 0; active_ = 0; t_ = 0.0f;
}

void traj_set_speed(float s) { speed_ = (s < 0.1f) ? 0.1f : (s > 1.0f ? 1.0f : s); }
void traj_last_target(float q[4]) { memcpy(q, last_, sizeof(last_)); }
int  traj_busy(void) { return active_ || head_ != tail_; }

int traj_push(const float qt[4], float dwell)
{
    int nh = (head_ + 1) % TQ;
    if (nh == tail_) return -1;                        /* queue full */
    seg_t *s = &q_[head_];
    float T = 0.2f;
    for (int i = 0; i < 4; i++) {
        s->q0[i] = last_[i]; s->d[i] = qt[i] - last_[i];
        float D = fabsf(s->d[i]), v = S4_VMAX[i]*speed_, a = S4_AMAX[i]*speed_*speed_;
        float Tv = 1.875f*D/v, Ta = sqrtf(5.7735f*D/a);
        if (Tv > T) T = Tv;
        if (Ta > T) T = Ta;
    }
    s->T = ceilf(T*S4_F_CTRL)/S4_F_CTRL; s->dwell = dwell;
    memcpy(last_, qt, sizeof(last_));
    head_ = nh;
    return 0;
}

void traj_tick(float qr[4], float qdr[4])
{
    const float Tc = 1.0f/S4_F_CTRL;
    for (int i = 0; i < 4; i++) qdr[i] = 0.0f;
    if (!active_ && tail_ != head_) { active_ = 1; t_ = 0.0f; }
    if (active_) {
        seg_t *s = &q_[tail_];
        t_ += Tc;
        if (t_ < s->T) {
            float u = t_/s->T, u2 = u*u, u3 = u2*u;
            float pp = u3*(10.0f - 15.0f*u + 6.0f*u2);
            float pd = 30.0f*u2*(1.0f - 2.0f*u + u2)/s->T;
            for (int i = 0; i < 4; i++) { cur_[i] = s->q0[i] + pp*s->d[i]; qdr[i] = pd*s->d[i]; }
        } else {
            for (int i = 0; i < 4; i++) cur_[i] = s->q0[i] + s->d[i];
            if (t_ >= s->T + s->dwell) { active_ = 0; tail_ = (tail_ + 1) % TQ; }
        }
    }
    memcpy(qr, cur_, sizeof(cur_));
}
