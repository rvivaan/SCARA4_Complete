/* controller.c - closed-loop stepper control of J1, Z, J2, J3.
 * Identical algorithm to control/s4_ctrl_simulate.m (the MATLAB simulation):
 *   encoder read + unwrap -> e = N q_ref - theta_enc
 *   w = N qd_ref + KP e + KI int(e) -> lead limiter -> STEP clamp + anti-windup
 *   -> step generator (40 kHz phase accumulator) -> TMC2209 STEP/DIR
 * All encoder and step counts are integers (no drift); floats only hold
 * differences relative to the joint zero. */
#include "controller.h"
#include "trajectory.h"
#include "mt6701.h"
#include "hal.h"
#include "s4_config.h"
#include <math.h>
#include <string.h>

#define PI_F      3.14159265359f
#define ENC_FULL  (1 << S4_ENC_BITS)
#define ENC_HALF  (1 << (S4_ENC_BITS - 1))
static const float LSB   = 2.0f*PI_F/(float)ENC_FULL;
static const float DSTEP = 2.0f*PI_F/(float)(S4_FULLSTEPS*S4_USTEP);
static const float PE    = 2.0f*PI_F/(float)S4_ROTOR_TEETH;    /* electrical period */
static const float FS    = 0.5f*PI_F/(float)S4_ROTOR_TEETH;    /* full step         */

typedef struct {
    int32_t  cnt, cnt_zero, cnt_sync;     /* encoder counts (multi-turn)            */
    uint16_t raw_prev;
    volatile int32_t step_pos;            /* steps issued (step ISR)                */
    int32_t  step_sync;
    float    west, integ, kp, ki, kslip, th_old;
    float    jog_v, jog_q;
    int      jog_on, latch_ok;
    int32_t  latch_cnt;
    uint32_t slips;
    volatile float rate;                  /* STEP rate for the step ISR [Hz]        */
    float    acc;
    int      dir;
} axis_t;

static axis_t ax_[S4_NAX];
static int closed_ = 1;
static ctrl_status_t st_;

static float wrap_e(float x)              /* wrap to +/- half an electrical period */
{
    x = fmodf(x + 0.5f*PE, PE);
    if (x < 0.0f) x += PE;
    return x - 0.5f*PE;
}

static int32_t enc_raw(int a, uint16_t r)
{
    return S4_ENC_INVERT[a] ? (int32_t)((ENC_FULL - r) & (ENC_FULL - 1)) : (int32_t)r;
}

static float theta(const axis_t *x)       /* motor angle from the joint zero [rad] */
{
    return (float)(x->cnt - x->cnt_zero)*LSB;
}

void ctrl_init(void)
{
    uint16_t ang[4]; uint8_t sts[4];
    memset(ax_, 0, sizeof(ax_));
    mt6701_read_all(ang, sts);
    for (int a = 0; a < S4_NAX; a++) {
        axis_t *x = &ax_[a];
        x->raw_prev = (uint16_t)enc_raw(a, ang[a]);
        x->cnt = x->raw_prev; x->cnt_zero = x->cnt;        /* joint zero = here (before homing) */
        x->cnt_sync = x->cnt; x->step_sync = 0;            /* field assumed on the rotor        */
        x->kp = S4_KP[a]; x->ki = S4_KI[a];
    }
    float q0[4] = {0, 0, 0, 0};
    traj_reset(q0);
    memset(&st_, 0, sizeof(st_));
}

void ctrl_set_closed_loop(int on)
{
    /* re-sync the field estimate to the rotor so a mode change does not move the axis */
    hal_irq_disable();
    for (int a = 0; a < S4_NAX; a++) {
        ax_[a].cnt_sync = ax_[a].cnt; ax_[a].step_sync = ax_[a].step_pos;
        ax_[a].kslip = 0.0f; ax_[a].integ = 0.0f;
    }
    closed_ = on;
    hal_irq_enable();
}
void ctrl_set_gains(int a, float kp, float ki) { ax_[a].kp = kp; ax_[a].ki = ki; ax_[a].integ = 0.0f; }

void ctrl_isr(void)
{
    const float Tc = 1.0f/S4_F_CTRL, LEADMAX = S4_LEAD_MAX_FS*FS;
    uint16_t ang[4]; uint8_t sts[4];
    uint32_t bad = mt6701_read_all(ang, sts);
    float qr[4], qdr[4];
    traj_tick(qr, qdr);
    for (int a = 0; a < S4_NAX; a++) {
        axis_t *x = &ax_[a];
        if (!(S4_ENC_CHECK_CRC && (bad & (1u << a)))) {     /* skip a corrupted sample */
            int32_t r = enc_raw(a, ang[a]);
            int32_t dd = r - (int32_t)x->raw_prev;
            dd = ((dd + ENC_HALF) & (ENC_FULL - 1)) - ENC_HALF;
            x->cnt += dd; x->raw_prev = (uint16_t)r;
        } else {
            st_.enc_crc_err++;
        }
        float th = theta(x);
        x->west = (1.0f - S4_VEL_FILT)*x->west + S4_VEL_FILT*(th - x->th_old)/Tc;
        x->th_old = th;
        float thf = (float)(x->cnt_sync - x->cnt_zero)*LSB + (float)(x->step_pos - x->step_sync)*DSTEP;
        float lead = thf - th;
        float kn = roundf(lead/PE);                          /* slip detection          */
        if (fabsf(lead/PE - x->kslip) > 0.75f) { x->slips += (uint32_t)fabsf(kn - x->kslip); x->kslip = kn; }

        float N = S4_GEAR[a], f;
        if (x->jog_on) {                                     /* homing jog               */
            x->jog_q += x->jog_v*Tc; qr[a] = x->jog_q; qdr[a] = x->jog_v;
            if (!x->latch_ok && hal_home_switch(a)) { x->latch_ok = 1; x->latch_cnt = x->cnt; x->jog_v = 0.0f; }
        }
        float e = N*qr[a] - th;
        if (closed_ || x->jog_on) {
            float w = N*qdr[a] + x->kp*e + x->ki*x->integ;
            float fend = thf + w*Tc;
            float le = wrap_e(fend - (th + x->west*Tc));
            if (le >  LEADMAX) fend -= le - LEADMAX;
            if (le < -LEADMAX) fend += -LEADMAX - le;
            f = (fend - thf)/Tc/DSTEP;
            int lim = (fabsf(f) > S4_F_STEP_MAX) || (fabsf(le) > LEADMAX);
            if (f >  S4_F_STEP_MAX) f =  S4_F_STEP_MAX;
            if (f < -S4_F_STEP_MAX) f = -S4_F_STEP_MAX;
            if (!lim) x->integ += e*Tc;                      /* anti-windup              */
        } else {                                             /* plain open-loop stepping */
            f = (N*qr[a] + N*qdr[a]*Tc - thf)/Tc/DSTEP;
            if (f >  S4_F_STEP_MAX) f =  S4_F_STEP_MAX;
            if (f < -S4_F_STEP_MAX) f = -S4_F_STEP_MAX;
        }
        x->rate = f;
        st_.q_enc[a] = th/N; st_.q_ref[a] = qr[a];
        st_.lead_fs[a] = wrap_e(lead)/FS; st_.step_rate[a] = f; st_.slips[a] = x->slips;
    }
    st_.ticks++;
}

void step_isr(void)
{
    const float dt = 1.0f/S4_F_STEP_ISR;
    uint32_t mask = 0;
    for (int a = 0; a < S4_NAX; a++) {
        axis_t *x = &ax_[a];
        x->acc += x->rate*dt;
        int s = 0;
        if (x->acc >= 1.0f) { s = 1; x->acc -= 1.0f; }
        else if (x->acc <= -1.0f) { s = -1; x->acc += 1.0f; }
        if (s != 0) {
            if (s != x->dir) { x->dir = s; hal_dir_write(a, (s > 0) ^ S4_DIR_INVERT[a]); }
            mask |= 1u << a;
            x->step_pos += s;
        }
    }
    if (mask) hal_step_pulse(mask);
}

void ctrl_get_status(ctrl_status_t *s)
{
    hal_irq_disable(); *s = st_; hal_irq_enable();
}

void ctrl_jog(int a, float v)
{
    hal_irq_disable();
    axis_t *x = &ax_[a];
    if (v != 0.0f) {
        if (!x->jog_on) { x->jog_q = theta(x)/S4_GEAR[a]; x->latch_ok = 0; }
        x->jog_on = 1; x->jog_v = v;
    } else {
        x->jog_on = 0; x->jog_v = 0.0f;
    }
    hal_irq_enable();
}

int ctrl_home_latched(int a, int32_t *count)
{
    if (!ax_[a].latch_ok) return 0;
    *count = ax_[a].latch_cnt;
    return 1;
}

void ctrl_redefine(int a, int32_t count_at, float q_at)
{
    /* the encoder count 'count_at' becomes joint position q_at */
    hal_irq_disable();
    axis_t *x = &ax_[a];
    int32_t z = count_at - (int32_t)lroundf(S4_GEAR[a]*q_at/LSB);
    x->th_old += (float)(x->cnt_zero - z)*LSB;      /* keep the velocity filter continuous */
    x->cnt_zero = z;
    x->integ = 0.0f;
    hal_irq_enable();
}

void ctrl_hold_here(void)
{
    float q[4];
    hal_irq_disable();
    for (int a = 0; a < S4_NAX; a++) {
        ax_[a].jog_on = 0; ax_[a].integ = 0.0f;
        q[a] = theta(&ax_[a])/S4_GEAR[a];
    }
    traj_reset(q);
    hal_irq_enable();
}
