#ifndef S4_CONTROLLER_H
#define S4_CONTROLLER_H
#include <stdint.h>
typedef struct {
    float    q_enc[4];      /* joint position from the encoders                  */
    float    q_ref[4];      /* trajectory reference                              */
    float    lead_fs[4];    /* field lead over rotor [full steps]                */
    float    step_rate[4];  /* commanded STEP rate [Hz]                          */
    uint32_t slips[4];      /* electrical periods slipped (4 full steps each)    */
    uint32_t enc_crc_err;   /* MT6701 CRC failures                               */
    uint32_t ticks;
} ctrl_status_t;

void ctrl_init(void);                 /* call after the drivers are enabled       */
void ctrl_isr(void);                  /* 1 kHz                                     */
void step_isr(void);                  /* 40 kHz                                    */
void ctrl_set_closed_loop(int on);
void ctrl_set_gains(int axis, float kp, float ki);
void ctrl_get_status(ctrl_status_t *s);
void ctrl_jog(int axis, float vel);   /* homing: constant joint velocity (0 = off) */
int  ctrl_home_latched(int axis, int32_t *count);
void ctrl_redefine(int axis, int32_t count_at, float q_at); /* set joint zero     */
void ctrl_hold_here(void);            /* reference := current encoder position     */
#endif
