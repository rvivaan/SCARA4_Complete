/* hal_host.c - PC implementation of hal.h with a simulated SCARA4 for testing the
 * firmware without hardware: stepper rotors follow their field with a lag, MT6701
 * SSI frames are produced bit by bit (with CRC), the TMC2209 UART is emulated at
 * register level (echo, IFCNT, replies with CRC), and home switches trip at their
 * joint positions. */
#include "hal.h"
#include "s4_config.h"
#include "mt6701.h"
#include "tmc2209.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI_F 3.14159265359
double sim_t = 0.0;                              /* simulated time [s]               */
double sim_thm[4], sim_wm[4], sim_qzero[4];      /* rotor angle, speed, joint offset */
double sim_enc_off[4];                           /* encoder magnet offset            */
static double err_prev[4];
long   sim_steps[4];
int    sim_dir[4];
static uint32_t frame_[4]; static int bit_ = 0, clk_ = 1, csn_ = 1;
static uint8_t rx_[256]; static int rxh_ = 0, rxt_ = 0;     /* TMC UART receive    */
static uint8_t tx_[16];  static int ntx_ = 0;
static uint32_t reg_[4][128], ifcnt_[4];
static char host_in_[4096]; static int hin_ = 0, hout_ = 0;
static const double DSTEP = 2.0*PI_F/(S4_FULLSTEPS*S4_USTEP);

static void push_rx(uint8_t b) { rx_[rxh_] = b; rxh_ = (rxh_ + 1) & 255; }

void hal_init(void)
{
    for (int a = 0; a < 4; a++) {
        sim_qzero[a] = (a == 1) ? 0.020 : (a == 3 ? 0.0 : 0.10*(a + 1)); /* power-up pose; J3 aligned by hand */
        sim_thm[a] = S4_GEAR[a]*sim_qzero[a];
        sim_enc_off[a] = 1.234*(a + 1);
    }
}
void hal_start_timers(void (*s)(void), void (*c)(void)) { (void)s; (void)c; }
uint32_t hal_micros(void) { return (uint32_t)(sim_t*1e6); }
void hal_delay_us(uint32_t us) { (void)us; }

double sim_joint(int a) { return sim_thm[a]/S4_GEAR[a]; }  /* true joint position */
void sim_shove(int a, double d) { sim_thm[a] += d; err_prev[a] -= d; }  /* knock the rotor */

void sim_plant_step(double dt)                   /* rotor follows the field (2nd order) */
{
    for (int a = 0; a < 4; a++) {
        double thf = S4_GEAR[a]*sim_qzero[a] + sim_steps[a]*DSTEP;
        double err = thf - sim_thm[a];
        /* magnetic spring: torque ~ sin(50*err); damping acts on the field-rotor error */
        double acc = 4.0e5*sin(50.0*err)/50.0 + 900.0*(err - err_prev[a])/dt;
        err_prev[a] = err;
        sim_wm[a] += acc*dt; sim_thm[a] += sim_wm[a]*dt;
    }
}

void hal_dir_write(int a, int level) { sim_dir[a] = level ? 1 : -1; }
void hal_step_pulse(uint32_t m)
{
    for (int a = 0; a < 4; a++) if (m & (1u << a)) sim_steps[a] += sim_dir[a];
}

static uint32_t make_frame(int a)
{
    double th = sim_thm[a] + sim_enc_off[a];
    double r = fmod(th, 2*PI_F); if (r < 0) r += 2*PI_F;
    uint32_t ang = (uint32_t)floor(r/(2*PI_F)*16384.0) & 0x3FFF;
    if (S4_ENC_INVERT[a]) ang = (16384 - ang) & 0x3FFF;
    uint32_t d18 = (ang << 4) | 0x0;                /* status 0 = magnet OK */
    return (d18 << 6) | mt6701_crc6(d18);
}
void hal_ssi_csn(int l)
{
    if (!l && csn_) { for (int a = 0; a < 4; a++) frame_[a] = make_frame(a); bit_ = 0; }
    csn_ = l;
}
void hal_ssi_clk(int l)
{
    if (l && !clk_ && !csn_) bit_++;                 /* rising edge: next bit appears */
    clk_ = l;
}
uint32_t hal_ssi_data(void)
{
    uint32_t d = 0;
    for (int a = 0; a < 4; a++) if (bit_ < 24 && ((frame_[a] >> (23 - bit_)) & 1u)) d |= 1u << a;
    return d;
}
void hal_ssi_halfbit_delay(void) { }

void hal_tmc_uart_write(const uint8_t *b, int n)
{
    for (int i = 0; i < n; i++) { push_rx(b[i]); tx_[ntx_++] = b[i]; }   /* echo */
    if (ntx_ == 8 && (tx_[2] & 0x80) && tmc_crc8(tx_, 7) == tx_[7] && tx_[1] < 4) {
        reg_[tx_[1]][tx_[2] & 0x7F] = ((uint32_t)tx_[3] << 24) | ((uint32_t)tx_[4] << 16) | ((uint32_t)tx_[5] << 8) | tx_[6];
        ifcnt_[tx_[1]]++; ntx_ = 0;
    } else if (ntx_ == 4 && !(tx_[2] & 0x80) && tmc_crc8(tx_, 3) == tx_[3] && tx_[1] < 4) {
        uint32_t v = (tx_[2] == TMC_IFCNT) ? (ifcnt_[tx_[1]] & 0xFF) : reg_[tx_[1]][tx_[2]];
        uint8_t r[8] = { 0x05, 0xFF, tx_[2], (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v, 0 };
        r[7] = tmc_crc8(r, 7);
        for (int i = 0; i < 8; i++) push_rx(r[i]);
        ntx_ = 0;
    }
    if (ntx_ >= 8) ntx_ = 0;
}
int hal_tmc_uart_read(uint8_t *b, int n, uint32_t t) { (void)t; int k = 0; while (k < n && rxt_ != rxh_) { b[k++] = rx_[rxt_]; rxt_ = (rxt_ + 1) & 255; } return k; }
void hal_tmc_uart_flush_rx(void) { rxt_ = rxh_; ntx_ = 0; }
uint32_t sim_tmc_reg(int addr, int reg) { return reg_[addr][reg]; }

int hal_home_switch(int a)
{
    if (S4_HOME_DIR[a] == 0) return 0;
    double q = sim_joint(a);
    return S4_HOME_DIR[a] > 0 ? q >= S4_HOME_POS[a] : q <= S4_HOME_POS[a];
}

void sim_host_send(const char *s) { while (*s) { host_in_[hin_++ & 4095] = *s++; } }
int hal_host_getc(void) { if (hout_ == hin_) return -1; return (unsigned char)host_in_[hout_++ & 4095]; }
void hal_host_puts(const char *s) { printf("[%7.3f s] %s", sim_t, s); }
void hal_irq_disable(void) { }
void hal_irq_enable(void) { }
