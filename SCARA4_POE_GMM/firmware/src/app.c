/* app.c - start-up, homing and the host command interface.
 *
 * Commands (one per line, units deg / mm / s):
 *   HOME                          home Z, J1, J2 on their switches (J3: current = 0)
 *   MOVEJ j1 z j2 j3 [dwell]      joint move (deg, mm, deg, deg), relative to home pose
 *   MOVEP x y z yaw [dwell]       tool-tip move in world mm / deg, using the calibrated
 *                                 model (inverse kinematics of the POE-P-GMM model)
 *   MODEL CAL | NOM               IK with calibrated (default) or nominal model
 *   LOOP CLOSED | OPEN            closed-loop (default) or plain open-loop stepping
 *   SPEED s                       speed scale 0.1 .. 1
 *   GAIN axis kp ki               axis 0..3 = J1, Z, J2, J3
 *   POSE                          joint values from the encoders (for calibration logs:
 *                                 same columns as the CSV of s4_load_measurements.m)
 *   STATUS                        reference, encoder position, lead, slips, CRC errors
 *   SELFTEST                      kinematics self-test against the exported vectors
 * Replies start with "OK" or "ERR". (No stop command: project rule.) */
#include "app.h"
#include "hal.h"
#include "controller.h"
#include "trajectory.h"
#include "kinematics.h"
#include "gmm_comp.h"
#include "tmc2209.h"
#include "s4_config.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define DEG (3.14159265359f/180.0f)
static char line_[128];
static int  nline_ = 0, use_cal_ = 1;
static int  home_state_ = 0, home_i_ = 0, home_ax_ = 0;   /* homing state machine */
static uint32_t home_t0_ = 0;
static const int home_order_[3] = S4_HOME_ORDER;

static void out(const char *fmt, ...)
{
    char b[256];
    va_list ap;
    va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
    hal_host_puts(b);
}

void app_init(void)
{
    out("SCARA4 firmware (POE-P-GMM calibrated kinematics, closed-loop steppers)\r\n");
    for (int a = 0; a < S4_NAX; a++) {
        int r = tmc_init_axis(a);
        out("TMC2209 axis %d (addr %d): %s\r\n", a, S4_TMC_ADDR[a],
            r == 0 ? "OK" : (r == -1 ? "ERR no reply" : "ERR write not confirmed"));
    }
    hal_delay_us(100000);                 /* rotor settles on the field before syncing */
    ctrl_init();
    float e;
    int st = kin_self_test(&e);
    out("Kinematics self-test: %s (max err %.2e), GMM %s\r\n", st == 0 ? "OK" : "ERR",
        (double)e, gmm_available() ? "on" : "off (no calibration exported)");
    out("Ready. Send HOME first.\r\n");
}

static int parse_floats(const char *s, float *v, int nmax)
{
    int n = 0; char *end;
    while (n < nmax) {
        float x = strtof(s, &end);
        if (end == s) break;
        v[n++] = x; s = end;
    }
    return n;
}

static void cmd(char *c)
{
    for (char *p = c; *p; p++) if (*p >= 'a' && *p <= 'z') *p -= 32;
    float v[6]; ctrl_status_t s;
    if (home_state_ && strncmp(c, "STATUS", 6) != 0) { out("ERR homing in progress\r\n"); return; }
    if (strncmp(c, "HOME", 4) == 0) {
        home_state_ = 1; home_i_ = 0; out("OK homing\r\n");
    } else if (strncmp(c, "MOVEJ", 5) == 0) {
        int n = parse_floats(c + 5, v, 5);
        if (n < 4) { out("ERR MOVEJ j1 z j2 j3 [dwell]\r\n"); return; }
        float q[4] = { v[0]*DEG, v[1]*1e-3f, v[2]*DEG, v[3]*DEG };
        if (!kin_in_limits(q)) { out("ERR outside joint limits\r\n"); return; }
        out(traj_push(q, n > 4 ? v[4] : 0.0f) == 0 ? "OK\r\n" : "ERR queue full\r\n");
    } else if (strncmp(c, "MOVEP", 5) == 0) {
        int n = parse_floats(c + 5, v, 5);
        if (n < 4) { out("ERR MOVEP x y z yaw [dwell]\r\n"); return; }
        float p[3] = { v[0]*1e-3f, v[1]*1e-3f, v[2]*1e-3f }, q[4];
        if (kin_ik(p, v[3]*DEG, use_cal_, q) != 0) { out("ERR unreachable\r\n"); return; }
        if (!kin_in_limits(q)) { out("ERR outside joint limits\r\n"); return; }
        if (traj_push(q, n > 4 ? v[4] : 0.0f) != 0) { out("ERR queue full\r\n"); return; }
        out("OK q = %.3f %.3f %.3f %.3f\r\n", (double)(q[0]/DEG), (double)(q[1]*1e3f),
            (double)(q[2]/DEG), (double)(q[3]/DEG));
    } else if (strncmp(c, "MODEL", 5) == 0) {
        use_cal_ = strstr(c, "NOM") ? 0 : 1; out("OK model %s\r\n", use_cal_ ? "CAL" : "NOM");
    } else if (strncmp(c, "LOOP", 4) == 0) {
        int on = strstr(c, "OPEN") ? 0 : 1; ctrl_set_closed_loop(on); out("OK loop %s\r\n", on ? "CLOSED" : "OPEN");
    } else if (strncmp(c, "SPEED", 5) == 0) {
        if (parse_floats(c + 5, v, 1) == 1) { traj_set_speed(v[0]); out("OK\r\n"); } else out("ERR SPEED s\r\n");
    } else if (strncmp(c, "GAIN", 4) == 0) {
        if (parse_floats(c + 4, v, 3) == 3 && v[0] >= 0 && v[0] < 4) { ctrl_set_gains((int)v[0], v[1], v[2]); out("OK\r\n"); }
        else out("ERR GAIN axis kp ki\r\n");
    } else if (strncmp(c, "POSE", 4) == 0) {
        ctrl_get_status(&s);
        out("OK %.4f,%.4f,%.4f,%.4f\r\n", (double)(s.q_enc[0]/DEG), (double)(s.q_enc[1]*1e3f),
            (double)(s.q_enc[2]/DEG), (double)(s.q_enc[3]/DEG));
    } else if (strncmp(c, "STATUS", 6) == 0) {
        ctrl_get_status(&s);
        out("OK ref %.3f %.3f %.3f %.3f | enc %.3f %.3f %.3f %.3f | lead %.2f %.2f %.2f %.2f | "
            "slips %lu %lu %lu %lu | crc_err %lu | %s%s\r\n",
            (double)(s.q_ref[0]/DEG), (double)(s.q_ref[1]*1e3f), (double)(s.q_ref[2]/DEG), (double)(s.q_ref[3]/DEG),
            (double)(s.q_enc[0]/DEG), (double)(s.q_enc[1]*1e3f), (double)(s.q_enc[2]/DEG), (double)(s.q_enc[3]/DEG),
            (double)s.lead_fs[0], (double)s.lead_fs[1], (double)s.lead_fs[2], (double)s.lead_fs[3],
            (unsigned long)s.slips[0], (unsigned long)s.slips[1], (unsigned long)s.slips[2], (unsigned long)s.slips[3],
            (unsigned long)s.enc_crc_err, traj_busy() ? "moving" : "idle", home_state_ ? " homing" : "");
    } else if (strncmp(c, "SELFTEST", 8) == 0) {
        float e; int r = kin_self_test(&e);
        out("%s self-test max err %.2e\r\n", r == 0 ? "OK" : "ERR", (double)e);
    } else if (c[0]) {
        out("ERR unknown command\r\n");
    }
}

static void homing_poll(void)
{
    int32_t cnt;
    switch (home_state_) {
    case 1:                                             /* start next axis */
        if (traj_busy()) return;
        if (home_i_ >= 3) {        /* J3 has no switch: its zero is the power-up position */
            home_state_ = 0; ctrl_hold_here();
            float home[4] = {0, 0, 0, 0}; traj_push(home, 0.0f);
            out("OK homed, moving to the home pose\r\n");
            return;
        }
        home_ax_ = home_order_[home_i_];
        ctrl_hold_here();
        ctrl_jog(home_ax_, S4_HOME_DIR[home_ax_]*S4_HOME_SPEED[home_ax_]);
        home_t0_ = hal_micros(); home_state_ = 2;
        break;
    case 2:                                             /* fast seek */
    case 4:                                             /* slow seek (1/10 speed) */
        if (ctrl_home_latched(home_ax_, &cnt)) {
            ctrl_jog(home_ax_, 0.0f);
            ctrl_redefine(home_ax_, cnt, S4_HOME_POS[home_ax_]);
            ctrl_hold_here();
            float q[4]; traj_last_target(q);
            q[home_ax_] -= S4_HOME_DIR[home_ax_]*S4_HOME_BACKOFF[home_ax_];
            traj_push(q, 0.2f);
            if (home_state_ == 2) { home_state_ = 3; break; }
            out("OK axis %d homed\r\n", home_ax_);
            home_i_++; home_state_ = 1;
        } else if (hal_micros() - home_t0_ > 90000000u) {
            ctrl_jog(home_ax_, 0.0f); ctrl_hold_here();
            out("ERR axis %d: switch not found\r\n", home_ax_); home_state_ = 0;
        }
        break;
    case 3:                                             /* backed off: approach slowly */
        if (traj_busy()) return;
        ctrl_hold_here();
        ctrl_jog(home_ax_, 0.1f*S4_HOME_DIR[home_ax_]*S4_HOME_SPEED[home_ax_]);
        home_t0_ = hal_micros(); home_state_ = 4;
        break;
    default: break;
    }
}

int app_busy(void) { return home_state_ != 0 || traj_busy(); }

void app_poll(void)
{
    int ch;
    while ((ch = hal_host_getc()) >= 0) {
        if (ch == '\r' || ch == '\n') {
            line_[nline_] = 0; if (nline_) cmd(line_); nline_ = 0;
        } else if (nline_ < (int)sizeof(line_) - 1) {
            line_[nline_++] = (char)ch;
        }
    }
    homing_poll();
}
