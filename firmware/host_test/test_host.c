/* test_host.c - runs the real firmware sources against the simulated robot.
 * Build: make -f Makefile.host && ./s4_host_test */
#include "hal.h"
#include "app.h"
#include "controller.h"
#include "kinematics.h"
#include "s4_config.h"
#include "tmc2209.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

extern double sim_t, sim_thm[4], sim_qzero[4];
double sim_joint(int a);
void   sim_plant_step(double dt);
void   sim_host_send(const char *s);
void   sim_shove(int a, double d);
uint32_t sim_tmc_reg(int addr, int reg);

static void run(double seconds)                  /* 1 ms control tick, 40 step ISRs */
{
    long n = (long)(seconds*1000.0 + 0.5);
    for (long k = 0; k < n; k++) {
        for (int i = 0; i < 40; i++) { step_isr(); sim_plant_step(25e-6); sim_t += 25e-6; }
        ctrl_isr();
        app_poll();
    }
}
static int wait_idle(double tmax)
{
    double t0 = sim_t; run(0.05);
    while (app_busy() && sim_t - t0 < tmax) run(0.05);
    run(0.3);
    return !app_busy();
}
#define CHECK(c, ...) do { printf((c) ? "  PASS " : "  FAIL "); printf(__VA_ARGS__); printf("\n"); fails += !(c); } while (0)

int main(void)
{
    int fails = 0;
    hal_init(); app_init();
    printf("\n== TMC2209 register check ==\n");
    CHECK((sim_tmc_reg(0, TMC_CHOPCONF) >> 24 & 0xF) == 4, "CHOPCONF MRES = 16 microsteps");
    CHECK((sim_tmc_reg(1, TMC_IHOLD_IRUN) >> 8 & 0x1F) == tmc_current_to_cs(1.0f), "Z IRUN code %lu (1.0 A)",
          (unsigned long)(sim_tmc_reg(1, TMC_IHOLD_IRUN) >> 8 & 0x1F));
    float e; CHECK(kin_self_test(&e) == 0, "FK + GMM vs Python reference: max err %.2e m", (double)e);

    printf("\n== homing ==\n");
    sim_host_send("HOME\n");
    CHECK(wait_idle(120.0), "homing finished");
    ctrl_status_t s; ctrl_get_status(&s);
    for (int a = 0; a < 3; a++)
        CHECK(fabs(s.q_enc[a] - sim_joint(a) + 0.0) < 2e-3*(a == 1 ? 0.01 : 1.0) + 1e-4,
              "axis %d firmware frame = true joint (err %.2e)", a, s.q_enc[a] - sim_joint(a));

    printf("\n== MOVEP to the 3x3 rack with the calibrated model ==\n");
    FILE *f = fopen("test_calib/rack_targets.json", "r");
    double P[9][3], Qx[9][4]; int nv = 0;
    if (f) {
        char buf[200000]; size_t n = fread(buf, 1, sizeof(buf) - 1, f); buf[n] = 0; fclose(f);
        char *c = buf;
        while (nv < 9 && (c = strstr(c, "[\n  ["))) {
            sscanf(c, "[\n  [ %lf , %lf , %lf ] , [ %lf , %lf , %lf , %lf ]", &P[nv][0], &P[nv][1], &P[nv][2],
                   &Qx[nv][0], &Qx[nv][1], &Qx[nv][2], &Qx[nv][3]);
            c++; nv++;
        }
    }
    CHECK(nv == 9, "read %d rack targets", nv);
    double worst = 0, worstq = 0;
    for (int v = 0; v < nv; v++) {
        char cmd[128];
        snprintf(cmd, sizeof cmd, "MOVEP %.4f %.4f %.4f %.4f 0.2\n", P[v][0]*1e3, P[v][1]*1e3, P[v][2]*1e3,
                 -1.278870461e-01*180.0/3.14159265359);
        sim_host_send(cmd); wait_idle(30.0);
        float qt[4], g[4][4];
        for (int a = 0; a < 4; a++) qt[a] = (float)sim_joint(a);
        kin_fk(qt, 1, g);
        double ep = sqrt(pow(g[0][3] - P[v][0], 2) + pow(g[1][3] - P[v][1], 2) + pow(g[2][3] - P[v][2], 2));
        double eq = 0; for (int a = 0; a < 4; a++) { double d = fabs(qt[a] - Qx[v][a]); if (a == 1) d *= 10; if (d > eq) eq = d; }
        if (ep > worst) worst = ep;
        if (eq > worstq) worstq = eq;
    }
    CHECK(worstq < 2e-3, "firmware IK = Python IK for every vial (max diff %.2e rad / 0.1 m)", worstq);
    CHECK(worst < 0.1e-3, "tool tip on target, model frame (worst %.3f mm)", worst*1e3);

    printf("\n== step-loss recovery: shove J1 by 3 electrical periods ==\n");
    for (int loop = 1; loop >= 0; loop--) {
        sim_host_send(loop ? "LOOP CLOSED\n" : "LOOP OPEN\n");
        sim_host_send("MOVEJ 10 -20 20 0 0.1\n"); wait_idle(30.0);
        double before = sim_joint(0);
        sim_shove(0, -3.0*2.0*3.14159265359/50.0);           /* rotor knocked back 12 full steps */
        run(1.0);
        double err = (sim_joint(0) - 10.0*3.14159265359/180.0)*180.0/3.14159265359;
        (void)before;
        if (loop) CHECK(fabs(err) < 0.02, "closed loop recovers (J1 error %.4f deg)", err);
        else      CHECK(fabs(err + 1.08) < 0.02, "open loop keeps the loss (J1 error %.3f deg = 12 full steps x 1.8 / 20)", err);
    }
    sim_host_send("LOOP CLOSED\nSTATUS\nPOSE\n"); run(0.1);
    printf("\n%s: %d failure(s)\n", fails ? "FAILED" : "ALL HOST TESTS PASSED", fails);
    return fails != 0;
}
