/* main.c: SCARA4 open-loop controller v5.4, MAX32690 EV kit, single file.
 *
 * Driver mapping (J1 and J2 swapped):
 *   J1: M3  STEP P2.28, DIR P2.29, EN P0.10, TMC2209 address 2, 1/16
 *   Z : M2  STEP P2.24, DIR P2.25, EN P0.23, TMC2209 address 1, 1/16
 *   J2: M1  STEP P0.7,  DIR P0.8,  EN P2.26, TMC2209 address 0, 1/32
 *
 * v5.4: per-driver EN control (active low: LOW = on, HIGH = off). EN pins are
 *       driven LOW at boot, so drivers behave as when EN was tied to GND.
 *       Remove each EN-to-GND link before wiring EN to the MCU.
 *       Enable state is verified through the driver's IOIN.ENN bit.
 * v5.3: J2 scale calibrated with J2_CAL = 0.5 (J2 travelled 2x the commanded angle).
 *
 * DIR_INVERT = { true, false, true } fixes the mirrored x-axis.
 * TMC UART: P0.9 TX -> 1 kohm -> shared PDN_UART bus; P2.11 RX -> bus. 19200 baud.
 * Console: 115200 8N1 with the existing APB baud workaround.
 * project.mk: PROJ_LDFLAGS += -u _printf_float -u _scanf_float
 *
 * Commands: ZERO, MOVE x y z, MOVEJ j1 z j2, WHERE, SPEED p, DRV, DIAG, EN,
 *           FAULTS, FAULTS CLEAR, CLEAR,
 *           ENABLE J1|Z|J2|ALL, DISABLE J1|J2, DISABLE Z CONFIRM, DISABLE ALL CONFIRM,
 *           OFF (J1+J2), ON (all), OFF ALL CONFIRM.
 * Disabling Z drops the carriage (lead screw not self-locking): support it first.
 * All commands except WHERE are refused while moving. No stop command.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

#include "mxc_device.h"
#include "mxc_delay.h"
#include "gpio.h"
#include "tmr.h"
#include "uart.h"
#include "nvic_table.h"
#include "board.h"

#define USE_BOARD_BUTTON 1
#if USE_BOARD_BUTTON
#include "pb.h"
#endif

#define NAX               3
#define CONSOLE_BAUD      115200u
#define CLOCK_CORRECTION  1.10f
#define TMC_BAUD          19200u
#define GAP_MS            2u
#define ISR_HZ            40000u
#define STEP_RATE_MAX     20000.0f
#define STEP_RATE_MIN     100.0f
#define DEG               0.01745329252f
#define RSENSE            0.11f
#define LOG_LEN           32u
#define EN_SETTLE_MS      2u

#define BASE_X            42.5f
#define L1                228.0f
#define L2                136.5f
#define TIP_Z             40.967f
#define REACH_MARGIN      2.0f

/* J2 measured: travelled 2x the commanded angle at 16297.466 pulses/rad. */
#define J2_CAL            0.5f

enum { J1, ZA, J2 };

static const char *const NAME[NAX] = { "J1", "Z", "J2" };

/* Axis order J1, Z, J2. J1 on M3 (addr 2), J2 on M1 (addr 0). */
static const uint8_t ADDR[NAX] = { 2u, 1u, 0u };

static const uint8_t MRES[NAX] = { 4u, 4u, 3u };   /* J1 1/16, Z 1/16, J2 1/32 */
static const float SCALE[NAX] = { 10185.916f, 400.0f, 16297.466f * J2_CAL };
static const float VMAX[NAX] = { 1.5f, 30.0f, 2.0f };
static const float AMAX[NAX] = { 8.0f, 400.0f, 10.0f };
static const float IRUN[NAX] = { 0.6f, 0.6f, 0.6f };
static const float IHOLD[NAX] = { 0.4f, 0.5f, 0.4f };
static const bool DIR_INVERT[NAX] = { false, false, true };

/* Assumed limits from the straight +Y home: degrees, mm, degrees. */
static const float QMIN[NAX] = { -121.7f, -100.0f, -145.6f };
static const float QMAX[NAX] = {   88.3f,  100.0f,    5.0f };

typedef struct {
    mxc_gpio_regs_t *port;
    uint32_t mask;
} pin_t;

static const pin_t STEP[NAX] = {
    { MXC_GPIO2, MXC_GPIO_PIN_28 },   /* J1 -> M3 STEP */
    { MXC_GPIO2, MXC_GPIO_PIN_24 },   /* Z  -> M2 STEP */
    { MXC_GPIO0, MXC_GPIO_PIN_7  }    /* J2 -> M1 STEP */
};

static const pin_t DIR[NAX] = {
    { MXC_GPIO2, MXC_GPIO_PIN_29 },   /* J1 -> M3 DIR */
    { MXC_GPIO2, MXC_GPIO_PIN_25 },   /* Z  -> M2 DIR */
    { MXC_GPIO0, MXC_GPIO_PIN_8  }    /* J2 -> M1 DIR */
};

/* EN pins (active low): LOW = driver on, HIGH = driver off. */
static const pin_t EN[NAX] = {
    { MXC_GPIO0, MXC_GPIO_PIN_10 },   /* J1 -> M3 EN */
    { MXC_GPIO0, MXC_GPIO_PIN_23 },   /* Z  -> M2 EN */
    { MXC_GPIO2, MXC_GPIO_PIN_26 }    /* J2 -> M1 EN */
};

static const pin_t TX = { MXC_GPIO0, MXC_GPIO_PIN_9 };
static const pin_t RX = { MXC_GPIO2, MXC_GPIO_PIN_11 };

#define TB_TMR    MXC_TMR1
#define STEP_TMR  MXC_TMR0
#define STEP_IRQ  TMR0_IRQn

#define R_GCONF     0x00u
#define R_GSTAT     0x01u
#define R_IFCNT     0x02u
#define R_NODECONF  0x03u
#define R_IOIN      0x06u
#define R_IHOLD     0x10u
#define R_TPD       0x11u
#define R_MSCNT     0x6Au
#define R_CHOP      0x6Cu
#define R_DRV       0x6Fu

#define GCONF_VAL     0x1C0u
#define GCONF_MASK    0x3FFu
#define CHOP_BASE     0x10000053u
#define CHOP_MASK     0x3F0387FFu
#define SENDDELAY_VAL (2u << 8)
#define TPOWERDOWN    20u
#define IHOLDDELAY    6u
#define IOIN_ENN      (1u << 0)
#define IOIN_SPREAD   (1u << 8)
#define GCONF_SPREAD  (1u << 2)

enum {
    F_UART   = 1u << 0,
    F_RESET  = 1u << 1,
    F_DRVERR = 1u << 2,
    F_UVCP   = 1u << 3,
    F_OT     = 1u << 4,
    F_SHORT  = 1u << 5,
    F_CONFIG = 1u << 6,
    F_ENN    = 1u << 7,
    F_PHASE  = 1u << 8
};

/* Faults that can really lose position: these clear the home reference. */
#define LOSES_POSITION (F_UART | F_RESET | F_CONFIG | F_DRVERR | \
                        F_OT | F_SHORT | F_UVCP | F_ENN)

typedef struct {
    uint32_t io, gs, ds, chop, gconf;
    uint16_t phase0, phase1, expected;
    bool regs_valid, phase_valid;
} snapshot_t;

typedef struct {
    uint32_t move;
    unsigned axis, flags;
    int32_t steps;
    snapshot_t s;
} fault_t;

static uint32_t ticks_ms, bit_ticks;
static uint32_t chop_wanted[NAX];
static bool configured[NAX], powered[NAX], homed, pending_done;
static float speed_fraction = 0.30f;
static uint32_t move_no, fault_count;
static fault_t faults[LOG_LEN];

static int32_t move_steps[NAX];
static uint32_t phase_before[NAX];
static bool phase_before_ok[NAX];

static volatile bool active;
static volatile int32_t position[NAX];
static uint32_t pulse_mask;

static struct {
    uint32_t count[NAX], error[NAX], total, done;
    int direction[NAX];
    float rate, cap, accel, phase;
} motion;

static void ms(uint32_t n)
{
    MXC_Delay(MXC_DELAY_MSEC(n));
}

static void pin_write(pin_t p, bool high)
{
    if (high) p.port->out_set = p.mask;
    else p.port->out_clr = p.mask;
}

static void gpio_setup(pin_t p, bool output, bool high)
{
    p.port->outen_clr = p.mask;
    pin_write(p, high);
    p.port->en0_set = p.mask;
    p.port->en1_clr = p.mask;
    p.port->en2_clr = p.mask;
    p.port->vssel |= p.mask;
    p.port->inen |= p.mask;
    if (output) p.port->outen_set = p.mask;
}

/* EN is active low: on = LOW. */
static void en_write(int i, bool on)
{
    pin_write(EN[i], !on);
}

static uint32_t gconf_expected(uint32_t ioin)
{
    return GCONF_VAL | ((ioin & IOIN_SPREAD) ? GCONF_SPREAD : 0u);
}

/* ---------------- TMC software UART ---------------- */

static uint32_t now(void)
{
    return MXC_TMR_GetCount(TB_TMR);
}

static void wait_until(uint32_t t)
{
    while ((int32_t)(now() - t) < 0) { }
}

static bool rx_high(void)
{
    return (RX.port->in & RX.mask) != 0u;
}

static bool timebase_init(void)
{
    mxc_tmr_cfg_t c = {
        .pres = TMR_PRES_1, .mode = TMR_MODE_CONTINUOUS,
        .bitMode = TMR_BIT_MODE_32, .clock = MXC_TMR_APB_CLK,
        .cmp_cnt = 0xFFFFFFFFu, .pol = 0
    };

    MXC_TMR_Shutdown(TB_TMR);
    if (MXC_TMR_Init(TB_TMR, &c, false) != 0) return false;
    MXC_TMR_Start(TB_TMR);

    uint32_t t0 = now();
    ms(10);
    ticks_ms = (now() - t0) / 10u;
    bit_ticks = ticks_ms * 1000u / TMC_BAUD;
    return bit_ticks != 0u;
}

static void uart_send(const uint8_t *d, unsigned n)
{
    uint32_t t = now();

    for (unsigned i = 0; i < n; ++i) {
        unsigned frame = ((unsigned)d[i] << 1) | (1u << 9);
        for (unsigned b = 0; b < 10; ++b) {
            pin_write(TX, ((frame >> b) & 1u) != 0u);
            t += bit_ticks;
            wait_until(t);
        }
    }

    pin_write(TX, true);
}

static bool uart_recv(uint8_t *v, uint32_t timeout)
{
    uint32_t start = now();
    while (rx_high()) {
        if (now() - start >= timeout) return false;
    }

    uint32_t t = now() + bit_ticks / 2u;
    wait_until(t);
    if (rx_high()) return false;

    unsigned x = 0;
    for (unsigned b = 0; b < 8; ++b) {
        t += bit_ticks;
        wait_until(t);
        if (rx_high()) x |= 1u << b;
    }

    wait_until(t + bit_ticks);
    if (!rx_high()) return false;

    *v = (uint8_t)x;
    return true;
}

static uint8_t crc8(const uint8_t *d, unsigned n)
{
    uint8_t crc = 0;
    for (unsigned i = 0; i < n; ++i) {
        uint8_t b = d[i];
        for (unsigned j = 0; j < 8; ++j) {
            unsigned mix = ((crc >> 7) ^ b) & 1u;
            crc = (uint8_t)((crc << 1) ^ (mix ? 0x07u : 0u));
            b >>= 1;
        }
    }
    return crc;
}

/* Call only while the step engine is idle. */
static bool rd(uint8_t a, uint8_t reg, uint32_t *value)
{
    for (unsigned k = 0; k < 3; ++k) {
        uint8_t q[4] = { 0x05u, a, reg, 0u }, r[8];
        unsigned n = 0;
        q[3] = crc8(q, 3);

        ms(GAP_MS);
        __disable_irq();
        uart_send(q, 4);
        while (n < 8 && uart_recv(&r[n],
               n ? bit_ticks * 20u : ticks_ms * 5u)) ++n;
        __enable_irq();

        if (n == 8 && r[0] == 0x05u && r[1] == 0xFFu &&
            r[2] == reg && r[7] == crc8(r, 7)) {
            *value = ((uint32_t)r[3] << 24) | ((uint32_t)r[4] << 16) |
                     ((uint32_t)r[5] << 8) | (uint32_t)r[6];
            return true;
        }

        ms(3);
    }
    return false;
}

static bool wr(uint8_t a, uint8_t reg, uint32_t value)
{
    for (unsigned k = 0; k < 3; ++k) {
        uint32_t before, after;
        if (!rd(a, R_IFCNT, &before)) continue;

        uint8_t p[8] = {
            0x05u, a, (uint8_t)(reg | 0x80u),
            (uint8_t)(value >> 24), (uint8_t)(value >> 16),
            (uint8_t)(value >> 8), (uint8_t)value, 0u
        };
        p[7] = crc8(p, 7);

        ms(GAP_MS);
        __disable_irq();
        uart_send(p, 8);
        __enable_irq();
        ms(GAP_MS);

        if (rd(a, R_IFCNT, &after) && (uint8_t)(after - before) == 1u)
            return true;
    }
    return false;
}

static uint32_t current_code(float amps, bool vsense)
{
    float vfs = vsense ? 0.180f : 0.325f;
    float cs = amps * 32.0f * 1.41421356f * (RSENSE + 0.02f) / vfs - 1.0f;
    return (uint32_t)lroundf(fminf(31.0f, fmaxf(0.0f, cs)));
}

static bool setup_write(int i, uint8_t reg, uint32_t value, const char *name)
{
    if (wr(ADDR[i], reg, value)) return true;

    printf("SETUP %s write failed: %s reg=0x%02X value=0x%08lX"
           " (IFCNT not confirmed)\r\n",
           NAME[i], name, (unsigned)reg, (unsigned long)value);
    return false;
}

/* Driver must be enabled (EN low) before calling.
 * 0 = configured, -1 = IOIN failed, -2 = write failed,
 * -3 = verification read failed, -4 = verification mismatch. */
static int tmc_setup(int i)
{
    uint8_t a = ADDR[i];
    uint32_t io = 0, c = 0, g = 0, gs = 0;
    configured[i] = false;
    powered[i] = false;

    if (!rd(a, R_IOIN, &io)) {
        printf("SETUP %s UART read failed: IOIN\r\n", NAME[i]);
        return -1;
    }
    if ((io >> 24) != 0x21u) {
        printf("SETUP %s unexpected IOIN=0x%08lX\r\n",
               NAME[i], (unsigned long)io);
        return -1;
    }

    bool vsense = IRUN[i] <= 0.9f && IHOLD[i] <= 0.9f;
    uint32_t chop = (CHOP_BASE & ~(0xFu << 24)) |
                    ((uint32_t)MRES[i] << 24) |
                    (vsense ? (1u << 17) : 0u);
    uint32_t ih = current_code(IHOLD[i], vsense) |
                  (current_code(IRUN[i], vsense) << 8) |
                  (IHOLDDELAY << 16);

    /* Current first, GCONF late, GSTAT cleared last. */
    if (!setup_write(i, R_NODECONF, SENDDELAY_VAL, "NODECONF") ||
        !setup_write(i, R_IHOLD, ih, "IHOLD_IRUN") ||
        !setup_write(i, R_TPD, TPOWERDOWN, "TPOWERDOWN") ||
        !setup_write(i, R_CHOP, chop, "CHOPCONF") ||
        !setup_write(i, R_GCONF, GCONF_VAL, "GCONF") ||
        !setup_write(i, R_GSTAT, 7u, "GSTAT"))
        return -2;

    bool ok_c = rd(a, R_CHOP, &c);
    bool ok_g = rd(a, R_GCONF, &g);
    bool ok_gs = rd(a, R_GSTAT, &gs);
    bool ok_io = rd(a, R_IOIN, &io);

    if (!ok_c || !ok_g || !ok_gs || !ok_io) {
        printf("SETUP %s UART read failed: CHOPCONF=%s GCONF=%s GSTAT=%s IOIN=%s\r\n",
               NAME[i], ok_c ? "OK" : "FAIL", ok_g ? "OK" : "FAIL",
               ok_gs ? "OK" : "FAIL", ok_io ? "OK" : "FAIL");
        return -3;
    }

    uint32_t g_want = gconf_expected(io);
    uint32_t c_diff = (c ^ chop) & CHOP_MASK;
    uint32_t g_diff = (g ^ g_want) & GCONF_MASK;

    if (c_diff || g_diff || (gs & 7u) || (io & IOIN_ENN)) {
        printf("SETUP %s read-back: CHOPCONF=0x%08lX expected=0x%08lX"
               " diff=0x%08lX | GCONF=0x%03lX expected=0x%03lX"
               " diff=0x%03lX | GSTAT=0x%02lX | IOIN=0x%08lX ENN=%u%s\r\n",
               NAME[i],
               (unsigned long)c, (unsigned long)chop, (unsigned long)c_diff,
               (unsigned long)(g & GCONF_MASK), (unsigned long)g_want,
               (unsigned long)g_diff, (unsigned long)(gs & 7u),
               (unsigned long)io, (unsigned)(io & IOIN_ENN),
               (io & IOIN_ENN) ? " (EN pin reads HIGH: check the EN wire)" : "");
        return -4;
    }

    chop_wanted[i] = chop;
    configured[i] = true;
    powered[i] = true;

    printf("%s (addr %u): configured | microsteps 1/%u | enabled\r\n",
           NAME[i], (unsigned)a, 256u >> MRES[i]);

    if (io & IOIN_SPREAD)
        printf("NOTE %s (addr %u): SPREAD pin HIGH - running in SpreadCycle\r\n",
               NAME[i], (unsigned)a);

    return 0;
}

/* ---------------- Enable control ---------------- */

/* Drive EN for the axes in mask, then verify with the driver's IOIN.ENN bit.
 * powered[] follows what the driver actually reports. */
static bool set_enable(uint32_t mask, bool on)
{
    bool ok = true;

    for (int i = 0; i < NAX; ++i) {
        if (!(mask & (1u << i))) continue;

        en_write(i, on);
        ms(EN_SETTLE_MS);

        uint32_t io;
        if (!rd(ADDR[i], R_IOIN, &io) || (io >> 24) != 0x21u) {
            printf("EN %s: pin set %s, driver did not answer - state not confirmed\r\n",
                   NAME[i], on ? "LOW (on)" : "HIGH (off)");
            configured[i] = false;
            powered[i] = false;
            ok = false;
            continue;
        }

        bool drv_on = (io & IOIN_ENN) == 0u;
        powered[i] = drv_on;
        if (drv_on != on) {
            printf("EN %s: pin set %s but driver reads ENN=%u - check the EN wire\r\n",
                   NAME[i], on ? "LOW (on)" : "HIGH (off)", (unsigned)(io & IOIN_ENN));
            ok = false;
        }
    }

    return ok;
}

static void print_en(void)
{
    for (int i = 0; i < NAX; ++i) {
        bool pin_high = (EN[i].port->out & EN[i].mask) != 0u;
        uint32_t io;
        if (rd(ADDR[i], R_IOIN, &io))
            printf("EN %s: pin %s, driver ENN=%u -> %s%s\r\n", NAME[i],
                   pin_high ? "HIGH" : "LOW", (unsigned)(io & IOIN_ENN),
                   (io & IOIN_ENN) ? "disabled" : "enabled",
                   (((io & IOIN_ENN) != 0u) != pin_high) ? " | MISMATCH: check the EN wire" : "");
        else
            printf("EN %s: pin %s, driver did not answer\r\n",
                   NAME[i], pin_high ? "HIGH" : "LOW");
    }
}

static uint32_t axis_mask(const char *s)
{
    if (strcmp(s, "J1") == 0)  return 1u << J1;
    if (strcmp(s, "Z") == 0)   return 1u << ZA;
    if (strcmp(s, "J2") == 0)  return 1u << J2;
    if (strcmp(s, "ALL") == 0) return 0x7u;
    return 0u;
}

static void list_axes(uint32_t mask, char *out, size_t len)
{
    out[0] = '\0';
    for (int i = 0; i < NAX; ++i) {
        if (!(mask & (1u << i))) continue;
        if (out[0]) strncat(out, " ", len - strlen(out) - 1u);
        strncat(out, NAME[i], len - strlen(out) - 1u);
    }
}

static void enable_axes(uint32_t mask)
{
    char who[16];
    list_axes(mask, who, sizeof who);
    bool ok = set_enable(mask, true);
    printf("%s enabled: %s%s\r\n", ok ? "OK" : "ERR", who,
           homed ? "" : " | not homed - put the arm at home and send ZERO");
}

static void disable_axes(uint32_t mask)
{
    char who[16];
    list_axes(mask, who, sizeof who);
    if (mask & (1u << ZA))
        printf("WARNING: Z disabled - the carriage drops unless supported\r\n");
    homed = false;
    bool ok = set_enable(mask, false);
    printf("%s disabled: %s | ZERO required after re-enabling\r\n",
           ok ? "OK" : "ERR", who);
}

/* GUI-compatible power commands. */
static void power_off(bool all)
{
    homed = false;
    if (all) printf("WARNING: Z disabled - the carriage drops unless supported\r\n");
    bool ok = set_enable(all ? 0x7u : ((1u << J1) | (1u << J2)), false);
    printf("%s power OFF: %s%s\r\n", ok ? "OK" : "ERR",
           all ? "J1 Z J2" : "J1 J2 (Z unchanged)",
           ok ? "" : " - driver state not confirmed");
}

static void power_on(void)
{
    homed = false;
    bool ok = set_enable(0x7u, true);
    printf("%s power ON%s. Put the arm straight forward and send ZERO.\r\n",
           ok ? "OK" : "ERR", ok ? "" : " - driver state not confirmed");
}

/* ---------------- Kinematics ---------------- */

static bool in_limits(const float q[NAX])
{
    float u[NAX] = { q[J1] / DEG, q[ZA], q[J2] / DEG };
    for (int i = 0; i < NAX; ++i) {
        if (!isfinite(u[i]) || u[i] < QMIN[i] || u[i] > QMAX[i])
            return false;
    }
    return true;
}

static void fk_xyz(const float q[NAX], float p[3])
{
    float a1 = 90.0f * DEG + q[J1];
    float a2 = a1 + q[J2];
    p[0] = BASE_X + L1 * cosf(a1) + L2 * cosf(a2);
    p[1] = L1 * sinf(a1) + L2 * sinf(a2);
    p[2] = TIP_Z + q[ZA];
}

static bool ik_xyz(const float p[3], float q[NAX])
{
    float x = p[0] - BASE_X, y = p[1];
    float r = hypotf(x, y);

    if (!isfinite(r) || r > L1 + L2 - REACH_MARGIN ||
        r < fabsf(L1 - L2) + REACH_MARGIN)
        return false;

    float c2 = (r * r - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
    float a2 = -acosf(fminf(1.0f, fmaxf(-1.0f, c2)));
    float a1 = atan2f(y, x) -
               atan2f(L2 * sinf(a2), L1 + L2 * cosf(a2));

    q[J1] = remainderf(a1 - 90.0f * DEG, 360.0f * DEG);
    q[ZA] = p[2] - TIP_Z;
    q[J2] = a2;
    return true;
}

/* ---------------- Step engine ---------------- */

static void step_timer_handler(void)
{
    MXC_TMR_ClearFlags(STEP_TMR);

    if (pulse_mask) {
        for (int i = 0; i < NAX; ++i) {
            if (pulse_mask & (1u << i)) pin_write(STEP[i], false);
        }
        pulse_mask = 0;

        if (motion.done == motion.total) {
            active = false;
            return;
        }

        motion.phase += motion.rate / (float)ISR_HZ;
        return;
    }

    if (!active) return;

    const float dt = 1.0f / (float)ISR_HZ;
    float vdec = sqrtf(2.0f * motion.accel *
                       (float)(motion.total - motion.done));
    float vmin = fminf(STEP_RATE_MIN, motion.cap);

    motion.rate = fmaxf(vmin, fminf(motion.cap,
                  fminf(motion.rate + motion.accel * dt, vdec)));
    motion.phase += motion.rate * dt;

    if (motion.phase < 1.0f) return;

    motion.phase -= 1.0f;
    ++motion.done;

    for (int i = 0; i < NAX; ++i) {
        motion.error[i] += motion.count[i];
        if (motion.error[i] >= motion.total) {
            motion.error[i] -= motion.total;
            pin_write(STEP[i], true);
            pulse_mask |= 1u << i;
            position[i] += motion.direction[i];
        }
    }
}

static bool step_timer_start(void)
{
    mxc_tmr_cfg_t c = {
        .pres = TMR_PRES_1, .mode = TMR_MODE_CONTINUOUS,
        .bitMode = TMR_BIT_MODE_32, .clock = MXC_TMR_APB_CLK,
        .cmp_cnt = ticks_ms * 1000u / ISR_HZ, .pol = 0
    };

    MXC_TMR_Shutdown(STEP_TMR);
    if (!c.cmp_cnt || MXC_TMR_Init(STEP_TMR, &c, false) != 0)
        return false;

    MXC_NVIC_SetVector(STEP_IRQ, step_timer_handler);
    NVIC_SetPriority(STEP_IRQ, 0);
    NVIC_EnableIRQ(STEP_IRQ);
    MXC_TMR_EnableInt(STEP_TMR);
    MXC_TMR_Start(STEP_TMR);
    return true;
}

static bool drivers_ready(void)
{
    for (int i = 0; i < NAX; ++i) {
        if (!configured[i]) {
            printf("ERR %s driver not configured; check setup or DIAG\r\n", NAME[i]);
            return false;
        }
        if (!powered[i]) {
            printf("ERR %s disabled; send ENABLE %s (or ON), then ZERO\r\n",
                   NAME[i], NAME[i]);
            return false;
        }
    }
    return true;
}

static void start_move(const float q[NAX])
{
    if (!drivers_ready()) return;
    if (!homed) {
        printf("ERR send ZERO first (arm at straight home)\r\n");
        return;
    }

    motion.total = 0;
    motion.done = 0;
    motion.phase = 0.0f;

    for (int i = 0; i < NAX; ++i) {
        int32_t target = (int32_t)lroundf(q[i] * SCALE[i]);
        int32_t d = target - position[i];
        move_steps[i] = d;
        motion.direction[i] = d < 0 ? -1 : 1;
        motion.count[i] = (uint32_t)(d < 0 ? -d : d);
        if (motion.count[i] > motion.total) motion.total = motion.count[i];

        phase_before_ok[i] = rd(ADDR[i], R_MSCNT, &phase_before[i]);
        phase_before[i] &= 0x3FFu;
    }

    ++move_no;
    motion.cap = STEP_RATE_MAX;
    motion.accel = 1e12f;

    for (int i = 0; i < NAX; ++i) {
        motion.error[i] = motion.total / 2u;
        if (!motion.count[i]) continue;

        float ratio = (float)motion.total / (float)motion.count[i];
        motion.cap = fminf(motion.cap,
                           VMAX[i] * SCALE[i] * speed_fraction * ratio);
        motion.accel = fminf(motion.accel,
                            AMAX[i] * SCALE[i] * speed_fraction *
                            speed_fraction * ratio);
        pin_write(DIR[i], (motion.direction[i] > 0) ^ DIR_INVERT[i]);
    }

    motion.rate = fminf(STEP_RATE_MIN, motion.cap);
    MXC_Delay(MXC_DELAY_USEC(20));

    printf("OK J1 %.3f Z %.3f J2 %.3f\r\n",
           (double)(q[J1] / DEG), (double)q[ZA], (double)(q[J2] / DEG));

    for (int i = 0; i < NAX; ++i) {
        if (move_steps[i])
            printf(" %s: %ld steps\r\n", NAME[i], (long)move_steps[i]);
    }

    pending_done = true;
    if (motion.total) active = true;
}

/* ---------------- Read-only driver diagnostics ---------------- */

static unsigned check_axis(int i, bool after_move, snapshot_t *s)
{
    uint8_t a = ADDR[i];
    unsigned flags = 0;
    memset(s, 0, sizeof *s);

    if (!rd(a, R_IOIN, &s->io) || (s->io >> 24) != 0x21u ||
        !rd(a, R_GSTAT, &s->gs) || !rd(a, R_DRV, &s->ds) ||
        !rd(a, R_CHOP, &s->chop) || !rd(a, R_GCONF, &s->gconf))
        return F_UART;

    s->regs_valid = true;

    if (s->gs & 1u) flags |= F_RESET;
    if (s->gs & 2u) flags |= F_DRVERR;
    if (s->gs & 4u) flags |= F_UVCP;
    if (s->ds & 2u) flags |= F_OT;
    if (s->ds & 0x3Cu) flags |= F_SHORT;

    /* EN state must match what the firmware commanded. */
    if (((s->io & IOIN_ENN) != 0u) == powered[i]) flags |= F_ENN;

    if (chop_wanted[i]) {
        uint32_t g_want = gconf_expected(s->io);
        if (((s->chop ^ chop_wanted[i]) & CHOP_MASK) ||
            ((s->gconf ^ g_want) & GCONF_MASK))
            flags |= F_CONFIG;
    }

    if (after_move && !flags) {
        uint32_t phase;
        if (!phase_before_ok[i] || !rd(a, R_MSCNT, &phase))
            return 0;

        unsigned per = 1u << MRES[i];
        unsigned expected = ((uint32_t)move_steps[i] * per) & 0x3FFu;
        unsigned observed = (phase - phase_before[i]) & 0x3FFu;

        s->phase0 = (uint16_t)phase_before[i];
        s->phase1 = (uint16_t)(phase & 0x3FFu);
        s->expected = (uint16_t)expected;
        s->phase_valid = true;

        if (observed != expected && observed != ((0u - expected) & 0x3FFu))
            flags |= F_PHASE;
    }

    return flags;
}

static void print_flags(unsigned flags)
{
    static const char *const names[] = {
        "UART-READ-FAILED", "DRIVER-RESET", "DRV_ERR", "CHARGE-PUMP-UV",
        "OVERTEMP", "SHORT", "SETTINGS-MISMATCH", "EN-MISMATCH", "PHASE-MISMATCH"
    };

    for (unsigned b = 0; b < sizeof names / sizeof names[0]; ++b) {
        if (flags & (1u << b)) printf(" %s", names[b]);
    }
}

static void print_snapshot(const snapshot_t *s)
{
    if (s->regs_valid) {
        printf(" | IOIN=0x%08lX ENN=%u GSTAT=0x%02lX DRV=0x%08lX"
               " CHOP=0x%08lX GCONF=0x%03lX MRES=%u CS_ACTUAL=%u",
               (unsigned long)s->io, (unsigned)(s->io & IOIN_ENN),
               (unsigned long)(s->gs & 7u),
               (unsigned long)s->ds, (unsigned long)s->chop,
               (unsigned long)(s->gconf & GCONF_MASK),
               (unsigned)((s->chop >> 24) & 0xFu),
               (unsigned)((s->ds >> 16) & 31u));
    }

    if (s->phase_valid) {
        unsigned observed = ((unsigned)s->phase1 - (unsigned)s->phase0) & 0x3FFu;
        printf(" | MSCNT %u -> %u delta=%u expected=+/-%u mod 1024",
               (unsigned)s->phase0, (unsigned)s->phase1,
               observed, (unsigned)s->expected);
    }
}

static void check_all(bool after_move)
{
    unsigned affected = 0;

    for (int i = 0; i < NAX; ++i) {
        snapshot_t s;
        unsigned flags = check_axis(i, after_move, &s);

        if (!flags) {
            if (!after_move) {
                printf("DIAG %s OK | %s", NAME[i], powered[i] ? "enabled" : "disabled");
                print_snapshot(&s);
                if (s.io & IOIN_SPREAD) printf(" | SPREAD HIGH (SpreadCycle)");
                if (s.ds & 1u) printf(" | overtemperature pre-warning");
                if (s.ds & 0xC0u) printf(" | open-load flag");
                printf("\r\n");
            }
            continue;
        }

        if (flags & LOSES_POSITION) homed = false;
        if (flags & ~(F_PHASE | F_ENN)) configured[i] = false;

        fault_t *f = &faults[fault_count % LOG_LEN];
        f->move = move_no;
        f->axis = (unsigned)i;
        f->flags = flags;
        f->steps = after_move ? move_steps[i] : 0;
        f->s = s;
        ++fault_count;
        ++affected;

        printf("DIAG %s WARN | logged fault #%lu (move %lu, cmd %ld steps):",
               NAME[i], (unsigned long)fault_count,
               (unsigned long)move_no, (long)f->steps);
        print_flags(flags);
        print_snapshot(&s);
        if (flags & F_ENN)
            printf(" | EN commanded %s - check the EN wire", powered[i] ? "on" : "off");
        if (flags & F_PHASE) printf(" | pulse count inconclusive");
        if (flags & LOSES_POSITION) printf(" | ZERO required");
        printf("\r\n");
    }

    if (affected)
        printf("DIAG summary: logged with warnings - %u axis fault(s);"
               " send FAULTS\r\n", affected);
    else
        printf("DIAG summary: OK\r\n");
}

static void print_faults(void)
{
    uint32_t first = fault_count > LOG_LEN ? fault_count - LOG_LEN : 0u;
    printf("FAULTS total %lu, showing %lu\r\n",
           (unsigned long)fault_count, (unsigned long)(fault_count - first));

    for (uint32_t k = first; k < fault_count; ++k) {
        const fault_t *f = &faults[k % LOG_LEN];
        printf("FAULT #%lu move %lu %s (addr %u) cmd %ld steps:",
               (unsigned long)(k + 1u), (unsigned long)f->move,
               NAME[f->axis], (unsigned)ADDR[f->axis], (long)f->steps);
        print_flags(f->flags);
        print_snapshot(&f->s);
        printf("\r\n");
    }
}

static void print_drv(void)
{
    for (int i = 0; i < NAX; ++i) {
        uint32_t s;
        if (!rd(ADDR[i], R_DRV, &s)) {
            printf("%s: no reply\r\n", NAME[i]);
            continue;
        }

        printf("%s DRV_STATUS 0x%08lX CS_ACTUAL %lu%s%s%s%s\r\n",
               NAME[i], (unsigned long)s, (unsigned long)((s >> 16) & 31u),
               (s & 2u) ? " OVERTEMP" : "",
               (s & 0x3Cu) ? " SHORT" : "",
               (s & 0xC0u) ? " OPEN-LOAD" : "",
               (s & (1u << 31)) ? " standstill" : "");
    }
}

/* ---------------- Explicit recovery ---------------- */

static void clear_drivers(void)
{
    homed = false;

    for (int i = 0; i < NAX; ++i) {
        uint32_t ds;

        if (!rd(ADDR[i], R_DRV, &ds)) {
            configured[i] = false;
            printf("CLEAR %s: no UART reply\r\n", NAME[i]);
            continue;
        }

        if (ds & 0x3Eu) {
            configured[i] = false;
            printf("CLEAR %s: active short/overtemperature status;"
                   " fix the cause and reset before retrying\r\n", NAME[i]);
            continue;
        }

        en_write(i, true);              /* setup needs the driver enabled */
        ms(EN_SETTLE_MS);
        int r = tmc_setup(i);
        printf("CLEAR %s: %s\r\n", NAME[i], r == 0 ? "ok" : "setup failed");
    }

    check_all(false);
}

/* ---------------- Console commands ---------------- */

static void command(char *c)
{
    float q[NAX], p[3], v;
    char extra, tok1[8], tok2[12];

    while (isspace((unsigned char)*c)) ++c;
    size_t n = strlen(c);
    while (n && isspace((unsigned char)c[n - 1])) c[--n] = '\0';
    if (!n) return;
    for (char *k = c; *k; ++k) *k = (char)toupper((unsigned char)*k);

    if (strcmp(c, "WHERE") == 0) {
        int32_t steps[NAX];
        __disable_irq();
        for (int i = 0; i < NAX; ++i) steps[i] = position[i];
        __enable_irq();

        for (int i = 0; i < NAX; ++i) q[i] = (float)steps[i] / SCALE[i];
        fk_xyz(q, p);

        printf("OK J1 %.3f Z %.3f J2 %.3f | x %.3f y %.3f z %.3f"
               " | power J1 %s Z %s J2 %s%s%s | faults %lu\r\n",
               (double)(q[J1] / DEG), (double)q[ZA], (double)(q[J2] / DEG),
               (double)p[0], (double)p[1], (double)p[2],
               configured[J1] && powered[J1] ? "on" : "off",
               configured[ZA] && powered[ZA] ? "on" : "off",
               configured[J2] && powered[J2] ? "on" : "off",
               homed ? "" : " | not homed", active ? " (moving)" : "",
               (unsigned long)fault_count);
        return;
    }

    if (active || pending_done) {
        printf("ERR busy (wait for DONE)\r\n");
        return;
    }

    if (strncmp(c, "MOVEJ ", 6) == 0 &&
        sscanf(c + 6, "%f %f %f %c", &q[J1], &q[ZA], &q[J2], &extra) == 3) {
        q[J1] *= DEG;
        q[J2] *= DEG;
        if (in_limits(q)) start_move(q);
        else printf("ERR outside joint limits\r\n");
    } else if (strncmp(c, "MOVE ", 5) == 0 &&
               sscanf(c + 5, "%f %f %f %c", &p[0], &p[1], &p[2], &extra) == 3) {
        if (!ik_xyz(p, q)) printf("ERR unreachable\r\n");
        else if (!in_limits(q)) printf("ERR outside joint limits\r\n");
        else start_move(q);
    } else if (strcmp(c, "ZERO") == 0) {
        if (!drivers_ready()) return;
        for (int i = 0; i < NAX; ++i) position[i] = 0;
        homed = true;
        printf("OK home set (both arms straight forward)\r\n");
    } else if (strncmp(c, "SPEED ", 6) == 0) {
        if (sscanf(c + 6, "%f %c", &v, &extra) != 1 ||
            !isfinite(v) || v < 1.0f || v > 100.0f) {
            printf("ERR SPEED 1..100\r\n");
        } else {
            unsigned pct = (unsigned)lroundf(v);
            speed_fraction = pct / 100.0f;
            printf("OK speed %u %%\r\n", pct);
        }
    } else if (strncmp(c, "ENABLE ", 7) == 0) {
        uint32_t m = (sscanf(c + 7, "%7s %c", tok1, &extra) == 1) ? axis_mask(tok1) : 0u;
        if (!m) printf("ERR ENABLE J1|Z|J2|ALL\r\n");
        else enable_axes(m);
    } else if (strncmp(c, "DISABLE ", 8) == 0) {
        int k = sscanf(c + 8, "%7s %11s %c", tok1, tok2, &extra);
        uint32_t m = (k >= 1 && k <= 2) ? axis_mask(tok1) : 0u;
        bool confirmed = (k == 2 && strcmp(tok2, "CONFIRM") == 0);
        if (!m || (k == 2 && !confirmed))
            printf("ERR DISABLE J1|J2, or DISABLE Z CONFIRM / DISABLE ALL CONFIRM\r\n");
        else if ((m & (1u << ZA)) && !confirmed)
            printf("ERR disabling Z drops the carriage - support it, then send DISABLE %s CONFIRM\r\n",
                   tok1);
        else
            disable_axes(m);
    } else if (strcmp(c, "EN") == 0) {
        print_en();
    } else if (strcmp(c, "DRV") == 0) {
        print_drv();
    } else if (strcmp(c, "DIAG") == 0) {
        check_all(false);
    } else if (strcmp(c, "FAULTS") == 0) {
        print_faults();
    } else if (strcmp(c, "FAULTS CLEAR") == 0) {
        fault_count = 0;
        printf("OK fault log cleared\r\n");
    } else if (strcmp(c, "CLEAR") == 0) {
        clear_drivers();
    } else if (strcmp(c, "OFF ALL CONFIRM") == 0) {
        power_off(true);
    } else if (strcmp(c, "OFF ALL") == 0) {
        printf("ERR disabling Z drops the carriage - support it, then send OFF ALL CONFIRM\r\n");
    } else if (strcmp(c, "OFF") == 0) {
        power_off(false);
    } else if (strcmp(c, "ON") == 0) {
        power_on();
    } else {
        printf("ERR unknown (MOVE | MOVEJ | WHERE | ZERO | SPEED | DRV | DIAG | EN"
               " | ENABLE | DISABLE | FAULTS | FAULTS CLEAR | CLEAR | OFF | ON)\r\n");
    }
}

/* ---------------- Main ---------------- */

int main(void)
{
    /* Drive EN LOW first so the drivers behave as when EN was tied to GND
       (Z keeps holding through start-up). */
    for (int i = 0; i < NAX; ++i) gpio_setup(EN[i], true, false);

    mxc_uart_regs_t *con = MXC_UART_GET_UART(CONSOLE_UART);
    unsigned baud = (unsigned)(CONSOLE_BAUD * CLOCK_CORRECTION + 0.5f);
    if (MXC_UART_Init(con, baud, MXC_UART_APB_CLK) != 0) return 1;
    ms(10);

    printf("\r\n=== SCARA4 open-loop controller v5.4 (EN J1 P0.10, Z P0.23, J2 P2.26;"
           " J2_CAL %.2f) ===\r\n", (double)J2_CAL);

    for (int i = 0; i < NAX; ++i) {
        gpio_setup(STEP[i], true, false);
        gpio_setup(DIR[i], true, false);
    }
    gpio_setup(TX, true, true);
    gpio_setup(RX, false, false);

    if (!timebase_init()) {
        printf("ERR TMR1 timebase init failed\r\n");
        return 1;
    }

    ms(500);
    printf("TMR1 %lu ticks/ms | TMC bus RX idle = %d (expect 1)\r\n",
           (unsigned long)ticks_ms, rx_high());

    bool all_ok = true;
    for (int i = 0; i < NAX; ++i) {
        int r = tmc_setup(i);
        if (r != 0) {
            all_ok = false;
            printf("%s (addr %u): %s; see SETUP line\r\n",
                   NAME[i], (unsigned)ADDR[i],
                   r == -1 ? "NOT FOUND or invalid IOIN" :
                   r == -2 ? "WRITE FAILED" :
                   r == -3 ? "VERIFY UART READ FAILED" : "READ-BACK MISMATCH");
        }
    }

    if (!step_timer_start()) {
        printf("ERR TMR0 step timer init failed\r\n");
        return 1;
    }

    if (all_ok) {
        printf("Home = both arms straight forward (+Y)."
               " Put the arm there and send ZERO. Speed 30 %%.\r\n");
    } else {
        printf("STARTUP: motion blocked; save the SETUP lines before recovery\r\n");
    }

    char line[96];
    size_t n = 0;
    bool overflow = false;

#if USE_BOARD_BUTTON
    bool stable = PB_Get(0) != 0;
    bool sample = stable;
    uint32_t changed = now();
#endif

    for (;;) {
        if (pending_done && !active) {
            check_all(true);
            pending_done = false;
            printf("DONE\r\n");
        }

        int ch = MXC_UART_ReadCharacterRaw(con);
        if (ch == '\r' || ch == '\n') {
            if (overflow) {
                printf("ERR command too long\r\n");
            } else if (n) {
                line[n] = '\0';
                command(line);
            }
            n = 0;
            overflow = false;
        } else if (ch >= 0) {
            if (ch == 0 || n >= sizeof line - 1) overflow = true;
            else if (!overflow) line[n++] = (char)ch;
        }

#if USE_BOARD_BUTTON
        bool b = PB_Get(0) != 0;
        uint32_t t = now();
        if (b != sample) {
            sample = b;
            changed = t;
        }

        if (sample != stable && t - changed >= ticks_ms * 50u) {
            stable = sample;
            if (stable) {
                if (active || pending_done)
                    printf("ERR button ignored while moving\r\n");
                else if (powered[J1] || powered[J2])
                    power_off(false);
                else
                    power_on();
            }
        }
#endif
    }
}