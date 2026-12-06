/* hal_max32690.c - HAL for the MAX32690 EV kit (Analog Devices MSDK).
 *
 * CHECK BEFORE FLASHING (this file is the only board-specific part):
 *  1. Pin numbers in board_pins below = your wiring. In CodeFusion Studio make sure
 *     every output pin is configured as GPIO OUTPUT with the output driver enabled
 *     (outen = 1) and the correct VDDIO level (this was the fix for the first motor test).
 *  2. MSDK function names/signatures can differ between MSDK releases; the calls used
 *     are MXC_GPIO_Config, MXC_TMR_Init/Start/ClearFlags/EnableInt, MXC_UART_Init,
 *     MXC_UART_ReadCharacterRaw/WriteCharacter, MXC_Delay. Compare with the examples
 *     shipped with your MSDK (Examples/MAX32690/TMR, UART, GPIO).
 *  3. TMC2209 UART: MCU TX -> 1 kohm -> PDN_UART of all four drivers, MCU RX -> PDN_UART.
 *     MS1/MS2 straps give addresses 0..3 (J1, Z, J2, J3). EN tied to GND.
 *  4. MT6701: 3.3 V, SSI mode (default output), shared CSN + CLK, one DO per sensor.  */
#include "hal.h"
#include "mxc_device.h"
#include "mxc_delay.h"
#include "gpio.h"
#include "tmr.h"
#include "uart.h"
#include "nvic_table.h"
#include "board.h"
#include <string.h>

/* ---------------- pin map (ASSUMED - edit to your wiring) ---------------- */
typedef struct { mxc_gpio_regs_t *port; uint32_t mask; } pin_t;
#define P(port, n) { MXC_GPIO##port, MXC_GPIO_PIN_##n }
static const pin_t STEP_[4] = { P(0, 7),  P(0, 9),  P(0, 11), P(0, 13) };  /* J1 = P0.7 (tested) */
static const pin_t DIR_[4]  = { P(0, 8),  P(0, 10), P(0, 12), P(0, 14) };  /* J1 = P0.8 (tested) */
static const pin_t SSI_CSN  =   P(1, 0);
static const pin_t SSI_CLK  =   P(1, 1);
static const pin_t SSI_DO_[4] = { P(1, 2), P(1, 3), P(1, 4), P(1, 5) };
static const pin_t HOME_[4] = { P(2, 0), P(2, 1), P(2, 2), P(2, 3) };    /* active low, pull-up */
#define TMC_UART   MXC_UART1
#define HOST_UART  MXC_UART_GET_UART(CONSOLE_UART)
#define STEP_TMR   MXC_TMR0
#define CTRL_TMR   MXC_TMR1
#define STEP_IRQ   TMR0_IRQn
#define CTRL_IRQ   TMR1_IRQn
#define HOME_ACTIVE_LOW 1

static void (*step_cb_)(void) = 0, (*ctrl_cb_)(void) = 0;
static volatile uint32_t ms_ = 0;

static void cfg_pin(pin_t p, mxc_gpio_func_t func, mxc_gpio_pad_t pad)
{
    mxc_gpio_cfg_t c;
    memset(&c, 0, sizeof(c));
    c.port = p.port; c.mask = p.mask; c.func = func; c.pad = pad;
    c.vssel = MXC_GPIO_VSSEL_VDDIOH; c.drvstr = MXC_GPIO_DRVSTR_0;
    MXC_GPIO_Config(&c);
}

void hal_init(void)
{
    for (int a = 0; a < 4; a++) {
        cfg_pin(STEP_[a], MXC_GPIO_FUNC_OUT, MXC_GPIO_PAD_NONE);
        cfg_pin(DIR_[a],  MXC_GPIO_FUNC_OUT, MXC_GPIO_PAD_NONE);
        cfg_pin(SSI_DO_[a], MXC_GPIO_FUNC_IN, MXC_GPIO_PAD_PULL_UP);
        cfg_pin(HOME_[a], MXC_GPIO_FUNC_IN, MXC_GPIO_PAD_PULL_UP);
        STEP_[a].port->out_clr = STEP_[a].mask;
    }
    cfg_pin(SSI_CSN, MXC_GPIO_FUNC_OUT, MXC_GPIO_PAD_NONE);
    cfg_pin(SSI_CLK, MXC_GPIO_FUNC_OUT, MXC_GPIO_PAD_NONE);
    SSI_CSN.port->out_set = SSI_CSN.mask;
    SSI_CLK.port->out_set = SSI_CLK.mask;
    MXC_UART_Init(TMC_UART, 115200, MXC_UART_APB_CLK);
}

static void step_handler(void) { MXC_TMR_ClearFlags(STEP_TMR); if (step_cb_) step_cb_(); }
static void ctrl_handler(void) { MXC_TMR_ClearFlags(CTRL_TMR); ms_++; if (ctrl_cb_) ctrl_cb_(); }

static void start_tmr(mxc_tmr_regs_t *t, IRQn_Type irq, void (*h)(void), uint32_t hz, uint32_t prio)
{
    mxc_tmr_cfg_t c;
    memset(&c, 0, sizeof(c));
    MXC_TMR_Shutdown(t);
    c.pres = TMR_PRES_1; c.mode = TMR_MODE_CONTINUOUS; c.bitMode = TMR_BIT_MODE_32;
    c.clock = MXC_TMR_APB_CLK; c.cmp_cnt = PeripheralClock/hz; c.pol = 0;
    MXC_TMR_Init(t, &c, false);
    MXC_NVIC_SetVector(irq, h);
    NVIC_SetPriority(irq, prio);
    NVIC_EnableIRQ(irq);
    MXC_TMR_EnableInt(t);
    MXC_TMR_Start(t);
}

void hal_start_timers(void (*step_isr)(void), void (*ctrl_isr)(void))
{
    step_cb_ = step_isr; ctrl_cb_ = ctrl_isr;
    start_tmr(STEP_TMR, STEP_IRQ, step_handler, 40000u, 0);   /* highest priority */
    start_tmr(CTRL_TMR, CTRL_IRQ, ctrl_handler, 1000u, 1);
}

uint32_t hal_micros(void) { return ms_*1000u; }
void hal_delay_us(uint32_t us) { MXC_Delay(MXC_DELAY_USEC(us)); }

void hal_dir_write(int a, int level)
{
    if (level) DIR_[a].port->out_set = DIR_[a].mask; else DIR_[a].port->out_clr = DIR_[a].mask;
}

void hal_step_pulse(uint32_t m)
{
    for (int a = 0; a < 4; a++) if (m & (1u << a)) STEP_[a].port->out_set = STEP_[a].mask;
    for (volatile int i = 0; i < 20; i++) { }                 /* >= 200 ns high at 120 MHz */
    for (int a = 0; a < 4; a++) if (m & (1u << a)) STEP_[a].port->out_clr = STEP_[a].mask;
}

void hal_ssi_csn(int l) { if (l) SSI_CSN.port->out_set = SSI_CSN.mask; else SSI_CSN.port->out_clr = SSI_CSN.mask; }
void hal_ssi_clk(int l) { if (l) SSI_CLK.port->out_set = SSI_CLK.mask; else SSI_CLK.port->out_clr = SSI_CLK.mask; }
uint32_t hal_ssi_data(void)
{
    uint32_t d = 0;
    for (int a = 0; a < 4; a++) if (SSI_DO_[a].port->in & SSI_DO_[a].mask) d |= 1u << a;
    return d;
}
void hal_ssi_halfbit_delay(void) { for (volatile int i = 0; i < 15; i++) { } }   /* ~1 MHz SSI */

void hal_tmc_uart_write(const uint8_t *b, int n)
{
    for (int i = 0; i < n; i++) while (MXC_UART_WriteCharacter(TMC_UART, b[i]) != E_NO_ERROR) { }
}
int hal_tmc_uart_read(uint8_t *b, int n, uint32_t timeout_us)
{
    int k = 0; uint32_t waited = 0;
    while (k < n && waited < timeout_us) {
        int c = MXC_UART_ReadCharacterRaw(TMC_UART);
        if (c >= 0) b[k++] = (uint8_t)c; else { MXC_Delay(MXC_DELAY_USEC(10)); waited += 10; }
    }
    return k;
}
void hal_tmc_uart_flush_rx(void) { while (MXC_UART_ReadCharacterRaw(TMC_UART) >= 0) { } }

int hal_home_switch(int a)
{
    int lvl = (HOME_[a].port->in & HOME_[a].mask) ? 1 : 0;
    return HOME_ACTIVE_LOW ? !lvl : lvl;
}

int hal_host_getc(void)
{
    int c = MXC_UART_ReadCharacterRaw(HOST_UART);
    return c >= 0 ? c : -1;
}
void hal_host_puts(const char *s) { while (*s) { while (MXC_UART_WriteCharacter(HOST_UART, (uint8_t)*s) != E_NO_ERROR) { } s++; } }

void hal_irq_disable(void) { __disable_irq(); }
void hal_irq_enable(void)  { __enable_irq(); }
