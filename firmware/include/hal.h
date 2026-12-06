/* hal.h - hardware abstraction. hal_max32690.c implements it for the MAX32690 EV kit,
 * host_test/hal_host.c implements it with a simulated robot for PC testing. */
#ifndef S4_HAL_H
#define S4_HAL_H
#include <stdint.h>

void     hal_init(void);
void     hal_start_timers(void (*step_isr)(void), void (*ctrl_isr)(void));
uint32_t hal_micros(void);
void     hal_delay_us(uint32_t us);

/* TMC2209 STEP/DIR (one pin each per axis) */
void     hal_dir_write(int axis, int level);
void     hal_step_pulse(uint32_t axis_mask);          /* >= 200 ns high pulse      */

/* MT6701 SSI bus: shared CSN and CLK, one DATA input per encoder */
void     hal_ssi_csn(int level);
void     hal_ssi_clk(int level);
uint32_t hal_ssi_data(void);                           /* bit a = DATA of axis a    */
void     hal_ssi_halfbit_delay(void);

/* TMC2209 single-wire UART (TX via 1k resistor to PDN_UART, RX direct) */
void     hal_tmc_uart_write(const uint8_t *buf, int n);
int      hal_tmc_uart_read(uint8_t *buf, int n, uint32_t timeout_us);
void     hal_tmc_uart_flush_rx(void);

int      hal_home_switch(int axis);                    /* 1 = pressed               */

/* host serial link (console UART) */
int      hal_host_getc(void);                          /* -1 = nothing received     */
void     hal_host_puts(const char *s);

void     hal_irq_disable(void);
void     hal_irq_enable(void);
#endif
