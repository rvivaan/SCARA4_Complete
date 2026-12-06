/* tmc2209.c - TMC2209 UART configuration (single shared bus, addresses 0-3).
 * Datagrams per the TMC2209 datasheet: write = 8 bytes, read request = 4 bytes,
 * reply = 8 bytes. On a single-wire bus the MCU also receives its own bytes (echo). */
#include "tmc2209.h"
#include "hal.h"
#include "s4_config.h"
#include <math.h>

uint8_t tmc_crc8(const uint8_t *d, int n)
{
    uint8_t crc = 0;
    for (int i = 0; i < n; i++) {
        uint8_t b = d[i];
        for (int j = 0; j < 8; j++) {
            if ((crc >> 7) ^ (b & 0x01u)) crc = (uint8_t)((crc << 1) ^ 0x07u);
            else                         crc = (uint8_t)(crc << 1);
            b >>= 1;
        }
    }
    return crc;
}

int tmc_write(uint8_t addr, uint8_t reg, uint32_t val)
{
    uint8_t f[8] = { 0x05, addr, (uint8_t)(reg | 0x80u),
                     (uint8_t)(val >> 24), (uint8_t)(val >> 16), (uint8_t)(val >> 8), (uint8_t)val, 0 };
    f[7] = tmc_crc8(f, 7);
    hal_tmc_uart_flush_rx();
    hal_tmc_uart_write(f, 8);
    uint8_t echo[8];
    hal_tmc_uart_read(echo, 8, 2000);              /* discard our own echo */
    hal_delay_us(200);
    return 0;
}

int tmc_read(uint8_t addr, uint8_t reg, uint32_t *val)
{
    uint8_t f[4] = { 0x05, addr, (uint8_t)(reg & 0x7Fu), 0 };
    f[3] = tmc_crc8(f, 3);
    hal_tmc_uart_flush_rx();
    hal_tmc_uart_write(f, 4);
    uint8_t echo[4], r[8];
    if (hal_tmc_uart_read(echo, 4, 2000) != 4) return -1;
    if (hal_tmc_uart_read(r, 8, 5000) != 8)    return -2;
    if (r[0] != 0x05 || r[1] != 0xFF || r[2] != (reg & 0x7Fu)) return -3;
    if (tmc_crc8(r, 7) != r[7])                return -4;
    *val = ((uint32_t)r[3] << 24) | ((uint32_t)r[4] << 16) | ((uint32_t)r[5] << 8) | r[6];
    return 0;
}

uint8_t tmc_current_to_cs(float irms)
{
    /* I_rms = (CS+1)/32 * Vfs/(Rsense + 0.02) / sqrt(2), Vfs = 0.325 V (vsense = 0) */
    float cs = 32.0f*1.41421356f*irms*(S4_RSENSE + 0.02f)/0.325f - 1.0f;
    if (cs < 0.0f) cs = 0.0f;
    if (cs > 31.0f) cs = 31.0f;
    return (uint8_t)(cs + 0.5f);
}

int tmc_init_axis(int axis)
{
    uint8_t a = S4_TMC_ADDR[axis];
    uint32_t c0, c1;
    if (tmc_read(a, TMC_IFCNT, &c0) != 0) return -1;          /* no answer on the bus */
    uint32_t gconf = (1u << 6)      /* pdn_disable: UART on PDN_UART pin        */
                   | (1u << 7)      /* mstep_reg_select: MRES from CHOPCONF      */
                   | (1u << 8);     /* multistep_filt                            */
    uint32_t mres = 4u;             /* 16 microsteps: 256>>4                    */
    uint32_t chop = (0x10000053u & ~(0x0Fu << 24)) | (mres << 24);   /* toff 3, intpol */
    uint32_t ihr = (uint32_t)tmc_current_to_cs(S4_IHOLD_A[axis])
                 | ((uint32_t)tmc_current_to_cs(S4_IRUN_A[axis]) << 8)
                 | (6u << 16);      /* IHOLDDELAY */
    tmc_write(a, TMC_GCONF, gconf);
    tmc_write(a, TMC_CHOPCONF, chop);
    tmc_write(a, TMC_IHOLD_IRUN, ihr);
    tmc_write(a, TMC_TPOWERDOWN, S4_TMC_TPOWERDOWN);
    tmc_write(a, TMC_TPWMTHRS, S4_TMC_TPWMTHRS);
    if (tmc_read(a, TMC_IFCNT, &c1) != 0) return -2;
    if (((c1 - c0) & 0xFFu) != 5u) return -3;                  /* not all writes taken */
    return 0;
}
