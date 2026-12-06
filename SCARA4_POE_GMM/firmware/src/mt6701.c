/* mt6701.c - MT6701 14-bit magnetic encoders over SSI, all four read at once.
 * Bus: one CSN and one CLK shared by all sensors, one DATA line per sensor.
 * SSI here = CLK idles high, data sampled on the falling edge (SPI mode 2).
 * If every read fails the CRC, set MT6701_SAMPLE_ON_RISING to 1 and check the
 * timing with a logic analyser (datasheet section "SSI interface"). */
#include "mt6701.h"
#include "hal.h"

#ifndef MT6701_SAMPLE_ON_RISING
#define MT6701_SAMPLE_ON_RISING 0
#endif

uint8_t mt6701_crc6(uint32_t data18)
{
    uint8_t crc = 0;
    for (int i = 17; i >= 0; i--) {
        uint8_t bit = (uint8_t)((data18 >> i) & 1u);
        uint8_t top = (uint8_t)((crc >> 5) & 1u);
        crc = (uint8_t)((crc << 1) & 0x3Fu);
        if (bit ^ top) crc ^= 0x03u;               /* x^6 + x + 1 */
    }
    return crc;
}

uint32_t mt6701_read_all(uint16_t angle[4], uint8_t status[4])
{
    uint32_t frame[4] = {0, 0, 0, 0};
    hal_ssi_clk(1);
    hal_ssi_csn(0);
    hal_ssi_halfbit_delay();
    for (int b = 0; b < 24; b++) {
        uint32_t d;
#if MT6701_SAMPLE_ON_RISING
        hal_ssi_clk(0); hal_ssi_halfbit_delay();
        hal_ssi_clk(1); d = hal_ssi_data(); hal_ssi_halfbit_delay();
#else
        hal_ssi_clk(0); hal_ssi_halfbit_delay();
        d = hal_ssi_data();
        hal_ssi_clk(1); hal_ssi_halfbit_delay();
#endif
        for (int a = 0; a < 4; a++) frame[a] = (frame[a] << 1) | ((d >> a) & 1u);
    }
    hal_ssi_csn(1);
    uint32_t bad = 0;
    for (int a = 0; a < 4; a++) {
        angle[a]  = (uint16_t)((frame[a] >> 10) & 0x3FFFu);
        status[a] = (uint8_t)((frame[a] >> 6) & 0x0Fu);
        if (mt6701_crc6(frame[a] >> 6) != (uint8_t)(frame[a] & 0x3Fu)) bad |= (1u << a);
    }
    return bad;
}
