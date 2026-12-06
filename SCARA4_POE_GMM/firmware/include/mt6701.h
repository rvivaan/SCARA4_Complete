#ifndef S4_MT6701_H
#define S4_MT6701_H
#include <stdint.h>
/* Reads all four MT6701 encoders in one 24-clock SSI burst.
 * Frame (MSB first): angle[13:0], magnetic status[3:0], CRC-6 (x^6 + x + 1).
 * Returns a bit mask of encoders whose CRC failed (0 = all good). */
uint32_t mt6701_read_all(uint16_t angle[4], uint8_t status[4]);
uint8_t  mt6701_crc6(uint32_t data18);
#endif
