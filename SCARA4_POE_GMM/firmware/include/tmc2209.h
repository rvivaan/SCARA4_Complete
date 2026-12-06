#ifndef S4_TMC2209_H
#define S4_TMC2209_H
#include <stdint.h>
#define TMC_GCONF      0x00
#define TMC_GSTAT      0x01
#define TMC_IFCNT      0x02
#define TMC_IHOLD_IRUN 0x10
#define TMC_TPOWERDOWN 0x11
#define TMC_TSTEP      0x12
#define TMC_TPWMTHRS   0x13
#define TMC_CHOPCONF   0x6C
#define TMC_DRV_STATUS 0x6F
uint8_t tmc_crc8(const uint8_t *d, int n);
int     tmc_write(uint8_t addr, uint8_t reg, uint32_t val);
int     tmc_read(uint8_t addr, uint8_t reg, uint32_t *val);   /* 0 = ok */
uint8_t tmc_current_to_cs(float irms);
int     tmc_init_axis(int axis);                              /* 0 = ok, writes verified */
#endif
