/**
 * @file ist8310.h
 * @brief IST8310 三轴磁力计 I2C 驱动（默认 7 位地址 0x0E，WHO_AM_I=0x10，灵敏度 0.3 uT/LSB）。
 */

#ifndef IST8310_H
#define IST8310_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_i2c.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IST8310_I2C_ADDR 0x0Eu
#define IST8310_WHO_AM_I 0x10u

typedef struct
{
    bsp_i2c_bus_t bus;
    uint8_t dev_addr_7bit;  /* 0 默认 0x0E */
    bsp_gpio_pin_t rst_pin; /* BSP_GPIO_PIN_NONE 表示不控制硬件复位脚 */
    uint32_t timeout_ms;
} ist8310_cfg_t;

typedef struct
{
    float mag_ut[3]; /* 三轴磁场强度 {mx, my, mz} [uT] */
    uint8_t chip_id;
    bool valid;
} ist8310_state_t;

typedef struct
{
    ist8310_cfg_t cfg;
    bsp_i2c_dev_t *i2c;
    ist8310_state_t state;
    bool initialized;
} ist8310_t;

bsp_status_t ist8310_init(ist8310_t *dev, const ist8310_cfg_t *cfg);
bsp_status_t ist8310_read(ist8310_t *dev);
void ist8310_parse_raw(const uint8_t raw6[6], float mag_ut_out[3]);


#ifdef __cplusplus
}
#endif

#endif
