/**
 * @file icm20602.h
 * @brief ICM-20602 6 轴 SPI IMU 驱动（WHO_AM_I=0x12，±8g / ±2000°/s 突发读取）。
 */

#ifndef ICM20602_H
#define ICM20602_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ICM20602_WHO_AM_I 0x12u

typedef struct
{
    bsp_spi_bus_t spi_bus;
    bsp_gpio_pin_t cs_pin;
} icm20602_cfg_t;

typedef struct
{
    float accel_m_s2[3];
    float gyro_rad_s[3];
    float temp_c;
    float gyro_bias[3];
    bool valid;
} icm20602_state_t;

typedef struct
{
    icm20602_cfg_t cfg;
    bsp_spi_dev_t *spi;
    icm20602_state_t state;
    bool initialized;
} icm20602_t;

bsp_status_t icm20602_init(icm20602_t *dev, const icm20602_cfg_t *cfg);
bsp_status_t icm20602_read(icm20602_t *dev);
void icm20602_parse_raw14(const uint8_t raw14[14], const float gyro_bias[3], icm20602_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
