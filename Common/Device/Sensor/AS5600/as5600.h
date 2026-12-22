/**
 * @file as5600.h
 * @brief AS5600 12 位 I2C 磁绝对值编码器驱动（地址 0x36，含多圈过零展开）。
 */

#ifndef AS5600_H
#define AS5600_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_i2c.h"
#include "bsp_status.h"
#include "zero_check.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AS5600_I2C_ADDR 0x36u

typedef struct
{
    bsp_i2c_bus_t bus;
    float zero_offset_rad;
    bool reverse;
    uint32_t timeout_ms;
} as5600_cfg_t;

typedef struct
{
    as5600_cfg_t cfg;
    bsp_i2c_dev_t *i2c;
    zero_check_t zc;
    uint16_t raw_angle;
    float angle_rad;
    float total_angle_rad;
    bool valid;
    bool initialized;
} as5600_t;

bsp_status_t as5600_init(as5600_t *dev, const as5600_cfg_t *cfg);
bsp_status_t as5600_read(as5600_t *dev);
void as5600_update_raw(as5600_t *dev, uint16_t raw12);


#ifdef __cplusplus
}
#endif

#endif
