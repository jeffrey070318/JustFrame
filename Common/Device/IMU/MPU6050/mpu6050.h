/**
 * @file mpu6050.h
 * @brief MPU6050 6 轴 I2C IMU 驱动（默认 7 位地址 0x68，±2g / ±250°/s 或可配量程，支持零偏标定）。
 */

#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_i2c.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MPU6050_DEFAULT_ADDR 0x68u
#define MPU6050_WHO_AM_I     0x68u

typedef struct
{
    bsp_i2c_bus_t bus;
    uint8_t dev_addr_7bit; /* 0 默认 0x68（AD0 拉高填 0x69） */
    uint32_t timeout_ms;
} mpu6050_cfg_t;

typedef struct
{
    float accel_m_s2[3];
    float gyro_rad_s[3];
    float temp_c;
    float gyro_bias[3];
    bool valid;
} mpu6050_state_t;

typedef struct
{
    mpu6050_cfg_t cfg;
    bsp_i2c_dev_t *i2c;
    mpu6050_state_t state;
    bool initialized;
} mpu6050_t;

bsp_status_t mpu6050_init(mpu6050_t *dev, const mpu6050_cfg_t *cfg);
bsp_status_t mpu6050_read(mpu6050_t *dev);
void mpu6050_parse_raw14(const uint8_t raw14[14], const float gyro_bias[3], mpu6050_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
