/**
 * @file mpu6050.c
 * @brief MPU6050 6 轴 I2C IMU 驱动实现。
 */

#include "mpu6050.h"
#include "math_utils.h"
#include <stddef.h>
#include <string.h>

#define MPU6050_REG_PWR_MGMT_1   0x6Bu
#define MPU6050_REG_SMPLRT_DIV   0x19u
#define MPU6050_REG_CONFIG       0x1Au
#define MPU6050_REG_GYRO_CONFIG  0x1Bu
#define MPU6050_REG_ACCEL_CONFIG 0x1Cu
#define MPU6050_REG_ACCEL_XOUT_H 0x3Bu
#define MPU6050_REG_WHO_AM_I     0x75u

void mpu6050_parse_raw14(const uint8_t raw14[14], const float gyro_bias[3], mpu6050_state_t *out)
{
    if (raw14 == NULL || out == NULL)
        return;

    const int16_t ax = (int16_t)(((uint16_t)raw14[0] << 8) | raw14[1]);
    const int16_t ay = (int16_t)(((uint16_t)raw14[2] << 8) | raw14[3]);
    const int16_t az = (int16_t)(((uint16_t)raw14[4] << 8) | raw14[5]);
    const int16_t tp = (int16_t)(((uint16_t)raw14[6] << 8) | raw14[7]);
    const int16_t gx = (int16_t)(((uint16_t)raw14[8] << 8) | raw14[9]);
    const int16_t gy = (int16_t)(((uint16_t)raw14[10] << 8) | raw14[11]);
    const int16_t gz = (int16_t)(((uint16_t)raw14[12] << 8) | raw14[13]);

    /* 默认 ±2g (16384 LSB/g) 与 ±250°/s (131 LSB/(°/s))。 */
    const float acc_scale = 9.80665f / 16384.0f;
    const float gyro_scale = MATH_DEG_TO_RAD / 131.0f;
    const float bx = (gyro_bias != NULL) ? gyro_bias[0] : 0.0f;
    const float by = (gyro_bias != NULL) ? gyro_bias[1] : 0.0f;
    const float bz = (gyro_bias != NULL) ? gyro_bias[2] : 0.0f;

    out->accel_m_s2[0] = (float)ax * acc_scale;
    out->accel_m_s2[1] = (float)ay * acc_scale;
    out->accel_m_s2[2] = (float)az * acc_scale;
    out->temp_c = (float)tp / 340.0f + 36.53f;
    out->gyro_rad_s[0] = (float)gx * gyro_scale - bx;
    out->gyro_rad_s[1] = (float)gy * gyro_scale - by;
    out->gyro_rad_s[2] = (float)gz * gyro_scale - bz;
    out->valid = true;
}

bsp_status_t mpu6050_init(mpu6050_t *dev, const mpu6050_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;

    const bsp_i2c_cfg_t icfg = {
        .bus = cfg->bus,
        .dev_addr_7bit = (cfg->dev_addr_7bit != 0u) ? cfg->dev_addr_7bit : MPU6050_DEFAULT_ADDR,
        .mode = BSP_I2C_MODE_BLOCKING,
        .timeout_ms = (cfg->timeout_ms > 0u) ? cfg->timeout_ms : 20u,
    };
    dev->i2c = bsp_i2c_open(&icfg);
    if (dev->i2c == NULL)
        return BSP_ERR_IO;

    uint8_t who = 0u;
    if (bsp_i2c_mem_read(dev->i2c, MPU6050_REG_WHO_AM_I, false, &who, 1u) != BSP_OK)
        return BSP_ERR_IO;
    if ((who & 0x7Eu) != (MPU6050_WHO_AM_I & 0x7Eu))
        return BSP_ERR_NOT_READY;

    const uint8_t zero = 0x00u;
    const uint8_t dlpf = 0x03u;
    (void)bsp_i2c_mem_write(dev->i2c, MPU6050_REG_PWR_MGMT_1, false, &zero, 1u);
    (void)bsp_i2c_mem_write(dev->i2c, MPU6050_REG_SMPLRT_DIV, false, &zero, 1u);
    (void)bsp_i2c_mem_write(dev->i2c, MPU6050_REG_CONFIG, false, &dlpf, 1u);
    (void)bsp_i2c_mem_write(dev->i2c, MPU6050_REG_GYRO_CONFIG, false, &zero, 1u);
    (void)bsp_i2c_mem_write(dev->i2c, MPU6050_REG_ACCEL_CONFIG, false, &zero, 1u);

    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t mpu6050_read(mpu6050_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    uint8_t raw[14];
    const bsp_status_t st = bsp_i2c_mem_read(dev->i2c, MPU6050_REG_ACCEL_XOUT_H, false, raw, sizeof(raw));
    if (st != BSP_OK)
    {
        dev->state.valid = false;
        return st;
    }

    mpu6050_parse_raw14(raw, dev->state.gyro_bias, &dev->state);
    return BSP_OK;
}
