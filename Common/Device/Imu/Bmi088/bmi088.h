/**
 * @file bmi088.h
 * @brief Bosch BMI088 板载六轴 SPI IMU 纯驱动（基于 bsp_spi + bsp_gpio + bsp_dwt，零 HAL 依赖）。
 */

#ifndef BMI088_H
#define BMI088_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "bsp_status.h"

typedef struct
{
    bsp_spi_bus_t spi_bus;
    bsp_gpio_pin_t acc_cs_pin;
    bsp_gpio_pin_t gyro_cs_pin;
} bmi088_cfg_t;

typedef struct
{
    float accel_m_s2[3];    /* {ax, ay, az}，单位 m/s^2 */
    float gyro_rad_s[3];    /* {gx, gy, gz}，单位 rad/s */
    float temp_c;           /* 芯片温度，单位 ℃ */
    bool valid;
} bmi088_state_t;

typedef struct
{
    bsp_spi_dev_t *acc_spi;
    bsp_spi_dev_t *gyro_spi;
    float acc_scale;        /* LSB -> m/s^2 */
    float gyro_scale;       /* LSB -> rad/s */
    bool initialized;
} bmi088_t;

/* 初始化并自检 BMI088（默认加计 ±6g / 800Hz，陀螺仪 ±2000dps / 1000Hz）。 */
bsp_status_t bmi088_init(bmi088_t *dev, const bmi088_cfg_t *cfg);

/* 阻塞读取一次六轴加速度、角速度与芯片温度（SI 单位）。 */
bsp_status_t bmi088_read(bmi088_t *dev, bmi088_state_t *out);

#endif
