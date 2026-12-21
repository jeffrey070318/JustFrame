/**
 * @file bmi088.h
 * @brief Bosch BMI088 板载六轴 SPI IMU 纯驱动（基于 bsp_spi + bsp_gpio + bsp_dwt，零 HAL 依赖）。
 */

#ifndef BMI088_H
#define BMI088_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_pwm.h"
#include "bsp_spi.h"
#include "bsp_status.h"
#include "imu_sample.h"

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

/* 将 BMI088 状态导出为统一 imu_sample_t 格式。 */
void bmi088_to_imu_sample(const bmi088_state_t *st, uint64_t timestamp_us, imu_sample_t *out);

/* 恒温加热 PI 闭环控制器（通常目标 40.0 ℃，可选绑定加热电阻 PWM 通道自动下发占空比）。 */
typedef struct
{
    float target_temp_c;
    float kp;
    float ki;
    float max_duty;
    float integral;
    bsp_pwm_dev_t *heater_pwm;
    bool initialized;
} bmi088_temp_ctrl_t;

bool bmi088_temp_ctrl_init(bmi088_temp_ctrl_t *tc, float target_temp_c,
                           float kp, float ki, float max_duty);
bsp_status_t bmi088_temp_ctrl_bind_pwm(bmi088_temp_ctrl_t *tc, const bsp_pwm_cfg_t *pwm_cfg);
float bmi088_temp_ctrl_step(bmi088_temp_ctrl_t *tc, float temp_c, float dt_s);

#endif
