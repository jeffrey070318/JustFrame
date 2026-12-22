/**
 * @file bmi088.h
 * @brief Bosch BMI088 板载六轴 SPI IMU 纯驱动（支持 19B 突发读、安装旋转矩阵、陀螺零偏标定与 EXTI DRDY 时间戳）。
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

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    bsp_spi_bus_t spi_bus;
    bsp_gpio_pin_t acc_cs_pin;
    bsp_gpio_pin_t gyro_cs_pin;
    /* 可选陀螺仪 DRDY EXTI 引脚（BSP_GPIO_PIN_NONE 表示禁用，仅用轮询采样）。 */
    bsp_gpio_pin_t gyro_int_pin;
    /* 可选安装旋转矩阵（行主序 3x3，sensor -> body）；全零时默认单位矩阵。 */
    float rot_mat[9];
    /* 可选陀螺仪零偏 [rad/s]（sensor 坐标系下扣减）。 */
    float gyro_bias_rad_s[3];
} bmi088_cfg_t;

typedef struct
{
    float accel_m_s2[3];    /* {ax, ay, az}，单位 m/s^2（已应用安装旋转矩阵） */
    float gyro_rad_s[3];    /* {gx, gy, gz}，单位 rad/s（已扣零偏并应用安装旋转矩阵） */
    float temp_c;           /* 芯片温度，单位 ℃ */
    uint64_t timestamp_us;  /* 采样微秒时间戳（优先取 DRDY EXTI 中断打点） */
    bool valid;
} bmi088_state_t;

typedef struct
{
    float gyro_bias_rad_s[3];
    float max_residual_rad_s;
    uint32_t sample_count;
} bmi088_calib_result_t;

typedef struct
{
    bsp_spi_dev_t *acc_spi;
    bsp_spi_dev_t *gyro_spi;
    bsp_gpio_pin_t gyro_int_pin;
    float acc_scale;        /* LSB -> m/s^2 */
    float gyro_scale;       /* LSB -> rad/s */
    float rot_mat[9];       /* 3x3 安装旋转矩阵（行主序） */
    float gyro_bias_rad_s[3];
    volatile uint64_t drdy_timestamp_us;
    volatile uint32_t drdy_dt_us;
    volatile uint32_t drdy_count;
    volatile uint8_t drdy_flag;
    bool initialized;
} bmi088_t;

/* 初始化并自检 BMI088（默认加计 ±6g / 800Hz，陀螺仪 ±2000dps / 1000Hz，可选使能 INT3 DRDY 下降沿中断）。 */
bsp_status_t bmi088_init(bmi088_t *dev, const bmi088_cfg_t *cfg);

/* 单次读取六轴加速度、角速度与芯片温度（加计 0x12..0x23 合并 18B 突发读，减少 SPI 事务）。 */
bsp_status_t bmi088_read(bmi088_t *dev, bmi088_state_t *out);

/* 纯解码接口：按原始 18B 加计突发块（0x12..0x23）与 6B 陀螺块解码并应用零偏和安装旋转，便于主机单测。 */
void bmi088_decode_burst(const bmi088_t *dev, const uint8_t acc_burst[18],
                         const uint8_t gyro_raw[6], uint64_t timestamp_us, bmi088_state_t *out);

/* 运行期设置安装旋转矩阵（3x3 行主序）与陀螺仪零偏 [rad/s]。 */
void bmi088_set_rotation(bmi088_t *dev, const float rot_mat[9]);
void bmi088_set_gyro_bias(bmi088_t *dev, const float bias_rad_s[3]);

/* 查询并清除 EXTI DRDY 就绪标志；若就绪则通过 out_ts_us / out_dt_us 返回中断打点与间隔。 */
bool bmi088_consume_drdy(bmi088_t *dev, uint64_t *out_ts_us, uint32_t *out_dt_us);

/* 静置陀螺仪零偏标定（在任务中阻塞采样 sample_count 次，校验静止方差后写入设备零偏）。 */
bsp_status_t bmi088_calibrate_gyro(bmi088_t *dev, uint32_t sample_count, uint32_t interval_us,
                                   float max_motion_rad_s, bmi088_calib_result_t *res_out);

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


#ifdef __cplusplus
}
#endif

#endif
