/**
 * @file bsp_pwm.h
 * @brief 平台无关 PWM 通道接口，支持运行期动态调整周期、频率与占空比。
 */

#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdint.h>
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 不透明 PWM 通道句柄，由板级静态池分配。 */
typedef struct bsp_pwm_dev bsp_pwm_dev_t;

/* PWM 打开配置：timer_id 对应物理定时器序号（如 3 表示 TIM3），channel 取值 1~4；period_s<=0 保留默认 ARR。 */
typedef struct
{
    uint8_t timer_id;
    uint8_t channel;
    float period_s;
    float duty_ratio;
} bsp_pwm_cfg_t;

/* 打开并启动指定 PWM 通道，失败返回 NULL。 */
bsp_pwm_dev_t *bsp_pwm_open(const bsp_pwm_cfg_t *cfg);

bsp_status_t bsp_pwm_start(bsp_pwm_dev_t *dev);
bsp_status_t bsp_pwm_stop(bsp_pwm_dev_t *dev);

/* 设置占空比，有效范围 [0.0, 1.0]，越界值内部限幅。 */
bsp_status_t bsp_pwm_set_duty(bsp_pwm_dev_t *dev, float duty_ratio);

/* 设置周期（单位 s，> 0）或频率（单位 Hz，> 0）；内部按定时器时钟自动重算最优预分频与 ARR。 */
bsp_status_t bsp_pwm_set_period_s(bsp_pwm_dev_t *dev, float period_s);
bsp_status_t bsp_pwm_set_freq_hz(bsp_pwm_dev_t *dev, float freq_hz);


#ifdef __cplusplus
}
#endif

#endif
