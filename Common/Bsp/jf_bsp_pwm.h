/**
 * @file jf_bsp_pwm.h
 * @brief 平台无关 PWM 通道接口，支持运行期动态调整周期、频率与占空比。
 */

#ifndef JF_BSP_PWM_H
#define JF_BSP_PWM_H

#include <stdint.h>
#include "jf_bsp_status.h"

/* 不透明 PWM 通道句柄，由板级静态池分配。 */
typedef struct jf_pwm_dev jf_pwm_dev_t;

/* PWM 打开配置：timer_id 对应物理定时器序号（如 3 表示 TIM3），channel 取值 1~4；period_s<=0 保留默认 ARR。 */
typedef struct
{
    uint8_t timer_id;
    uint8_t channel;
    float period_s;
    float duty_ratio;
} jf_pwm_cfg_t;

/* 打开并启动指定 PWM 通道，失败返回 NULL。 */
jf_pwm_dev_t *jf_pwm_open(const jf_pwm_cfg_t *cfg);

jf_status_t jf_pwm_start(jf_pwm_dev_t *dev);
jf_status_t jf_pwm_stop(jf_pwm_dev_t *dev);

/* 设置占空比，有效范围 [0.0, 1.0]，越界值内部限幅。 */
jf_status_t jf_pwm_set_duty(jf_pwm_dev_t *dev, float duty_ratio);

/* 设置周期（单位 s，> 0）或频率（单位 Hz，> 0）；内部按定时器时钟自动重算最优预分频与 ARR。 */
jf_status_t jf_pwm_set_period_s(jf_pwm_dev_t *dev, float period_s);
jf_status_t jf_pwm_set_freq_hz(jf_pwm_dev_t *dev, float freq_hz);

#endif
