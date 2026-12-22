/**
 * @file stepper_stepdir.h
 * @brief 通用 STEP/DIR/EN 步进电机脉冲跟踪驱动（适配 A4988/TMC2209/TB6600，内置梯形加减速）。
 */

#ifndef STEPPER_STEPDIR_H
#define STEPPER_STEPDIR_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    bsp_gpio_pin_t step_pin;
    bsp_gpio_pin_t dir_pin;
    bsp_gpio_pin_t en_pin;     /* BSP_GPIO_PIN_NONE 表示常使能 */
    bool dir_invert;
    bool en_active_low;
    float max_speed_sps;       /* 最大步进频率 [step/s]，须 > 0 */
    float accel_sps2;          /* 最大加速度 [step/s^2]，须 > 0 */
    float pos_gain_per_s;      /* 位置跟踪比例增益 [1/s]（0 时默认 20.0） */
    uint16_t pulse_high_us;    /* STEP 脉冲高电平脉宽 [us]（0 时默认 2 us） */
} stepper_sd_cfg_t;

typedef struct
{
    stepper_sd_cfg_t cfg;
    int32_t current_steps;
    int32_t target_steps;
    float current_sps;
    float step_accum;          /* 小数步累加器 */
    bool enabled;
    bool initialized;
} stepper_sd_t;

bsp_status_t stepper_sd_init(stepper_sd_t *dev, const stepper_sd_cfg_t *cfg);
void stepper_sd_set_enable(stepper_sd_t *dev, bool enable);
void stepper_sd_set_target(stepper_sd_t *dev, int32_t target_steps);
void stepper_sd_move_rel(stepper_sd_t *dev, int32_t delta_steps);
void stepper_sd_zero(stepper_sd_t *dev);

/* 固定周期调用（典型 1 ms），按梯形加减速规划速度并输出对应数量 STEP 脉冲，返回本次发出步数。 */
int32_t stepper_sd_tick(stepper_sd_t *dev, float dt_s);

bool stepper_sd_is_idle(const stepper_sd_t *dev);


#ifdef __cplusplus
}
#endif

#endif
