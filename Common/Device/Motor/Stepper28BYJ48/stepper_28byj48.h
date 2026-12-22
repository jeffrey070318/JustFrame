/**
 * @file stepper_28byj48.h
 * @brief 28BYJ-48 / ULN2003 四相步进电机纯驱动（基于 bsp_gpio，支持跨端口引脚）。
 *
 * 支持八拍半步与四拍双相高力矩全步、步频斜率加速度限幅、指令超时自动断电防线圈过热与累计步数统计。
 * 换相函数 stepper_28byj48_tick 应在固定高频定时器中断（如 10 kHz）中调用。
 */

#ifndef STEPPER_28BYJ48_H
#define STEPPER_28BYJ48_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define STEPPER_28BYJ48_DEFAULT_TICK_HZ    10000u
#define STEPPER_28BYJ48_MAX_STEP_HZ        1400
#define STEPPER_28BYJ48_DEFAULT_TIMEOUT_MS 100u

typedef struct
{
    bsp_gpio_pin_t coil_pins[4]; /* 按 ULN2003 IN1..IN4 顺序配置，不限制同一 GPIO 端口 */
    uint32_t tick_hz;            /* 定时中断调用频率 [Hz]，0 默认 10000 Hz */
    uint16_t max_step_hz;        /* 最高速度上限（等效半步/秒），0 默认 1400 */
    uint16_t accel_hz_per_s;     /* 步频斜率上限（等效半步/秒²），0 表示立即切换 */
    uint16_t cmd_timeout_ms;     /* 失联自动断电超时 [ms]，0 默认 100 ms */
    bool reverse;
    bool full_step;              /* false=八拍半步，true=四拍双相高力矩全步 */
} stepper_28byj48_cfg_t;

typedef struct
{
    stepper_28byj48_cfg_t cfg;
    uint32_t timeout_ticks;
    uint16_t ticks_per_ms;
    uint16_t accel_per_ms;
    volatile int16_t target_speed;
    volatile int16_t speed;
    uint32_t accumulator;
    uint32_t command_age;
    volatile int32_t step_count; /* 逻辑前进方向累计等效半步数（4096 对应输出轴 1 圈） */
    uint16_t accel_div;
    uint8_t phase;
    bool initialized;
} stepper_28byj48_t;

bsp_status_t stepper_28byj48_init(stepper_28byj48_t *dev, const stepper_28byj48_cfg_t *cfg);

/* 设定目标步频（带方向，单位：等效半步/秒）并重置指令超时计时。 */
void stepper_28byj48_set_speed(stepper_28byj48_t *dev, int16_t step_hz);

/* 立即停机并断电四相线圈（不经减速斜坡）。 */
void stepper_28byj48_stop(stepper_28byj48_t *dev);

/* 原子读取累计逻辑等效半步数。 */
int32_t stepper_28byj48_get_steps(const stepper_28byj48_t *dev);

/* 定时中断驱动入口：按 tick_hz 频率推进一次加速度斜坡、超时保护与相位输出。 */
void stepper_28byj48_tick(stepper_28byj48_t *dev);


#ifdef __cplusplus
}
#endif

#endif
