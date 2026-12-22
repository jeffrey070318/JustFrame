/**
 * @file dc_motor.h
 * @brief 带 AB 相正交编码器的 6P 直流电机纯驱动（支持 DRV8701E 单方向引脚与 TB6612 双方向引脚 H 桥）。
 *
 * 驱动基于 Common/BSP 的 bsp_pwm 与 bsp_gpio，负责：
 * - H 桥安全换向输出（换向前先清零占空比）与滑行/刹车停机；
 * - AB 相正交四倍频格雷码查表解码（GPIO 双边沿 EXTI 中断内 O(1) 计数，兼容任意端口）；
 * - 周期采样输出速度（counts/s 与 rad/s）、累计圈数/角度（rad）及非阻塞堵转告警标志。
 *
 * 驱动不包含外层 PID 闭环控制律，上层按需组合 Common/Controller/PID。
 */

#ifndef DC_MOTOR_H
#define DC_MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_encoder.h"
#include "bsp_gpio.h"
#include "bsp_pwm.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

/* H 桥控制形态：PWM_DIR 对应 DRV8701E；PWM_IN12 对应 TB6612/L298N；PWM_DUAL 对应 HIP4082/BTN7971 双路 PWM。 */
typedef enum
{
    DC_MOTOR_BRIDGE_PWM_DIR = 0,
    DC_MOTOR_BRIDGE_PWM_IN12,
    DC_MOTOR_BRIDGE_PWM_DUAL
} dc_motor_bridge_t;

/* 停机方式：COAST 为自由滑行，BRAKE 为短接刹车（仅 PWM_IN12 支持双向拉高刹车，PWM_DIR 恒为 0 占空比）。 */
typedef enum
{
    DC_MOTOR_STOP_COAST = 0,
    DC_MOTOR_STOP_BRAKE
} dc_motor_stop_mode_t;

typedef struct
{
    dc_motor_bridge_t bridge;
    dc_motor_stop_mode_t stop_mode;
    uint8_t pwm_timer_id;
    uint8_t pwm_channel;
    uint8_t pwm2_timer_id;         /* 仅 PWM_DUAL 模式使用：反向 PWM 定时器序号 */
    uint8_t pwm2_channel;          /* 仅 PWM_DUAL 模式使用：反向 PWM 通道 1~4 */
    float pwm_period_s;            /* PWM 周期 [s]，<= 0 时保留板级默认周期 */
    bsp_gpio_pin_t dir_pin1;       /* PWM_DIR 模式为 PHASE/DIR，PWM_IN12 模式为 IN1 */
    bsp_gpio_pin_t dir_pin2;       /* PWM_IN12 模式为 IN2，PWM_DIR 模式填 BSP_GPIO_PIN_NONE */
    uint8_t enc_timer_id;          /* 硬件正交编码器定时器序号（> 0 时走 bsp_encoder；0 时按 enc_a/b 走 EXTI） */
    bsp_gpio_pin_t enc_a_pin;      /* 软解码编码器 A 相引脚（无编码器或硬件编码器模式填 BSP_GPIO_PIN_NONE） */
    bsp_gpio_pin_t enc_b_pin;      /* 软解码编码器 B 相引脚 */
    uint32_t counts_per_rev;       /* 输出轴每圈四倍频脉冲数（4 * PPR * 减速比）；0 时 rad 输出保持 0 */
    float max_duty;                /* 输出占空比上限，范围 (0.0, 1.0]，0 默认 1.0 */
    bool motor_reverse;            /* 反转驱动输出极性 */
    bool encoder_reverse;          /* 反转编码器计数正方向 */
} dc_motor_cfg_t;

typedef struct
{
    int32_t total_counts;          /* 上电累计四倍频脉冲数 */
    int16_t delta_counts;          /* 上次采样周期脉冲增量 */
    float speed_counts_s;          /* 实测速度 [counts/s] */
    float speed_rad_s;             /* 输出轴角速度 [rad/s]（需配置 counts_per_rev > 0） */
    float angle_rad;               /* 输出轴累计角位移 [rad]（需配置 counts_per_rev > 0） */
    float duty_applied;            /* 当前实际下发归一化占空比 [-1.0, 1.0] */
    uint32_t invalid_transitions;  /* 编码器非法跳变累计次数（用于诊断干扰或丢边沿） */
    bool enabled;
    bool stalled;                  /* 持续高占空比低速堵转告警标志，仅提示不自动锁死 */
} dc_motor_state_t;

typedef struct
{
    dc_motor_cfg_t cfg;
    bsp_pwm_dev_t *pwm;
    bsp_pwm_dev_t *pwm2;
    bsp_encoder_dev_t *hw_enc;     /* 非 NULL 时使用硬件定时器正交编码器 */
    volatile int32_t enc_total;
    volatile uint32_t enc_invalid;
    volatile uint8_t enc_state;
    int32_t last_sample_counts;
    dc_motor_state_t state;
    float stall_timer_s;
    bool has_encoder;
    bool dir_initialized;
    bool last_forward;
    bool initialized;
} dc_motor_t;

/* 纯逻辑四倍频格雷码状态转移解码：prev_state / curr_state 低 2 位为 (A << 1) | B，返回 +1 / -1 / 0。 */
int8_t dc_motor_decode_ab(uint8_t prev_state, uint8_t curr_state);

/* 初始化 6P 直流编码电机：打开 PWM、默认停机，并按需为 AB 相挂接双边沿 EXTI 回调。 */
bsp_status_t dc_motor_init(dc_motor_t *dev, const dc_motor_cfg_t *cfg);

/* 使能或失能输出；失能立即停机并清零占空比，使能时同步编码器采样基准。 */
void dc_motor_set_enable(dc_motor_t *dev, bool enable);

/* 立即按配置停机模式停车并失能输出。 */
void dc_motor_stop(dc_motor_t *dev);

/* 设置归一化输出 [-1.0, 1.0]（自动按 max_duty 限幅并按 motor_reverse 翻转极性）；未使能时不驱动硬件。 */
bsp_status_t dc_motor_set_duty(dc_motor_t *dev, float duty);

/* 清零编码器累计脉冲、采样基准与角度统计。 */
void dc_motor_reset_encoder(dc_motor_t *dev);

/* 周期采样编码器增量并刷新速度、角度与堵转告警；dt_s 为采样间隔 [s]（必须 > 0）。 */
bsp_status_t dc_motor_update(dc_motor_t *dev, float dt_s);

/* 读取最新一致状态快照。 */
void dc_motor_get_state(const dc_motor_t *dev, dc_motor_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
