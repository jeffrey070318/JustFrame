/**
 * @file servo.h
 * @brief 通用舵机驱动：支持 PWM 180° 位置舵机、PWM 360° 连续调速舵机与 0x55 0x55 串口总线舵机。
 */

#ifndef JF_SERVO_H
#define JF_SERVO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_pwm.h"
#include "bsp_status.h"
#include "bsp_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    SERVO_MODE_PWM_POS = 0u, /* 位置型 PWM 舵机（默认 50 Hz，500..2500 us 映射 0..max_angle_deg） */
    SERVO_MODE_PWM_360,      /* 360° 连续旋转 PWM 舵机（[-1, 1] 映射 min..max 脉宽，0 居中停转） */
    SERVO_MODE_UART_BUS      /* 幻尔/LewanSoul 0x55 0x55 串口总线舵机 */
} servo_mode_t;

typedef struct
{
    servo_mode_t mode;
    /* PWM 模式参数 */
    bsp_pwm_cfg_t pwm;
    float period_s;       /* PWM 周期 [s]（0 时默认 0.020 s 即 50 Hz） */
    float min_pulse_s;    /* 最小脉宽 [s]（0 时默认 0.0005 s） */
    float max_pulse_s;    /* 最大脉宽 [s]（0 时默认 0.0025 s） */
    float max_angle_deg;  /* 最大行程角度 [deg]（0 时默认 180.0） */
    /* 串口总线模式参数 */
    bsp_uart_dev_t *uart; /* 允许多个总线舵机共享同一已打开串口 */
    uint8_t bus_id;       /* 总线舵机 ID（0..253，0xFE 广播） */
} servo_cfg_t;

typedef struct
{
    servo_cfg_t cfg;
    bsp_pwm_dev_t *pwm;
    float target_deg;
    float target_speed;
    bool initialized;
} servo_t;

bsp_status_t servo_init(servo_t *dev, const servo_cfg_t *cfg);

/* PWM 位置舵机设角 [0 .. max_angle_deg]；总线舵机设角并指定运行时间 time_ms。 */
bsp_status_t servo_set_angle(servo_t *dev, float angle_deg, uint16_t time_ms);

/* 360° 连续旋转 PWM 舵机调速，speed_norm 范围 [-1.0, 1.0]，0 为中停。 */
bsp_status_t servo_set_speed(servo_t *dev, float speed_norm);

/* 释放力矩（PWM 置 0 占空比；总线舵机发送卸力指令）。 */
bsp_status_t servo_release(servo_t *dev);

/* 0x55 0x55 串口总线舵机纯帧打包工具（便于单测与半双工发送）。 */
uint16_t servo_bus_pack_move(uint8_t id, uint16_t pos_0_1000, uint16_t time_ms,
                             uint8_t *out_buf, size_t out_cap);
uint16_t servo_bus_pack_unload(uint8_t id, uint8_t *out_buf, size_t out_cap);
uint16_t servo_bus_pack_read_pos(uint8_t id, uint8_t *out_buf, size_t out_cap);
bool servo_bus_parse_pos_resp(const uint8_t *frame, size_t len, uint8_t expected_id, uint16_t *pos_out);


#ifdef __cplusplus
}
#endif

#endif
