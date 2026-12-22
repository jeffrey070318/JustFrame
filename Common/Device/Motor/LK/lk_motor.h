/**
 * @file lk_motor.h
 * @brief 瓴控科技（LK / MF9025 / MG 系列）CAN 电机驱动：单机 0x140+ID 与多机 0x280 转矩控制 + 多圈编码器展开。
 */

#ifndef LK_MOTOR_H
#define LK_MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    int8_t temp_c;
    int16_t iq_raw;         /* 原始电流值（MF9025 对应 [-2048, 2048] -> [-33A, 33A]） */
    float current_a;
    float vel_rad_s;
    uint16_t ecd_raw;       /* 16 位单圈编码器 [0..65535] */
    float angle_rad;        /* 单圈角度 [0, 2*pi) */
    float total_angle_rad;  /* 多圈连续角位移 [rad] */
    int32_t rounds;
    uint32_t rx_count;
    bool online;
} lk_motor_state_t;

typedef struct
{
    bsp_can_bus_t bus;
    uint8_t motor_id;       /* 1 .. 32，对应 CAN ID 0x140 + motor_id */
    float iq_scale_a;       /* 满量程 2048 对应电流 [A]（0 时默认 33.0f 适配 MF9025） */
    float encoder_counts;   /* 单圈分辨率（0 时默认 65536.0f） */
    bool reverse;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} lk_motor_cfg_t;

typedef struct
{
    lk_motor_cfg_t cfg;
    bsp_can_dev_t *can_dev;
    daemon_dev_t *daemon;
    lk_motor_state_t state;
    uint16_t last_ecd;
    bool has_ecd;
    bool initialized;
} lk_motor_t;

bsp_status_t lk_motor_init(lk_motor_t *m, const lk_motor_cfg_t *cfg);
bsp_status_t lk_motor_enable(lk_motor_t *m);
bsp_status_t lk_motor_disable(lk_motor_t *m);
bsp_status_t lk_motor_set_torque_raw(lk_motor_t *m, int16_t iq_ctrl);
bsp_status_t lk_motor_set_current_a(lk_motor_t *m, float current_a);

/* 一对四广播转矩控制帧（CAN ID 0x280，顺序对应 ID 1..4）。 */
bsp_status_t lk_motor_send_multi4(bsp_can_bus_t bus, const int16_t iq_ctrl[4]);

bool lk_motor_parse_frame(lk_motor_t *m, const uint8_t data[8]);
void lk_motor_get_state(const lk_motor_t *m, lk_motor_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
