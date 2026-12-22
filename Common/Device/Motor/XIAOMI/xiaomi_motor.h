/**
 * @file xiaomi_motor.h
 * @brief 小米 CyberGear 微电机 CAN 29 位扩展帧驱动（使能/失能/设零/运控 MIT + 反馈解析）。
 */

#ifndef XIAOMI_MOTOR_H
#define XIAOMI_MOTOR_H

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
    float pos_rad;
    float vel_rad_s;
    float torque_nm;
    float temp_c;
    uint8_t mode;
    uint8_t fault_bits;
    uint32_t rx_count;
    bool online;
} xiaomi_motor_state_t;

typedef struct
{
    bsp_can_bus_t bus;
    uint8_t motor_id;       /* 电机 CAN ID（默认 127 / 0x7F） */
    uint8_t master_id;      /* 主机 CAN ID（默认 0xFD） */
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} xiaomi_motor_cfg_t;

typedef struct
{
    xiaomi_motor_cfg_t cfg;
    bsp_can_dev_t *can_enable_dev;  /* type=3 使能并绑定反馈接收 */
    bsp_can_dev_t *can_disable_dev; /* type=4 失能 */
    bsp_can_dev_t *can_zero_dev;    /* type=6 设机械零点 */
    daemon_dev_t *daemon;
    xiaomi_motor_state_t state;
    bool initialized;
} xiaomi_motor_t;

/* 构造小米 29 位扩展帧 ID：type(5b) | data2(16b) | target_id(8b)。 */
uint32_t xiaomi_motor_make_ext_id(uint8_t comm_type, uint16_t data2, uint8_t target_id);

bsp_status_t xiaomi_motor_init(xiaomi_motor_t *m, const xiaomi_motor_cfg_t *cfg);
bsp_status_t xiaomi_motor_enable(xiaomi_motor_t *m);
bsp_status_t xiaomi_motor_disable(xiaomi_motor_t *m, bool clear_fault);
bsp_status_t xiaomi_motor_set_zero(xiaomi_motor_t *m);

/* 打包并准备发送帧（因扩展 ID 随 data2 变化，提供纯编码与直发接口）。 */
void xiaomi_motor_pack_mit(uint8_t motor_id, float pos_rad, float vel_rad_s,
                        float kp, float kd, float torque_nm,
                        uint32_t *ext_id_out, uint8_t data_out[8]);
bsp_status_t xiaomi_motor_send_mit(xiaomi_motor_t *m, float pos_rad, float vel_rad_s,
                                float kp, float kd, float torque_nm);

bool xiaomi_motor_parse_frame(xiaomi_motor_t *m, uint32_t ext_id, const uint8_t data[8]);
void xiaomi_motor_get_state(const xiaomi_motor_t *m, xiaomi_motor_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
