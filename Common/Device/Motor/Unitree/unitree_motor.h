/**
 * @file unitree_motor.h
 * @brief 宇树 GO-M8010-6 关节电机 RS485 协议编解码与驱动（17B 下行 / 16B 上行 + CRC16-CCITT）。
 */

#ifndef UNITREE_MOTOR_H
#define UNITREE_MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_rs485.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UNITREE_GO_TX_LEN 17u
#define UNITREE_GO_RX_LEN 16u

typedef struct
{
    uint8_t motor_id; /* 0 .. 14（15 为广播） */
    uint8_t mode;     /* 0=锁定, 1=FOC 闭环, 2=开环校准 */
    float torque_nm;  /* 前馈转矩 [N·m]（电机侧） */
    float vel_rad_s;  /* 目标角速度 [rad/s] */
    float pos_rad;    /* 目标位置 [rad] */
    float kp;         /* 位置刚度 [0 .. 25.599] */
    float kd;         /* 速度阻尼 [0 .. 25.599] */
} unitree_go_cmd_t;

typedef struct
{
    uint8_t motor_id;
    uint8_t mode;
    uint8_t error_code;
    int8_t temp_c;
    float torque_nm;
    float vel_rad_s;
    float pos_rad;
    uint16_t foot_force;
    bool valid;
} unitree_go_state_t;

/* 纯协议打包与校验解包（可直接主机单测或配合 bsp_rs485 收发）。 */
bool unitree_go_pack_cmd(const unitree_go_cmd_t *cmd, uint8_t out_frame[UNITREE_GO_TX_LEN]);
bool unitree_go_parse_resp(const uint8_t frame[UNITREE_GO_RX_LEN], unitree_go_state_t *out);

bsp_status_t unitree_go_send(bsp_rs485_t *rs485, const unitree_go_cmd_t *cmd);


#ifdef __cplusplus
}
#endif

#endif
