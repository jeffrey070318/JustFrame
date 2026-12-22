/**
 * @file ht04_motor.h
 * @brief 海泰机电 HT04 关节电机 CAN MIT 协议驱动（0xFC 使能 / 0xFD 失能 / 0xFE 标零）。
 */

#ifndef HT04_MOTOR_H
#define HT04_MOTOR_H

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
    uint8_t motor_id;
    float pos_rad;
    float vel_rad_s;
    float torque_nm;
    uint32_t rx_count;
    bool online;
} ht04_state_t;

typedef struct
{
    bsp_can_bus_t bus;
    uint32_t tx_id;
    uint32_t rx_id;
    bool reverse;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} ht04_cfg_t;

typedef struct
{
    ht04_cfg_t cfg;
    bsp_can_dev_t *can_dev;
    daemon_dev_t *daemon;
    ht04_state_t state;
    bool initialized;
} ht04_motor_t;

bsp_status_t ht04_init(ht04_motor_t *m, const ht04_cfg_t *cfg);
bsp_status_t ht04_enable(ht04_motor_t *m);
bsp_status_t ht04_disable(ht04_motor_t *m);
bsp_status_t ht04_set_zero(ht04_motor_t *m);
bsp_status_t ht04_send_mit(ht04_motor_t *m, float pos_rad, float vel_rad_s,
                           float kp, float kd, float torque_nm);
bool ht04_parse_frame(ht04_motor_t *m, const uint8_t data[6]);
void ht04_get_state(const ht04_motor_t *m, ht04_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
