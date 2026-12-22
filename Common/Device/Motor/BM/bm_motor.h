/**
 * @file bm_motor.h
 * @brief 本末科技直驱轮毂电机（M1502D / P1010B）CAN 驱动（0x32/0x33 多机合帧控制 + 0x96+ID 反馈）。
 */

#ifndef BM_MOTOR_H
#define BM_MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    BM_MODE_VOLTAGE = 0x00u,
    BM_MODE_CURRENT = 0x01u,
    BM_MODE_VELOCITY = 0x02u,
    BM_MODE_POSITION = 0x03u,
    BM_MODE_DISABLE = 0x09u,
    BM_MODE_ENABLE = 0x0Au
} bm_motor_mode_t;

typedef struct
{
    float vel_rad_s;
    float current_a;
    float angle_rad;
    float total_angle_rad;
    int32_t rounds;
    uint8_t fault_code;
    uint8_t mode;
    uint32_t rx_count;
    bool online;
} bm_motor_state_t;

typedef struct
{
    bsp_can_bus_t bus;
    uint8_t motor_id; /* 1 .. 8，对应反馈 CAN ID 0x96 + motor_id */
    bool reverse;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} bm_motor_cfg_t;

typedef struct
{
    bm_motor_cfg_t cfg;
    bsp_can_dev_t *can_dev;
    daemon_dev_t *daemon;
    bm_motor_state_t state;
    uint16_t last_ecd;
    bool has_ecd;
    bool initialized;
} bm_motor_t;

bsp_status_t bm_motor_init(bm_motor_t *m, const bm_motor_cfg_t *cfg);
bsp_status_t bm_motor_set_modes(bsp_can_bus_t bus, const uint8_t modes[8]);

/* 一对四控制发送：group=0 发 0x32（ID 1..4），group=1 发 0x33（ID 5..8）；单位与所选模式一致。 */
bsp_status_t bm_motor_send_group(bsp_can_bus_t bus, uint8_t group, const int16_t cmds[4]);

bool bm_motor_parse_frame(bm_motor_t *m, const uint8_t data[8]);
void bm_motor_get_state(const bm_motor_t *m, bm_motor_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
