/**
 * @file jyme02_can.h
 * @brief 维特智能 JY-ME02-CAN 绝对值磁编码器驱动（CAN 帧头 0x55 0x55，单圈角度/角速度/多圈）。
 */

#ifndef JYME02_CAN_H
#define JYME02_CAN_H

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
    float angle_rad;
    float vel_rad_s;
    int16_t turns;
    float total_angle_rad;
    uint32_t rx_count;
    bool online;
} jyme02_state_t;

typedef struct
{
    bsp_can_bus_t bus;
    uint32_t rx_id; /* 默认 0x50 */
    bool reverse;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} jyme02_cfg_t;

typedef struct
{
    jyme02_cfg_t cfg;
    bsp_can_dev_t *can_dev;
    daemon_dev_t *daemon;
    jyme02_state_t state;
    bool initialized;
} jyme02_t;

bsp_status_t jyme02_init(jyme02_t *dev, const jyme02_cfg_t *cfg);
bool jyme02_parse_frame(jyme02_t *dev, const uint8_t data[8]);
void jyme02_get_state(const jyme02_t *dev, jyme02_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
