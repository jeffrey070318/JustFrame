/**
 * @file camera_sync.h
 * @brief MCU 侧 IMU-相机硬件触发脉冲与微秒时间戳同步状态机（8B 命令帧 + 12B 事件回执帧）。
 */

#ifndef CAMERA_SYNC_H
#define CAMERA_SYNC_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"

#define CAMERA_SYNC_CMD_LEN   8u
#define CAMERA_SYNC_EVENT_LEN 12u

typedef enum
{
    CAM_SYNC_CMD_STOP = 0u,
    CAM_SYNC_CMD_START = 1u
} camera_sync_cmd_type_t;

typedef enum
{
    CAM_SYNC_EVT_STOPPED = 0u,
    CAM_SYNC_EVT_STARTED = 1u,
    CAM_SYNC_EVT_TRIGGER = 2u
} camera_sync_evt_type_t;

typedef struct
{
    uint8_t type;
    uint8_t reserved;
    uint16_t seq;
    uint64_t timestamp_us;
} camera_sync_event_t;

typedef struct
{
    bsp_gpio_pin_t trig_pin;
    bool active_high;
    uint32_t period_us;      /* 触发周期 [us]（如 10000 对应 100 Hz） */
    uint32_t pulse_width_us; /* 触发脉宽 [us]（如 200 us） */
} camera_sync_cfg_t;

typedef struct
{
    camera_sync_cfg_t cfg;
    bool running;
    bool pulse_active;
    uint64_t next_trig_us;
    uint64_t pulse_end_us;
    uint16_t frame_seq;
    bool initialized;
} camera_sync_t;

bool camera_sync_init(camera_sync_t *cs, const camera_sync_cfg_t *cfg);
void camera_sync_start(camera_sync_t *cs, uint64_t now_us, camera_sync_event_t *evt_out);
void camera_sync_stop(camera_sync_t *cs, uint64_t now_us, camera_sync_event_t *evt_out);

/* 在高频 IMU 采样循环调用；返回 true 表示本拍产生新曝光边沿，evt_out 记录精确微秒时间戳。 */
bool camera_sync_step(camera_sync_t *cs, uint64_t now_us, camera_sync_event_t *evt_out);

/* 8B 控制帧解析与 12B 事件帧打包（小端 + 帧头 0xCA/0xCB + XOR 校验）。 */
bool camera_sync_parse_cmd(const uint8_t raw[CAMERA_SYNC_CMD_LEN],
                           camera_sync_cmd_type_t *cmd_out, uint32_t *period_us_out);
void camera_sync_pack_event(const camera_sync_event_t *evt, uint8_t out[CAMERA_SYNC_EVENT_LEN]);

#endif
