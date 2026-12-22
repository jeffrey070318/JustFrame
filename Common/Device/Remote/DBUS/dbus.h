/**
 * @file dbus.h
 * @brief 大疆 DT7/DR16 传统 DBUS 遥控接收驱动（100000 bps 8E1，18 字节定长帧）。
 */

#ifndef DBUS_H
#define DBUS_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DBUS_FRAME_SIZE 18u
#define DBUS_CH_OFFSET  1024
#define DBUS_CH_RANGE   660

typedef enum
{
    DBUS_SW_UP   = 1u,
    DBUS_SW_DOWN = 2u,
    DBUS_SW_MID  = 3u
} dbus_sw_t;

typedef struct
{
    int16_t ch[4];       /* 右水平、右竖直、左竖直、左水平，范围 [-660, 660] */
    int16_t wheel;       /* 左侧拨轮，范围 [-660, 660] */
    uint8_t s1;          /* 右侧三档开关（1上/3中/2下） */
    uint8_t s2;          /* 左侧三档开关（1上/3中/2下） */
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    uint8_t mouse_l;
    uint8_t mouse_r;
    uint16_t key_bits;   /* W/S/A/D/Shift/Ctrl/Q/E/R/F/G/Z/X/C/V/B 位图 */
    uint32_t rx_count;
    uint32_t last_rx_ms;
    bool valid;
    bool online;
} dbus_state_t;

typedef struct
{
    bsp_uart_port_t port;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} dbus_cfg_t;

typedef struct
{
    dbus_cfg_t cfg;
    bsp_uart_dev_t *uart;
    daemon_dev_t *daemon;
    dbus_state_t state;
    bool initialized;
} dbus_t;

/* 打开串口并自动覆写为 100000 bps 8E1，启动 DMA 空闲接收。 */
bsp_status_t dbus_init(dbus_t *dev, const dbus_cfg_t *cfg);

/* 纯协议解码：校验 18 字节长度与通道/开关范围，合法时写入 out 并返回 true。 */
bool dbus_parse_frame(dbus_state_t *out, const uint8_t *raw, uint16_t len, uint32_t now_ms);

/* 原子读取最新一致状态快照。 */
void dbus_get_state(const dbus_t *dev, dbus_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
