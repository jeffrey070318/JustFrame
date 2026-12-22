/**
 * @file vt13.h
 * @brief RoboMaster 图传遥控链路 VT13 流式接收与解码驱动（921600 bps 8N1，21 字节帧 + CRC16）。
 */

#ifndef VT13_H
#define VT13_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VT13_FRAME_SIZE 21u
#define VT13_HEADER_0   0xA9u
#define VT13_HEADER_1   0x53u
#define VT13_CH_OFFSET  1024
#define VT13_CH_MIN     364u
#define VT13_CH_MAX     1684u

typedef enum
{
    VT13_SW_C = 0u,
    VT13_SW_N = 1u,
    VT13_SW_S = 2u
} vt13_mode_sw_t;

typedef struct
{
    int16_t ch[4];       /* 右水平、右竖直、左竖直、左水平，范围 [-660, 660] */
    int16_t wheel;       /* 拨轮，范围 [-660, 660] */
    uint8_t mode_sw;     /* 挡位开关：0=C, 1=N, 2=S */
    uint8_t pause;       /* 暂停/急停键 */
    uint8_t fn_1;        /* 自定义左键 */
    uint8_t fn_2;        /* 自定义右键 */
    uint8_t trigger;     /* 扳机键 */
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    uint8_t mouse_l;
    uint8_t mouse_r;
    uint8_t mouse_m;
    uint16_t key_bits;
    uint32_t rx_count;
    uint32_t last_rx_ms;
    bool valid;
    bool online;
} vt13_state_t;

typedef struct
{
    bsp_uart_port_t port;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} vt13_cfg_t;

typedef struct
{
    vt13_cfg_t cfg;
    bsp_uart_dev_t *uart;
    daemon_dev_t *daemon;
    vt13_state_t state;
    uint8_t rx_ring[VT13_FRAME_SIZE];
    uint8_t rx_len;
    uint32_t last_byte_ms;
    bool initialized;
} vt13_t;

/* 打开串口并自动覆写为 921600 bps 8N1，启动 DMA 空闲接收。 */
bsp_status_t vt13_init(vt13_t *dev, const vt13_cfg_t *cfg);

/* 流式喂入任意长度字节流（自动同步 0xA9 0x53 帧头与大疆反射 CRC16），返回成功解包帧数。 */
uint16_t vt13_feed_bytes(vt13_t *dev, const uint8_t *data, size_t len, uint32_t now_ms);

/* 原子读取最新一致状态快照。 */
void vt13_get_state(const vt13_t *dev, vt13_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
