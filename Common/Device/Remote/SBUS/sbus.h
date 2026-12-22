/**
 * @file sbus.h
 * @brief 标准 SBUS 遥控接收驱动（100000 bps 8E2，25 字节定长帧，适配富斯 i6x 等接收机）。
 */

#ifndef SBUS_H
#define SBUS_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SBUS_FRAME_SIZE   25u
#define SBUS_CHANNEL_NUM  16u
#define SBUS_HEADER_BYTE  0x0Fu
#define SBUS_FOOTER_BYTE  0x00u

typedef struct
{
    uint16_t ch[SBUS_CHANNEL_NUM]; /* 原始 11 位通道值（0~2047，中点约 992/1024） */
    bool frame_lost;               /* 接收机丢帧标志（flags bit 2） */
    bool failsafe;                 /* 接收机失控保护标志（flags bit 3），置位时不应喂狗 */
    uint32_t rx_count;
    uint32_t last_rx_ms;
    bool valid;
    bool online;
} sbus_state_t;

typedef struct
{
    bsp_uart_port_t port;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} sbus_cfg_t;

typedef struct
{
    sbus_cfg_t cfg;
    bsp_uart_dev_t *uart;
    daemon_dev_t *daemon;
    sbus_state_t state;
    bool initialized;
} sbus_t;

/* 打开串口并自动覆写为 100000 bps 8E2，启动 DMA 空闲接收。 */
bsp_status_t sbus_init(sbus_t *dev, const sbus_cfg_t *cfg);

/* 纯协议解码：校验 25 字节长度、0x0F 帧头与 0x00 帧尾；合法返回 true。 */
bool sbus_parse_frame(sbus_state_t *out, const uint8_t *raw, uint16_t len, uint32_t now_ms);

/* 原子读取最新一致状态快照。 */
void sbus_get_state(const sbus_t *dev, sbus_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
