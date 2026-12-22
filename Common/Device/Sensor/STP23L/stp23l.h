/**
 * @file stp23l.h
 * @brief 乐动 STP-23L 激光 ToF 测距串口驱动（230400 bps，4B 0xAA 帧头，每帧 12 点加权平均距离）。
 */

#ifndef STP23L_H
#define STP23L_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define STP23L_MAX_FRAME_LEN 204u

typedef struct
{
    uint16_t dist_mm;      /* 有效点平均距离 [mm] */
    uint16_t noise;        /* 平均环境噪声 */
    uint8_t valid_points;  /* 本帧有效测距点数（0..12） */
    uint32_t rx_count;
    bool valid;
    bool online;
} stp23l_state_t;

typedef struct
{
    bsp_uart_port_t port; /* 0 时仅作纯字节流解包 */
    uint32_t baudrate;    /* 0 默认 230400 */
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} stp23l_cfg_t;

typedef struct
{
    stp23l_cfg_t cfg;
    bsp_uart_dev_t *uart;
    daemon_dev_t *daemon;
    stp23l_state_t state;
    uint8_t rx_buf[STP23L_MAX_FRAME_LEN];
    uint16_t rx_len;
    bool initialized;
} stp23l_t;

bsp_status_t stp23l_init(stp23l_t *dev, const stp23l_cfg_t *cfg);
uint16_t stp23l_feed_bytes(stp23l_t *dev, const uint8_t *data, size_t len);
void stp23l_get_state(const stp23l_t *dev, stp23l_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
