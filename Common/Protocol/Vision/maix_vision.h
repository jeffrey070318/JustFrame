/**
 * @file maix_vision.h
 * @brief MaixVision 9 字节定长视觉串口帧流式解析器（0xAA valid x_mm err_mm score sum8 0x55）。
 */

#ifndef MAIX_VISION_H
#define MAIX_VISION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAIX_VISION_FRAME_LEN 9u

typedef struct
{
    bool target_valid;
    int16_t x_mm;
    int16_t err_mm;
    uint8_t score;
    uint32_t rx_count;
    uint32_t last_rx_ms;
    bool online;
} maix_vision_state_t;

typedef struct
{
    bsp_uart_port_t port;       /* 为 0 时仅作纯协议流式解析器使用，不打开串口 */
    uint32_t baudrate;          /* 0 时默认 115200 */
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} maix_vision_cfg_t;

typedef struct
{
    maix_vision_cfg_t cfg;
    bsp_uart_dev_t *uart;
    daemon_dev_t *daemon;
    maix_vision_state_t state;
    uint8_t rx_buf[MAIX_VISION_FRAME_LEN];
    uint8_t rx_len;
    bool initialized;
} maix_vision_t;

bsp_status_t maix_vision_init(maix_vision_t *dev, const maix_vision_cfg_t *cfg);
uint16_t maix_vision_feed_bytes(maix_vision_t *dev, const uint8_t *data, size_t len, uint32_t now_ms);
void maix_vision_get_state(const maix_vision_t *dev, maix_vision_state_t *out);

/* 打包 9 字节测试/发送帧。 */
void maix_vision_pack(bool target_valid, int16_t x_mm, int16_t err_mm, uint8_t score,
                      uint8_t out_frame[MAIX_VISION_FRAME_LEN]);


#ifdef __cplusplus
}
#endif

#endif
