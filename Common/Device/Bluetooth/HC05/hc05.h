/**
 * @file hc05.h
 * @brief HC05 蓝牙串口定界透传驱动（帧格式：[0xAA][载荷 N 字节][0x55]，基于 bsp_uart，零 HAL 依赖）。
 */

#ifndef HC05_H
#define HC05_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 协议定界字节与默认载荷容量配置 */
#define HC05_FRAME_HEAD          0xAAu
#define HC05_FRAME_END           0x55u
#define HC05_DEFAULT_PAYLOAD_LEN 4u
#define HC05_MAX_PAYLOAD_LEN     60u
#define HC05_FRAME_OVERHEAD      2u

typedef struct
{
    uint8_t recv_data[HC05_MAX_PAYLOAD_LEN];
    uint8_t payload_len;
    uint32_t rx_count;
    uint32_t last_rx_ms; /* 最近一帧有效接收时刻，单位 ms */
    bool valid;
    bool online;
} hc05_state_t;

typedef struct
{
    bsp_uart_port_t port;
    uint32_t baudrate;          /* 0 保留板级 .ioc 默认波特率 */
    uint8_t payload_len;        /* 0 表示默认 HC05_DEFAULT_PAYLOAD_LEN，有效范围 1..60 */
    bsp_uart_tx_mode_t tx_mode; /* 发送方式：BLOCKING / IT / DMA */
    uint32_t daemon_timeout_ms; /* 0 表示不启用 daemon 监控 */
    daemon_group_t daemon_group;
} hc05_cfg_t;

typedef struct
{
    hc05_cfg_t cfg;
    bsp_uart_dev_t *uart;
    daemon_dev_t *daemon;
    hc05_state_t state;
    uint8_t tx_buf[HC05_MAX_PAYLOAD_LEN + HC05_FRAME_OVERHEAD];
    bool initialized;
} hc05_t;

/* 纯协议打包：封装 [0xAA][payload][0x55]，返回总字节数（payload_len + 2），失败返回 0。 */
uint16_t hc05_pack_frame(const uint8_t *payload, uint8_t payload_len,
                         uint8_t *out_frame, size_t out_cap);

/* 纯协议解包：要求 len 严格等于 expected_payload_len + 2 且帧头/帧尾匹配，合法时写入输出。 */
bool hc05_parse_frame(const uint8_t *raw, uint16_t len,
                      uint8_t expected_payload_len, uint8_t *out_payload);

/* 打开串口并启动 DMA 空闲接收，按需注册 daemon 心跳监控。 */
bsp_status_t hc05_init(hc05_t *dev, const hc05_cfg_t *cfg);

/* 打包并发送 1..cfg.payload_len 字节载荷；异步发送模式下发忙返回 BSP_ERR_BUSY，不覆写在途缓冲。 */
bsp_status_t hc05_send(hc05_t *dev, const uint8_t *data, uint8_t len);

/* 原子读取最新一致接收状态快照（含 daemon 在线状态）。 */
void hc05_get_state(const hc05_t *dev, hc05_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
