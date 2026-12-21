/**
 * @file topic_bridge.h
 * @brief 跨板/上下位机串口多 Topic 透明同步协议（0x5A 0xA5 + topic_id + len + payload + CRC16）。
 */

#ifndef TOPIC_BRIDGE_H
#define TOPIC_BRIDGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"

#define TOPIC_BRIDGE_MAX_PAYLOAD 128u
#define TOPIC_BRIDGE_MAX_ROUTES  16u
#define TOPIC_BRIDGE_MAX_FRAME   (TOPIC_BRIDGE_MAX_PAYLOAD + 7u)

typedef bsp_status_t (*topic_bridge_tx_fn_t)(const uint8_t *data, uint16_t len, void *ctx);
typedef void (*topic_bridge_rx_cb_t)(uint16_t topic_id, const uint8_t *payload,
                                     uint8_t len, void *ctx);

typedef struct
{
    uint16_t topic_id;
    topic_bridge_rx_cb_t cb;
    void *ctx;
} topic_bridge_route_t;

typedef struct
{
    topic_bridge_tx_fn_t tx_fn;
    void *tx_ctx;
    bsp_uart_dev_t *uart;
    bsp_uart_tx_mode_t uart_tx_mode;
    topic_bridge_route_t routes[TOPIC_BRIDGE_MAX_ROUTES];
    uint8_t route_count;
    uint8_t rx_buf[TOPIC_BRIDGE_MAX_FRAME];
    uint16_t rx_len;
    uint32_t tx_frames;
    uint32_t rx_frames;
    uint32_t rx_errors;
    bool initialized;
} topic_bridge_t;

bool topic_bridge_init(topic_bridge_t *br, topic_bridge_tx_fn_t tx_fn, void *tx_ctx);

/* 便捷直连 bsp_uart（打开串口自动收发跨板 Topic 帧）。 */
bsp_status_t topic_bridge_init_uart(topic_bridge_t *br, bsp_uart_port_t port,
                                    uint32_t baudrate, bsp_uart_tx_mode_t tx_mode);
bool topic_bridge_subscribe(topic_bridge_t *br, uint16_t topic_id,
                            topic_bridge_rx_cb_t cb, void *ctx);

/* 打包并经底层字节流发送一条 Topic 消息。 */
bsp_status_t topic_bridge_publish(topic_bridge_t *br, uint16_t topic_id,
                                  const void *payload, uint8_t len);

/* 流式喂入远端字节流并自动路由分发至已订阅回调，返回本次解包成功帧数。 */
uint16_t topic_bridge_feed(topic_bridge_t *br, const uint8_t *data, size_t len);

#endif
