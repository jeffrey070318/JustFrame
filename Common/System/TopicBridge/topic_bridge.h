/**
 * @file topic_bridge.h
 * @brief 跨板/上下位机串口多 Topic 透明同步协议（支持 32B 对齐发送缓冲、本机 TopicBus 双向桥接与 ISR-任务解耦轮询）。
 */

#ifndef TOPIC_BRIDGE_H
#define TOPIC_BRIDGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.h"
#include "ring_buffer.h"
#include "topic_bus.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TOPIC_BRIDGE_MAX_PAYLOAD   128u
#define TOPIC_BRIDGE_MAX_ROUTES    16u
#define TOPIC_BRIDGE_MAX_TX_BINDS  16u
#define TOPIC_BRIDGE_MAX_FRAME     (TOPIC_BRIDGE_MAX_PAYLOAD + 7u)
#define TOPIC_BRIDGE_RX_RING_CAP   512u

typedef bsp_status_t (*topic_bridge_tx_fn_t)(const uint8_t *data, uint16_t len, void *ctx);
typedef void (*topic_bridge_rx_cb_t)(uint16_t topic_id, const uint8_t *payload,
                                     uint8_t len, void *ctx);

typedef struct
{
    uint16_t topic_id;
    topic_bridge_rx_cb_t cb;
    void *ctx;
    topic_pub_t *bus_pub;
    uint8_t expected_len;
} topic_bridge_route_t;

typedef struct
{
    uint16_t wire_topic_id;
    topic_sub_t *bus_sub;
    uint8_t payload_len;
} topic_bridge_tx_bind_t;

typedef struct
{
    topic_bridge_tx_fn_t tx_fn;
    void *tx_ctx;
    bsp_uart_dev_t *uart;
    bsp_uart_tx_mode_t uart_tx_mode;
    daemon_dev_t *daemon;
    topic_bridge_route_t routes[TOPIC_BRIDGE_MAX_ROUTES];
    uint8_t route_count;
    topic_bridge_tx_bind_t tx_binds[TOPIC_BRIDGE_MAX_TX_BINDS];
    uint8_t tx_bind_count;
    /* 实例内 32B 对齐发送缓冲，避免异步 DMA/IT 传栈数组产生悬空指针与 Cache 行串扰。 */
    uint8_t tx_frame[(TOPIC_BRIDGE_MAX_FRAME + 31u) & ~31u] __attribute__((aligned(32)));
    uint8_t rx_buf[TOPIC_BRIDGE_MAX_FRAME];
    uint16_t rx_len;
    ring_buffer_t rx_ring;
    uint8_t rx_ring_storage[TOPIC_BRIDGE_RX_RING_CAP];
    bool async_rx_poll;
    uint32_t tx_frames;
    uint32_t tx_drops;
    uint32_t rx_frames;
    uint32_t rx_errors;
    uint32_t rx_ring_drops;
    bool initialized;
} topic_bridge_t;

bool topic_bridge_init(topic_bridge_t *br, topic_bridge_tx_fn_t tx_fn, void *tx_ctx);

/* 便捷直连 bsp_uart（打开串口自动收发跨板 Topic 帧；默认同步在回调解包，可调用 set_async_rx 改为任务轮询解包）。 */
bsp_status_t topic_bridge_init_uart(topic_bridge_t *br, bsp_uart_port_t port,
                                    uint32_t baudrate, bsp_uart_tx_mode_t tx_mode);

/* 启用/关闭中断到任务的接收环队解耦；开启后 UART ISR 仅写入 rx_ring，任务中调用 topic_bridge_poll_rx() 统一派发。 */
void topic_bridge_set_async_rx(topic_bridge_t *br, bool enable);

/* 绑定可选 Daemon 句柄，每次收到合法跨板帧自动喂狗。 */
void topic_bridge_bind_daemon(topic_bridge_t *br, daemon_dev_t *daemon);

bool topic_bridge_subscribe(topic_bridge_t *br, uint16_t topic_id,
                            topic_bridge_rx_cb_t cb, void *ctx);

/* 透明下行桥接：收到远端 wire_topic_id 且长度匹配 payload_len 时，自动发布到本机 TopicBus 的 local_topic_id。 */
bool topic_bridge_bind_rx_topic(topic_bridge_t *br, uint16_t wire_topic_id,
                                topic_id_t local_topic_id, uint8_t payload_len);

/* 透明上行桥接：订阅本机 TopicBus 的 local_topic_id，调用 topic_bridge_sync_tx() 时有新快照即自动封包外发。 */
bool topic_bridge_bind_tx_topic(topic_bridge_t *br, topic_id_t local_topic_id,
                                uint16_t wire_topic_id, uint8_t payload_len);

/* 打包并经底层字节流发送一条 Topic 消息（使用实例内 32B 对齐缓冲）。 */
bsp_status_t topic_bridge_publish(topic_bridge_t *br, uint16_t topic_id,
                                  const void *payload, uint8_t len);

/* 扫描所有上行绑定主题，将本机 TopicBus 中有新更新的主题自动打包外发，返回本次成功发送帧数。 */
uint16_t topic_bridge_sync_tx(topic_bridge_t *br);

/* 任务上下文消费 rx_ring 中的字节并解包派发，返回本次成功解包帧数。 */
uint16_t topic_bridge_poll_rx(topic_bridge_t *br);

/* 流式喂入远端字节流并自动路由分发至已订阅回调与本机 TopicBus，返回本次解包成功帧数。 */
uint16_t topic_bridge_feed(topic_bridge_t *br, const uint8_t *data, size_t len);


#ifdef __cplusplus
}
#endif

#endif
