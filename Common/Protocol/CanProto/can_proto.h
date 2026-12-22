/**
 * @file can_proto.h
 * @brief 跨板经典 CAN 多帧分片重组通信协议（支持 <= 60B 透明载荷 + CRC8 + Daemon 在线监控）。
 */

#ifndef CAN_PROTO_H
#define CAN_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_PROTO_MAX_PAYLOAD 60u

typedef void (*can_proto_rx_cb_t)(const uint8_t *payload, uint8_t len, void *ctx);

typedef struct
{
    bsp_can_bus_t bus;
    uint32_t tx_id;
    uint32_t rx_id;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
    can_proto_rx_cb_t rx_cb;
    void *ctx;
} can_proto_cfg_t;

typedef struct
{
    can_proto_cfg_t cfg;
    bsp_can_dev_t *can_dev;
    daemon_dev_t *daemon;
    uint8_t tx_gen;
    uint8_t rx_gen;
    uint8_t rx_expected_len;
    uint8_t rx_expected_crc;
    uint8_t rx_offset;
    uint8_t rx_next_idx;
    bool rx_active;
    uint8_t rx_buf[CAN_PROTO_MAX_PAYLOAD];
    uint8_t latest_buf[CAN_PROTO_MAX_PAYLOAD];
    uint8_t latest_len;
    uint32_t rx_ok_count;
    uint32_t rx_err_count;
    bool initialized;
} can_proto_t;

bsp_status_t can_proto_init(can_proto_t *proto, const can_proto_cfg_t *cfg);

/* 将 <= 60B 载荷自动加头/CRC8 并拆分为 8 字节 CAN 帧发出。 */
bsp_status_t can_proto_send(can_proto_t *proto, const uint8_t *payload, uint8_t len);

/* 直接喂入单帧 CAN 数据（支持不依赖硬件直接主机单测）。 */
bool can_proto_feed_frame(can_proto_t *proto, const uint8_t *data, uint8_t len);

/* 读取最近一次完整校验通过的载荷，返回长度（0 表示尚无有效包）。 */
uint8_t can_proto_read_latest(const can_proto_t *proto, uint8_t *out, uint8_t cap);
bool can_proto_is_online(const can_proto_t *proto);

/* 高频 7 字节单帧快捷打包与校验（第 8 字节存放 CRC8/DJI）。 */
void can_proto_pack_fast7(const uint8_t payload7[7], uint8_t out_frame8[8]);
bool can_proto_unpack_fast7(const uint8_t frame8[8], uint8_t out_payload7[7]);


#ifdef __cplusplus
}
#endif

#endif
