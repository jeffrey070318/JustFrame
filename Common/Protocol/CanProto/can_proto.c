/**
 * @file can_proto.c
 * @brief 跨板经典 CAN 多帧分片重组协议实现。
 *
 * 帧布局：
 * - 首帧（idx = 0）：[ (gen<<4)|0, payload_len, crc8, data[0..4] ]
 * - 续帧（idx >= 1）：[ (gen<<4)|idx, data[k..k+6] ]
 */

#include "can_proto.h"
#include "crc.h"
#include <string.h>

static void can_proto_can_rx_cb(const bsp_can_frame_t *frame, void *ctx)
{
    can_proto_t *proto = (can_proto_t *)ctx;
    if (proto == NULL || frame == NULL || frame->data == NULL)
        return;

    if (can_proto_feed_frame(proto, frame->data, frame->len) && proto->daemon != NULL)
        daemon_feed(proto->daemon);
}

bsp_status_t can_proto_init(can_proto_t *proto, const can_proto_cfg_t *cfg)
{
    if (proto == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(proto, 0, sizeof(*proto));
    proto->cfg = *cfg;

    if (cfg->daemon_timeout_ms > 0u)
    {
        const daemon_cfg_t dcfg = {
            .timeout_ms = cfg->daemon_timeout_ms,
            .init_grace_ms = 0u,
            .group = cfg->daemon_group,
            .repeat_offline_cb = false,
            .offline_cb = NULL,
            .ctx = NULL,
        };
        proto->daemon = daemon_register(&dcfg);
        if (proto->daemon == NULL)
            return BSP_ERR_NO_MEM;
    }

    const bsp_can_dev_cfg_t ccfg = {
        .bus = cfg->bus,
        .tx_id = cfg->tx_id,
        .rx_id = cfg->rx_id,
        .rx_mask = (cfg->rx_id != 0u) ? 0x7FFu : 0u,
        .is_ext = false,
        .is_fd = false,
        .rx_cb = can_proto_can_rx_cb,
        .ctx = proto,
    };
    proto->can_dev = bsp_can_register(&ccfg);
    if (proto->can_dev == NULL)
        return BSP_ERR_IO;

    proto->initialized = true;
    return BSP_OK;
}

bsp_status_t can_proto_send(can_proto_t *proto, const uint8_t *payload, uint8_t len)
{
    if (proto == NULL || !proto->initialized || payload == NULL ||
        len == 0u || len > CAN_PROTO_MAX_PAYLOAD)
        return BSP_ERR_INVALID_ARG;

    const uint8_t gen = (uint8_t)(proto->tx_gen & 0x0Fu);
    proto->tx_gen = (uint8_t)((proto->tx_gen + 1u) & 0x0Fu);
    const uint8_t crc = crc8_dji(payload, len);

    /* 发送首帧：3B 帧头 + 最多 5B 载荷。 */
    uint8_t frame[8] = {0};
    const uint8_t first_n = (len < 5u) ? len : 5u;
    frame[0] = (uint8_t)(gen << 4);
    frame[1] = len;
    frame[2] = crc;
    memcpy(&frame[3], payload, first_n);
    bsp_status_t st = bsp_can_send(proto->can_dev, frame, (uint8_t)(3u + first_n), 0u);
    if (st != BSP_OK)
        return st;

    uint8_t offset = first_n;
    uint8_t idx = 1u;
    while (offset < len)
    {
        const uint8_t rem = (uint8_t)(len - offset);
        const uint8_t chunk = (rem < 7u) ? rem : 7u;
        frame[0] = (uint8_t)((gen << 4) | (idx & 0x0Fu));
        memcpy(&frame[1], payload + offset, chunk);
        st = bsp_can_send(proto->can_dev, frame, (uint8_t)(1u + chunk), 0u);
        if (st != BSP_OK)
            return st;
        offset = (uint8_t)(offset + chunk);
        idx += 1u;
    }

    return BSP_OK;
}

bool can_proto_feed_frame(can_proto_t *proto, const uint8_t *data, uint8_t len)
{
    if (proto == NULL || data == NULL || len == 0u || len > 8u)
        return false;

    const uint8_t gen = (uint8_t)(data[0] >> 4);
    const uint8_t idx = (uint8_t)(data[0] & 0x0Fu);

    if (idx == 0u)
    {
        if (len < 4u)
        {
            proto->rx_active = false;
            proto->rx_err_count += 1u;
            return false;
        }
        const uint8_t total_len = data[1];
        if (total_len == 0u || total_len > CAN_PROTO_MAX_PAYLOAD)
        {
            proto->rx_active = false;
            proto->rx_err_count += 1u;
            return false;
        }
        const uint8_t chunk = (uint8_t)(len - 3u);
        const uint8_t copy_n = (chunk < total_len) ? chunk : total_len;
        proto->rx_gen = gen;
        proto->rx_expected_len = total_len;
        proto->rx_expected_crc = data[2];
        memcpy(proto->rx_buf, &data[3], copy_n);
        proto->rx_offset = copy_n;
        proto->rx_next_idx = 1u;
        proto->rx_active = true;
    }
    else
    {
        if (!proto->rx_active || gen != proto->rx_gen || idx != proto->rx_next_idx || len < 2u)
        {
            proto->rx_active = false;
            proto->rx_err_count += 1u;
            return false;
        }
        const uint8_t rem = (uint8_t)(proto->rx_expected_len - proto->rx_offset);
        const uint8_t chunk = (uint8_t)(len - 1u);
        const uint8_t copy_n = (chunk < rem) ? chunk : rem;
        memcpy(proto->rx_buf + proto->rx_offset, &data[1], copy_n);
        proto->rx_offset = (uint8_t)(proto->rx_offset + copy_n);
        proto->rx_next_idx += 1u;
    }

    if (proto->rx_offset < proto->rx_expected_len)
        return false;

    proto->rx_active = false;
    if (crc8_dji(proto->rx_buf, proto->rx_expected_len) != proto->rx_expected_crc)
    {
        proto->rx_err_count += 1u;
        return false;
    }

    memcpy(proto->latest_buf, proto->rx_buf, proto->rx_expected_len);
    proto->latest_len = proto->rx_expected_len;
    proto->rx_ok_count += 1u;

    if (proto->cfg.rx_cb != NULL)
        proto->cfg.rx_cb(proto->latest_buf, proto->latest_len, proto->cfg.ctx);
    return true;
}

uint8_t can_proto_read_latest(const can_proto_t *proto, uint8_t *out, uint8_t cap)
{
    if (proto == NULL || out == NULL || proto->latest_len == 0u)
        return 0u;
    const uint8_t n = (proto->latest_len < cap) ? proto->latest_len : cap;
    memcpy(out, proto->latest_buf, n);
    return n;
}

bool can_proto_is_online(const can_proto_t *proto)
{
    if (proto == NULL || !proto->initialized)
        return false;
    return (proto->daemon != NULL) ? daemon_is_online(proto->daemon) : (proto->rx_ok_count > 0u);
}

void can_proto_pack_fast7(const uint8_t payload7[7], uint8_t out_frame8[8])
{
    if (payload7 == NULL || out_frame8 == NULL)
        return;
    memcpy(out_frame8, payload7, 7u);
    out_frame8[7] = crc8_dji(payload7, 7u);
}

bool can_proto_unpack_fast7(const uint8_t frame8[8], uint8_t out_payload7[7])
{
    if (frame8 == NULL || out_payload7 == NULL)
        return false;
    if (crc8_dji(frame8, 7u) != frame8[7])
        return false;
    memcpy(out_payload7, frame8, 7u);
    return true;
}
