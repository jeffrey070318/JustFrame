/**
 * @file master_protocol.c
 * @brief 上位机视觉定长二进制流式协议实现。
 */

#include "master_protocol.h"
#include "crc.h"
#include <string.h>

void master_parser_init(master_parser_t *p)
{
    if (p != NULL)
        memset(p, 0, sizeof(*p));
}

uint16_t master_proto_pack(uint8_t cmd_id, const uint8_t *payload, uint8_t payload_len,
                           uint8_t *out_buf, size_t out_cap)
{
    if (out_buf == NULL || payload_len > MASTER_PROTO_MAX_PAYLOAD ||
        (payload_len > 0u && payload == NULL))
        return 0u;

    const uint16_t total = (uint16_t)(6u + payload_len);
    if (out_cap < total)
        return 0u;

    out_buf[0] = MASTER_PROTO_SOF_0;
    out_buf[1] = MASTER_PROTO_SOF_1;
    out_buf[2] = cmd_id;
    out_buf[3] = payload_len;
    if (payload_len > 0u)
        memcpy(&out_buf[4], payload, payload_len);

    const uint16_t crc = crc16_mcrf4xx(out_buf, (size_t)(4u + payload_len));
    out_buf[4u + payload_len] = (uint8_t)(crc & 0xFFu);
    out_buf[5u + payload_len] = (uint8_t)(crc >> 8);
    return total;
}

bool master_parser_feed_byte(master_parser_t *p, uint8_t byte, master_frame_t *out_frame)
{
    if (p == NULL || out_frame == NULL)
        return false;

    if (p->len == 0u)
    {
        if (byte == MASTER_PROTO_SOF_0)
            p->buf[p->len++] = byte;
        return false;
    }

    if (p->len == 1u)
    {
        if (byte == MASTER_PROTO_SOF_1)
            p->buf[p->len++] = byte;
        else if (byte != MASTER_PROTO_SOF_0)
            p->len = 0u;
        return false;
    }

    if (p->len >= MASTER_PROTO_MAX_FRAME)
        p->len = 0u;

    p->buf[p->len++] = byte;
    if (p->len < 4u)
        return false;

    const uint8_t payload_len = p->buf[3];
    if (payload_len > MASTER_PROTO_MAX_PAYLOAD)
    {
        p->len = 0u;
        p->crc_err_count += 1u;
        return false;
    }

    const uint16_t total = (uint16_t)(6u + payload_len);
    if (p->len < total)
        return false;

    const uint16_t rx_crc = (uint16_t)p->buf[4u + payload_len] |
                            ((uint16_t)p->buf[5u + payload_len] << 8);
    const uint16_t calc = crc16_mcrf4xx(p->buf, (size_t)(4u + payload_len));
    p->len = 0u;

    if (rx_crc != calc)
    {
        p->crc_err_count += 1u;
        return false;
    }

    out_frame->cmd_id = p->buf[2];
    out_frame->payload_len = payload_len;
    if (payload_len > 0u)
        memcpy(out_frame->payload, &p->buf[4], payload_len);
    p->ok_count += 1u;
    return true;
}
