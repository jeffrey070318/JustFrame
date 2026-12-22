/**
 * @file master_protocol.h
 * @brief 上位机视觉定长二进制流式协议（0x00A5 帧头 + 小端紧凑载荷 + CRC16/MCRF4XX）。
 */

#ifndef MASTER_PROTOCOL_H
#define MASTER_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MASTER_PROTO_SOF_0      0xA5u
#define MASTER_PROTO_SOF_1      0x00u
#define MASTER_PROTO_MAX_PAYLOAD 96u
#define MASTER_PROTO_MAX_FRAME   (MASTER_PROTO_MAX_PAYLOAD + 6u) /* SOF(2)+CMD(1)+LEN(1)+PAYLOAD+CRC16(2) */

typedef struct
{
    uint8_t cmd_id;
    uint8_t payload_len;
    uint8_t payload[MASTER_PROTO_MAX_PAYLOAD];
} master_frame_t;

typedef struct
{
    uint8_t buf[MASTER_PROTO_MAX_FRAME];
    uint16_t len;
    uint32_t ok_count;
    uint32_t crc_err_count;
} master_parser_t;

void master_parser_init(master_parser_t *p);

/* 打包标准帧（SOF 0xA5 0x00 + cmd_id + payload_len + payload + CRC16 LE），返回总字节数。 */
uint16_t master_proto_pack(uint8_t cmd_id, const uint8_t *payload, uint8_t payload_len,
                           uint8_t *out_buf, size_t out_cap);

/* 逐字节流式解析；返回 true 时 out_frame 含一帧完整校验通过的数据。 */
bool master_parser_feed_byte(master_parser_t *p, uint8_t byte, master_frame_t *out_frame);


#ifdef __cplusplus
}
#endif

#endif
