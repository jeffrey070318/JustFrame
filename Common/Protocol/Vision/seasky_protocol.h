/**
 * @file seasky_protocol.h
 * @brief Seasky 视觉上位机变长浮点帧协议（0xA5 + 2B长度 + CRC8 + 2B标志 + N*float + CRC16）。
 */

#ifndef SEASKY_PROTOCOL_H
#define SEASKY_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SEASKY_SOF        0xA5u
#define SEASKY_MAX_FLOATS 16u

typedef struct
{
    uint16_t flag_id;
    uint8_t float_count;
    float data[SEASKY_MAX_FLOATS];
} seasky_frame_t;

/* 打包变长浮点帧，返回总字节数（4B头 + 2B标志 + 4*count + 2B CRC16），失败返回 0。 */
uint16_t seasky_pack(uint16_t flag_id, const float *values, uint8_t count,
                     uint8_t *out_buf, size_t out_cap);

/* 校验并解包完整单帧，成功返回 true。 */
bool seasky_unpack(const uint8_t *frame, size_t len, seasky_frame_t *out);


#ifdef __cplusplus
}
#endif

#endif
