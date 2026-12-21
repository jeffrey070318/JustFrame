/**
 * @file seasky_protocol.c
 * @brief Seasky 视觉上位机变长浮点帧编解码实现。
 */

#include "seasky_protocol.h"
#include "crc.h"
#include <string.h>

uint16_t seasky_pack(uint16_t flag_id, const float *values, uint8_t count,
                     uint8_t *out_buf, size_t out_cap)
{
    if (out_buf == NULL || count > SEASKY_MAX_FLOATS || (count > 0u && values == NULL))
        return 0u;

    const uint16_t data_len = (uint16_t)(count * 4u);
    const uint16_t total = (uint16_t)(4u + 2u + data_len + 2u);
    if (out_cap < total)
        return 0u;

    out_buf[0] = SEASKY_SOF;
    out_buf[1] = (uint8_t)(data_len & 0xFFu);
    out_buf[2] = (uint8_t)(data_len >> 8);
    out_buf[3] = crc8_dji(out_buf, 3u);
    out_buf[4] = (uint8_t)(flag_id & 0xFFu);
    out_buf[5] = (uint8_t)(flag_id >> 8);

    if (data_len > 0u)
        memcpy(&out_buf[6], values, data_len);

    const uint16_t crc16 = crc16_mcrf4xx(out_buf, (size_t)(6u + data_len));
    out_buf[6u + data_len] = (uint8_t)(crc16 & 0xFFu);
    out_buf[7u + data_len] = (uint8_t)(crc16 >> 8);
    return total;
}

bool seasky_unpack(const uint8_t *frame, size_t len, seasky_frame_t *out)
{
    if (frame == NULL || out == NULL || len < 8u || frame[0] != SEASKY_SOF)
        return false;

    if (crc8_dji(frame, 3u) != frame[3])
        return false;

    const uint16_t data_len = (uint16_t)frame[1] | ((uint16_t)frame[2] << 8);
    if ((data_len % 4u) != 0u)
        return false;

    const uint8_t count = (uint8_t)(data_len / 4u);
    const size_t total = 8u + (size_t)data_len;
    if (count > SEASKY_MAX_FLOATS || len < total)
        return false;

    const uint16_t rx_crc = (uint16_t)frame[6u + data_len] | ((uint16_t)frame[7u + data_len] << 8);
    if (crc16_mcrf4xx(frame, (size_t)(6u + data_len)) != rx_crc)
        return false;

    out->flag_id = (uint16_t)frame[4] | ((uint16_t)frame[5] << 8);
    out->float_count = count;
    if (data_len > 0u)
        memcpy(out->data, &frame[6], data_len);
    return true;
}
