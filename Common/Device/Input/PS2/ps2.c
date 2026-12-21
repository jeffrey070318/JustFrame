/**
 * @file ps2.c
 * @brief PS2 手柄 9 字节响应帧解析实现。
 */

#include "ps2.h"
#include "math_utils.h"
#include <stddef.h>
#include <string.h>

bool ps2_parse_frame(const uint8_t raw[9], ps2_state_t *out)
{
    if (raw == NULL || out == NULL)
        return false;
    if (raw[2] != 0x5Au || (raw[1] != 0x41u && raw[1] != 0x73u))
    {
        out->valid = false;
        return false;
    }

    memset(out, 0, sizeof(*out));
    out->mode = raw[1];
    const uint16_t active_low = (uint16_t)raw[3] | ((uint16_t)raw[4] << 8);
    out->key_mask = (uint16_t)(~active_low);

    if (raw[1] == 0x73u)
    {
        out->rx = math_clamp(((float)raw[5] - 128.0f) / 128.0f, -1.0f, 1.0f);
        out->ry = math_clamp((128.0f - (float)raw[6]) / 128.0f, -1.0f, 1.0f);
        out->lx = math_clamp(((float)raw[7] - 128.0f) / 128.0f, -1.0f, 1.0f);
        out->ly = math_clamp((128.0f - (float)raw[8]) / 128.0f, -1.0f, 1.0f);
    }

    out->valid = true;
    return true;
}
