/**
 * @file vofa.c
 * @brief VOFA+ JustFloat / FireWater 协议打包与串口发送实现。
 */

#include "vofa.h"
#include <stdio.h>
#include <string.h>

static const uint8_t s_justfloat_tail[4] = {0x00u, 0x00u, 0x80u, 0x7Fu};

uint16_t vofa_pack_justfloat(const float *channels, uint8_t ch_count,
                             uint8_t *out_buf, size_t out_cap)
{
    if (channels == NULL || out_buf == NULL || ch_count == 0u || ch_count > VOFA_MAX_CHANNELS)
        return 0u;

    const size_t data_bytes = (size_t)ch_count * sizeof(float);
    const size_t total = data_bytes + sizeof(s_justfloat_tail);
    if (out_cap < total)
        return 0u;

    memcpy(out_buf, channels, data_bytes);
    memcpy(out_buf + data_bytes, s_justfloat_tail, sizeof(s_justfloat_tail));
    return (uint16_t)total;
}

uint16_t vofa_pack_firewater(const float *channels, uint8_t ch_count,
                             char *out_buf, size_t out_cap)
{
    if (channels == NULL || out_buf == NULL || ch_count == 0u ||
        ch_count > VOFA_MAX_CHANNELS || out_cap < 4u)
        return 0u;

    size_t pos = 0u;
    for (uint8_t i = 0u; i < ch_count; ++i)
    {
        const int n = snprintf(out_buf + pos, out_cap - pos,
                               (i + 1u < ch_count) ? "%.4f," : "%.4f\n",
                               (double)channels[i]);
        if (n <= 0 || (size_t)n >= out_cap - pos)
            return 0u;
        pos += (size_t)n;
    }
    return (uint16_t)pos;
}

bsp_status_t vofa_send_justfloat_uart(bsp_uart_dev_t *uart, const float *channels,
                                      uint8_t ch_count, bsp_uart_tx_mode_t mode)
{
    if (uart == NULL)
        return BSP_ERR_INVALID_ARG;
    if (mode != BSP_UART_TX_BLOCKING && !bsp_uart_is_tx_ready(uart))
        return BSP_ERR_BUSY;

    static uint8_t s_tx_buf[((VOFA_MAX_CHANNELS * 4u + 4u) + 31u) & ~31u]
        __attribute__((aligned(32)));
    const uint16_t len = vofa_pack_justfloat(channels, ch_count, s_tx_buf, sizeof(s_tx_buf));
    if (len == 0u)
        return BSP_ERR_INVALID_ARG;

    return bsp_uart_send(uart, s_tx_buf, len, mode);
}
