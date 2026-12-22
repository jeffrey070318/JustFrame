/**
 * @file serialplot.c
 * @brief SerialPlot 上位机二进制波形打包与发送实现。
 */

#include "serialplot.h"
#include <string.h>

uint16_t serialplot_pack_float(const float *channels, uint8_t ch_count,
                               uint8_t *out_buf, size_t out_cap)
{
    if (channels == NULL || out_buf == NULL || ch_count == 0u || ch_count > SERIALPLOT_MAX_CHANNELS)
        return 0u;

    const uint16_t total = (uint16_t)(1u + (uint16_t)ch_count * 4u);
    if (out_cap < total)
        return 0u;

    out_buf[0] = SERIALPLOT_FRAME_HEADER;
    memcpy(&out_buf[1], channels, (size_t)ch_count * 4u);
    return total;
}

bsp_status_t serialplot_send_float_uart(bsp_uart_dev_t *uart, const float *channels,
                                        uint8_t ch_count, bsp_uart_tx_mode_t mode)
{
    if (uart == NULL)
        return BSP_ERR_INVALID_ARG;
    if (mode != BSP_UART_TX_BLOCKING && !bsp_uart_is_tx_ready(uart))
        return BSP_ERR_BUSY;

    /* 32B 对齐静态发送缓冲，避免异步 IT/DMA 模式下栈帧销毁及 H7 D-Cache 缓存行串扰。 */
    static uint8_t s_tx_buf[(1u + SERIALPLOT_MAX_CHANNELS * 4u + 31u) & ~31u]
        __attribute__((aligned(32)));
    const uint16_t len = serialplot_pack_float(channels, ch_count, s_tx_buf, sizeof(s_tx_buf));
    if (len == 0u)
        return BSP_ERR_INVALID_ARG;
    return bsp_uart_send(uart, s_tx_buf, len, mode);
}
