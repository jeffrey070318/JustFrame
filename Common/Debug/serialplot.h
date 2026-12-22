/**
 * @file serialplot.h
 * @brief SerialPlot 上位机二进制波形打包与串口发送工具（0xAB 帧头 + 多通道 float）。
 */

#ifndef SERIALPLOT_H
#define SERIALPLOT_H

#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SERIALPLOT_FRAME_HEADER 0xABu
#define SERIALPLOT_MAX_CHANNELS 16u

uint16_t serialplot_pack_float(const float *channels, uint8_t ch_count,
                               uint8_t *out_buf, size_t out_cap);

bsp_status_t serialplot_send_float_uart(bsp_uart_dev_t *uart, const float *channels,
                                        uint8_t ch_count, bsp_uart_tx_mode_t mode);


#ifdef __cplusplus
}
#endif

#endif
