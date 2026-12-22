/**
 * @file vofa.h
 * @brief VOFA+ 上位机波形协议打包与发送工具（JustFloat 二进制帧与 FireWater 文本帧）。
 */

#ifndef VOFA_H
#define VOFA_H

#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VOFA_MAX_CHANNELS 20u

/* 纯编码函数：将 ch_count 路 float 打包为 JustFloat 帧（4*ch_count + 4 字节尾），返回写入字节数。 */
uint16_t vofa_pack_justfloat(const float *channels, uint8_t ch_count,
                             uint8_t *out_buf, size_t out_cap);

/* 纯编码函数：将 ch_count 路 float 格式化为 FireWater 文本行（"v0,v1,...\n"），返回字节数。 */
uint16_t vofa_pack_firewater(const float *channels, uint8_t ch_count,
                             char *out_buf, size_t out_cap);

/* 通过已打开的 bsp_uart 发送 JustFloat 帧。 */
bsp_status_t vofa_send_justfloat_uart(bsp_uart_dev_t *uart, const float *channels,
                                      uint8_t ch_count, bsp_uart_tx_mode_t mode);


#ifdef __cplusplus
}
#endif

#endif
