/**
 * @file vofa.hpp
 * @brief VOFA+ 上位机波形协议打包与串口发送工具（JustFloat 二进制帧与 FireWater 文本帧）。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include "bsp_status.h"
#include "bsp_uart.h"

namespace jf {

inline constexpr uint8_t kVofaMaxChannels = 20u;

class Vofa {
public:
    /* 将 ch_count 路 float 打包为 JustFloat 帧（4 * ch_count + 4 字节尾），返回写入字节数。 */
    static uint16_t PackJustFloat(const float *channels, uint8_t ch_count,
                                  uint8_t *out_buf, std::size_t out_cap) noexcept;

    /* 将 ch_count 路 float 格式化为 FireWater 文本行（"v0,v1,...\n"），返回字节数。 */
    static uint16_t PackFireWater(const float *channels, uint8_t ch_count,
                                  char *out_buf, std::size_t out_cap) noexcept;

    /* 通过已打开的 bsp_uart 发送 JustFloat 帧。 */
    static bsp_status_t SendJustFloatUart(bsp_uart_dev_t *uart, const float *channels,
                                          uint8_t ch_count,
                                          bsp_uart_tx_mode_t mode = BSP_UART_TX_DMA) noexcept;

    template <std::size_t N>
    static bsp_status_t SendJustFloat(bsp_uart_dev_t *uart, const std::array<float, N> &ch,
                                      bsp_uart_tx_mode_t mode = BSP_UART_TX_DMA) noexcept {
        static_assert(N >= 1u && N <= kVofaMaxChannels, "VOFA 通道数越界");
        return SendJustFloatUart(uart, ch.data(), static_cast<uint8_t>(N), mode);
    }
};

} // namespace jf
