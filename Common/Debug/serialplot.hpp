/**
 * @file serialplot.hpp
 * @brief SerialPlot 上位机二进制波形打包与串口发送工具（0xAB 帧头 + 多通道 float）。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include "bsp_status.h"
#include "bsp_uart.h"

namespace jf {

inline constexpr uint8_t kSerialPlotFrameHeader = 0xABu;
inline constexpr uint8_t kSerialPlotMaxChannels = 16u;

class SerialPlot {
public:
    static uint16_t PackFloat(const float *channels, uint8_t ch_count,
                              uint8_t *out_buf, std::size_t out_cap) noexcept;

    static bsp_status_t SendFloatUart(bsp_uart_dev_t *uart, const float *channels,
                                      uint8_t ch_count,
                                      bsp_uart_tx_mode_t mode = BSP_UART_TX_DMA) noexcept;

    template <std::size_t N>
    static bsp_status_t SendFloat(bsp_uart_dev_t *uart, const std::array<float, N> &ch,
                                  bsp_uart_tx_mode_t mode = BSP_UART_TX_DMA) noexcept {
        static_assert(N >= 1u && N <= kSerialPlotMaxChannels, "SerialPlot 通道数越界");
        return SendFloatUart(uart, ch.data(), static_cast<uint8_t>(N), mode);
    }
};

} // namespace jf
