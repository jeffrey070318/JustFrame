/**
 * @file serialplot.cpp
 * @brief SerialPlot 上位机二进制波形打包与发送实现。
 */

#include "serialplot.hpp"
#include <cstring>

namespace jf {

uint16_t SerialPlot::PackFloat(const float *channels, uint8_t ch_count,
                               uint8_t *out_buf, std::size_t out_cap) noexcept {
    if (channels == nullptr || out_buf == nullptr || ch_count == 0u ||
        ch_count > kSerialPlotMaxChannels) {
        return 0u;
    }

    const uint16_t total = static_cast<uint16_t>(1u + static_cast<uint16_t>(ch_count) * 4u);
    if (out_cap < total) {
        return 0u;
    }

    out_buf[0] = kSerialPlotFrameHeader;
    std::memcpy(&out_buf[1], channels, static_cast<std::size_t>(ch_count) * 4u);
    return total;
}

bsp_status_t SerialPlot::SendFloatUart(bsp_uart_dev_t *uart, const float *channels,
                                       uint8_t ch_count, bsp_uart_tx_mode_t mode) noexcept {
    if (uart == nullptr) {
        return BSP_ERR_INVALID_ARG;
    }
    if (mode != BSP_UART_TX_BLOCKING && !bsp_uart_is_tx_ready(uart)) {
        return BSP_ERR_BUSY;
    }

    /* 32B 对齐静态发送缓冲，避免异步 IT/DMA 模式下栈帧销毁及 H7 D-Cache 缓存行串扰。 */
    alignas(32) static uint8_t s_tx_buf[(1u + kSerialPlotMaxChannels * 4u + 31u) & ~31u];
    const uint16_t len = PackFloat(channels, ch_count, s_tx_buf, sizeof(s_tx_buf));
    if (len == 0u) {
        return BSP_ERR_INVALID_ARG;
    }
    return bsp_uart_send(uart, s_tx_buf, len, mode);
}

} // namespace jf
