/**
 * @file vofa.cpp
 * @brief VOFA+ JustFloat / FireWater 协议打包与串口发送实现。
 */

#include "vofa.hpp"
#include <cstdio>
#include <cstring>

namespace jf {

namespace {
constexpr uint8_t kJustFloatTail[4] = {0x00u, 0x00u, 0x80u, 0x7Fu};
} // namespace

uint16_t Vofa::PackJustFloat(const float *channels, uint8_t ch_count,
                             uint8_t *out_buf, std::size_t out_cap) noexcept {
    if (channels == nullptr || out_buf == nullptr || ch_count == 0u ||
        ch_count > kVofaMaxChannels) {
        return 0u;
    }

    const std::size_t data_bytes = static_cast<std::size_t>(ch_count) * sizeof(float);
    const std::size_t total = data_bytes + sizeof(kJustFloatTail);
    if (out_cap < total) {
        return 0u;
    }

    std::memcpy(out_buf, channels, data_bytes);
    std::memcpy(out_buf + data_bytes, kJustFloatTail, sizeof(kJustFloatTail));
    return static_cast<uint16_t>(total);
}

uint16_t Vofa::PackFireWater(const float *channels, uint8_t ch_count,
                             char *out_buf, std::size_t out_cap) noexcept {
    if (channels == nullptr || out_buf == nullptr || ch_count == 0u ||
        ch_count > kVofaMaxChannels || out_cap < 4u) {
        return 0u;
    }

    std::size_t pos = 0u;
    for (uint8_t i = 0u; i < ch_count; ++i) {
        const int n = std::snprintf(out_buf + pos, out_cap - pos,
                                    (i + 1u < ch_count) ? "%.4f," : "%.4f\n",
                                    static_cast<double>(channels[i]));
        if (n <= 0 || static_cast<std::size_t>(n) >= out_cap - pos) {
            return 0u;
        }
        pos += static_cast<std::size_t>(n);
    }
    return static_cast<uint16_t>(pos);
}

bsp_status_t Vofa::SendJustFloatUart(bsp_uart_dev_t *uart, const float *channels,
                                     uint8_t ch_count, bsp_uart_tx_mode_t mode) noexcept {
    if (uart == nullptr) {
        return BSP_ERR_INVALID_ARG;
    }
    if (mode != BSP_UART_TX_BLOCKING && !bsp_uart_is_tx_ready(uart)) {
        return BSP_ERR_BUSY;
    }

    /* 32B 对齐静态发送缓冲，避免异步 IT/DMA 模式下栈帧销毁及 H7 D-Cache 缓存行串扰。 */
    alignas(32) static uint8_t s_tx_buf[((kVofaMaxChannels * 4u + 4u) + 31u) & ~31u];
    const uint16_t len = PackJustFloat(channels, ch_count, s_tx_buf, sizeof(s_tx_buf));
    if (len == 0u) {
        return BSP_ERR_INVALID_ARG;
    }

    return bsp_uart_send(uart, s_tx_buf, len, mode);
}

} // namespace jf
