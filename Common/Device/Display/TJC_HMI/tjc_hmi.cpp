/**
 * @file tjc_hmi.cpp
 * @brief 淘晶驰串口屏指令发送与 0x65 触摸事件流式解包实现。
 */

#include "tjc_hmi.hpp"
#include <cstdio>
#include <cstring>

namespace jf {

void TjcHmi::Init(bsp_uart_dev_t *uart, TjcTouchCb touch_cb, void *ctx) noexcept {
    *this = TjcHmi{};
    uart_ = uart;
    touch_cb_ = touch_cb;
    ctx_ = ctx;
}

uint16_t TjcHmi::PackCmd(const char *cmd, uint8_t *out_buf, std::size_t out_cap) noexcept {
    if (cmd == nullptr || out_buf == nullptr) {
        return 0u;
    }
    const std::size_t n = std::strlen(cmd);
    if (out_cap < (n + 3u)) {
        return 0u;
    }
    std::memcpy(out_buf, cmd, n);
    out_buf[n] = 0xFFu;
    out_buf[n + 1u] = 0xFFu;
    out_buf[n + 2u] = 0xFFu;
    return static_cast<uint16_t>(n + 3u);
}

bsp_status_t TjcHmi::SendCmd(const char *cmd) noexcept {
    if (uart_ == nullptr || cmd == nullptr) {
        return BSP_ERR_INVALID_ARG;
    }
    uint8_t buf[128];
    const uint16_t len = PackCmd(cmd, buf, sizeof(buf));
    if (len == 0u) {
        return BSP_ERR_NO_MEM;
    }
    return bsp_uart_send(uart_, buf, len, BSP_UART_TX_BLOCKING);
}

bsp_status_t TjcHmi::SetText(const char *obj_name, const char *text) noexcept {
    if (obj_name == nullptr || text == nullptr) {
        return BSP_ERR_INVALID_ARG;
    }
    char cmd[120];
    (void)std::snprintf(cmd, sizeof(cmd), "%s.txt=\"%s\"", obj_name, text);
    return SendCmd(cmd);
}

bsp_status_t TjcHmi::SetVal(const char *obj_name, int32_t val) noexcept {
    if (obj_name == nullptr) {
        return BSP_ERR_INVALID_ARG;
    }
    char cmd[64];
    (void)std::snprintf(cmd, sizeof(cmd), "%s.val=%ld", obj_name, static_cast<long>(val));
    return SendCmd(cmd);
}

bsp_status_t TjcHmi::AddWave(uint8_t comp_id, uint8_t ch, uint8_t val) noexcept {
    char cmd[48];
    (void)std::snprintf(cmd, sizeof(cmd), "add %u,%u,%u",
                        static_cast<unsigned>(comp_id),
                        static_cast<unsigned>(ch),
                        static_cast<unsigned>(val));
    return SendCmd(cmd);
}

uint16_t TjcHmi::FeedBytes(const uint8_t *data, std::size_t len) noexcept {
    if (data == nullptr || len == 0u) {
        return 0u;
    }

    uint16_t events = 0u;
    for (std::size_t i = 0u; i < len; ++i) {
        if (rx_len_ == 0u && data[i] != 0x65u) {
            continue;
        }
        rx_buf_[rx_len_++] = data[i];
        if (rx_len_ < 7u) {
            continue;
        }

        if (rx_buf_[0] == 0x65u &&
            rx_buf_[4] == 0xFFu && rx_buf_[5] == 0xFFu && rx_buf_[6] == 0xFFu) {
            const TjcTouchEvent evt{rx_buf_[1], rx_buf_[2], rx_buf_[3]};
            touch_count_ += 1u;
            events += 1u;
            if (touch_cb_ != nullptr) {
                touch_cb_(evt, ctx_);
            }
            rx_len_ = 0u;
            continue;
        }

        uint8_t shift = 1u;
        while (shift < 7u && rx_buf_[shift] != 0x65u) {
            shift += 1u;
        }
        const uint8_t rem = static_cast<uint8_t>(7u - shift);
        if (rem > 0u) {
            std::memmove(rx_buf_, &rx_buf_[shift], rem);
        }
        rx_len_ = rem;
    }
    return events;
}

} // namespace jf
