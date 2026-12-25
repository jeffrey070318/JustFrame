/**
 * @file hc05.cpp
 * @brief HC05 蓝牙串口定界透传驱动实现。
 */

#include "hc05.hpp"
#include <cstring>
#include "bsp_dwt.h"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define JF_HC05_LOCK()   taskENTER_CRITICAL()
#define JF_HC05_UNLOCK() taskEXIT_CRITICAL()
#else
#define JF_HC05_LOCK()   ((void)0)
#define JF_HC05_UNLOCK() ((void)0)
#endif

namespace jf {

uint16_t Hc05::PackFrame(const uint8_t *payload, uint8_t payload_len,
                         uint8_t *out_frame, std::size_t out_cap) noexcept {
    const std::size_t total = static_cast<std::size_t>(payload_len) + kHc05FrameOverhead;
    if (payload == nullptr || out_frame == nullptr || payload_len == 0u ||
        payload_len > kHc05MaxPayloadLen || out_cap < total) {
        return 0u;
    }

    out_frame[0] = kHc05FrameHead;
    std::memcpy(&out_frame[1], payload, payload_len);
    out_frame[payload_len + 1u] = kHc05FrameEnd;
    return static_cast<uint16_t>(total);
}

bool Hc05::ParseFrame(const uint8_t *raw, uint16_t len,
                      uint8_t expected_payload_len, uint8_t *out_payload) noexcept {
    if (raw == nullptr || out_payload == nullptr || expected_payload_len == 0u ||
        expected_payload_len > kHc05MaxPayloadLen) {
        return false;
    }

    const uint16_t expected_len = static_cast<uint16_t>(expected_payload_len + kHc05FrameOverhead);
    if (len != expected_len || raw[0] != kHc05FrameHead || raw[expected_len - 1u] != kHc05FrameEnd) {
        return false;
    }

    std::memcpy(out_payload, &raw[1], expected_payload_len);
    return true;
}

/* 串口 DMA/IDLE 中断上下文：仅做定长帧校验与状态写入，禁止阻塞。 */
void Hc05::UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept {
    if (ctx == nullptr) {
        return;
    }
    static_cast<Hc05 *>(ctx)->OnUartRx(data, len);
}

void Hc05::OnUartRx(const uint8_t *data, uint16_t len) noexcept {
    if (data == nullptr) {
        return;
    }

    uint8_t parsed[kHc05MaxPayloadLen];
    if (!ParseFrame(data, len, cfg_.payload_len, parsed)) {
        return;
    }

    std::memcpy(state_.recv_data, parsed, cfg_.payload_len);
    state_.payload_len = cfg_.payload_len;
    state_.rx_count++;
    state_.last_rx_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    state_.valid = true;

    if (daemon_.Valid()) {
        daemon_.Feed();
    }
}

bsp_status_t Hc05::Init(const Hc05Config &cfg) noexcept {
    if (cfg.payload_len > kHc05MaxPayloadLen) {
        return BSP_ERR_INVALID_ARG;
    }

    *this = Hc05{};
    cfg_ = cfg;
    if (cfg_.payload_len == 0u) {
        cfg_.payload_len = kHc05DefaultPayloadLen;
    }

    if (cfg_.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg_.daemon_timeout_ms;
        dcfg.group = cfg_.daemon_group;
        if (!daemon_.Register(dcfg)) {
            return BSP_ERR_NO_MEM;
        }
    }

    const uint16_t frame_len = static_cast<uint16_t>(cfg_.payload_len + kHc05FrameOverhead);
    bsp_uart_cfg_t ucfg{};
    ucfg.port = cfg_.port;
    ucfg.baudrate = cfg_.baudrate;
    ucfg.data_bits = 8u;
    ucfg.parity = BSP_UART_PARITY_NONE;
    ucfg.stop_bits = BSP_UART_STOPBITS_1;
    ucfg.rx_buf = nullptr;
    ucfg.rx_buf_size = frame_len;
    ucfg.rx_cb = &Hc05::UartRxThunk;
    ucfg.ctx = this;

    uart_ = bsp_uart_open(&ucfg);
    if (uart_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t Hc05::Send(const uint8_t *data, uint8_t len) noexcept {
    if (!initialized_) {
        return BSP_ERR_NOT_READY;
    }
    if (data == nullptr || len == 0u || len > cfg_.payload_len) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.tx_mode != BSP_UART_TX_BLOCKING && !bsp_uart_is_tx_ready(uart_)) {
        return BSP_ERR_BUSY;
    }

    const uint16_t frame_len = PackFrame(data, len, tx_buf_, sizeof(tx_buf_));
    if (frame_len == 0u) {
        return BSP_ERR_INVALID_ARG;
    }

    return bsp_uart_send(uart_, tx_buf_, frame_len, cfg_.tx_mode);
}

Hc05State Hc05::State() const noexcept {
    Hc05State out{};
    JF_HC05_LOCK();
    out = state_;
    JF_HC05_UNLOCK();
    out.online = daemon_.Valid() ? daemon_.IsOnline() : out.valid;
    return out;
}

bool Hc05::IsOnline() const noexcept {
    return daemon_.Valid() ? daemon_.IsOnline() : state_.valid;
}

} // namespace jf
