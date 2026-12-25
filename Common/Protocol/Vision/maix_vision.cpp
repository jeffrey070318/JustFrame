/**
 * @file maix_vision.cpp
 * @brief MaixVision 9 字节定长视觉串口帧流式解析实现。
 */

#include "maix_vision.hpp"
#include <cstring>
#include "bsp_dwt.h"
#include "crc.hpp"

namespace jf {

void MaixVision::Pack(bool target_valid, int16_t x_mm, int16_t err_mm, uint8_t score,
                      uint8_t out_frame[kMaixVisionFrameLen]) noexcept {
    if (out_frame == nullptr) {
        return;
    }
    const uint16_t x_raw = static_cast<uint16_t>(x_mm);
    const uint16_t err_raw = static_cast<uint16_t>(err_mm);
    out_frame[0] = kMaixVisionSof;
    out_frame[1] = target_valid ? 1u : 0u;
    out_frame[2] = static_cast<uint8_t>(x_raw & 0xFFu);
    out_frame[3] = static_cast<uint8_t>(x_raw >> 8);
    out_frame[4] = static_cast<uint8_t>(err_raw & 0xFFu);
    out_frame[5] = static_cast<uint8_t>(err_raw >> 8);
    out_frame[6] = score;
    out_frame[7] = ChecksumSum8(&out_frame[1], 6u);
    out_frame[8] = kMaixVisionEof;
}

uint16_t MaixVision::FeedBytes(const uint8_t *data, std::size_t len, uint32_t now_ms) noexcept {
    if (data == nullptr || len == 0u) {
        return 0u;
    }

    uint16_t ok_frames = 0u;
    for (std::size_t i = 0u; i < len; ++i) {
        if (rx_len_ == 0u && data[i] != kMaixVisionSof) {
            continue;
        }

        rx_buf_[rx_len_++] = data[i];
        if (rx_len_ < kMaixVisionFrameLen) {
            continue;
        }

        if (rx_buf_[0] == kMaixVisionSof && rx_buf_[8] == kMaixVisionEof &&
            ChecksumSum8(&rx_buf_[1], 6u) == rx_buf_[7]) {
            const uint32_t seq = __atomic_load_n(&state_seq_, __ATOMIC_RELAXED);
            __atomic_store_n(&state_seq_, seq + 1u, __ATOMIC_RELEASE);

            state_.target_valid = (rx_buf_[1] != 0u);
            state_.x_mm = static_cast<int16_t>(
                static_cast<uint16_t>(rx_buf_[2]) |
                static_cast<uint16_t>(static_cast<uint16_t>(rx_buf_[3]) << 8));
            state_.err_mm = static_cast<int16_t>(
                static_cast<uint16_t>(rx_buf_[4]) |
                static_cast<uint16_t>(static_cast<uint16_t>(rx_buf_[5]) << 8));
            state_.score = rx_buf_[6];
            state_.rx_count += 1u;
            state_.last_rx_ms = now_ms;

            __atomic_store_n(&state_seq_, seq + 2u, __ATOMIC_RELEASE);
            rx_len_ = 0u;
            ok_frames = static_cast<uint16_t>(ok_frames + 1u);
            continue;
        }

        /* 帧尾或校验不匹配时滑窗重同步至缓冲内下一个 0xAA 帧头。 */
        uint8_t shift = 1u;
        while (shift < kMaixVisionFrameLen && rx_buf_[shift] != kMaixVisionSof) {
            shift = static_cast<uint8_t>(shift + 1u);
        }
        const uint8_t rem = static_cast<uint8_t>(kMaixVisionFrameLen - shift);
        if (rem > 0u) {
            std::memmove(rx_buf_, &rx_buf_[shift], rem);
        }
        rx_len_ = rem;
    }

    return ok_frames;
}

void MaixVision::UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept {
    auto *dev = static_cast<MaixVision *>(ctx);
    if (dev == nullptr || data == nullptr) {
        return;
    }
    const uint32_t now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (dev->FeedBytes(data, len, now_ms) > 0u && dev->daemon_ != nullptr) {
        Daemon::Feed(dev->daemon_);
    }
}

bsp_status_t MaixVision::Init(const MaixVisionConfig &cfg) noexcept {
    cfg_ = cfg;
    uart_ = nullptr;
    daemon_ = nullptr;
    state_ = MaixVisionState{};
    __atomic_store_n(&state_seq_, 0u, __ATOMIC_RELEASE);
    std::memset(rx_buf_, 0, sizeof(rx_buf_));
    rx_len_ = 0u;
    initialized_ = false;

    if (cfg.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg.daemon_timeout_ms;
        dcfg.group = cfg.daemon_group;
        daemon_ = Daemon::RegisterRaw(dcfg);
        if (daemon_ == nullptr) {
            return BSP_ERR_NO_MEM;
        }
    }

    if (static_cast<uint32_t>(cfg.port) != 0u) {
        bsp_uart_cfg_t ucfg{};
        ucfg.port = cfg.port;
        ucfg.baudrate = (cfg.baudrate > 0u) ? cfg.baudrate : 115200u;
        ucfg.data_bits = 8u;
        ucfg.parity = BSP_UART_PARITY_NONE;
        ucfg.stop_bits = BSP_UART_STOPBITS_1;
        ucfg.rx_buf = nullptr;
        ucfg.rx_buf_size = 64u;
        ucfg.rx_cb = UartRxThunk;
        ucfg.ctx = this;

        uart_ = bsp_uart_open(&ucfg);
        if (uart_ == nullptr) {
            return BSP_ERR_IO;
        }
    }

    initialized_ = true;
    return BSP_OK;
}

MaixVisionState MaixVision::State() const noexcept {
    MaixVisionState snap{};
    for (;;) {
        const uint32_t seq1 = __atomic_load_n(&state_seq_, __ATOMIC_ACQUIRE);
        if ((seq1 & 1u) != 0u) {
            continue;
        }
        snap = state_;
        const uint32_t seq2 = __atomic_load_n(&state_seq_, __ATOMIC_ACQUIRE);
        if (seq1 == seq2) {
            break;
        }
    }
    snap.online = (daemon_ != nullptr) ? Daemon::IsOnline(daemon_) : (snap.rx_count > 0u);
    return snap;
}

bool MaixVision::IsOnline() const noexcept {
    if (!initialized_) {
        return false;
    }
    return State().online;
}

} // namespace jf
