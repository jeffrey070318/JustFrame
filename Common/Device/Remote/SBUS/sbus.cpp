/**
 * @file sbus.cpp
 * @brief SBUS 25 字节帧纯解码与 bsp_uart 适配实现。
 */

#include "sbus.hpp"

#include <cstring>

#include "bsp_dwt.h"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define SBUS_LOCK()   taskENTER_CRITICAL()
#define SBUS_UNLOCK() taskEXIT_CRITICAL()
#else
#define SBUS_LOCK()   ((void)0)
#define SBUS_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

uint16_t ReadCh11(const uint8_t *raw, uint8_t ch_idx) noexcept
{
    const auto bit_index = static_cast<uint16_t>(static_cast<uint16_t>(ch_idx) * 11u);
    const auto byte_index = static_cast<uint8_t>(1u + (bit_index / 8u));
    const auto bit_offset = static_cast<uint8_t>(bit_index % 8u);

    uint32_t v = (static_cast<uint32_t>(raw[byte_index]) >> bit_offset) |
                 (static_cast<uint32_t>(raw[byte_index + 1u]) << (8u - bit_offset));
    if (bit_offset > 5u)
        v |= static_cast<uint32_t>(raw[byte_index + 2u]) << (16u - bit_offset);

    return static_cast<uint16_t>(v & 0x07FFu);
}

} // namespace

void Sbus::UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept
{
    if (ctx != nullptr)
        static_cast<Sbus *>(ctx)->OnUartRx(data, len);
}

void Sbus::OnUartRx(const uint8_t *data, uint16_t len) noexcept
{
    if (data == nullptr || len == 0u)
        return;

    const auto now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    (void)FeedBytes(data, len, now_ms);
}

uint16_t Sbus::FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms) noexcept
{
    if (data == nullptr || len == 0u)
        return 0u;

    /* SBUS 帧宽约 3 ms、周期 7~14 ms；超过 5 ms 视为新帧边界。 */
    if (rx_len_ > 0u && static_cast<uint32_t>(now_ms - last_byte_ms_) > 5u)
        rx_len_ = 0u;
    last_byte_ms_ = now_ms;

    auto on_frame = [&]() noexcept {
        if (state_.failsafe || state_.frame_lost)
        {
            good_streak_ = 0u;
            return;
        }
        const uint8_t req = (cfg_.recover_good_frames == 0u) ? 1u : cfg_.recover_good_frames;
        if (good_streak_ < req)
            good_streak_ += 1u;
        if (good_streak_ >= req && daemon_ != nullptr)
            Daemon::Feed(daemon_);
    };

    if (rx_len_ == 0u && len == kSbusFrameSize && ParseFrame(state_, data, len, now_ms))
    {
        on_frame();
        return 1u;
    }

    uint16_t frames = 0u;
    for (uint16_t i = 0u; i < len; ++i)
    {
        rx_buf_[rx_len_++] = data[i];
        while (rx_len_ > 0u && rx_buf_[0] != kSbusHeaderByte)
        {
            rx_len_ -= 1u;
            if (rx_len_ > 0u)
                std::memmove(rx_buf_, rx_buf_ + 1u, rx_len_);
        }
        if (rx_len_ < kSbusFrameSize)
            continue;

        if (ParseFrame(state_, rx_buf_, kSbusFrameSize, now_ms))
        {
            on_frame();
            frames += 1u;
            rx_len_ = 0u;
        }
        else
        {
            rx_len_ -= 1u;
            std::memmove(rx_buf_, rx_buf_ + 1u, rx_len_);
            while (rx_len_ > 0u && rx_buf_[0] != kSbusHeaderByte)
            {
                rx_len_ -= 1u;
                if (rx_len_ > 0u)
                    std::memmove(rx_buf_, rx_buf_ + 1u, rx_len_);
            }
        }
    }
    return frames;
}

bool Sbus::ParseFrame(SbusState &out, const uint8_t *raw, uint16_t len, uint32_t now_ms) noexcept
{
    if (raw == nullptr || len != kSbusFrameSize)
        return false;
    if (raw[0] != kSbusHeaderByte || raw[24] != kSbusFooterByte)
        return false;

    for (uint8_t i = 0u; i < kSbusChannelNum; ++i)
        out.ch[i] = ReadCh11(raw, i);

    out.frame_lost = (raw[23] & 0x04u) != 0u;
    out.failsafe = (raw[23] & 0x08u) != 0u;
    out.rx_count += 1u;
    out.last_rx_ms = now_ms;
    out.valid = true;
    return true;
}

bsp_status_t Sbus::Init(const SbusConfig &cfg) noexcept
{
    cfg_ = cfg;
    uart_ = nullptr;
    daemon_ = nullptr;
    state_ = {};
    rx_len_ = 0u;
    good_streak_ = 0u;
    last_byte_ms_ = 0u;
    initialized_ = false;

    if (cfg.daemon_timeout_ms > 0u)
    {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg.daemon_timeout_ms;
        dcfg.group = cfg.daemon_group;
        daemon_ = Daemon::RegisterRaw(dcfg);
        if (daemon_ == nullptr)
            return BSP_ERR_NO_MEM;
    }

    bsp_uart_cfg_t ucfg{};
    ucfg.port = cfg.port;
    ucfg.baudrate = 100000u;
    ucfg.data_bits = 8u;
    ucfg.parity = BSP_UART_PARITY_EVEN;
    ucfg.stop_bits = BSP_UART_STOPBITS_2;
    ucfg.rx_buf = nullptr;
    ucfg.rx_buf_size = 100u;
    ucfg.rx_cb = UartRxThunk;
    ucfg.ctx = this;

    uart_ = bsp_uart_open(&ucfg);
    if (uart_ == nullptr)
        return BSP_ERR_IO;

    initialized_ = true;
    return BSP_OK;
}

SbusState Sbus::State() const noexcept
{
    SbusState out{};
    uint8_t streak = 0u;
    SBUS_LOCK();
    out = state_;
    streak = good_streak_;
    SBUS_UNLOCK();

    const uint8_t req = (cfg_.recover_good_frames == 0u) ? 1u : cfg_.recover_good_frames;
    const bool healthy = !out.failsafe && !out.frame_lost && (streak >= req);
    out.online = healthy && ((daemon_ != nullptr) ? Daemon::IsOnline(daemon_) : out.valid);
    return out;
}

} // namespace jf
