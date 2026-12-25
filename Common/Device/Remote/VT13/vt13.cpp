/**
 * @file vt13.cpp
 * @brief VT13 图传遥控 21 字节流式同步、大疆官方反射 CRC16（0x8408）校验与位解码实现。
 */

#include "vt13.hpp"

#include <cstring>

#include "bsp_dwt.h"
#include "dji_crc.hpp"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define VT13_LOCK()   taskENTER_CRITICAL()
#define VT13_UNLOCK() taskEXIT_CRITICAL()
#else
#define VT13_LOCK()   ((void)0)
#define VT13_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

inline constexpr uint32_t kVt13StreamGapMs = 100u;

uint16_t ReadBits(const uint8_t *data, uint16_t bit_offset, uint8_t bit_count) noexcept
{
    uint16_t v = 0u;
    for (uint8_t i = 0u; i < bit_count; ++i)
    {
        const auto b = static_cast<uint16_t>(bit_offset + i);
        if ((data[b >> 3] & static_cast<uint8_t>(1u << (b & 7u))) != 0u)
            v |= static_cast<uint16_t>(1u << i);
    }
    return v;
}

bool VerifyVt13Crc(const uint8_t raw[kVt13FrameSize], Vt13CrcMode mode) noexcept
{
    if (mode == Vt13CrcMode::DjiReflected)
        return DjiCrc16Verify(raw, kVt13FrameSize);
    const uint16_t rx_crc = ReadBits(raw, 152u, 16u);
    return DjiCrc16CcittFalse(raw, kVt13FrameSize - 2u) == rx_crc;
}

bool DecodeFrame(const uint8_t raw[kVt13FrameSize], Vt13State &out, uint32_t now_ms,
                 Vt13CrcMode crc_mode) noexcept
{
    if (!VerifyVt13Crc(raw, crc_mode))
        return false;

    int16_t ch[4]{};
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const uint16_t v = ReadBits(raw, static_cast<uint16_t>(16u + 11u * i), 11u);
        if (v < kVt13ChMin || v > kVt13ChMax)
            return false;
        ch[i] = static_cast<int16_t>(static_cast<int32_t>(v) - kVt13ChOffset);
    }

    const uint16_t wheel_raw = ReadBits(raw, 65u, 11u);
    if (wheel_raw < kVt13ChMin || wheel_raw > kVt13ChMax)
        return false;

    const auto mode_sw = static_cast<uint8_t>(ReadBits(raw, 60u, 2u));
    const auto pause = static_cast<uint8_t>(ReadBits(raw, 62u, 1u));
    const auto mouse_l = static_cast<uint8_t>(ReadBits(raw, 128u, 2u));
    const auto mouse_r = static_cast<uint8_t>(ReadBits(raw, 130u, 2u));
    const auto mouse_m = static_cast<uint8_t>(ReadBits(raw, 132u, 2u));
    if (mode_sw > static_cast<uint8_t>(Vt13ModeSwitch::S) || mouse_l > 1u || mouse_r > 1u || mouse_m > 1u)
        return false;

    const uint8_t prev_pause = out.valid ? out.pause : 0u;
    const uint8_t prev_mode_sw = out.valid ? out.mode_sw : static_cast<uint8_t>(Vt13ModeSwitch::C);
    if (pause != 0u && prev_pause == 0u)
        out.rearm_seq += 1u;
    if (mode_sw == static_cast<uint8_t>(Vt13ModeSwitch::C) &&
        prev_mode_sw != static_cast<uint8_t>(Vt13ModeSwitch::C))
        out.stop_seq += 1u;

    out.ch[0] = ch[0];
    out.ch[1] = ch[1];
    out.ch[2] = ch[2];
    out.ch[3] = ch[3];
    out.wheel = static_cast<int16_t>(static_cast<int32_t>(wheel_raw) - kVt13ChOffset);
    out.mode_sw = mode_sw;
    out.pause = pause;
    out.fn_1 = static_cast<uint8_t>(ReadBits(raw, 63u, 1u));
    out.fn_2 = static_cast<uint8_t>(ReadBits(raw, 64u, 1u));
    out.trigger = static_cast<uint8_t>(ReadBits(raw, 76u, 1u));
    out.mouse_x = static_cast<int16_t>(ReadBits(raw, 80u, 16u));
    out.mouse_y = static_cast<int16_t>(ReadBits(raw, 96u, 16u));
    out.mouse_z = static_cast<int16_t>(ReadBits(raw, 112u, 16u));
    out.mouse_l = mouse_l;
    out.mouse_r = mouse_r;
    out.mouse_m = mouse_m;
    out.key_bits = ReadBits(raw, 136u, 16u);
    out.rx_count += 1u;
    out.last_rx_ms = now_ms;
    out.valid = true;
    return true;
}

} // namespace

uint16_t Vt13::FeedBytes(const uint8_t *data, std::size_t len, uint32_t now_ms) noexcept
{
    if (data == nullptr || len == 0u)
        return 0u;

    if (rx_len_ > 0u && static_cast<uint32_t>(now_ms - last_byte_ms_) > kVt13StreamGapMs)
        rx_len_ = 0u;
    last_byte_ms_ = now_ms;

    uint16_t valid_frames = 0u;
    for (std::size_t i = 0u; i < len; ++i)
    {
        rx_ring_[rx_len_++] = data[i];

        while (rx_len_ > 0u &&
               (rx_ring_[0] != kVt13Header0 ||
                (rx_len_ >= 2u && rx_ring_[1] != kVt13Header1)))
        {
            rx_len_ -= 1u;
            std::memmove(rx_ring_, rx_ring_ + 1u, rx_len_);
        }

        if (rx_len_ < kVt13FrameSize)
            continue;

        if (DecodeFrame(rx_ring_, state_, now_ms, cfg_.crc_mode))
        {
            valid_frames += 1u;
            rx_len_ = 0u;
        }
        else
        {
            rx_len_ -= 1u;
            std::memmove(rx_ring_, rx_ring_ + 1u, rx_len_);
        }
    }

    return valid_frames;
}

void Vt13::UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept
{
    if (ctx != nullptr)
        static_cast<Vt13 *>(ctx)->OnUartRx(data, len);
}

void Vt13::OnUartRx(const uint8_t *data, uint16_t len) noexcept
{
    if (data == nullptr)
        return;

    const auto now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (FeedBytes(data, len, now_ms) > 0u && daemon_ != nullptr)
        Daemon::Feed(daemon_);
}

bsp_status_t Vt13::Init(const Vt13Config &cfg) noexcept
{
    cfg_ = cfg;
    uart_ = nullptr;
    daemon_ = nullptr;
    state_ = {};
    rx_len_ = 0u;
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
    ucfg.baudrate = 921600u;
    ucfg.data_bits = 8u;
    ucfg.parity = BSP_UART_PARITY_NONE;
    ucfg.stop_bits = BSP_UART_STOPBITS_1;
    ucfg.rx_buf = nullptr;
    ucfg.rx_buf_size = 64u;
    ucfg.rx_cb = UartRxThunk;
    ucfg.ctx = this;

    uart_ = bsp_uart_open(&ucfg);
    if (uart_ == nullptr)
        return BSP_ERR_IO;

    initialized_ = true;
    return BSP_OK;
}

Vt13State Vt13::State() const noexcept
{
    Vt13State out{};
    VT13_LOCK();
    out = state_;
    VT13_UNLOCK();

    out.online = (daemon_ != nullptr) ? Daemon::IsOnline(daemon_) : out.valid;
    return out;
}

} // namespace jf
