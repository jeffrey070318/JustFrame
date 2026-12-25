/**
 * @file dbus.cpp
 * @brief 大疆 DBUS 18 字节帧纯解码与 bsp_uart 适配实现。
 */

#include "dbus.hpp"

#include <cstdlib>
#include <cstring>

#include "bsp_dwt.h"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define DBUS_LOCK()   taskENTER_CRITICAL()
#define DBUS_UNLOCK() taskEXIT_CRITICAL()
#else
#define DBUS_LOCK()   ((void)0)
#define DBUS_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

bool IsSwitchValid(uint8_t sw) noexcept
{
    return sw == static_cast<uint8_t>(DbusSwitch::Up) ||
           sw == static_cast<uint8_t>(DbusSwitch::Down) ||
           sw == static_cast<uint8_t>(DbusSwitch::Mid);
}

} // namespace

void Dbus::UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept
{
    if (ctx != nullptr)
        static_cast<Dbus *>(ctx)->OnUartRx(data, len);
}

void Dbus::OnUartRx(const uint8_t *data, uint16_t len) noexcept
{
    if (data == nullptr || len == 0u)
        return;

    const auto now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (FeedBytes(data, len, now_ms) > 0u && daemon_ != nullptr)
        Daemon::Feed(daemon_);
}

uint16_t Dbus::FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms) noexcept
{
    if (data == nullptr || len == 0u)
        return 0u;

    /* DBUS 帧宽约 1.8 ms、周期 14 ms；超过 5 ms 视为新帧边界，防止半帧残留导致长久失步。 */
    if (rx_len_ > 0u && static_cast<uint32_t>(now_ms - last_byte_ms_) > 5u)
        rx_len_ = 0u;
    last_byte_ms_ = now_ms;

    if (rx_len_ == 0u && len == kDbusFrameSize && ParseFrame(state_, data, len, now_ms))
        return 1u;

    uint16_t frames = 0u;
    for (uint16_t i = 0u; i < len; ++i)
    {
        if (rx_len_ >= kDbusFrameSize)
        {
            std::memmove(rx_buf_, rx_buf_ + 1u, kDbusFrameSize - 1u);
            rx_len_ = static_cast<uint8_t>(kDbusFrameSize - 1u);
        }
        rx_buf_[rx_len_++] = data[i];
        if (rx_len_ < kDbusFrameSize)
            continue;

        if (ParseFrame(state_, rx_buf_, kDbusFrameSize, now_ms))
        {
            frames += 1u;
            rx_len_ = 0u;
        }
        else
        {
            std::memmove(rx_buf_, rx_buf_ + 1u, kDbusFrameSize - 1u);
            rx_len_ = static_cast<uint8_t>(kDbusFrameSize - 1u);
        }
    }
    return frames;
}

bool Dbus::ParseFrame(DbusState &out, const uint8_t *raw, uint16_t len, uint32_t now_ms) noexcept
{
    if (raw == nullptr || len != kDbusFrameSize)
        return false;

    const auto ch0 = static_cast<int16_t>(
        ((static_cast<uint16_t>(raw[0]) | (static_cast<uint16_t>(raw[1]) << 8)) & 0x07FFu) - kDbusChOffset);
    const auto ch1 = static_cast<int16_t>(
        (((static_cast<uint16_t>(raw[1]) >> 3) | (static_cast<uint16_t>(raw[2]) << 5)) & 0x07FFu) - kDbusChOffset);
    const auto ch2 = static_cast<int16_t>(
        (((static_cast<uint16_t>(raw[2]) >> 6) | (static_cast<uint16_t>(raw[3]) << 2) |
          (static_cast<uint16_t>(raw[4]) << 10)) & 0x07FFu) - kDbusChOffset);
    const auto ch3 = static_cast<int16_t>(
        (((static_cast<uint16_t>(raw[4]) >> 1) | (static_cast<uint16_t>(raw[5]) << 7)) & 0x07FFu) - kDbusChOffset);
    const auto s1 = static_cast<uint8_t>((raw[5] >> 4) & 0x03u);
    const auto s2 = static_cast<uint8_t>((raw[5] >> 6) & 0x03u);
    const auto wheel = static_cast<int16_t>(
        ((static_cast<uint16_t>(raw[16]) | (static_cast<uint16_t>(raw[17]) << 8)) & 0x07FFu) - kDbusChOffset);

    if (std::abs(ch0) > kDbusChRange || std::abs(ch1) > kDbusChRange ||
        std::abs(ch2) > kDbusChRange || std::abs(ch3) > kDbusChRange ||
        std::abs(wheel) > kDbusChRange || !IsSwitchValid(s1) || !IsSwitchValid(s2))
        return false;

    out.ch[0] = ch0;
    out.ch[1] = ch1;
    out.ch[2] = ch2;
    out.ch[3] = ch3;
    out.wheel = wheel;
    out.s1 = s1;
    out.s2 = s2;
    out.mouse_x = static_cast<int16_t>(static_cast<uint16_t>(raw[6]) | (static_cast<uint16_t>(raw[7]) << 8));
    out.mouse_y = static_cast<int16_t>(static_cast<uint16_t>(raw[8]) | (static_cast<uint16_t>(raw[9]) << 8));
    out.mouse_z = static_cast<int16_t>(static_cast<uint16_t>(raw[10]) | (static_cast<uint16_t>(raw[11]) << 8));
    out.mouse_l = raw[12];
    out.mouse_r = raw[13];
    out.key_bits = static_cast<uint16_t>(raw[14]) | static_cast<uint16_t>(static_cast<uint16_t>(raw[15]) << 8);
    out.rx_count += 1u;
    out.last_rx_ms = now_ms;
    out.valid = true;
    return true;
}

bsp_status_t Dbus::Init(const DbusConfig &cfg) noexcept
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
    ucfg.baudrate = 100000u;
    ucfg.data_bits = 8u;
    ucfg.parity = BSP_UART_PARITY_EVEN;
    ucfg.stop_bits = BSP_UART_STOPBITS_1;
    ucfg.rx_buf = nullptr;
    ucfg.rx_buf_size = 72u;
    ucfg.rx_cb = UartRxThunk;
    ucfg.ctx = this;

    uart_ = bsp_uart_open(&ucfg);
    if (uart_ == nullptr)
        return BSP_ERR_IO;

    initialized_ = true;
    return BSP_OK;
}

DbusState Dbus::State() const noexcept
{
    DbusState out{};
    DBUS_LOCK();
    out = state_;
    DBUS_UNLOCK();

    out.online = (daemon_ != nullptr) ? Daemon::IsOnline(daemon_) : out.valid;
    return out;
}

} // namespace jf
