/**
 * @file stp23l.hpp
 * @brief 乐动 STP-23L 激光 ToF 测距串口驱动（230400 bps，4B 0xAA 帧头，每帧 12 点加权平均距离）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.hpp"

namespace jf {

inline constexpr std::size_t kStp23lMaxFrameLen = 204u;
inline constexpr uint32_t kStp23lDefaultBaudrate = 230400u;

struct Stp23lState {
    uint16_t dist_mm{0u};     /* 有效点平均距离 [mm] */
    uint16_t noise{0u};       /* 平均环境噪声 */
    uint8_t valid_points{0u}; /* 本帧有效测距点数（0..12） */
    uint32_t rx_count{0u};
    bool valid{false};
    bool online{false};
};

struct Stp23lConfig {
    bsp_uart_port_t port{static_cast<bsp_uart_port_t>(0)}; /* 0 时仅作纯字节流解包 */
    uint32_t baudrate{kStp23lDefaultBaudrate};             /* 0 时默认 230400 */
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class Stp23l {
public:
    Stp23l() noexcept = default;
    Stp23l(const Stp23l &) = delete;
    Stp23l &operator=(const Stp23l &) = delete;

    bsp_status_t Init(const Stp23lConfig &cfg) noexcept;
    uint16_t FeedBytes(const uint8_t *data, std::size_t len) noexcept;

    Stp23lState State() const noexcept;
    bool IsOnline() const noexcept;
    bool Initialized() const noexcept { return initialized_; }

private:
    static void UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    void OnUartRx(const uint8_t *data, uint16_t len) noexcept;
    void DecodePoints(const uint8_t *payload, uint16_t plen) noexcept;

    Stp23lConfig cfg_{};
    bsp_uart_dev_t *uart_{nullptr};
    Daemon daemon_{};
    Stp23lState state_{};
    uint8_t rx_buf_[kStp23lMaxFrameLen]{};
    uint16_t rx_len_{0u};
    bool initialized_{false};
};

} // namespace jf
