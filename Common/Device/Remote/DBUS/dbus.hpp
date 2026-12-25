/**
 * @file dbus.hpp
 * @brief 大疆 DT7/DR16 传统 DBUS 遥控接收驱动（100000 bps 8E1，18 字节定长帧）。
 */

#pragma once

#include <cstdint>

#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.hpp"

namespace jf {

inline constexpr uint16_t kDbusFrameSize = 18u;
inline constexpr int16_t kDbusChOffset = 1024;
inline constexpr int16_t kDbusChRange = 660;

enum class DbusSwitch : uint8_t {
    Up = 1u,
    Down = 2u,
    Mid = 3u,
};

struct DbusState {
    int16_t ch[4]{0, 0, 0, 0}; /* 右水平、右竖直、左竖直、左水平，范围 [-660, 660] */
    int16_t wheel{0};          /* 左侧拨轮，范围 [-660, 660] */
    uint8_t s1{0u};            /* 右侧三档开关（1上/3中/2下） */
    uint8_t s2{0u};            /* 左侧三档开关（1上/3中/2下） */
    int16_t mouse_x{0};
    int16_t mouse_y{0};
    int16_t mouse_z{0};
    uint8_t mouse_l{0u};
    uint8_t mouse_r{0u};
    uint16_t key_bits{0u};     /* W/S/A/D/Shift/Ctrl/Q/E/R/F/G/Z/X/C/V/B 位图 */
    uint32_t rx_count{0u};
    uint32_t last_rx_ms{0u};
    bool valid{false};
    bool online{false};
};

struct DbusConfig {
    bsp_uart_port_t port{BSP_UART_1};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class Dbus {
public:
    /* 打开串口并自动覆写为 100000 bps 8E1，启动 DMA 空闲接收。 */
    bsp_status_t Init(const DbusConfig &cfg) noexcept;

    /* 原子读取最新一致状态快照。 */
    DbusState State() const noexcept;
    bool IsOnline() const noexcept { return State().online; }

    /* 流式喂入字节流（兼容 Circular DMA 半满/回卷拆帧），返回成功解包帧数。 */
    uint16_t FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms) noexcept;

    /* 纯协议解码：校验 18 字节长度与通道/开关范围，合法时写入 out 并返回 true。 */
    static bool ParseFrame(DbusState &out, const uint8_t *raw, uint16_t len, uint32_t now_ms) noexcept;

private:
    static void UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    void OnUartRx(const uint8_t *data, uint16_t len) noexcept;

    DbusConfig cfg_{};
    bsp_uart_dev_t *uart_{nullptr};
    DaemonDev *daemon_{nullptr};
    DbusState state_{};
    uint8_t rx_buf_[kDbusFrameSize]{};
    uint8_t rx_len_{0u};
    uint32_t last_byte_ms_{0u};
    bool initialized_{false};
};

} // namespace jf
