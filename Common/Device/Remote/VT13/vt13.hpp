/**
 * @file vt13.hpp
 * @brief RoboMaster 图传遥控链路 VT13 流式接收与解码驱动（921600 bps 8N1，21 字节帧 + CRC16）。
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.hpp"

namespace jf {

inline constexpr uint8_t kVt13FrameSize = 21u;
inline constexpr uint8_t kVt13Header0 = 0xA9u;
inline constexpr uint8_t kVt13Header1 = 0x53u;
inline constexpr int16_t kVt13ChOffset = 1024;
inline constexpr uint16_t kVt13ChMin = 364u;
inline constexpr uint16_t kVt13ChMax = 1684u;

enum class Vt13ModeSwitch : uint8_t {
    C = 0u,
    N = 1u,
    S = 2u,
};

enum class Vt13CrcMode : uint8_t {
    CcittFalse = 0u,  /* 非反射 0x1021（默认，对齐实车 VT13 图传接收机） */
    DjiReflected = 1u /* 反射 0x8408（大疆裁判表 CRC16 变体） */
};

struct Vt13State {
    int16_t ch[4]{0, 0, 0, 0}; /* 右水平、右竖直、左竖直、左水平，范围 [-660, 660] */
    int16_t wheel{0};          /* 拨轮，范围 [-660, 660] */
    uint8_t mode_sw{0u};       /* 挡位开关：0=C, 1=N, 2=S */
    uint8_t pause{0u};         /* 暂停/急停键 */
    uint8_t fn_1{0u};          /* 自定义左键 */
    uint8_t fn_2{0u};          /* 自定义右键 */
    uint8_t trigger{0u};       /* 扳机键 */
    int16_t mouse_x{0};
    int16_t mouse_y{0};
    int16_t mouse_z{0};
    uint8_t mouse_l{0u};
    uint8_t mouse_r{0u};
    uint8_t mouse_m{0u};
    uint16_t key_bits{0u};
    uint32_t rearm_seq{0u};    /* pause 键上升沿累计次数（ISR 级捕获，不漏短按） */
    uint32_t stop_seq{0u};     /* 拨入 C 挡下降沿累计次数（ISR 级捕获） */
    uint32_t rx_count{0u};
    uint32_t last_rx_ms{0u};
    bool valid{false};
    bool online{false};
};

struct Vt13Config {
    bsp_uart_port_t port{BSP_UART_1};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
    Vt13CrcMode crc_mode{Vt13CrcMode::CcittFalse};
};

class Vt13 {
public:
    /* 打开串口并自动覆写为 921600 bps 8N1，启动 DMA 空闲接收。 */
    bsp_status_t Init(const Vt13Config &cfg) noexcept;

    /* 流式喂入任意长度字节流（自动同步 0xA9 0x53 帧头与大疆反射 CRC16），返回成功解包帧数。 */
    uint16_t FeedBytes(const uint8_t *data, std::size_t len, uint32_t now_ms) noexcept;

    /* 原子读取最新一致状态快照。 */
    Vt13State State() const noexcept;
    bool IsOnline() const noexcept { return State().online; }

private:
    static void UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    void OnUartRx(const uint8_t *data, uint16_t len) noexcept;

    Vt13Config cfg_{};
    bsp_uart_dev_t *uart_{nullptr};
    DaemonDev *daemon_{nullptr};
    Vt13State state_{};
    uint8_t rx_ring_[kVt13FrameSize]{};
    uint8_t rx_len_{0u};
    uint32_t last_byte_ms_{0u};
    bool initialized_{false};
};

} // namespace jf
