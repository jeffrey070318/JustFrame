/**
 * @file hc05.hpp
 * @brief HC05 蓝牙串口定界透传驱动（帧格式：[0xAA][载荷 N 字节][0x55]，基于 bsp_uart）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.hpp"

namespace jf {

inline constexpr uint8_t kHc05FrameHead = 0xAAu;
inline constexpr uint8_t kHc05FrameEnd = 0x55u;
inline constexpr uint8_t kHc05DefaultPayloadLen = 4u;
inline constexpr uint8_t kHc05MaxPayloadLen = 60u;
inline constexpr uint8_t kHc05FrameOverhead = 2u;

struct Hc05State {
    uint8_t recv_data[kHc05MaxPayloadLen]{};
    uint8_t payload_len{0u};
    uint32_t rx_count{0u};
    uint32_t last_rx_ms{0u};
    bool valid{false};
    bool online{false};
};

/* baudrate=0 保留板级默认波特率；payload_len=0 使用默认长度 4 字节（范围 1..60）；daemon_timeout_ms=0 禁用监控。 */
struct Hc05Config {
    bsp_uart_port_t port{BSP_UART_1};
    uint32_t baudrate{0u};
    uint8_t payload_len{kHc05DefaultPayloadLen};
    bsp_uart_tx_mode_t tx_mode{BSP_UART_TX_DMA};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class Hc05 {
public:
    Hc05() noexcept = default;

    /* 封装 [0xAA][payload][0x55]，返回总字节数（payload_len + 2），参数非法或容量不足返回 0。 */
    static uint16_t PackFrame(const uint8_t *payload, uint8_t payload_len,
                              uint8_t *out_frame, std::size_t out_cap) noexcept;

    /* 校验定长帧头尾并提取载荷，要求 len 严格等于 expected_payload_len + 2。 */
    static bool ParseFrame(const uint8_t *raw, uint16_t len,
                           uint8_t expected_payload_len, uint8_t *out_payload) noexcept;

    /* 打开串口并启动 DMA 空闲接收，按需注册 Daemon 监控。 */
    bsp_status_t Init(const Hc05Config &cfg) noexcept;

    /* 打包并发送 1..cfg.payload_len 字节载荷；异步发送忙时返回 BSP_ERR_BUSY，不覆写在途缓冲。 */
    bsp_status_t Send(const uint8_t *data, uint8_t len) noexcept;

    /* 临界区保护下读取最新接收状态快照（含在线判定）。 */
    Hc05State State() const noexcept;

    bool IsOnline() const noexcept;

private:
    static void UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    void OnUartRx(const uint8_t *data, uint16_t len) noexcept;

    Hc05Config cfg_{};
    bsp_uart_dev_t *uart_{nullptr};
    Daemon daemon_{};
    Hc05State state_{};
    uint8_t tx_buf_[kHc05MaxPayloadLen + kHc05FrameOverhead]{};
    bool initialized_{false};
};

} // namespace jf
