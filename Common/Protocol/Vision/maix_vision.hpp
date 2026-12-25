/**
 * @file maix_vision.hpp
 * @brief MaixVision 9 字节定长视觉串口帧流式解析器（0xAA + valid + x_mm + err_mm + score + sum8 + 0x55）。
 *
 * x_mm 与 err_mm 为小端有符号 16 位整型（单位 mm）；校验和为字节 [1..6] 的低 8 位累加和。
 * 串口接收回调在中断上下文执行，State() 使用无 RMW 序号锁保证跨上下文快照一致性。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.hpp"

namespace jf {

inline constexpr std::size_t kMaixVisionFrameLen = 9u;
inline constexpr uint8_t kMaixVisionSof = 0xAAu;
inline constexpr uint8_t kMaixVisionEof = 0x55u;

struct MaixVisionState {
    bool target_valid{false};
    int16_t x_mm{0};       /* 目标横坐标，单位 mm */
    int16_t err_mm{0};     /* 目标中心偏差，单位 mm */
    uint8_t score{0u};     /* 置信度评分，范围 [0, 255] */
    uint32_t rx_count{0u};
    uint32_t last_rx_ms{0u};
    bool online{false};
};

struct MaixVisionConfig {
    bsp_uart_port_t port{static_cast<bsp_uart_port_t>(0)}; /* 为 0 时仅作纯协议解析器，不打开串口 */
    uint32_t baudrate{0u};                                 /* 为 0 时默认 115200 bps */
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class MaixVision {
public:
    MaixVision() noexcept = default;

    /* 初始化解析状态；配置非零 port 时自动打开 8N1 串口并绑定接收中断回调。 */
    bsp_status_t Init(const MaixVisionConfig &cfg) noexcept;

    /* 喂入串口字节流并自动滑窗重同步，返回本次校验通过的完整帧数量。 */
    uint16_t FeedBytes(const uint8_t *data, std::size_t len, uint32_t now_ms) noexcept;

    /* 无锁读取最新一致状态快照（含在线判定）。 */
    MaixVisionState State() const noexcept;
    bool IsOnline() const noexcept;
    bool Initialized() const noexcept { return initialized_; }

    /* 打包 9 字节定长视觉帧（小端 x_mm/err_mm + Sum8 校验）。 */
    static void Pack(bool target_valid, int16_t x_mm, int16_t err_mm, uint8_t score,
                     uint8_t out_frame[kMaixVisionFrameLen]) noexcept;

private:
    static void UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept;

    MaixVisionConfig cfg_{};
    bsp_uart_dev_t *uart_{nullptr};
    DaemonDev *daemon_{nullptr};
    MaixVisionState state_{};
    volatile uint32_t state_seq_{0u};
    uint8_t rx_buf_[kMaixVisionFrameLen]{};
    uint8_t rx_len_{0u};
    bool initialized_{false};
};

} // namespace jf
