/**
 * @file sbus.hpp
 * @brief 标准 SBUS 遥控接收驱动（100000 bps 8E2，25 字节定长帧，适配富斯 i6x 等接收机）。
 */

#pragma once

#include <cstdint>

#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.hpp"

namespace jf {

inline constexpr uint16_t kSbusFrameSize = 25u;
inline constexpr uint8_t kSbusChannelNum = 16u;
inline constexpr uint8_t kSbusHeaderByte = 0x0Fu;
inline constexpr uint8_t kSbusFooterByte = 0x00u;

struct SbusState {
    uint16_t ch[kSbusChannelNum]{}; /* 原始 11 位通道值（0~2047，中点约 992/1024） */
    bool frame_lost{false};         /* 接收机丢帧标志（flags bit 2） */
    bool failsafe{false};           /* 接收机失控保护标志（flags bit 3），置位时不应喂狗 */
    uint32_t rx_count{0u};
    uint32_t last_rx_ms{0u};
    bool valid{false};
    bool online{false};
};

struct SbusConfig {
    bsp_uart_port_t port{BSP_UART_1};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
    uint8_t recover_good_frames{0u}; /* 失控/丢帧后恢复在线所需连续健康帧数（0 表示立即恢复） */
};

class Sbus {
public:
    /* 打开串口并自动覆写为 100000 bps 8E2，启动 DMA 空闲接收。 */
    bsp_status_t Init(const SbusConfig &cfg) noexcept;

    /* 流式喂入字节流（同步 0x0F 帧头与 0x00 帧尾，兼容 Circular DMA 拆帧），返回解码帧数。 */
    uint16_t FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms) noexcept;

    /* 原子读取最新一致状态快照。 */
    SbusState State() const noexcept;
    bool IsOnline() const noexcept { return State().online; }

    /* 纯协议解码：校验 25 字节长度、0x0F 帧头与 0x00 帧尾；合法返回 true。 */
    static bool ParseFrame(SbusState &out, const uint8_t *raw, uint16_t len, uint32_t now_ms) noexcept;

private:
    static void UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    void OnUartRx(const uint8_t *data, uint16_t len) noexcept;

    SbusConfig cfg_{};
    bsp_uart_dev_t *uart_{nullptr};
    DaemonDev *daemon_{nullptr};
    SbusState state_{};
    uint8_t rx_buf_[kSbusFrameSize]{};
    uint8_t rx_len_{0u};
    uint8_t good_streak_{0u};
    uint32_t last_byte_ms_{0u};
    bool initialized_{false};
};

} // namespace jf
