/**
 * @file wit_imu.hpp
 * @brief 维特智能 WT901 / HWT101 串口 IMU 通用 11 字节 0x55 流式解包驱动（支持粘包与多帧类型）。
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.hpp"
#include "imu_sample.hpp"

namespace jf {

inline constexpr uint8_t kWitFrameLen = 11u;

struct WitImuState {
    float accel_m_s2[3]{0.0f, 0.0f, 0.0f};
    float gyro_rad_s[3]{0.0f, 0.0f, 0.0f};
    float euler_rad[3]{0.0f, 0.0f, 0.0f};  /* {roll, pitch, yaw} [rad] */
    float quat[4]{0.0f, 0.0f, 0.0f, 0.0f}; /* {w, x, y, z} */
    float temp_c{0.0f};
    uint32_t rx_count{0u};
    bool online{false};
};

struct WitImuConfig {
    /* 为 0 时仅作纯协议流式解包，不打开串口硬件。 */
    bsp_uart_port_t port{static_cast<bsp_uart_port_t>(0)};
    uint32_t baudrate{0u}; /* 0 默认 115200 bps */
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class WitImu final : public IImu {
public:
    WitImu() noexcept = default;

    bsp_status_t Init(const WitImuConfig &cfg) noexcept;
    uint16_t FeedBytes(const uint8_t *data, std::size_t len) noexcept;

    /* 临界区原子读取最新一致状态快照。 */
    void GetState(WitImuState &out) const noexcept;
    WitImuState State() const noexcept;

    bool ReadSample(ImuSample &out) noexcept override;
    bool IsOnline() const noexcept override;

private:
    static void UartRxCb(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    void OnUartRx(const uint8_t *data, uint16_t len) noexcept;
    bool DecodePacket(const uint8_t frame[kWitFrameLen]) noexcept;

    WitImuConfig cfg_{};
    bsp_uart_dev_t *uart_{nullptr};
    Daemon daemon_{};
    WitImuState state_{};
    uint8_t rx_buf_[kWitFrameLen]{};
    uint8_t rx_len_{0u};
    bool initialized_{false};
};

} // namespace jf
