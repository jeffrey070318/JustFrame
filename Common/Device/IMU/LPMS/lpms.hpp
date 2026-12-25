/**
 * @file lpms.hpp
 * @brief 阿路比 LPMS 系列惯导 LPBUS 串口流式解包驱动（0x3A 帧头 + 累加和 + 0x0D 0x0A 帧尾）。
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.hpp"
#include "imu_sample.hpp"

namespace jf {

inline constexpr uint8_t kLpmsSyncByte = 0x3Au;
inline constexpr uint8_t kLpmsTail0 = 0x0Du;
inline constexpr uint8_t kLpmsTail1 = 0x0Au;
inline constexpr uint16_t kLpmsCmdGetData = 0x0009u;
inline constexpr uint16_t kLpmsHeaderLen = 7u;
inline constexpr uint16_t kLpmsOverheadLen = 11u;
inline constexpr uint16_t kLpmsMaxFrameLen = 128u;

struct LpmsState {
    float euler_rad[3]{0.0f, 0.0f, 0.0f};  /* {roll, pitch, yaw} [rad] */
    float gyro_rad_s[3]{0.0f, 0.0f, 0.0f}; /* {gx, gy, gz} [rad/s] */
    float accel_m_s2[3]{0.0f, 0.0f, 0.0f}; /* {ax, ay, az} [m/s^2] */
    uint32_t imu_time_ms{0u};
    uint32_t rx_count{0u};
    uint32_t last_rx_ms{0u};
    bool valid{false};
    bool online{false};
};

struct LpmsConfig {
    bsp_uart_port_t port{BSP_UART_1};
    uint32_t baudrate{0u};     /* 0 表示默认 921600 bps */
    uint16_t device_id{0u};    /* 0 表示接受任意设备 ID */
    bool angles_in_rad{false}; /* true=模块直接输出 rad，false=输出 deg 由驱动转 rad */
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class Lpms final : public IImu {
public:
    Lpms() noexcept = default;

    /* 构造 LPBUS 标准帧，返回总字节数（payload_len + 11），失败返回 0。 */
    static uint16_t BuildPacket(uint16_t device_id, uint16_t cmd, const uint8_t *payload,
                                uint16_t payload_len, uint8_t *out, std::size_t out_cap) noexcept;

    bsp_status_t Init(const LpmsConfig &cfg) noexcept;
    uint16_t FeedBytes(const uint8_t *data, std::size_t len, uint32_t now_ms) noexcept;

    /* 临界区原子读取最新一致状态快照。 */
    void GetState(LpmsState &out) const noexcept;
    LpmsState State() const noexcept;

    bool ReadSample(ImuSample &out) noexcept override;
    bool IsOnline() const noexcept override;

private:
    static void UartRxCb(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    void OnUartRx(const uint8_t *data, uint16_t len) noexcept;
    bool ParseData(const uint8_t *payload, uint16_t len, uint32_t now_ms) noexcept;

    LpmsConfig cfg_{};
    bsp_uart_dev_t *uart_{nullptr};
    Daemon daemon_{};
    LpmsState state_{};
    uint8_t rx_buf_[kLpmsMaxFrameLen]{};
    uint16_t rx_len_{0u};
    bool initialized_{false};
};

} // namespace jf
