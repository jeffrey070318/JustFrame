/**
 * @file hipnuc.hpp
 * @brief 超核电子 HI91 惯导串口流式解包驱动（0x5A 0xA5 帧头 + CRC16 + 0x91 载荷）及 CANopen TPDO 解析。
 *
 * 输出统一为 SI 单位：euler_rad[3] = {roll, pitch, yaw} [rad]，
 * gyro_rad_s[3] [rad/s]，accel_m_s2[3] [m/s^2]，temp_c [℃]。
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.hpp"
#include "imu_sample.hpp"

namespace jf {

inline constexpr uint8_t kHipnucSync0 = 0x5Au;
inline constexpr uint8_t kHipnucSync1 = 0xA5u;
inline constexpr uint16_t kHipnucHeaderLen = 6u;
inline constexpr uint8_t kHipnucTagHi91 = 0x91u;
inline constexpr uint16_t kHipnucHi91Len = 76u;
inline constexpr uint16_t kHipnucMaxFrameLen = 128u;
inline constexpr uint16_t kHipnucStatusAttConv = 1u << 7;

struct HipnucState {
    float euler_rad[3]{0.0f, 0.0f, 0.0f};  /* {roll, pitch, yaw} [rad] */
    float gyro_rad_s[3]{0.0f, 0.0f, 0.0f}; /* {gx, gy, gz} [rad/s] */
    float accel_m_s2[3]{0.0f, 0.0f, 0.0f}; /* {ax, ay, az} [m/s^2] */
    float quat[4]{0.0f, 0.0f, 0.0f, 0.0f}; /* {w, x, y, z} */
    float temp_c{0.0f};                    /* 温度 [℃] */
    uint16_t main_status{0u};              /* HI91 状态位图（bit7 = 姿态收敛） */
    uint32_t imu_time_ms{0u};              /* 模块内部时间戳 [ms] */
    uint32_t rx_count{0u};
    uint32_t last_rx_ms{0u};
    bool quat_valid{false};
    bool valid{false};
    bool online{false};
};

struct HipnucConfig {
    bsp_uart_port_t port{BSP_UART_1};
    uint32_t baudrate{0u}; /* 0 表示默认 921600 bps */
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class Hipnuc final : public IImu {
public:
    Hipnuc() noexcept = default;

    /* 计算超核协议 CRC16（初值 0x0000，多项式 0x1021，覆盖帧头前 4 字节与载荷）。 */
    static uint16_t Crc16(const uint8_t *hdr4, const uint8_t *payload,
                          uint16_t payload_len) noexcept;

    /* 解析超核 CANopen TPDO 帧（0x180+id 加速度，0x280+id 角速度，0x380+id 欧拉角，0x480+id 四元数）。 */
    static bool ParseCanFrame(HipnucState &state, uint32_t can_id, uint8_t node_id,
                              const uint8_t data[8], uint32_t now_ms) noexcept;

    bsp_status_t Init(const HipnucConfig &cfg) noexcept;
    uint16_t FeedBytes(const uint8_t *data, std::size_t len, uint32_t now_ms) noexcept;

    /* 临界区原子读取最新一致状态快照。 */
    void GetState(HipnucState &out) const noexcept;
    HipnucState State() const noexcept;

    bool ReadSample(ImuSample &out) noexcept override;
    bool IsOnline() const noexcept override;

private:
    static void UartRxCb(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    void OnUartRx(const uint8_t *data, uint16_t len) noexcept;
    bool ParseHi91(const uint8_t *payload, uint16_t payload_len, uint32_t now_ms) noexcept;

    HipnucConfig cfg_{};
    bsp_uart_dev_t *uart_{nullptr};
    Daemon daemon_{};
    HipnucState state_{};
    uint8_t rx_buf_[kHipnucMaxFrameLen]{};
    uint16_t rx_len_{0u};
    bool initialized_{false};
};

} // namespace jf
