/**
 * @file jy901s.hpp
 * @brief 维特 JY901S 九轴 I2C IMU 驱动（默认 7 位地址 0x50，读取 0x34..0x3F 连续寄存器）。
 */

#pragma once

#include <cstdint>

#include "bsp_i2c.h"
#include "bsp_status.h"
#include "daemon.hpp"
#include "imu_sample.hpp"

namespace jf {

inline constexpr uint8_t kJy901sDefaultAddr = 0x50u;

struct Jy901sConfig {
    bsp_i2c_bus_t bus{BSP_I2C_1};
    uint8_t dev_addr_7bit{0u}; /* 0 默认 0x50 */
    uint32_t timeout_ms{0u};   /* 0 默认 15 ms */
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

struct Jy901sState {
    float accel_m_s2[3]{0.0f, 0.0f, 0.0f};
    float gyro_rad_s[3]{0.0f, 0.0f, 0.0f};
    float mag_raw[3]{0.0f, 0.0f, 0.0f};
    float euler_rad[3]{0.0f, 0.0f, 0.0f}; /* {roll, pitch, yaw} [rad] */
    bool valid{false};
    bool online{false};
};

class Jy901s final : public IImu {
public:
    Jy901s() noexcept = default;

    /* 解码 0x34..0x3F 共 24 字节小端寄存器块（AX..AZ, GX..GZ, HX..HZ, Roll..Yaw）。 */
    static void ParseBlock24(const uint8_t raw24[24], Jy901sState &out) noexcept;

    bsp_status_t Init(const Jy901sConfig &cfg) noexcept;
    bsp_status_t Read() noexcept;

    const Jy901sState &State() const noexcept { return state_; }

    bool ReadSample(ImuSample &out) noexcept override;
    bool IsOnline() const noexcept override;

private:
    Jy901sConfig cfg_{};
    bsp_i2c_dev_t *i2c_{nullptr};
    Daemon daemon_{};
    Jy901sState state_{};
    bool initialized_{false};
};

} // namespace jf
