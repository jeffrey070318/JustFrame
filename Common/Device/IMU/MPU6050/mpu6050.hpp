/**
 * @file mpu6050.hpp
 * @brief MPU6050 六轴 I2C IMU 驱动（默认 7 位地址 0x68，±2g / ±250°/s，支持陀螺零偏扣减）。
 */

#pragma once

#include <cstdint>

#include "bsp_i2c.h"
#include "bsp_status.h"
#include "imu_sample.hpp"

namespace jf {

inline constexpr uint8_t kMpu6050DefaultAddr = 0x68u;
inline constexpr uint8_t kMpu6050WhoAmI = 0x68u;

struct Mpu6050Config {
    bsp_i2c_bus_t bus{BSP_I2C_1};
    uint8_t dev_addr_7bit{0u}; /* 0 默认 0x68（AD0 拉高填 0x69） */
    uint32_t timeout_ms{0u};   /* 0 默认 20 ms */
};

struct Mpu6050State {
    float accel_m_s2[3]{0.0f, 0.0f, 0.0f};
    float gyro_rad_s[3]{0.0f, 0.0f, 0.0f};
    float temp_c{0.0f};
    float gyro_bias[3]{0.0f, 0.0f, 0.0f};
    bool valid{false};
};

class Mpu6050 final : public IImu {
public:
    Mpu6050() noexcept = default;

    /* 解码 14 字节大端突发数据（±2g / ±250°/s），可选扣减陀螺零偏 [rad/s]。 */
    static void ParseRaw14(const uint8_t raw14[14], const float gyro_bias[3],
                           Mpu6050State &out) noexcept;

    bsp_status_t Init(const Mpu6050Config &cfg) noexcept;
    bsp_status_t Read() noexcept;
    void SetGyroBias(const float bias_rad_s[3]) noexcept;

    const Mpu6050State &State() const noexcept { return state_; }

    bool ReadSample(ImuSample &out) noexcept override;
    bool IsOnline() const noexcept override { return initialized_; }

private:
    Mpu6050Config cfg_{};
    bsp_i2c_dev_t *i2c_{nullptr};
    Mpu6050State state_{};
    bool initialized_{false};
};

} // namespace jf
