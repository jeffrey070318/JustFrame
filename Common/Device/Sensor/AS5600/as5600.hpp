/**
 * @file as5600.hpp
 * @brief AS5600 12 位 I2C 磁绝对值编码器驱动（地址 0x36，含多圈过零展开）。
 */

#pragma once

#include <cstdint>
#include "bsp_i2c.h"
#include "bsp_status.h"
#include "zero_check.hpp"

namespace jf {

inline constexpr uint8_t kAs5600I2cAddr = 0x36u;

struct As5600Config {
    bsp_i2c_bus_t bus{BSP_I2C_1};
    float zero_offset_rad{0.0f};
    bool reverse{false};
    uint32_t timeout_ms{10u};
};

class As5600 {
public:
    As5600() noexcept = default;

    bsp_status_t Init(const As5600Config &cfg) noexcept;
    bsp_status_t Read() noexcept;
    void UpdateRaw(uint16_t raw12) noexcept;

    uint16_t RawAngle() const noexcept { return raw_angle_; }
    float AngleRad() const noexcept { return angle_rad_; }
    float TotalAngleRad() const noexcept { return total_angle_rad_; }
    bool Valid() const noexcept { return valid_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    As5600Config cfg_{};
    bsp_i2c_dev_t *i2c_{nullptr};
    MultiTurnUnwrap unwrap_{};
    uint16_t raw_angle_{0u};
    float angle_rad_{0.0f};
    float total_angle_rad_{0.0f};
    bool valid_{false};
    bool initialized_{false};
};

} // namespace jf
