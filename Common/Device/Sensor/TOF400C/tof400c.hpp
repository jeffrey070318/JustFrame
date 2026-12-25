/**
 * @file tof400c.hpp
 * @brief TOF400C（VL53L1X）I2C 激光 ToF 测距驱动（7 位地址 0x29，16 位寄存器寻址）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_i2c.h"
#include "bsp_status.h"

namespace jf {

inline constexpr uint8_t kTof400cI2cAddr = 0x29u;
inline constexpr uint16_t kTof400cModelId = 0xEACCu;
inline constexpr std::size_t kTof400cResultLen = 17u;

struct Tof400cConfig {
    bsp_i2c_bus_t bus{BSP_I2C_1};
    uint8_t dev_addr_7bit{kTof400cI2cAddr}; /* 0 时默认 0x29 */
    uint32_t timeout_ms{30u};
};

struct Tof400cState {
    uint16_t model_id{0u};
    uint16_t dist_mm{0u};
    uint8_t range_status{0u};
    bool valid{false};
};

class Tof400c {
public:
    Tof400c() noexcept = default;

    static void ParseResult(const uint8_t raw17[kTof400cResultLen], Tof400cState &out) noexcept;

    bsp_status_t Init(const Tof400cConfig &cfg) noexcept;
    bsp_status_t Poll() noexcept;

    const Tof400cState &State() const noexcept { return state_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    Tof400cConfig cfg_{};
    bsp_i2c_dev_t *i2c_{nullptr};
    Tof400cState state_{};
    bool initialized_{false};
};

} // namespace jf
