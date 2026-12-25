/**
 * @file ist8310.hpp
 * @brief IST8310 三轴磁力计 I2C 驱动（默认 7 位地址 0x0E，WHO_AM_I=0x10，灵敏度 0.3 uT/LSB）。
 */

#pragma once

#include <cstdint>
#include "bsp_gpio.h"
#include "bsp_i2c.h"
#include "bsp_status.h"

namespace jf {

inline constexpr uint8_t kIst8310I2cAddr = 0x0Eu;
inline constexpr uint8_t kIst8310WhoAmI = 0x10u;

struct Ist8310Config {
    bsp_i2c_bus_t bus{BSP_I2C_1};
    uint8_t dev_addr_7bit{kIst8310I2cAddr};      /* 0 时默认 0x0E */
    bsp_gpio_pin_t rst_pin{BSP_GPIO_PIN_NONE};   /* BSP_GPIO_PIN_NONE 表示不控制硬件复位脚 */
    uint32_t timeout_ms{20u};
};

struct Ist8310State {
    float mag_ut[3]{0.0f, 0.0f, 0.0f}; /* 三轴磁场强度 {mx, my, mz} [uT] */
    uint8_t chip_id{0u};
    bool valid{false};
};

class Ist8310 {
public:
    Ist8310() noexcept = default;

    static void ParseRaw(const uint8_t raw6[6], float mag_ut_out[3]) noexcept;

    bsp_status_t Init(const Ist8310Config &cfg) noexcept;
    bsp_status_t Read() noexcept;

    const Ist8310State &State() const noexcept { return state_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    Ist8310Config cfg_{};
    bsp_i2c_dev_t *i2c_{nullptr};
    Ist8310State state_{};
    bool initialized_{false};
};

} // namespace jf
