/**
 * @file icm20602.hpp
 * @brief ICM-20602 六轴 SPI IMU 驱动（WHO_AM_I=0x12，±8g / ±2000°/s 突发读取）。
 */

#pragma once

#include <cstdint>

#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "bsp_status.h"
#include "imu_sample.hpp"

namespace jf {

inline constexpr uint8_t kIcm20602WhoAmI = 0x12u;

struct Icm20602Config {
    bsp_spi_bus_t spi_bus{BSP_SPI_1};
    bsp_gpio_pin_t cs_pin{BSP_GPIO_PIN_NONE};
};

struct Icm20602State {
    float accel_m_s2[3]{0.0f, 0.0f, 0.0f};
    float gyro_rad_s[3]{0.0f, 0.0f, 0.0f};
    float temp_c{0.0f};
    float gyro_bias[3]{0.0f, 0.0f, 0.0f};
    bool valid{false};
};

class Icm20602 final : public IImu {
public:
    Icm20602() noexcept = default;

    /* 解码 14 字节大端突发数据（±8g / ±2000°/s），可选扣减陀螺零偏 [rad/s]。 */
    static void ParseRaw14(const uint8_t raw14[14], const float gyro_bias[3],
                           Icm20602State &out) noexcept;

    bsp_status_t Init(const Icm20602Config &cfg) noexcept;
    bsp_status_t Read() noexcept;
    void SetGyroBias(const float bias_rad_s[3]) noexcept;

    const Icm20602State &State() const noexcept { return state_; }

    bool ReadSample(ImuSample &out) noexcept override;
    bool IsOnline() const noexcept override { return initialized_; }

private:
    bsp_status_t WriteReg(uint8_t reg, uint8_t val) noexcept;

    Icm20602Config cfg_{};
    bsp_spi_dev_t *spi_{nullptr};
    Icm20602State state_{};
    bool initialized_{false};
};

} // namespace jf
