/**
 * @file ad9833.hpp
 * @brief AD9833 SPI 16 位 DDS 波形发生器驱动（支持正弦/三角/方波、28 位频率字与 12 位相位设置）。
 */

#pragma once

#include <cstdint>
#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "bsp_status.h"

namespace jf {

inline constexpr double kAd9833DefaultMclkHz = 25000000.0;

enum class Ad9833Wave : uint8_t {
    Sine = 0u,
    Triangle = 1u,
    Square = 2u,
};

struct Ad9833Config {
    bsp_spi_bus_t spi_bus{BSP_SPI_1};
    bsp_gpio_pin_t fsync_pin{BSP_GPIO_PIN_NONE};
    double mclk_hz{kAd9833DefaultMclkHz}; /* 主晶振频率 [Hz]（<=0 时默认 25 MHz） */
};

class Ad9833 {
public:
    Ad9833() noexcept = default;

    /* 纯公式换算：计算 28 位频率寄存器字与 12 位相位寄存器字。 */
    static uint32_t CalcFreqWord(double freq_hz, double mclk_hz) noexcept;
    static uint16_t CalcPhaseWord(float phase_deg) noexcept;

    bsp_status_t Init(const Ad9833Config &cfg) noexcept;
    bsp_status_t SetOutput(Ad9833Wave wave, double freq_hz, float phase_deg = 0.0f) noexcept;

    bool Initialized() const noexcept { return initialized_; }

private:
    bsp_status_t WriteReg(uint16_t word) noexcept;

    Ad9833Config cfg_{};
    bsp_spi_dev_t *spi_{nullptr};
    bool initialized_{false};
};

} // namespace jf
