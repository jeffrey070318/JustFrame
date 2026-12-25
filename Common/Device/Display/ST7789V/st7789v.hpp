/**
 * @file st7789v.hpp
 * @brief ST7789V SPI RGB565 彩色 LCD 驱动（横竖 4 方向、窗口设置、填充矩形、画点与画线）。
 */

#pragma once

#include <cstdint>
#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "bsp_status.h"

namespace jf {

/* rotation 取值 0..3 对应 0/90/180/270 度；rst_pin/blk_pin 可填 BSP_GPIO_PIN_NONE。 */
struct St7789vConfig {
    bsp_spi_bus_t spi_bus{BSP_SPI_1};
    bsp_gpio_pin_t cs_pin{BSP_GPIO_PIN_NONE};
    bsp_gpio_pin_t dc_pin{BSP_GPIO_PIN_NONE};
    bsp_gpio_pin_t rst_pin{BSP_GPIO_PIN_NONE};
    bsp_gpio_pin_t blk_pin{BSP_GPIO_PIN_NONE};
    uint16_t width{240u};
    uint16_t height{240u};
    uint16_t x_offset{0u};
    uint16_t y_offset{0u};
    uint8_t rotation{0u};
};

class St7789v {
public:
    St7789v() noexcept = default;

    static constexpr uint16_t Rgb565(uint8_t r, uint8_t g, uint8_t b) noexcept {
        return static_cast<uint16_t>(
            ((static_cast<uint16_t>(r) & 0xF8u) << 8) |
            ((static_cast<uint16_t>(g) & 0xFCu) << 3) |
            (static_cast<uint16_t>(b) >> 3));
    }

    bsp_status_t Init(const St7789vConfig &cfg) noexcept;
    bsp_status_t SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) noexcept;
    bsp_status_t FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t rgb565) noexcept;
    bsp_status_t DrawPixel(uint16_t x, uint16_t y, uint16_t rgb565) noexcept;
    bsp_status_t DrawLine(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t rgb565) noexcept;

private:
    bsp_status_t WriteCmd(uint8_t cmd) noexcept;
    bsp_status_t WriteData(const uint8_t *data, uint16_t len) noexcept;

    St7789vConfig cfg_{};
    bsp_spi_dev_t *spi_{nullptr};
    bool initialized_{false};
};

} // namespace jf
