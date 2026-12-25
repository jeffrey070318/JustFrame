/**
 * @file st7789v.cpp
 * @brief ST7789V SPI RGB565 彩色 LCD 驱动实现。
 */

#include "st7789v.hpp"
#include <cstdlib>
#include "bsp_dwt.h"

namespace jf {

bsp_status_t St7789v::WriteCmd(uint8_t cmd) noexcept {
    (void)bsp_gpio_write(cfg_.dc_pin, false);
    return bsp_spi_transmit(spi_, &cmd, 1u);
}

bsp_status_t St7789v::WriteData(const uint8_t *data, uint16_t len) noexcept {
    (void)bsp_gpio_write(cfg_.dc_pin, true);
    return bsp_spi_transmit(spi_, data, len);
}

bsp_status_t St7789v::Init(const St7789vConfig &cfg) noexcept {
    if (cfg.dc_pin == BSP_GPIO_PIN_NONE || cfg.width == 0u || cfg.height == 0u) {
        return BSP_ERR_INVALID_ARG;
    }

    *this = St7789v{};
    cfg_ = cfg;

    bsp_spi_cfg_t scfg{};
    scfg.bus = cfg.spi_bus;
    scfg.cs_pin = cfg.cs_pin;
    scfg.cs_active_low = true;
    scfg.mode = BSP_SPI_MODE_BLOCKING;
    scfg.timeout_ms = 20u;

    spi_ = bsp_spi_open(&scfg);
    if (spi_ == nullptr) {
        return BSP_ERR_IO;
    }

    if (cfg.rst_pin != BSP_GPIO_PIN_NONE) {
        (void)bsp_gpio_write(cfg.rst_pin, false);
        bsp_dwt_delay_us(10000u);
        (void)bsp_gpio_write(cfg.rst_pin, true);
        bsp_dwt_delay_us(10000u);
    }

    static constexpr uint8_t kMadctl[4] = {0x00u, 0x60u, 0xC0u, 0xA0u};
    const uint8_t colmod = 0x55u;
    const uint8_t madctl = kMadctl[cfg.rotation & 0x03u];

    (void)WriteCmd(0x11u);
    (void)WriteCmd(0x36u);
    (void)WriteData(&madctl, 1u);
    (void)WriteCmd(0x3Au);
    (void)WriteData(&colmod, 1u);
    (void)WriteCmd(0x21u);
    (void)WriteCmd(0x29u);

    if (cfg.blk_pin != BSP_GPIO_PIN_NONE) {
        (void)bsp_gpio_write(cfg.blk_pin, true);
    }

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t St7789v::SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) noexcept {
    if (!initialized_ || x0 > x1 || y0 > y1 || x1 >= cfg_.width || y1 >= cfg_.height) {
        return BSP_ERR_INVALID_ARG;
    }

    const uint16_t sx = static_cast<uint16_t>(x0 + cfg_.x_offset);
    const uint16_t ex = static_cast<uint16_t>(x1 + cfg_.x_offset);
    const uint16_t sy = static_cast<uint16_t>(y0 + cfg_.y_offset);
    const uint16_t ey = static_cast<uint16_t>(y1 + cfg_.y_offset);

    const uint8_t col[4] = {
        static_cast<uint8_t>(sx >> 8), static_cast<uint8_t>(sx),
        static_cast<uint8_t>(ex >> 8), static_cast<uint8_t>(ex)
    };
    const uint8_t row[4] = {
        static_cast<uint8_t>(sy >> 8), static_cast<uint8_t>(sy),
        static_cast<uint8_t>(ey >> 8), static_cast<uint8_t>(ey)
    };

    bsp_status_t st = WriteCmd(0x2Au);
    if (st != BSP_OK) {
        return st;
    }
    st = WriteData(col, 4u);
    if (st != BSP_OK) {
        return st;
    }
    st = WriteCmd(0x2Bu);
    if (st != BSP_OK) {
        return st;
    }
    st = WriteData(row, 4u);
    if (st != BSP_OK) {
        return st;
    }
    return WriteCmd(0x2Cu);
}

bsp_status_t St7789v::FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                               uint16_t rgb565) noexcept {
    if (!initialized_ || w == 0u || h == 0u ||
        static_cast<uint32_t>(x) + w > cfg_.width ||
        static_cast<uint32_t>(y) + h > cfg_.height) {
        return BSP_ERR_INVALID_ARG;
    }

    bsp_status_t st = SetWindow(x, y, static_cast<uint16_t>(x + w - 1u),
                                static_cast<uint16_t>(y + h - 1u));
    if (st != BSP_OK) {
        return st;
    }

    uint8_t chunk[64];
    for (uint8_t i = 0u; i < 32u; ++i) {
        chunk[i * 2u] = static_cast<uint8_t>(rgb565 >> 8);
        chunk[i * 2u + 1u] = static_cast<uint8_t>(rgb565 & 0xFFu);
    }

    uint32_t rem = static_cast<uint32_t>(w) * static_cast<uint32_t>(h);
    while (rem > 0u) {
        const uint16_t px = (rem > 32u) ? 32u : static_cast<uint16_t>(rem);
        st = WriteData(chunk, static_cast<uint16_t>(px * 2u));
        if (st != BSP_OK) {
            return st;
        }
        rem -= px;
    }
    return BSP_OK;
}

bsp_status_t St7789v::DrawPixel(uint16_t x, uint16_t y, uint16_t rgb565) noexcept {
    return FillRect(x, y, 1u, 1u, rgb565);
}

bsp_status_t St7789v::DrawLine(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1,
                               uint16_t rgb565) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    int32_t ix0 = static_cast<int32_t>(x0);
    int32_t iy0 = static_cast<int32_t>(y0);
    const int32_t ix1 = static_cast<int32_t>(x1);
    const int32_t iy1 = static_cast<int32_t>(y1);
    const int32_t dx = std::abs(ix1 - ix0);
    const int32_t sx = (ix0 < ix1) ? 1 : -1;
    const int32_t dy = -std::abs(iy1 - iy0);
    const int32_t sy = (iy0 < iy1) ? 1 : -1;
    int32_t err = dx + dy;

    while (true) {
        (void)DrawPixel(static_cast<uint16_t>(ix0), static_cast<uint16_t>(iy0), rgb565);
        if (ix0 == ix1 && iy0 == iy1) {
            break;
        }
        const int32_t e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            ix0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            iy0 += sy;
        }
    }
    return BSP_OK;
}

} // namespace jf
