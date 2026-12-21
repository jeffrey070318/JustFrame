/**
 * @file st7789v.c
 * @brief ST7789V SPI RGB565 彩色 LCD 驱动实现。
 */

#include "st7789v.h"
#include "bsp_dwt.h"
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

static bsp_status_t lcd_write_cmd(st7789v_t *dev, uint8_t cmd)
{
    (void)bsp_gpio_write(dev->cfg.dc_pin, false);
    return bsp_spi_transmit(dev->spi, &cmd, 1u);
}

static bsp_status_t lcd_write_data(st7789v_t *dev, const uint8_t *data, uint16_t len)
{
    (void)bsp_gpio_write(dev->cfg.dc_pin, true);
    return bsp_spi_transmit(dev->spi, data, len);
}

bsp_status_t st7789v_init(st7789v_t *dev, const st7789v_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->dc_pin == BSP_GPIO_PIN_NONE ||
        cfg->width == 0u || cfg->height == 0u)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;

    const bsp_spi_cfg_t scfg = {
        .bus = cfg->spi_bus,
        .cs_pin = cfg->cs_pin,
        .cs_active_low = true,
        .mode = BSP_SPI_MODE_BLOCKING,
        .timeout_ms = 20u,
    };
    dev->spi = bsp_spi_open(&scfg);
    if (dev->spi == NULL)
        return BSP_ERR_IO;

    if (cfg->rst_pin != BSP_GPIO_PIN_NONE)
    {
        (void)bsp_gpio_write(cfg->rst_pin, false);
        bsp_dwt_delay_us(10000u);
        (void)bsp_gpio_write(cfg->rst_pin, true);
        bsp_dwt_delay_us(10000u);
    }

    static const uint8_t s_madctl[4] = {0x00u, 0x60u, 0xC0u, 0xA0u};
    const uint8_t colmod = 0x55u; /* RGB565 16-bit */
    const uint8_t madctl = s_madctl[cfg->rotation & 0x03u];

    (void)lcd_write_cmd(dev, 0x11u); /* Sleep Out */
    (void)lcd_write_cmd(dev, 0x36u);
    (void)lcd_write_data(dev, &madctl, 1u);
    (void)lcd_write_cmd(dev, 0x3Au);
    (void)lcd_write_data(dev, &colmod, 1u);
    (void)lcd_write_cmd(dev, 0x21u); /* Display Inversion On */
    (void)lcd_write_cmd(dev, 0x29u); /* Display On */

    if (cfg->blk_pin != BSP_GPIO_PIN_NONE)
        (void)bsp_gpio_write(cfg->blk_pin, true);

    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t st7789v_set_window(st7789v_t *dev, uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    if (dev == NULL || !dev->initialized || x0 > x1 || y0 > y1 ||
        x1 >= dev->cfg.width || y1 >= dev->cfg.height)
        return BSP_ERR_INVALID_ARG;

    const uint16_t sx = (uint16_t)(x0 + dev->cfg.x_offset);
    const uint16_t ex = (uint16_t)(x1 + dev->cfg.x_offset);
    const uint16_t sy = (uint16_t)(y0 + dev->cfg.y_offset);
    const uint16_t ey = (uint16_t)(y1 + dev->cfg.y_offset);

    const uint8_t col[4] = {(uint8_t)(sx >> 8), (uint8_t)sx, (uint8_t)(ex >> 8), (uint8_t)ex};
    const uint8_t row[4] = {(uint8_t)(sy >> 8), (uint8_t)sy, (uint8_t)(ey >> 8), (uint8_t)ey};

    bsp_status_t st = lcd_write_cmd(dev, 0x2Au);
    if (st != BSP_OK) return st;
    st = lcd_write_data(dev, col, 4u);
    if (st != BSP_OK) return st;
    st = lcd_write_cmd(dev, 0x2Bu);
    if (st != BSP_OK) return st;
    st = lcd_write_data(dev, row, 4u);
    if (st != BSP_OK) return st;
    return lcd_write_cmd(dev, 0x2Cu);
}

bsp_status_t st7789v_fill_rect(st7789v_t *dev, uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t rgb565)
{
    if (dev == NULL || !dev->initialized || w == 0u || h == 0u ||
        (uint32_t)x + w > dev->cfg.width || (uint32_t)y + h > dev->cfg.height)
        return BSP_ERR_INVALID_ARG;

    bsp_status_t st = st7789v_set_window(dev, x, y, (uint16_t)(x + w - 1u), (uint16_t)(y + h - 1u));
    if (st != BSP_OK)
        return st;

    uint8_t chunk[64];
    for (uint8_t i = 0u; i < 32u; ++i)
    {
        chunk[i * 2u] = (uint8_t)(rgb565 >> 8);
        chunk[i * 2u + 1u] = (uint8_t)(rgb565 & 0xFFu);
    }

    uint32_t rem = (uint32_t)w * (uint32_t)h;
    while (rem > 0u)
    {
        const uint16_t px = (rem > 32u) ? 32u : (uint16_t)rem;
        st = lcd_write_data(dev, chunk, (uint16_t)(px * 2u));
        if (st != BSP_OK)
            return st;
        rem -= px;
    }
    return BSP_OK;
}

bsp_status_t st7789v_draw_pixel(st7789v_t *dev, uint16_t x, uint16_t y, uint16_t rgb565)
{
    return st7789v_fill_rect(dev, x, y, 1u, 1u, rgb565);
}

bsp_status_t st7789v_draw_line(st7789v_t *dev, uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t rgb565)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    int32_t ix0 = (int32_t)x0;
    int32_t iy0 = (int32_t)y0;
    const int32_t ix1 = (int32_t)x1;
    const int32_t iy1 = (int32_t)y1;
    const int32_t dx = abs(ix1 - ix0);
    const int32_t sx = (ix0 < ix1) ? 1 : -1;
    const int32_t dy = -abs(iy1 - iy0);
    const int32_t sy = (iy0 < iy1) ? 1 : -1;
    int32_t err = dx + dy;

    while (true)
    {
        (void)st7789v_draw_pixel(dev, (uint16_t)ix0, (uint16_t)iy0, rgb565);
        if (ix0 == ix1 && iy0 == iy1)
            break;
        const int32_t e2 = 2 * err;
        if (e2 >= dy)
        {
            err += dy;
            ix0 += sx;
        }
        if (e2 <= dx)
        {
            err += dx;
            iy0 += sy;
        }
    }
    return BSP_OK;
}
