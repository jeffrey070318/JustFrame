/**
 * @file st7789v.h
 * @brief ST7789V SPI RGB565 彩色 LCD 驱动（横竖 4 方向、窗口设置、填充矩形、画点/画线）。
 */

#ifndef ST7789V_H
#define ST7789V_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    bsp_spi_bus_t spi_bus;
    bsp_gpio_pin_t cs_pin;
    bsp_gpio_pin_t dc_pin;
    bsp_gpio_pin_t rst_pin; /* BSP_GPIO_PIN_NONE 表示无复位脚 */
    bsp_gpio_pin_t blk_pin; /* BSP_GPIO_PIN_NONE 表示背光常亮 */
    uint16_t width;
    uint16_t height;
    uint16_t x_offset;
    uint16_t y_offset;
    uint8_t rotation;       /* 0..3 对应 0/90/180/270 度 */
} st7789v_cfg_t;

typedef struct
{
    st7789v_cfg_t cfg;
    bsp_spi_dev_t *spi;
    bool initialized;
} st7789v_t;

static inline uint16_t st7789v_rgb565(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t)((((uint16_t)r & 0xF8u) << 8) |
                      (((uint16_t)g & 0xFCu) << 3) |
                      ((uint16_t)b >> 3));
}

bsp_status_t st7789v_init(st7789v_t *dev, const st7789v_cfg_t *cfg);
bsp_status_t st7789v_set_window(st7789v_t *dev, uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);
bsp_status_t st7789v_fill_rect(st7789v_t *dev, uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t rgb565);
bsp_status_t st7789v_draw_pixel(st7789v_t *dev, uint16_t x, uint16_t y, uint16_t rgb565);
bsp_status_t st7789v_draw_line(st7789v_t *dev, uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t rgb565);


#ifdef __cplusplus
}
#endif

#endif
