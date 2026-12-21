/**
 * @file oled.c
 * @brief SSD1306 128x64 I2C OLED 显示驱动实现（页优先显存 + 按页突发刷屏）。
 */

#include "oled.h"
#include "oled_font.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define OLED_CTRL_CMD  0x00u
#define OLED_CTRL_DATA 0x40u

static bsp_status_t oled_write_cmds(oled_t *dev, const uint8_t *cmds, uint16_t count)
{
    uint8_t buf[32];
    if (count == 0u || count >= sizeof(buf))
        return BSP_ERR_INVALID_ARG;

    buf[0] = OLED_CTRL_CMD;
    memcpy(&buf[1], cmds, count);
    return bsp_i2c_transmit(dev->i2c, buf, (uint16_t)(count + 1u));
}

bsp_status_t oled_init(oled_t *dev, const oled_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));

    const bsp_i2c_cfg_t icfg = {
        .bus = cfg->bus,
        .dev_addr_7bit = (cfg->dev_addr_7bit == 0u) ? OLED_DEFAULT_I2C_ADDR : cfg->dev_addr_7bit,
        .mode = BSP_I2C_MODE_BLOCKING,
        .timeout_ms = (cfg->timeout_ms == 0u) ? OLED_DEFAULT_TIMEOUT_MS : cfg->timeout_ms,
        .done_cb = NULL,
        .ctx = NULL,
    };
    dev->i2c = bsp_i2c_open(&icfg);
    if (dev->i2c == NULL)
        return BSP_ERR_IO;

    /* SSD1306 128x64 页寻址模式标准初始化序列 */
    static const uint8_t s_init_cmds[] = {
        0xAEu,        /* 关闭显示 */
        0x20u, 0x02u, /* 页寻址模式（Page Addressing Mode） */
        0xB0u,        /* 起始页地址 0 */
        0xC8u,        /* COM 反向扫描（上下不翻转） */
        0x00u, 0x10u, /* 起始列地址低/高半字节 = 0 */
        0x40u,        /* 显示起始行 = 0 */
        0x81u, 0xFFu, /* 最大对比度 */
        0xA1u,        /* 段重映射（左右不翻转） */
        0xA6u,        /* 正常极性显示 */
        0xA8u, 0x3Fu, /* 复用率 64 */
        0xA4u,        /* 输出跟随 GDDRAM */
        0xD3u, 0x00u, /* 显示偏移 = 0 */
        0xD5u, 0xF0u, /* 显示时钟分频与振荡频率 */
        0xD9u, 0x22u, /* 预充电周期 */
        0xDAu, 0x12u, /* COM 引脚硬件配置 */
        0xDBu, 0x20u, /* VCOMH 电平 0.77 x Vcc */
        0x8Du, 0x14u, /* 启用内部电荷泵 */
        0xAFu,        /* 打开显示 */
    };

    const bsp_status_t st = oled_write_cmds(dev, s_init_cmds, (uint16_t)sizeof(s_init_cmds));
    if (st != BSP_OK)
        return st;

    dev->col_offset = cfg->col_offset;
    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t oled_display_on(oled_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_NOT_READY;
    static const uint8_t s_on_cmds[] = {0x8Du, 0x14u, 0xAFu};
    return oled_write_cmds(dev, s_on_cmds, (uint16_t)sizeof(s_on_cmds));
}

bsp_status_t oled_display_off(oled_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_NOT_READY;
    static const uint8_t s_off_cmds[] = {0x8Du, 0x10u, 0xAEu};
    return oled_write_cmds(dev, s_off_cmds, (uint16_t)sizeof(s_off_cmds));
}

void oled_fill(oled_t *dev, oled_pen_t pen)
{
    if (dev == NULL)
        return;
    if (pen == OLED_PEN_CLEAR)
    {
        memset(dev->gram, 0x00, sizeof(dev->gram));
        return;
    }
    if (pen == OLED_PEN_WRITE)
    {
        memset(dev->gram, 0xFF, sizeof(dev->gram));
        return;
    }
    for (uint8_t page = 0u; page < OLED_PAGE_COUNT; ++page)
    {
        for (uint8_t col = 0u; col < OLED_WIDTH; ++col)
            dev->gram[page][col] ^= 0xFFu;
    }
}

void oled_draw_point(oled_t *dev, int16_t x, int16_t y, oled_pen_t pen)
{
    if (dev == NULL || x < 0 || x >= (int16_t)OLED_WIDTH || y < 0 || y >= (int16_t)OLED_HEIGHT)
        return;

    const uint8_t page = (uint8_t)(y >> 3);
    const uint8_t mask = (uint8_t)(1u << (y & 7));
    switch (pen)
    {
    case OLED_PEN_WRITE:
        dev->gram[page][x] |= mask;
        break;
    case OLED_PEN_INVERT:
        dev->gram[page][x] ^= mask;
        break;
    case OLED_PEN_CLEAR:
    default:
        dev->gram[page][x] &= (uint8_t)(~mask);
        break;
    }
}

void oled_draw_line(oled_t *dev, uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, oled_pen_t pen)
{
    if (dev == NULL)
        return;

    int16_t x = (int16_t)x1;
    int16_t y = (int16_t)y1;
    const int16_t dx = (x2 >= x1) ? (int16_t)(x2 - x1) : (int16_t)(x1 - x2);
    const int16_t dy = (y2 >= y1) ? (int16_t)(y2 - y1) : (int16_t)(y1 - y2);
    const int16_t sx = (x1 < x2) ? 1 : -1;
    const int16_t sy = (y1 < y2) ? 1 : -1;
    int16_t err = dx - dy;

    for (;;)
    {
        oled_draw_point(dev, x, y, pen);
        if (x == (int16_t)x2 && y == (int16_t)y2)
            return;
        const int16_t e2 = err * 2;
        if (e2 > -dy)
        {
            err -= dy;
            x += sx;
        }
        if (e2 < dx)
        {
            err += dx;
            y += sy;
        }
    }
}

void oled_show_char(oled_t *dev, uint8_t row, uint8_t col, char ch)
{
    if (dev == NULL || row > OLED_MAX_CHAR_ROW || col > OLED_MAX_CHAR_COL ||
        ch < ' ' || ch > '~')
        return;

    uint8_t x = (uint8_t)(col * OLED_CHAR_WIDTH);
    const uint8_t y0 = (uint8_t)(row * OLED_CHAR_HEIGHT);
    uint8_t y = y0;
    const uint8_t glyph_idx = (uint8_t)(ch - ' ');

    for (uint8_t t = 0u; t < 12u; ++t)
    {
        uint8_t bits = s_oled_asc2_1206[glyph_idx][t];
        for (uint8_t bit = 0u; bit < 8u; ++bit)
        {
            oled_draw_point(dev, (int16_t)x, (int16_t)y,
                            (bits & 0x80u) ? OLED_PEN_WRITE : OLED_PEN_CLEAR);
            bits <<= 1;
            y++;
            if ((uint8_t)(y - y0) == OLED_CHAR_HEIGHT)
            {
                y = y0;
                x++;
                break;
            }
        }
    }
}

void oled_show_string(oled_t *dev, uint8_t row, uint8_t col, const char *str)
{
    if (dev == NULL || str == NULL)
        return;

    for (uint16_t i = 0u; str[i] != '\0' && row <= OLED_MAX_CHAR_ROW; ++i)
    {
        oled_show_char(dev, row, col, str[i]);
        col++;
        if (col > OLED_MAX_CHAR_COL)
        {
            col = 0u;
            row++;
        }
    }
}

void oled_printf(oled_t *dev, uint8_t row, uint8_t col, const char *fmt, ...)
{
    if (dev == NULL || fmt == NULL || row > OLED_MAX_CHAR_ROW || col > OLED_MAX_CHAR_COL)
        return;

    char line_buf[OLED_MAX_CHAR_COL + 2u];
    const size_t remain = (size_t)(OLED_MAX_CHAR_COL + 1u - col);

    va_list ap;
    va_start(ap, fmt);
    (void)vsnprintf(line_buf, remain + 1u, fmt, ap);
    va_end(ap);

    oled_show_string(dev, row, col, line_buf);
}

bsp_status_t oled_refresh(oled_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_NOT_READY;

    uint8_t page_buf[1u + OLED_WIDTH];
    page_buf[0] = OLED_CTRL_DATA;

    for (uint8_t page = 0u; page < OLED_PAGE_COUNT; ++page)
    {
        const uint8_t col_lo = (uint8_t)(dev->col_offset & 0x0Fu);
        const uint8_t col_hi = (uint8_t)(0x10u | ((dev->col_offset >> 4) & 0x0Fu));
        const uint8_t pos_cmds[3] = {(uint8_t)(0xB0u + page), col_hi, col_lo};
        bsp_status_t st = oled_write_cmds(dev, pos_cmds, (uint16_t)sizeof(pos_cmds));
        if (st != BSP_OK)
            return st;

        memcpy(&page_buf[1], dev->gram[page], OLED_WIDTH);
        st = bsp_i2c_transmit(dev->i2c, page_buf, (uint16_t)sizeof(page_buf));
        if (st != BSP_OK)
            return st;
    }
    return BSP_OK;
}

bsp_status_t oled_show_logo(oled_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_NOT_READY;

    oled_fill(dev, OLED_PEN_CLEAR);
    for (uint8_t y = 0u; y < OLED_HEIGHT; y += 8u)
    {
        for (uint8_t x = 0u; x < OLED_WIDTH; ++x)
        {
            uint8_t bits = s_oled_logo_bmp[x][y >> 3];
            for (uint8_t i = 0u; i < 8u; ++i)
            {
                oled_draw_point(dev, (int16_t)x, (int16_t)(y + i),
                                (bits & 0x80u) ? OLED_PEN_WRITE : OLED_PEN_CLEAR);
                bits <<= 1;
            }
        }
    }
    return oled_refresh(dev);
}

void oled_draw_rect(oled_t *dev, int16_t x, int16_t y, uint8_t w, uint8_t h, bool filled, oled_pen_t pen)
{
    if (dev == NULL || w == 0u || h == 0u)
        return;

    if (filled)
    {
        for (int16_t yy = y; yy < (int16_t)(y + h); ++yy)
        {
            for (int16_t xx = x; xx < (int16_t)(x + w); ++xx)
                oled_draw_point(dev, xx, yy, pen);
        }
        return;
    }

    for (int16_t xx = x; xx < (int16_t)(x + w); ++xx)
    {
        oled_draw_point(dev, xx, y, pen);
        oled_draw_point(dev, xx, (int16_t)(y + h - 1u), pen);
    }
    for (int16_t yy = y; yy < (int16_t)(y + h); ++yy)
    {
        oled_draw_point(dev, x, yy, pen);
        oled_draw_point(dev, (int16_t)(x + w - 1u), yy, pen);
    }
}

void oled_draw_circle(oled_t *dev, int16_t cx, int16_t cy, uint8_t radius, bool filled, oled_pen_t pen)
{
    if (dev == NULL)
        return;

    int16_t x = (int16_t)radius;
    int16_t y = 0;
    int16_t err = 1 - x;

    while (x >= y)
    {
        if (filled)
        {
            for (int16_t i = (int16_t)(cx - x); i <= (int16_t)(cx + x); ++i)
            {
                oled_draw_point(dev, i, (int16_t)(cy + y), pen);
                oled_draw_point(dev, i, (int16_t)(cy - y), pen);
            }
            for (int16_t i = (int16_t)(cx - y); i <= (int16_t)(cx + y); ++i)
            {
                oled_draw_point(dev, i, (int16_t)(cy + x), pen);
                oled_draw_point(dev, i, (int16_t)(cy - x), pen);
            }
        }
        else
        {
            oled_draw_point(dev, (int16_t)(cx + x), (int16_t)(cy + y), pen);
            oled_draw_point(dev, (int16_t)(cx + y), (int16_t)(cy + x), pen);
            oled_draw_point(dev, (int16_t)(cx - y), (int16_t)(cy + x), pen);
            oled_draw_point(dev, (int16_t)(cx - x), (int16_t)(cy + y), pen);
            oled_draw_point(dev, (int16_t)(cx - x), (int16_t)(cy - y), pen);
            oled_draw_point(dev, (int16_t)(cx - y), (int16_t)(cy - x), pen);
            oled_draw_point(dev, (int16_t)(cx + y), (int16_t)(cy - x), pen);
            oled_draw_point(dev, (int16_t)(cx + x), (int16_t)(cy - y), pen);
        }

        y += 1;
        if (err < 0)
        {
            err += 2 * y + 1;
        }
        else
        {
            x -= 1;
            err += 2 * (y - x + 1);
        }
    }
}
