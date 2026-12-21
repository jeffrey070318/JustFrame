/**
 * @file ws2812.c
 * @brief WS2812 SPI 码流编码与发送实现。
 */

#include "ws2812.h"
#include <string.h>

static void ws2812_encode_byte(uint8_t val, uint8_t out4[4])
{
    /* 每字节 8 位拆为 4 个 SPI 字节，高位在前：bit=1 -> 0xC (1100b)，bit=0 -> 0x8 (1000b)。 */
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const uint8_t hi = (val & (uint8_t)(1u << (7u - 2u * i))) != 0u ? 0xCu : 0x8u;
        const uint8_t lo = (val & (uint8_t)(1u << (6u - 2u * i))) != 0u ? 0xCu : 0x8u;
        out4[i] = (uint8_t)((hi << 4) | lo);
    }
}

void ws2812_encode_rgb(uint8_t r, uint8_t g, uint8_t b, uint8_t out12[WS2812_BYTES_PER_LED])
{
    if (out12 == NULL)
        return;
    ws2812_encode_byte(g, out12);
    ws2812_encode_byte(r, out12 + 4u);
    ws2812_encode_byte(b, out12 + 8u);
}

bsp_status_t ws2812_init(ws2812_t *dev, const ws2812_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->led_count == 0u || cfg->tx_buf == NULL)
        return BSP_ERR_INVALID_ARG;

    const size_t need = WS2812_BUF_SIZE(cfg->led_count);
    if (cfg->tx_buf_size < need || need > 0xFFFFu)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    memset(cfg->tx_buf, 0, need);

    const bsp_spi_cfg_t scfg = {
        .bus = cfg->spi_bus,
        .cs_pin = BSP_GPIO_PIN_NONE,
        .cs_active_low = true,
        .mode = cfg->spi_mode,
        .timeout_ms = 10u,
        .done_cb = NULL,
        .ctx = NULL,
    };
    dev->spi = bsp_spi_open(&scfg);
    if (dev->spi == NULL)
        return BSP_ERR_IO;

    dev->led_count = cfg->led_count;
    dev->tx_buf = cfg->tx_buf;
    dev->tx_len = (uint16_t)need;
    dev->initialized = true;
    (void)ws2812_fill(dev, 0u, 0u, 0u);
    return BSP_OK;
}

bsp_status_t ws2812_set_pixel(ws2812_t *dev, uint16_t index, uint8_t r, uint8_t g, uint8_t b)
{
    if (dev == NULL || !dev->initialized || index >= dev->led_count)
        return BSP_ERR_INVALID_ARG;

    uint8_t *slot = dev->tx_buf + WS2812_RESET_BYTES + (size_t)index * WS2812_BYTES_PER_LED;
    ws2812_encode_rgb(r, g, b, slot);
    return BSP_OK;
}

bsp_status_t ws2812_fill(ws2812_t *dev, uint8_t r, uint8_t g, uint8_t b)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    for (uint16_t i = 0u; i < dev->led_count; ++i)
        (void)ws2812_set_pixel(dev, i, r, g, b);
    return BSP_OK;
}

bsp_status_t ws2812_flush(ws2812_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;
    return bsp_spi_transmit(dev->spi, dev->tx_buf, dev->tx_len);
}

void ws2812_hsv_to_rgb(float h_deg, float s, float v,
                       uint8_t *r_out, uint8_t *g_out, uint8_t *b_out)
{
    if (r_out == NULL || g_out == NULL || b_out == NULL)
        return;

    while (h_deg < 0.0f) h_deg += 360.0f;
    while (h_deg >= 360.0f) h_deg -= 360.0f;
    if (s < 0.0f) s = 0.0f;
    if (s > 1.0f) s = 1.0f;
    if (v < 0.0f) v = 0.0f;
    if (v > 1.0f) v = 1.0f;

    const float c = v * s;
    const float h_sec = h_deg / 60.0f;
    const int sec = (int)h_sec;
    const float f = h_sec - (float)sec;
    const float p = v - c;
    const float q = v - c * f;
    const float t = v - c * (1.0f - f);

    float rf = 0.0f, gf = 0.0f, bf = 0.0f;
    if (sec == 0)      { rf = v; gf = t; bf = p; }
    else if (sec == 1) { rf = q; gf = v; bf = p; }
    else if (sec == 2) { rf = p; gf = v; bf = t; }
    else if (sec == 3) { rf = p; gf = q; bf = v; }
    else if (sec == 4) { rf = t; gf = p; bf = v; }
    else               { rf = v; gf = p; bf = q; }

    *r_out = (uint8_t)(rf * 255.0f + 0.5f);
    *g_out = (uint8_t)(gf * 255.0f + 0.5f);
    *b_out = (uint8_t)(bf * 255.0f + 0.5f);
}

ws2812_status_level_t ws2812_arbitrate_status(uint32_t busy_mask, uint32_t warn_mask,
                                              uint32_t error_mask,
                                              uint8_t *r_out, uint8_t *g_out, uint8_t *b_out)
{
    ws2812_status_level_t lv = WS2812_STATUS_OK;
    uint8_t r = 0u, g = 40u, b = 0u; /* OK: 绿 */

    if (error_mask != 0u)
    {
        lv = WS2812_STATUS_ERROR;
        r = 60u; g = 0u; b = 0u; /* ERROR: 红 */
    }
    else if (warn_mask != 0u)
    {
        lv = WS2812_STATUS_WARNING;
        r = 50u; g = 35u; b = 0u; /* WARNING: 黄 */
    }
    else if (busy_mask != 0u)
    {
        lv = WS2812_STATUS_BUSY;
        r = 0u; g = 25u; b = 50u; /* BUSY: 青蓝 */
    }

    if (r_out != NULL) *r_out = r;
    if (g_out != NULL) *g_out = g;
    if (b_out != NULL) *b_out = b;
    return lv;
}
