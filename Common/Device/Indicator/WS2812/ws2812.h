/**
 * @file ws2812.h
 * @brief WS2812 可编程 RGB 彩灯 SPI 编码驱动（3 MHz SPI 下每 4 位编码 1 位归零码）。
 *
 * 硬件提示：在 STM32H7 上使用 SPI6/BDMA 时，调用方应通过 tx_buf 传入位于 RAM_D3 的静态缓冲区。
 */

#ifndef WS2812_H
#define WS2812_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_spi.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WS2812_BYTES_PER_LED 12u
#define WS2812_RESET_BYTES   64u
#define WS2812_BUF_SIZE(n)   ((size_t)(n) * WS2812_BYTES_PER_LED + 2u * WS2812_RESET_BYTES)

typedef struct
{
    bsp_spi_bus_t spi_bus;
    bsp_spi_xfer_mode_t spi_mode;
    uint16_t led_count;
    uint8_t *tx_buf;
    size_t tx_buf_size;
} ws2812_cfg_t;

typedef struct
{
    bsp_spi_dev_t *spi;
    uint16_t led_count;
    uint8_t *tx_buf;
    uint16_t tx_len;
    bool initialized;
} ws2812_t;

/* 纯编码函数：将单颗灯 RGB 写入 12 字节 SPI 码流（GRB 顺序，'0'->0b1000，'1'->0b1100）。 */
void ws2812_encode_rgb(uint8_t r, uint8_t g, uint8_t b, uint8_t out12[WS2812_BYTES_PER_LED]);

bsp_status_t ws2812_init(ws2812_t *dev, const ws2812_cfg_t *cfg);
bsp_status_t ws2812_set_pixel(ws2812_t *dev, uint16_t index, uint8_t r, uint8_t g, uint8_t b);
bsp_status_t ws2812_fill(ws2812_t *dev, uint8_t r, uint8_t g, uint8_t b);
bsp_status_t ws2812_flush(ws2812_t *dev);

/* HSV 转 RGB（h_deg=[0,360), s=[0,1], v=[0,1]）。 */
void ws2812_hsv_to_rgb(float h_deg, float s, float v,
                       uint8_t *r_out, uint8_t *g_out, uint8_t *b_out);

/* 多模块位掩码优先级状态灯仲裁（OK < BUSY < WARNING < ERROR）。 */
typedef enum
{
    WS2812_STATUS_OK = 0u,
    WS2812_STATUS_BUSY,
    WS2812_STATUS_WARNING,
    WS2812_STATUS_ERROR
} ws2812_status_level_t;

ws2812_status_level_t ws2812_arbitrate_status(uint32_t busy_mask, uint32_t warn_mask,
                                              uint32_t error_mask,
                                              uint8_t *r_out, uint8_t *g_out, uint8_t *b_out);


#ifdef __cplusplus
}
#endif

#endif
