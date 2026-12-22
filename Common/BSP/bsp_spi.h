/**
 * @file bsp_spi.h
 * @brief 平台无关 SPI 主机从设备接口，统一阻塞/中断/DMA 收发及片选管理。
 */

#ifndef BSP_SPI_H
#define BSP_SPI_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    BSP_SPI_1 = 1,
    BSP_SPI_2 = 2,
    BSP_SPI_3 = 3,
    BSP_SPI_4 = 4,
    BSP_SPI_5 = 5,
    BSP_SPI_6 = 6,
    BSP_SPI_MAX
} bsp_spi_bus_t;

typedef enum
{
    BSP_SPI_MODE_BLOCKING = 0,
    BSP_SPI_MODE_IT,
    BSP_SPI_MODE_DMA
} bsp_spi_xfer_mode_t;

typedef struct bsp_spi_dev bsp_spi_dev_t;

/* 异步传输完成回调，在 SPI/DMA 中断上下文执行，禁止阻塞。 */
typedef void (*bsp_spi_done_cb_t)(void *ctx);

/* 从设备配置：cs_pin 为 BSP_GPIO_PIN_NONE 时不自动操作片选；cs_active_low 为 true 表示低电平有效。 */
typedef struct
{
    bsp_spi_bus_t bus;
    bsp_gpio_pin_t cs_pin;
    bool cs_active_low;
    bsp_spi_xfer_mode_t mode;
    uint32_t timeout_ms;
    bsp_spi_done_cb_t done_cb;
    void *ctx;
} bsp_spi_cfg_t;

bsp_spi_dev_t *bsp_spi_open(const bsp_spi_cfg_t *cfg);
bsp_status_t bsp_spi_set_mode(bsp_spi_dev_t *dev, bsp_spi_xfer_mode_t mode);

/* 单向发送、单向接收、全双工收发；DMA 模式下部分总线（如 H7 SPI6/BDMA）要求缓冲区位于对应 DMA 可达内存域。 */
bsp_status_t bsp_spi_transmit(bsp_spi_dev_t *dev, const uint8_t *tx, uint16_t len);
bsp_status_t bsp_spi_receive(bsp_spi_dev_t *dev, uint8_t *rx, uint16_t len);
bsp_status_t bsp_spi_transceive(bsp_spi_dev_t *dev, const uint8_t *tx, uint8_t *rx, uint16_t len);


#ifdef __cplusplus
}
#endif

#endif
