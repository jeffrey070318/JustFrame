/**
 * @file jf_bsp_spi.h
 * @brief 平台无关 SPI 主机从设备接口，统一阻塞/中断/DMA 收发及片选管理。
 */

#ifndef JF_BSP_SPI_H
#define JF_BSP_SPI_H

#include <stdint.h>
#include "jf_bsp_gpio.h"
#include "jf_bsp_status.h"

typedef enum
{
    JF_SPI_1 = 1,
    JF_SPI_2 = 2,
    JF_SPI_3 = 3,
    JF_SPI_4 = 4,
    JF_SPI_5 = 5,
    JF_SPI_6 = 6,
    JF_SPI_MAX
} jf_spi_bus_t;

typedef enum
{
    JF_SPI_MODE_BLOCKING = 0,
    JF_SPI_MODE_IT,
    JF_SPI_MODE_DMA
} jf_spi_xfer_mode_t;

typedef struct jf_spi_dev jf_spi_dev_t;

/* 异步传输完成回调，在 SPI/DMA 中断上下文执行，禁止阻塞。 */
typedef void (*jf_spi_done_cb_t)(void *ctx);

/* 从设备配置：cs_pin 为 JF_GPIO_PIN_NONE 时不自动操作片选；cs_active_low 默认为 true。 */
typedef struct
{
    jf_spi_bus_t bus;
    jf_gpio_pin_id_t cs_pin;
    bool cs_active_low;
    jf_spi_xfer_mode_t mode;
    uint32_t timeout_ms;
    jf_spi_done_cb_t done_cb;
    void *ctx;
} jf_spi_cfg_t;

jf_spi_dev_t *jf_spi_open(const jf_spi_cfg_t *cfg);
jf_status_t jf_spi_set_mode(jf_spi_dev_t *dev, jf_spi_xfer_mode_t mode);

/* 单向发送、单向接收、全双工收发；DMA 模式下部分总线（如 H7 SPI6/BDMA）要求缓冲区位于对应 DMA 可达内存域。 */
jf_status_t jf_spi_transmit(jf_spi_dev_t *dev, const uint8_t *tx, uint16_t len);
jf_status_t jf_spi_receive(jf_spi_dev_t *dev, uint8_t *rx, uint16_t len);
jf_status_t jf_spi_transceive(jf_spi_dev_t *dev, const uint8_t *tx, uint8_t *rx, uint16_t len);

#endif
