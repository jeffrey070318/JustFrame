/**
 * @file bsp_spi.c
 * @brief TKX_F407 SPI1/SPI2 主机驱动实现，统一管理片选与阻塞/中断/DMA 收发。
 */

#include "bsp_spi.h"
#include <stddef.h>
#include <string.h>
#include "spi.h"

#define BSP_SPI_POOL_SIZE          8u
#define BSP_SPI_DEFAULT_TIMEOUT_MS 10u

struct bsp_spi_dev
{
    bsp_spi_bus_t bus;
    SPI_HandleTypeDef *hspi;
    bsp_gpio_pin_t cs_pin;
    bool cs_active_low;
    bsp_spi_xfer_mode_t mode;
    uint32_t timeout_ms;
    bsp_spi_done_cb_t done_cb;
    void *ctx;
};

static struct bsp_spi_dev s_spi_pool[BSP_SPI_POOL_SIZE];
static uint8_t s_spi_count;
static struct bsp_spi_dev *volatile s_active_dev[BSP_SPI_MAX];

static bool spi_bus_acquire(struct bsp_spi_dev *dev)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (s_active_dev[dev->bus] != NULL)
    {
        __set_PRIMASK(primask);
        return false;
    }
    s_active_dev[dev->bus] = dev;
    __set_PRIMASK(primask);
    return true;
}

static void spi_bus_release(bsp_spi_bus_t bus)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_active_dev[bus] = NULL;
    __set_PRIMASK(primask);
}

static SPI_HandleTypeDef *spi_resolve_handle(bsp_spi_bus_t bus)
{
    switch (bus)
    {
    case BSP_SPI_1: return &hspi1;
    case BSP_SPI_2: return &hspi2;
    default:        return NULL;
    }
}

static bsp_spi_bus_t spi_bus_from_handle(const SPI_HandleTypeDef *hspi)
{
    if (hspi == &hspi1)
        return BSP_SPI_1;
    if (hspi == &hspi2)
        return BSP_SPI_2;
    return BSP_SPI_MAX;
}

static void spi_cs_select(const struct bsp_spi_dev *dev, bool active)
{
    if (dev->cs_pin == BSP_GPIO_PIN_NONE)
        return;
    const bool level = dev->cs_active_low ? !active : active;
    (void)bsp_gpio_write(dev->cs_pin, level);
}

static bsp_status_t spi_hal_to_status(HAL_StatusTypeDef ret)
{
    if (ret == HAL_OK)
        return BSP_OK;
    if (ret == HAL_BUSY)
        return BSP_ERR_BUSY;
    if (ret == HAL_TIMEOUT)
        return BSP_ERR_TIMEOUT;
    return BSP_ERR_IO;
}

bsp_spi_dev_t *bsp_spi_open(const bsp_spi_cfg_t *cfg)
{
    if (cfg == NULL || cfg->bus >= BSP_SPI_MAX || s_spi_count >= BSP_SPI_POOL_SIZE)
        return NULL;

    SPI_HandleTypeDef *hspi = spi_resolve_handle(cfg->bus);
    if (hspi == NULL)
        return NULL;

    struct bsp_spi_dev *dev = &s_spi_pool[s_spi_count++];
    memset(dev, 0, sizeof(*dev));
    dev->bus = cfg->bus;
    dev->hspi = hspi;
    dev->cs_pin = cfg->cs_pin;
    dev->cs_active_low = cfg->cs_active_low;
    dev->mode = cfg->mode;
    dev->timeout_ms = (cfg->timeout_ms == 0u) ? BSP_SPI_DEFAULT_TIMEOUT_MS : cfg->timeout_ms;
    dev->done_cb = cfg->done_cb;
    dev->ctx = cfg->ctx;

    spi_cs_select(dev, false);
    return dev;
}

bsp_status_t bsp_spi_set_mode(bsp_spi_dev_t *dev, bsp_spi_xfer_mode_t mode)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;
    dev->mode = mode;
    return BSP_OK;
}

bsp_status_t bsp_spi_transmit(bsp_spi_dev_t *dev, const uint8_t *tx, uint16_t len)
{
    if (dev == NULL || tx == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;
    if (dev->mode == BSP_SPI_MODE_DMA && dev->hspi->hdmatx == NULL)
        return BSP_ERR_UNSUPPORTED;
    if (!spi_bus_acquire(dev))
        return BSP_ERR_BUSY;

    if (dev->mode == BSP_SPI_MODE_BLOCKING)
    {
        spi_cs_select(dev, true);
        const HAL_StatusTypeDef ret = HAL_SPI_Transmit(dev->hspi, (uint8_t *)tx, len, dev->timeout_ms);
        spi_cs_select(dev, false);
        spi_bus_release(dev->bus);
        return spi_hal_to_status(ret);
    }

    spi_cs_select(dev, true);

    const HAL_StatusTypeDef ret = (dev->mode == BSP_SPI_MODE_IT)
                                      ? HAL_SPI_Transmit_IT(dev->hspi, (uint8_t *)tx, len)
                                      : HAL_SPI_Transmit_DMA(dev->hspi, (uint8_t *)tx, len);
    if (ret != HAL_OK)
    {
        spi_cs_select(dev, false);
        spi_bus_release(dev->bus);
    }
    return spi_hal_to_status(ret);
}

bsp_status_t bsp_spi_receive(bsp_spi_dev_t *dev, uint8_t *rx, uint16_t len)
{
    if (dev == NULL || rx == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;
    if (dev->mode == BSP_SPI_MODE_DMA && dev->hspi->hdmarx == NULL)
        return BSP_ERR_UNSUPPORTED;
    if (!spi_bus_acquire(dev))
        return BSP_ERR_BUSY;

    if (dev->mode == BSP_SPI_MODE_BLOCKING)
    {
        spi_cs_select(dev, true);
        const HAL_StatusTypeDef ret = HAL_SPI_Receive(dev->hspi, rx, len, dev->timeout_ms);
        spi_cs_select(dev, false);
        spi_bus_release(dev->bus);
        return spi_hal_to_status(ret);
    }

    spi_cs_select(dev, true);

    const HAL_StatusTypeDef ret = (dev->mode == BSP_SPI_MODE_IT)
                                      ? HAL_SPI_Receive_IT(dev->hspi, rx, len)
                                      : HAL_SPI_Receive_DMA(dev->hspi, rx, len);
    if (ret != HAL_OK)
    {
        spi_cs_select(dev, false);
        spi_bus_release(dev->bus);
    }
    return spi_hal_to_status(ret);
}

bsp_status_t bsp_spi_transceive(bsp_spi_dev_t *dev, const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    if (dev == NULL || tx == NULL || rx == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;
    if (dev->mode == BSP_SPI_MODE_DMA &&
        (dev->hspi->hdmatx == NULL || dev->hspi->hdmarx == NULL))
        return BSP_ERR_UNSUPPORTED;
    if (!spi_bus_acquire(dev))
        return BSP_ERR_BUSY;

    if (dev->mode == BSP_SPI_MODE_BLOCKING)
    {
        spi_cs_select(dev, true);
        const HAL_StatusTypeDef ret =
            HAL_SPI_TransmitReceive(dev->hspi, (uint8_t *)tx, rx, len, dev->timeout_ms);
        spi_cs_select(dev, false);
        spi_bus_release(dev->bus);
        return spi_hal_to_status(ret);
    }

    spi_cs_select(dev, true);

    const HAL_StatusTypeDef ret = (dev->mode == BSP_SPI_MODE_IT)
                                      ? HAL_SPI_TransmitReceive_IT(dev->hspi, (uint8_t *)tx, rx, len)
                                      : HAL_SPI_TransmitReceive_DMA(dev->hspi, (uint8_t *)tx, rx, len);
    if (ret != HAL_OK)
    {
        spi_cs_select(dev, false);
        spi_bus_release(dev->bus);
    }
    return spi_hal_to_status(ret);
}

static void spi_finish_async(SPI_HandleTypeDef *hspi, bool notify)
{
    const bsp_spi_bus_t bus = spi_bus_from_handle(hspi);
    if (bus >= BSP_SPI_MAX)
        return;

    struct bsp_spi_dev *dev = s_active_dev[bus];
    if (dev == NULL)
        return;

    spi_cs_select(dev, false);
    s_active_dev[bus] = NULL;

    if (notify && dev->done_cb != NULL)
        dev->done_cb(dev->ctx);
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)   { spi_finish_async(hspi, true); }
void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi)   { spi_finish_async(hspi, true); }
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) { spi_finish_async(hspi, true); }
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)    { spi_finish_async(hspi, false); }
