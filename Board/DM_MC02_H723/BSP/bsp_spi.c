/**
 * @file bsp_spi.c
 * @brief DM_MC02_H723 SPI 主机驱动实现：原子总线占位、D-Cache 对齐维护与 DTCMRAM 安全 DMA 中转缓冲。
 *
 * 硬件约束：SPI6 绑定 BDMA，DMA 模式传输时须使用 RAM_D3 (0x38000000)；普通 SPI2 DMA 禁止直接访问 DTCMRAM (0x20000000)。
 */

#include "bsp_spi.h"
#include "bsp_dcache.h"
#include <stddef.h>
#include <string.h>
#include "spi.h"

#define BSP_SPI_POOL_SIZE          8u
#define BSP_SPI_DEFAULT_TIMEOUT_MS 10u
#define BSP_SPI_DMA_STAGE_SIZE     128u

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
    uint8_t *pending_rx;
    uint16_t pending_rx_len;
    bool using_stage_rx;
};

static struct bsp_spi_dev s_spi_pool[BSP_SPI_POOL_SIZE];
static uint8_t s_spi_count;
static struct bsp_spi_dev *volatile s_active_dev[BSP_SPI_MAX];

/* 32B 对齐 AXI SRAM 中转缓冲，当调用方传入 DTCMRAM 栈指针或未对齐指针时自动安全中转。 */
static uint8_t s_dma_tx_stage[BSP_SPI_DMA_STAGE_SIZE] __attribute__((aligned(32)));
static uint8_t s_dma_rx_stage[BSP_SPI_DMA_STAGE_SIZE] __attribute__((aligned(32)));

static bool spi_addr_is_dtcm(const void *ptr)
{
    const uintptr_t addr = (uintptr_t)ptr;
    return (addr >= 0x20000000u && addr < 0x20020000u);
}

static bool spi_addr_is_ram_d3(const void *ptr)
{
    const uintptr_t addr = (uintptr_t)ptr;
    return (addr >= 0x38000000u && addr < 0x38010000u);
}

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
    case BSP_SPI_2: return &hspi2;
    case BSP_SPI_6: return &hspi6;
    default:        return NULL;
    }
}

static bsp_spi_bus_t spi_bus_from_handle(const SPI_HandleTypeDef *hspi)
{
    if (hspi == &hspi2)
        return BSP_SPI_2;
    if (hspi == &hspi6)
        return BSP_SPI_6;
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

    HAL_StatusTypeDef ret = HAL_ERROR;
    if (dev->mode == BSP_SPI_MODE_BLOCKING)
    {
        spi_cs_select(dev, true);
        ret = HAL_SPI_Transmit(dev->hspi, tx, len, dev->timeout_ms);
        spi_cs_select(dev, false);
        spi_bus_release(dev->bus);
        return spi_hal_to_status(ret);
    }

    const uint8_t *dma_tx = tx;
    if (dev->mode == BSP_SPI_MODE_DMA)
    {
        if (dev->bus == BSP_SPI_6 && !spi_addr_is_ram_d3(tx))
        {
            spi_bus_release(dev->bus);
            return BSP_ERR_INVALID_ARG;
        }
        if (dev->bus != BSP_SPI_6 && spi_addr_is_dtcm(tx))
        {
            if (len > BSP_SPI_DMA_STAGE_SIZE)
            {
                spi_bus_release(dev->bus);
                return BSP_ERR_INVALID_ARG;
            }
            memcpy(s_dma_tx_stage, tx, len);
            dma_tx = s_dma_tx_stage;
        }
        bsp_dcache_clean(dma_tx, len);
    }

    dev->pending_rx = NULL;
    dev->pending_rx_len = 0u;
    dev->using_stage_rx = false;
    spi_cs_select(dev, true);

    ret = (dev->mode == BSP_SPI_MODE_IT)
              ? HAL_SPI_Transmit_IT(dev->hspi, tx, len)
              : HAL_SPI_Transmit_DMA(dev->hspi, dma_tx, len);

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

    HAL_StatusTypeDef ret = HAL_ERROR;
    if (dev->mode == BSP_SPI_MODE_BLOCKING)
    {
        spi_cs_select(dev, true);
        ret = HAL_SPI_Receive(dev->hspi, rx, len, dev->timeout_ms);
        spi_cs_select(dev, false);
        spi_bus_release(dev->bus);
        return spi_hal_to_status(ret);
    }

    uint8_t *dma_rx = rx;
    bool use_stage = false;
    if (dev->mode == BSP_SPI_MODE_DMA)
    {
        if (dev->bus == BSP_SPI_6 && !spi_addr_is_ram_d3(rx))
        {
            spi_bus_release(dev->bus);
            return BSP_ERR_INVALID_ARG;
        }
        if (dev->bus != BSP_SPI_6 &&
            (spi_addr_is_dtcm(rx) || (((uintptr_t)rx & 31u) != 0u)))
        {
            if (len > BSP_SPI_DMA_STAGE_SIZE)
            {
                spi_bus_release(dev->bus);
                return BSP_ERR_INVALID_ARG;
            }
            dma_rx = s_dma_rx_stage;
            use_stage = true;
        }
        bsp_dcache_clean_invalidate(dma_rx, len);
    }

    dev->pending_rx = rx;
    dev->pending_rx_len = len;
    dev->using_stage_rx = use_stage;
    spi_cs_select(dev, true);

    ret = (dev->mode == BSP_SPI_MODE_IT)
              ? HAL_SPI_Receive_IT(dev->hspi, rx, len)
              : HAL_SPI_Receive_DMA(dev->hspi, dma_rx, len);

    if (ret != HAL_OK)
    {
        spi_cs_select(dev, false);
        dev->pending_rx = NULL;
        dev->pending_rx_len = 0u;
        dev->using_stage_rx = false;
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

    HAL_StatusTypeDef ret = HAL_ERROR;
    if (dev->mode == BSP_SPI_MODE_BLOCKING)
    {
        spi_cs_select(dev, true);
        ret = HAL_SPI_TransmitReceive(dev->hspi, tx, rx, len, dev->timeout_ms);
        spi_cs_select(dev, false);
        spi_bus_release(dev->bus);
        return spi_hal_to_status(ret);
    }

    const uint8_t *dma_tx = tx;
    uint8_t *dma_rx = rx;
    bool use_stage_rx = false;
    if (dev->mode == BSP_SPI_MODE_DMA)
    {
        if (dev->bus == BSP_SPI_6 && (!spi_addr_is_ram_d3(tx) || !spi_addr_is_ram_d3(rx)))
        {
            spi_bus_release(dev->bus);
            return BSP_ERR_INVALID_ARG;
        }
        if (dev->bus != BSP_SPI_6 && spi_addr_is_dtcm(tx))
        {
            if (len > BSP_SPI_DMA_STAGE_SIZE)
            {
                spi_bus_release(dev->bus);
                return BSP_ERR_INVALID_ARG;
            }
            memcpy(s_dma_tx_stage, tx, len);
            dma_tx = s_dma_tx_stage;
        }
        if (dev->bus != BSP_SPI_6 &&
            (spi_addr_is_dtcm(rx) || (((uintptr_t)rx & 31u) != 0u)))
        {
            if (len > BSP_SPI_DMA_STAGE_SIZE)
            {
                spi_bus_release(dev->bus);
                return BSP_ERR_INVALID_ARG;
            }
            dma_rx = s_dma_rx_stage;
            use_stage_rx = true;
        }
        bsp_dcache_clean(dma_tx, len);
        bsp_dcache_clean_invalidate(dma_rx, len);
    }

    dev->pending_rx = rx;
    dev->pending_rx_len = len;
    dev->using_stage_rx = use_stage_rx;
    spi_cs_select(dev, true);

    ret = (dev->mode == BSP_SPI_MODE_IT)
              ? HAL_SPI_TransmitReceive_IT(dev->hspi, tx, rx, len)
              : HAL_SPI_TransmitReceive_DMA(dev->hspi, dma_tx, dma_rx, len);

    if (ret != HAL_OK)
    {
        spi_cs_select(dev, false);
        dev->pending_rx = NULL;
        dev->pending_rx_len = 0u;
        dev->using_stage_rx = false;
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
    if (dev->mode == BSP_SPI_MODE_DMA && dev->pending_rx != NULL && dev->pending_rx_len > 0u)
    {
        if (dev->using_stage_rx)
        {
            bsp_dcache_invalidate(s_dma_rx_stage, dev->pending_rx_len);
            if (notify)
                memcpy(dev->pending_rx, s_dma_rx_stage, dev->pending_rx_len);
        }
        else
        {
            bsp_dcache_invalidate(dev->pending_rx, dev->pending_rx_len);
        }
    }

    dev->pending_rx = NULL;
    dev->pending_rx_len = 0u;
    dev->using_stage_rx = false;
    s_active_dev[bus] = NULL;

    if (notify && dev->done_cb != NULL)
        dev->done_cb(dev->ctx);
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)   { spi_finish_async(hspi, true); }
void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi)   { spi_finish_async(hspi, true); }
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) { spi_finish_async(hspi, true); }
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)    { spi_finish_async(hspi, false); }
