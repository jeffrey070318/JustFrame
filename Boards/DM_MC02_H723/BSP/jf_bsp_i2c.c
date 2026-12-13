/**
 * @file jf_bsp_i2c.c
 * @brief DM_MC02_H723 I2C 主机驱动实现，统一 7 位地址换算与阻塞/IT/DMA 传输。
 */

#include "jf_bsp_i2c.h"
#include "jf_bsp_dcache.h"
#include <stddef.h>
#include <string.h>
#include "i2c.h"

#define JF_I2C_POOL_SIZE          8u
#define JF_I2C_DEFAULT_TIMEOUT_MS 10u

struct jf_i2c_dev
{
    jf_i2c_bus_t bus;
    I2C_HandleTypeDef *hi2c;
    uint16_t addr_8bit;
    jf_i2c_xfer_mode_t mode;
    uint32_t timeout_ms;
    jf_i2c_done_cb_t done_cb;
    void *ctx;
    uint8_t *pending_rx;
    uint16_t pending_rx_len;
};

static struct jf_i2c_dev s_i2c_pool[JF_I2C_POOL_SIZE];
static uint8_t s_i2c_count;
static struct jf_i2c_dev *s_active_dev[JF_I2C_MAX];

static I2C_HandleTypeDef *i2c_resolve_handle(jf_i2c_bus_t bus)
{
    switch (bus)
    {
    case JF_I2C_2: return &hi2c2;
    default:       return NULL;
    }
}

static jf_i2c_bus_t i2c_bus_from_handle(const I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c2)
        return JF_I2C_2;
    return JF_I2C_MAX;
}

static jf_status_t i2c_hal_to_status(HAL_StatusTypeDef ret)
{
    if (ret == HAL_OK)
        return JF_OK;
    if (ret == HAL_BUSY)
        return JF_ERR_BUSY;
    if (ret == HAL_TIMEOUT)
        return JF_ERR_TIMEOUT;
    return JF_ERR_IO;
}

jf_i2c_dev_t *jf_i2c_open(const jf_i2c_cfg_t *cfg)
{
    if (cfg == NULL || cfg->bus >= JF_I2C_MAX || cfg->dev_addr_7bit > 0x7Fu ||
        s_i2c_count >= JF_I2C_POOL_SIZE)
        return NULL;

    I2C_HandleTypeDef *hi2c = i2c_resolve_handle(cfg->bus);
    if (hi2c == NULL)
        return NULL;

    struct jf_i2c_dev *dev = &s_i2c_pool[s_i2c_count++];
    memset(dev, 0, sizeof(*dev));
    dev->bus = cfg->bus;
    dev->hi2c = hi2c;
    dev->addr_8bit = (uint16_t)(cfg->dev_addr_7bit << 1);
    dev->mode = cfg->mode;
    dev->timeout_ms = (cfg->timeout_ms == 0u) ? JF_I2C_DEFAULT_TIMEOUT_MS : cfg->timeout_ms;
    dev->done_cb = cfg->done_cb;
    dev->ctx = cfg->ctx;
    return dev;
}

jf_status_t jf_i2c_transmit(jf_i2c_dev_t *dev, const uint8_t *tx, uint16_t len)
{
    if (dev == NULL || tx == NULL || len == 0u)
        return JF_ERR_INVALID_ARG;
    if (s_active_dev[dev->bus] != NULL)
        return JF_ERR_BUSY;

    HAL_StatusTypeDef ret = HAL_ERROR;
    if (dev->mode == JF_I2C_MODE_BLOCKING)
    {
        ret = HAL_I2C_Master_Transmit(dev->hi2c, dev->addr_8bit, (uint8_t *)tx, len,
                                      dev->timeout_ms);
        return i2c_hal_to_status(ret);
    }

    if (dev->mode == JF_I2C_MODE_DMA && dev->hi2c->hdmatx == NULL)
        return JF_ERR_UNSUPPORTED;

    dev->pending_rx = NULL;
    dev->pending_rx_len = 0u;
    s_active_dev[dev->bus] = dev;

    if (dev->mode == JF_I2C_MODE_IT)
    {
        ret = HAL_I2C_Master_Transmit_IT(dev->hi2c, dev->addr_8bit, (uint8_t *)tx, len);
    }
    else
    {
        jf_dcache_clean(tx, len);
        ret = HAL_I2C_Master_Transmit_DMA(dev->hi2c, dev->addr_8bit, (uint8_t *)tx, len);
    }

    if (ret != HAL_OK)
        s_active_dev[dev->bus] = NULL;
    return i2c_hal_to_status(ret);
}

jf_status_t jf_i2c_receive(jf_i2c_dev_t *dev, uint8_t *rx, uint16_t len)
{
    if (dev == NULL || rx == NULL || len == 0u)
        return JF_ERR_INVALID_ARG;
    if (s_active_dev[dev->bus] != NULL)
        return JF_ERR_BUSY;

    HAL_StatusTypeDef ret = HAL_ERROR;
    if (dev->mode == JF_I2C_MODE_BLOCKING)
    {
        ret = HAL_I2C_Master_Receive(dev->hi2c, dev->addr_8bit, rx, len, dev->timeout_ms);
        return i2c_hal_to_status(ret);
    }

    if (dev->mode == JF_I2C_MODE_DMA && dev->hi2c->hdmarx == NULL)
        return JF_ERR_UNSUPPORTED;

    dev->pending_rx = rx;
    dev->pending_rx_len = len;
    s_active_dev[dev->bus] = dev;

    if (dev->mode == JF_I2C_MODE_IT)
    {
        ret = HAL_I2C_Master_Receive_IT(dev->hi2c, dev->addr_8bit, rx, len);
    }
    else
    {
        jf_dcache_clean_invalidate(rx, len);
        ret = HAL_I2C_Master_Receive_DMA(dev->hi2c, dev->addr_8bit, rx, len);
    }

    if (ret != HAL_OK)
        s_active_dev[dev->bus] = NULL;
    return i2c_hal_to_status(ret);
}

jf_status_t jf_i2c_mem_write(jf_i2c_dev_t *dev, uint16_t mem_addr, bool mem_addr_16bit,
                             const uint8_t *data, uint16_t len)
{
    if (dev == NULL || data == NULL || len == 0u)
        return JF_ERR_INVALID_ARG;

    const uint16_t mem_size = mem_addr_16bit ? I2C_MEMADD_SIZE_16BIT : I2C_MEMADD_SIZE_8BIT;
    return i2c_hal_to_status(HAL_I2C_Mem_Write(dev->hi2c, dev->addr_8bit, mem_addr, mem_size,
                                               (uint8_t *)data, len, dev->timeout_ms));
}

jf_status_t jf_i2c_mem_read(jf_i2c_dev_t *dev, uint16_t mem_addr, bool mem_addr_16bit,
                            uint8_t *data, uint16_t len)
{
    if (dev == NULL || data == NULL || len == 0u)
        return JF_ERR_INVALID_ARG;

    const uint16_t mem_size = mem_addr_16bit ? I2C_MEMADD_SIZE_16BIT : I2C_MEMADD_SIZE_8BIT;
    return i2c_hal_to_status(HAL_I2C_Mem_Read(dev->hi2c, dev->addr_8bit, mem_addr, mem_size,
                                              data, len, dev->timeout_ms));
}

static void i2c_finish_async(I2C_HandleTypeDef *hi2c, bool notify)
{
    const jf_i2c_bus_t bus = i2c_bus_from_handle(hi2c);
    if (bus >= JF_I2C_MAX)
        return;

    struct jf_i2c_dev *dev = s_active_dev[bus];
    if (dev == NULL)
        return;

    if (dev->mode == JF_I2C_MODE_DMA && dev->pending_rx != NULL && dev->pending_rx_len > 0u)
        jf_dcache_invalidate(dev->pending_rx, dev->pending_rx_len);

    dev->pending_rx = NULL;
    dev->pending_rx_len = 0u;
    s_active_dev[bus] = NULL;

    if (notify && dev->done_cb != NULL)
        dev->done_cb(dev->ctx);
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    i2c_finish_async(hi2c, true);
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    i2c_finish_async(hi2c, true);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    i2c_finish_async(hi2c, false);
}
