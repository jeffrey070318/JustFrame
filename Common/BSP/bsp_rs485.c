/**
 * @file bsp_rs485.c
 * @brief 半双工 RS485 传输层实现（基于 bsp_uart + bsp_gpio + bsp_dwt，零 HAL 依赖）。
 */

#include "bsp_rs485.h"
#include "bsp_dwt.h"
#include <stddef.h>
#include <string.h>

static void rs485_set_dir(const bsp_rs485_t *dev, bool tx)
{
    if (dev->cfg.dir_pin == BSP_GPIO_PIN_NONE)
        return;
    const bool level = tx ? dev->cfg.tx_high : !dev->cfg.tx_high;
    (void)bsp_gpio_write(dev->cfg.dir_pin, level);
}

static void rs485_rx_trampoline(const uint8_t *data, uint16_t len, void *ctx)
{
    bsp_rs485_t *dev = (bsp_rs485_t *)ctx;
    if (dev == NULL)
        return;

    dev->diag.rx_frames += 1u;
    dev->diag.rx_bytes += len;
    if (dev->user_rx_cb != NULL)
        dev->user_rx_cb(data, len, dev->user_ctx);
}

bsp_status_t bsp_rs485_init(bsp_rs485_t *dev, const bsp_rs485_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    dev->user_rx_cb = cfg->uart.rx_cb;
    dev->user_ctx = cfg->uart.ctx;

    bsp_uart_cfg_t ucfg = cfg->uart;
    ucfg.rx_cb = rs485_rx_trampoline;
    ucfg.ctx = dev;

    rs485_set_dir(dev, false);
    dev->uart = bsp_uart_open(&ucfg);
    if (dev->uart == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t bsp_rs485_send(bsp_rs485_t *dev, const uint8_t *data, uint16_t len)
{
    if (dev == NULL || !dev->initialized || data == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;

    rs485_set_dir(dev, true);
    if (dev->cfg.turnaround_us > 0u)
        bsp_dwt_delay_us(dev->cfg.turnaround_us);

    const bsp_status_t st = bsp_uart_send(dev->uart, data, len, BSP_UART_TX_BLOCKING);

    if (dev->cfg.turnaround_us > 0u)
        bsp_dwt_delay_us(dev->cfg.turnaround_us);
    rs485_set_dir(dev, false);

    if (st == BSP_OK)
        dev->diag.tx_frames += 1u;
    else
        dev->diag.tx_errors += 1u;
    return st;
}

const bsp_rs485_diag_t *bsp_rs485_get_diag(const bsp_rs485_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return NULL;
    return &dev->diag;
}
