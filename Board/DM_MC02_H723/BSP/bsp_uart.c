/**
 * @file bsp_uart.c
 * @brief DM_MC02_H723 串口驱动实现：支持运行期波特率/校验/停止位覆写、32B 对齐 DMA 空闲接收与错误自动重启。
 */

#include "bsp_uart.h"
#include "bsp_dcache.h"
#include <stddef.h>
#include <string.h>
#include "usart.h"

#define BSP_UART_POOL_SIZE       8u
#define BSP_UART_DEFAULT_RX_SIZE 256u
#define BSP_UART_BLOCK_TX_MS     100u

struct bsp_uart_dev
{
    bsp_uart_port_t port;
    UART_HandleTypeDef *huart;
    uint8_t *rx_buf;
    uint16_t rx_buf_size;
    bsp_uart_rx_cb_t rx_cb;
    void *ctx;
    bool rx_enabled;
};

static struct bsp_uart_dev s_uart_pool[BSP_UART_POOL_SIZE];
/* 独立 32 字节对齐静态缓冲池，确保各串口接收缓冲不与其他变量共享 D-Cache 缓存行。 */
static uint8_t s_default_rx_buf[BSP_UART_POOL_SIZE][BSP_UART_DEFAULT_RX_SIZE]
    __attribute__((aligned(32)));
static uint8_t s_uart_count;

static UART_HandleTypeDef *uart_resolve_handle(bsp_uart_port_t port)
{
    switch (port)
    {
    case BSP_UART_1:  return &huart1;
    case BSP_UART_2:  return &huart2;
    case BSP_UART_3:  return &huart3;
    case BSP_UART_5:  return &huart5;
    case BSP_UART_7:  return &huart7;
    case BSP_UART_8:  return &huart8;
    case BSP_UART_9:  return &huart9;
    case BSP_UART_10: return &huart10;
    default:          return NULL;
    }
}

static bsp_status_t uart_apply_runtime_cfg(UART_HandleTypeDef *huart, const bsp_uart_cfg_t *cfg)
{
    const bool need_reinit = (cfg->baudrate != 0u) || (cfg->data_bits != 0u) ||
                             (cfg->parity != BSP_UART_PARITY_KEEP) ||
                             (cfg->stop_bits != BSP_UART_STOPBITS_KEEP);
    if (!need_reinit)
        return BSP_OK;

    (void)HAL_UART_Abort(huart);

    if (cfg->baudrate != 0u)
        huart->Init.BaudRate = cfg->baudrate;

    if (cfg->parity != BSP_UART_PARITY_KEEP)
    {
        switch (cfg->parity)
        {
        case BSP_UART_PARITY_NONE: huart->Init.Parity = UART_PARITY_NONE; break;
        case BSP_UART_PARITY_EVEN: huart->Init.Parity = UART_PARITY_EVEN; break;
        case BSP_UART_PARITY_ODD:  huart->Init.Parity = UART_PARITY_ODD;  break;
        default: return BSP_ERR_INVALID_ARG;
        }
    }

    if (cfg->stop_bits != BSP_UART_STOPBITS_KEEP)
    {
        switch (cfg->stop_bits)
        {
        case BSP_UART_STOPBITS_1: huart->Init.StopBits = UART_STOPBITS_1; break;
        case BSP_UART_STOPBITS_2: huart->Init.StopBits = UART_STOPBITS_2; break;
        default: return BSP_ERR_INVALID_ARG;
        }
    }

    /* STM32 HAL 的 WordLength 包含校验位：物理 8 位数据配奇偶校验时必须切为 9B。 */
    if (cfg->data_bits != 0u || cfg->parity != BSP_UART_PARITY_KEEP)
    {
        const uint8_t data_bits = (cfg->data_bits != 0u) ? cfg->data_bits : 8u;
        const bool has_parity = (huart->Init.Parity != UART_PARITY_NONE);
        if (data_bits == 7u && !has_parity)
            huart->Init.WordLength = UART_WORDLENGTH_7B;
        else if ((data_bits == 7u && has_parity) || (data_bits == 8u && !has_parity))
            huart->Init.WordLength = UART_WORDLENGTH_8B;
        else if (data_bits == 8u && has_parity)
            huart->Init.WordLength = UART_WORDLENGTH_9B;
        else
            return BSP_ERR_INVALID_ARG;
    }

    return HAL_UART_Init(huart) == HAL_OK ? BSP_OK : BSP_ERR_IO;
}

static bsp_status_t uart_start_rx_dma(struct bsp_uart_dev *dev)
{
    if (dev == NULL || dev->huart == NULL || dev->rx_buf == NULL || dev->rx_buf_size == 0u)
        return BSP_ERR_INVALID_ARG;
    if (dev->huart->hdmarx == NULL)
        return BSP_ERR_UNSUPPORTED;

#ifdef UART_CLEAR_OREF
    __HAL_UART_CLEAR_FLAG(dev->huart,
                          UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
#endif
    bsp_dcache_clean_invalidate(dev->rx_buf, dev->rx_buf_size);
    if (HAL_UARTEx_ReceiveToIdle_DMA(dev->huart, dev->rx_buf, dev->rx_buf_size) != HAL_OK)
        return BSP_ERR_IO;

    /* 禁用半传输中断，仅在空闲或接收满时进入回调。 */
    __HAL_DMA_DISABLE_IT(dev->huart->hdmarx, DMA_IT_HT);
    return BSP_OK;
}

bsp_uart_dev_t *bsp_uart_open(const bsp_uart_cfg_t *cfg)
{
    if (cfg == NULL || s_uart_count >= BSP_UART_POOL_SIZE)
        return NULL;

    UART_HandleTypeDef *huart = uart_resolve_handle(cfg->port);
    if (huart == NULL)
        return NULL;

    for (uint8_t i = 0u; i < s_uart_count; ++i)
    {
        if (s_uart_pool[i].huart == huart)
            return NULL;
    }

    if (uart_apply_runtime_cfg(huart, cfg) != BSP_OK)
        return NULL;

    struct bsp_uart_dev *dev = &s_uart_pool[s_uart_count];
    memset(dev, 0, sizeof(*dev));
    dev->port = cfg->port;
    dev->huart = huart;
    dev->rx_cb = cfg->rx_cb;
    dev->ctx = cfg->ctx;

    if (cfg->rx_cb != NULL)
    {
        if (cfg->rx_buf != NULL)
        {
            if (cfg->rx_buf_size == 0u)
                return NULL;
            dev->rx_buf = cfg->rx_buf;
            dev->rx_buf_size = cfg->rx_buf_size;
        }
        else
        {
            const uint16_t size = (cfg->rx_buf_size == 0u ||
                                   cfg->rx_buf_size > BSP_UART_DEFAULT_RX_SIZE)
                                      ? BSP_UART_DEFAULT_RX_SIZE
                                      : cfg->rx_buf_size;
            dev->rx_buf = s_default_rx_buf[s_uart_count];
            dev->rx_buf_size = size;
        }

        dev->rx_enabled = true;
        s_uart_count++;
        if (uart_start_rx_dma(dev) != BSP_OK)
        {
            s_uart_count--;
            return NULL;
        }
        return dev;
    }

    s_uart_count++;
    return dev;
}

bsp_status_t bsp_uart_restart_rx(bsp_uart_dev_t *dev)
{
    if (dev == NULL || !dev->rx_enabled)
        return BSP_ERR_INVALID_ARG;

    (void)HAL_UART_AbortReceive(dev->huart);
    return uart_start_rx_dma(dev);
}

bsp_status_t bsp_uart_send(bsp_uart_dev_t *dev, const uint8_t *data, uint16_t len,
                           bsp_uart_tx_mode_t mode)
{
    if (dev == NULL || dev->huart == NULL || data == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;

    HAL_StatusTypeDef hal_ret = HAL_ERROR;
    switch (mode)
    {
    case BSP_UART_TX_BLOCKING:
        hal_ret = HAL_UART_Transmit(dev->huart, data, len, BSP_UART_BLOCK_TX_MS);
        break;
    case BSP_UART_TX_IT:
        hal_ret = HAL_UART_Transmit_IT(dev->huart, data, len);
        break;
    case BSP_UART_TX_DMA:
        if (dev->huart->hdmatx == NULL)
            return BSP_ERR_UNSUPPORTED;
        bsp_dcache_clean(data, len);
        hal_ret = HAL_UART_Transmit_DMA(dev->huart, data, len);
        break;
    default:
        return BSP_ERR_INVALID_ARG;
    }

    if (hal_ret == HAL_OK)
        return BSP_OK;
    if (hal_ret == HAL_BUSY)
        return BSP_ERR_BUSY;
    if (hal_ret == HAL_TIMEOUT)
        return BSP_ERR_TIMEOUT;
    return BSP_ERR_IO;
}

bool bsp_uart_is_tx_ready(const bsp_uart_dev_t *dev)
{
    return dev != NULL && dev->huart != NULL && dev->huart->gState == HAL_UART_STATE_READY;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    for (uint8_t i = 0u; i < s_uart_count; ++i)
    {
        struct bsp_uart_dev *dev = &s_uart_pool[i];
        if (dev->huart != huart || !dev->rx_enabled)
            continue;

        const uint16_t recv_len = (Size > dev->rx_buf_size) ? dev->rx_buf_size : Size;
        if (recv_len > 0u)
        {
            bsp_dcache_invalidate(dev->rx_buf, recv_len);
            if (dev->rx_cb != NULL)
                dev->rx_cb(dev->rx_buf, recv_len, dev->ctx);
        }
        (void)uart_start_rx_dma(dev);
        return;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0u; i < s_uart_count; ++i)
    {
        struct bsp_uart_dev *dev = &s_uart_pool[i];
        if (dev->huart != huart || !dev->rx_enabled)
            continue;

        (void)HAL_UART_AbortReceive(huart);
        (void)uart_start_rx_dma(dev);
        return;
    }
}
