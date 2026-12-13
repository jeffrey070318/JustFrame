/**
 * @file jf_bsp_uart.c
 * @brief DM_MC02_H723 串口驱动实现：支持运行期波特率/校验/停止位覆写、32B 对齐 DMA 空闲接收与错误自动重启。
 */

#include "jf_bsp_uart.h"
#include "jf_bsp_dcache.h"
#include <stddef.h>
#include <string.h>
#include "usart.h"

#define JF_UART_POOL_SIZE       8u
#define JF_UART_DEFAULT_RX_SIZE 256u
#define JF_UART_BLOCK_TX_MS     100u

struct jf_uart_dev
{
    jf_uart_port_t port;
    UART_HandleTypeDef *huart;
    uint8_t *rx_buf;
    uint16_t rx_buf_size;
    jf_uart_rx_cb_t rx_cb;
    void *ctx;
    bool rx_enabled;
};

static struct jf_uart_dev s_uart_pool[JF_UART_POOL_SIZE];
/* 独立 32 字节对齐静态缓冲池，确保各串口接收缓冲不与其他变量共享 D-Cache 缓存行。 */
static uint8_t s_default_rx_buf[JF_UART_POOL_SIZE][JF_UART_DEFAULT_RX_SIZE]
    __attribute__((aligned(32)));
static uint8_t s_uart_count;

static UART_HandleTypeDef *uart_resolve_handle(jf_uart_port_t port)
{
    switch (port)
    {
    case JF_UART_1:  return &huart1;
    case JF_UART_2:  return &huart2;
    case JF_UART_3:  return &huart3;
    case JF_UART_5:  return &huart5;
    case JF_UART_7:  return &huart7;
    case JF_UART_8:  return &huart8;
    case JF_UART_9:  return &huart9;
    case JF_UART_10: return &huart10;
    default:         return NULL;
    }
}

static jf_status_t uart_apply_runtime_cfg(UART_HandleTypeDef *huart, const jf_uart_cfg_t *cfg)
{
    const bool need_reinit = (cfg->baudrate != 0u) || (cfg->data_bits != 0u) ||
                             (cfg->parity != JF_UART_PARITY_KEEP) ||
                             (cfg->stop_bits != JF_UART_STOPBITS_KEEP);
    if (!need_reinit)
        return JF_OK;

    (void)HAL_UART_Abort(huart);

    if (cfg->baudrate != 0u)
        huart->Init.BaudRate = cfg->baudrate;

    if (cfg->parity != JF_UART_PARITY_KEEP)
    {
        switch (cfg->parity)
        {
        case JF_UART_PARITY_NONE: huart->Init.Parity = UART_PARITY_NONE; break;
        case JF_UART_PARITY_EVEN: huart->Init.Parity = UART_PARITY_EVEN; break;
        case JF_UART_PARITY_ODD:  huart->Init.Parity = UART_PARITY_ODD;  break;
        default: return JF_ERR_INVALID_ARG;
        }
    }

    if (cfg->stop_bits != JF_UART_STOPBITS_KEEP)
    {
        switch (cfg->stop_bits)
        {
        case JF_UART_STOPBITS_1: huart->Init.StopBits = UART_STOPBITS_1; break;
        case JF_UART_STOPBITS_2: huart->Init.StopBits = UART_STOPBITS_2; break;
        default: return JF_ERR_INVALID_ARG;
        }
    }

    /* STM32 HAL 的 WordLength 包含校验位：物理 8 位数据配奇偶校验时必须切为 9B。 */
    if (cfg->data_bits != 0u || cfg->parity != JF_UART_PARITY_KEEP)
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
            return JF_ERR_INVALID_ARG;
    }

    return HAL_UART_Init(huart) == HAL_OK ? JF_OK : JF_ERR_IO;
}

static jf_status_t uart_start_rx_dma(struct jf_uart_dev *dev)
{
    if (dev == NULL || dev->huart == NULL || dev->rx_buf == NULL || dev->rx_buf_size == 0u)
        return JF_ERR_INVALID_ARG;
    if (dev->huart->hdmarx == NULL)
        return JF_ERR_UNSUPPORTED;

#ifdef UART_CLEAR_OREF
    __HAL_UART_CLEAR_FLAG(dev->huart,
                          UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
#endif
    jf_dcache_clean_invalidate(dev->rx_buf, dev->rx_buf_size);
    if (HAL_UARTEx_ReceiveToIdle_DMA(dev->huart, dev->rx_buf, dev->rx_buf_size) != HAL_OK)
        return JF_ERR_IO;

    /* 禁用半传输中断，仅在空闲或接收满时进入回调。 */
    __HAL_DMA_DISABLE_IT(dev->huart->hdmarx, DMA_IT_HT);
    return JF_OK;
}

jf_uart_dev_t *jf_uart_open(const jf_uart_cfg_t *cfg)
{
    if (cfg == NULL || s_uart_count >= JF_UART_POOL_SIZE)
        return NULL;

    UART_HandleTypeDef *huart = uart_resolve_handle(cfg->port);
    if (huart == NULL)
        return NULL;

    for (uint8_t i = 0u; i < s_uart_count; ++i)
    {
        if (s_uart_pool[i].huart == huart)
            return NULL;
    }

    if (uart_apply_runtime_cfg(huart, cfg) != JF_OK)
        return NULL;

    struct jf_uart_dev *dev = &s_uart_pool[s_uart_count];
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
            const uint16_t size = (cfg->rx_buf_size == 0u || cfg->rx_buf_size > JF_UART_DEFAULT_RX_SIZE)
                                      ? JF_UART_DEFAULT_RX_SIZE
                                      : cfg->rx_buf_size;
            dev->rx_buf = s_default_rx_buf[s_uart_count];
            dev->rx_buf_size = size;
        }

        dev->rx_enabled = true;
        s_uart_count++;
        if (uart_start_rx_dma(dev) != JF_OK)
        {
            s_uart_count--;
            return NULL;
        }
        return dev;
    }

    s_uart_count++;
    return dev;
}

jf_status_t jf_uart_restart_rx(jf_uart_dev_t *dev)
{
    if (dev == NULL || !dev->rx_enabled)
        return JF_ERR_INVALID_ARG;

    (void)HAL_UART_AbortReceive(dev->huart);
    return uart_start_rx_dma(dev);
}

jf_status_t jf_uart_send(jf_uart_dev_t *dev, const uint8_t *data, uint16_t len,
                         jf_uart_tx_mode_t mode)
{
    if (dev == NULL || dev->huart == NULL || data == NULL || len == 0u)
        return JF_ERR_INVALID_ARG;

    HAL_StatusTypeDef hal_ret = HAL_ERROR;
    switch (mode)
    {
    case JF_UART_TX_BLOCKING:
        hal_ret = HAL_UART_Transmit(dev->huart, data, len, JF_UART_BLOCK_TX_MS);
        break;
    case JF_UART_TX_IT:
        hal_ret = HAL_UART_Transmit_IT(dev->huart, data, len);
        break;
    case JF_UART_TX_DMA:
        if (dev->huart->hdmatx == NULL)
            return JF_ERR_UNSUPPORTED;
        jf_dcache_clean(data, len);
        hal_ret = HAL_UART_Transmit_DMA(dev->huart, data, len);
        break;
    default:
        return JF_ERR_INVALID_ARG;
    }

    if (hal_ret == HAL_OK)
        return JF_OK;
    if (hal_ret == HAL_BUSY)
        return JF_ERR_BUSY;
    if (hal_ret == HAL_TIMEOUT)
        return JF_ERR_TIMEOUT;
    return JF_ERR_IO;
}

bool jf_uart_is_tx_ready(const jf_uart_dev_t *dev)
{
    return dev != NULL && dev->huart != NULL && dev->huart->gState == HAL_UART_STATE_READY;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    for (uint8_t i = 0u; i < s_uart_count; ++i)
    {
        struct jf_uart_dev *dev = &s_uart_pool[i];
        if (dev->huart != huart || !dev->rx_enabled)
            continue;

        const uint16_t recv_len = (Size > dev->rx_buf_size) ? dev->rx_buf_size : Size;
        if (recv_len > 0u)
        {
            jf_dcache_invalidate(dev->rx_buf, recv_len);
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
        struct jf_uart_dev *dev = &s_uart_pool[i];
        if (dev->huart != huart || !dev->rx_enabled)
            continue;

        (void)HAL_UART_AbortReceive(huart);
        (void)uart_start_rx_dma(dev);
        return;
    }
}
