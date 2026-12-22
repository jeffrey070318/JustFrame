/**
 * @file bsp_uart.c
 * @brief DJI_A_F427 串口驱动实现（USART1/2/3、UART7/8）：有 RX DMA 走 Circular DMA 零盲窗接收，无 RX DMA 回退 IT 空闲接收，内置静态异步发送队列。
 */

#include "bsp_uart.h"
#include <stddef.h>
#include <string.h>
#include "usart.h"

#define BSP_UART_POOL_SIZE       6u
#define BSP_UART_DEFAULT_RX_SIZE 256u
#define BSP_UART_TX_RING_SIZE    512u
#define BSP_UART_TX_CHUNK_SIZE   256u
#define BSP_UART_BLOCK_TX_MS     100u

struct bsp_uart_dev
{
    bsp_uart_port_t port;
    UART_HandleTypeDef *huart;
    uint8_t *rx_buf;
    uint16_t rx_buf_size;
    uint16_t last_rx_pos;
    bsp_uart_rx_cb_t rx_cb;
    void *ctx;
    bool rx_enabled;
    bool rx_circular;
    uint8_t *tx_ring;
    uint16_t tx_head;
    uint16_t tx_tail;
    uint8_t *tx_stage;
    volatile uint8_t tx_busy;
    bsp_uart_tx_mode_t tx_active_mode;
};

static struct bsp_uart_dev s_uart_pool[BSP_UART_POOL_SIZE];
static uint8_t s_default_rx_buf[BSP_UART_POOL_SIZE][BSP_UART_DEFAULT_RX_SIZE];
static uint8_t s_tx_ring_pool[BSP_UART_POOL_SIZE][BSP_UART_TX_RING_SIZE];
static uint8_t s_tx_stage_pool[BSP_UART_POOL_SIZE][BSP_UART_TX_CHUNK_SIZE];
static uint8_t s_uart_count;

static UART_HandleTypeDef *uart_resolve_handle(bsp_uart_port_t port)
{
    switch (port)
    {
    case BSP_UART_1: return &huart1;
    case BSP_UART_2: return &huart2;
    case BSP_UART_3: return &huart3;
    case BSP_UART_7: return &huart7;
    case BSP_UART_8: return &huart8;
    default:         return NULL;
    }
}

static uint16_t uart_tx_used(const struct bsp_uart_dev *dev)
{
    return (uint16_t)((dev->tx_head - dev->tx_tail + BSP_UART_TX_RING_SIZE) % BSP_UART_TX_RING_SIZE);
}

static uint16_t uart_tx_free(const struct bsp_uart_dev *dev)
{
    return (uint16_t)((BSP_UART_TX_RING_SIZE - 1u) - uart_tx_used(dev));
}

static void uart_tx_kick_locked(struct bsp_uart_dev *dev)
{
    if (dev->tx_busy != 0u || dev->tx_head == dev->tx_tail)
        return;

    const uint16_t avail = uart_tx_used(dev);
    const uint16_t n = (avail <= BSP_UART_TX_CHUNK_SIZE) ? avail : BSP_UART_TX_CHUNK_SIZE;
    const uint16_t first = (uint16_t)(BSP_UART_TX_RING_SIZE - dev->tx_tail);
    if (n <= first)
    {
        memcpy(dev->tx_stage, &dev->tx_ring[dev->tx_tail], n);
    }
    else
    {
        memcpy(dev->tx_stage, &dev->tx_ring[dev->tx_tail], first);
        memcpy(dev->tx_stage + first, &dev->tx_ring[0], (size_t)(n - first));
    }
    dev->tx_tail = (uint16_t)((dev->tx_tail + n) % BSP_UART_TX_RING_SIZE);
    dev->tx_busy = 1u;

    const HAL_StatusTypeDef st =
        (dev->tx_active_mode == BSP_UART_TX_DMA && dev->huart->hdmatx != NULL)
            ? HAL_UART_Transmit_DMA(dev->huart, dev->tx_stage, n)
            : HAL_UART_Transmit_IT(dev->huart, dev->tx_stage, n);

    if (st != HAL_OK)
        dev->tx_busy = 0u;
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

    /* STM32F4 HAL 的 WordLength 包含校验位：8 位有效数据配奇偶校验必须切为 9B。 */
    if (cfg->data_bits != 0u || cfg->parity != BSP_UART_PARITY_KEEP)
    {
        const uint8_t data_bits = (cfg->data_bits != 0u) ? cfg->data_bits : 8u;
        const bool has_parity = (huart->Init.Parity != UART_PARITY_NONE);
        if ((data_bits == 7u && has_parity) || (data_bits == 8u && !has_parity))
            huart->Init.WordLength = UART_WORDLENGTH_8B;
        else if (data_bits == 8u && has_parity)
            huart->Init.WordLength = UART_WORDLENGTH_9B;
        else
            return BSP_ERR_INVALID_ARG;
    }

    return HAL_UART_Init(huart) == HAL_OK ? BSP_OK : BSP_ERR_IO;
}

static bsp_status_t uart_start_rx(struct bsp_uart_dev *dev)
{
    if (dev == NULL || dev->huart == NULL || dev->rx_buf == NULL || dev->rx_buf_size == 0u)
        return BSP_ERR_INVALID_ARG;

    __HAL_UART_CLEAR_OREFLAG(dev->huart);

    if (dev->huart->hdmarx != NULL)
    {
        if (dev->huart->hdmarx->Init.Mode != DMA_CIRCULAR)
        {
            dev->huart->hdmarx->Init.Mode = DMA_CIRCULAR;
            if (HAL_DMA_Init(dev->huart->hdmarx) != HAL_OK)
                return BSP_ERR_IO;
        }
        dev->last_rx_pos = 0u;
        dev->rx_circular = true;
        if (HAL_UARTEx_ReceiveToIdle_DMA(dev->huart, dev->rx_buf, dev->rx_buf_size) != HAL_OK)
            return BSP_ERR_IO;
        return BSP_OK;
    }

    dev->last_rx_pos = 0u;
    dev->rx_circular = false;
    /* USART2 / USART3 未绑定 RX DMA 时自动回退到空闲中断接收。 */
    return HAL_UARTEx_ReceiveToIdle_IT(dev->huart, dev->rx_buf, dev->rx_buf_size) == HAL_OK
               ? BSP_OK
               : BSP_ERR_IO;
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

    const uint8_t idx = s_uart_count;
    struct bsp_uart_dev *dev = &s_uart_pool[idx];
    memset(dev, 0, sizeof(*dev));
    dev->port = cfg->port;
    dev->huart = huart;
    dev->rx_cb = cfg->rx_cb;
    dev->ctx = cfg->ctx;
    dev->tx_ring = s_tx_ring_pool[idx];
    dev->tx_stage = s_tx_stage_pool[idx];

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
            dev->rx_buf = s_default_rx_buf[idx];
            dev->rx_buf_size = size;
        }

        dev->rx_enabled = true;
        s_uart_count++;
        if (uart_start_rx(dev) != BSP_OK)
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
    return uart_start_rx(dev);
}

bsp_status_t bsp_uart_send(bsp_uart_dev_t *dev, const uint8_t *data, uint16_t len,
                           bsp_uart_tx_mode_t mode)
{
    if (dev == NULL || dev->huart == NULL || data == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;

    if (mode == BSP_UART_TX_BLOCKING)
    {
        if (dev->tx_busy != 0u)
            return BSP_ERR_BUSY;
        const HAL_StatusTypeDef hal_ret =
            HAL_UART_Transmit(dev->huart, (uint8_t *)data, len, BSP_UART_BLOCK_TX_MS);
        if (hal_ret == HAL_OK)
            return BSP_OK;
        if (hal_ret == HAL_BUSY)
            return BSP_ERR_BUSY;
        if (hal_ret == HAL_TIMEOUT)
            return BSP_ERR_TIMEOUT;
        return BSP_ERR_IO;
    }

    if (mode != BSP_UART_TX_IT && mode != BSP_UART_TX_DMA)
        return BSP_ERR_INVALID_ARG;
    if (mode == BSP_UART_TX_DMA && dev->huart->hdmatx == NULL)
        return BSP_ERR_UNSUPPORTED;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (len > uart_tx_free(dev))
    {
        __set_PRIMASK(primask);
        return BSP_ERR_BUSY;
    }

    const uint16_t first = (uint16_t)(BSP_UART_TX_RING_SIZE - dev->tx_head);
    if (len <= first)
    {
        memcpy(&dev->tx_ring[dev->tx_head], data, len);
    }
    else
    {
        memcpy(&dev->tx_ring[dev->tx_head], data, first);
        memcpy(&dev->tx_ring[0], data + first, (size_t)(len - first));
    }
    dev->tx_head = (uint16_t)((dev->tx_head + len) % BSP_UART_TX_RING_SIZE);
    dev->tx_active_mode = mode;
    uart_tx_kick_locked(dev);

    __set_PRIMASK(primask);
    return BSP_OK;
}

bool bsp_uart_is_tx_ready(const bsp_uart_dev_t *dev)
{
    if (dev == NULL || dev->huart == NULL)
        return false;
    return dev->tx_busy == 0u && dev->huart->gState == HAL_UART_STATE_READY;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    for (uint8_t i = 0u; i < s_uart_count; ++i)
    {
        struct bsp_uart_dev *dev = &s_uart_pool[i];
        if (dev->huart != huart || !dev->rx_enabled)
            continue;

        const uint16_t curr_pos = (Size > dev->rx_buf_size) ? dev->rx_buf_size : Size;
        if (!dev->rx_circular)
        {
            if (curr_pos > 0u && dev->rx_cb != NULL)
                dev->rx_cb(dev->rx_buf, curr_pos, dev->ctx);
            (void)uart_start_rx(dev);
            return;
        }

        if (curr_pos == dev->last_rx_pos)
            return;

        if (curr_pos > dev->last_rx_pos)
        {
            const uint16_t start = dev->last_rx_pos;
            const uint16_t len = (uint16_t)(curr_pos - start);
            dev->last_rx_pos = (curr_pos == dev->rx_buf_size) ? 0u : curr_pos;
            if (len > 0u && dev->rx_cb != NULL)
                dev->rx_cb(&dev->rx_buf[start], len, dev->ctx);
        }
        else
        {
            const uint16_t start = dev->last_rx_pos;
            const uint16_t tail_len = (uint16_t)(dev->rx_buf_size - start);
            dev->last_rx_pos = curr_pos;
            if (tail_len > 0u && dev->rx_cb != NULL)
                dev->rx_cb(&dev->rx_buf[start], tail_len, dev->ctx);
            if (curr_pos > 0u && dev->rx_cb != NULL)
                dev->rx_cb(&dev->rx_buf[0], curr_pos, dev->ctx);
        }
        return;
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0u; i < s_uart_count; ++i)
    {
        struct bsp_uart_dev *dev = &s_uart_pool[i];
        if (dev->huart != huart)
            continue;

        dev->tx_busy = 0u;
        uart_tx_kick_locked(dev);
        return;
    }
}

void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0u; i < s_uart_count; ++i)
    {
        struct bsp_uart_dev *dev = &s_uart_pool[i];
        if (dev->huart != huart || !dev->rx_enabled)
            continue;

        (void)uart_start_rx(dev);
        return;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0u; i < s_uart_count; ++i)
    {
        struct bsp_uart_dev *dev = &s_uart_pool[i];
        if (dev->huart != huart)
            continue;

        if (dev->rx_enabled)
        {
            if (HAL_UART_AbortReceive_IT(huart) != HAL_OK)
                (void)uart_start_rx(dev);
        }
        if (dev->tx_busy != 0u && huart->gState == HAL_UART_STATE_READY)
        {
            dev->tx_busy = 0u;
            uart_tx_kick_locked(dev);
        }
        return;
    }
}
