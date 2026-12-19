/**
 * @file bsp_uart.c
 * @brief MSPM0G3507 三路串口驱动（UART0/1/2）：支持运行期参数覆写、DMA 空闲超时接收与异步发送。
 */

#include "bsp_uart.h"
#include <stddef.h>
#include <string.h>
#include "bsp_dwt.h"
#include "mspm0_board_internal.h"

#define MSPM0_UART_COUNT          3u
#define MSPM0_UART_DEFAULT_RX_LEN 256u
#define MSPM0_UART_BLOCK_US       50000u

#define MSPM0_UART_RX_ERR_MASK                                  \
    (DL_UART_MAIN_INTERRUPT_OVERRUN_ERROR |                     \
     DL_UART_MAIN_INTERRUPT_BREAK_ERROR |                       \
     DL_UART_MAIN_INTERRUPT_PARITY_ERROR |                      \
     DL_UART_MAIN_INTERRUPT_FRAMING_ERROR |                     \
     DL_UART_MAIN_INTERRUPT_NOISE_ERROR)

#define MSPM0_UART_RX_IRQ_MASK                                  \
    (DL_UART_MAIN_INTERRUPT_DMA_DONE_RX |                       \
     DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR |                  \
     DL_UART_MAIN_INTERRUPT_RX | MSPM0_UART_RX_ERR_MASK)

#define MSPM0_UART_TX_IRQ_MASK                                  \
    (DL_UART_MAIN_INTERRUPT_TX |                                \
     DL_UART_MAIN_INTERRUPT_DMA_DONE_TX |                       \
     DL_UART_MAIN_INTERRUPT_EOT_DONE)

typedef struct
{
    UART_Regs *regs;
    uint8_t rx_dma_ch;
    uint8_t tx_dma_ch;
    IRQn_Type irqn;
} mspm0_uart_hw_t;

struct bsp_uart_dev
{
    bsp_uart_port_t port;
    const mspm0_uart_hw_t *hw;
    uint8_t *rx_buf;
    uint16_t rx_buf_size;
    bsp_uart_rx_cb_t rx_cb;
    void *ctx;
    const uint8_t *tx_ptr;
    uint16_t tx_len;
    uint16_t tx_idx;
    volatile bool tx_busy;
    bool tx_data_loaded;
    bool tx_eot_seen;
    bool rx_enabled;
    bool in_use;
};

static const mspm0_uart_hw_t s_uart_hw[MSPM0_UART_COUNT] = {
    {
        .regs = UART1_INST,
        .rx_dma_ch = DMA_CH0_CHAN_ID,
        .tx_dma_ch = DMA_CH1_CHAN_ID,
        .irqn = UART1_INST_INT_IRQN,
    },
    {
        .regs = UART2_INST,
        .rx_dma_ch = DMA_CH2_CHAN_ID,
        .tx_dma_ch = DMA_CH3_CHAN_ID,
        .irqn = UART2_INST_INT_IRQN,
    },
    {
        .regs = UART3_INST,
        .rx_dma_ch = DMA_CH4_CHAN_ID,
        .tx_dma_ch = DMA_CH5_CHAN_ID,
        .irqn = UART3_INST_INT_IRQN,
    },
};

static struct bsp_uart_dev s_uart_pool[MSPM0_UART_COUNT];
static uint8_t s_default_rx_buf[MSPM0_UART_COUNT][MSPM0_UART_DEFAULT_RX_LEN];

static int uart_port_to_idx(bsp_uart_port_t port)
{
    switch (port)
    {
    case BSP_UART_1: return 0;
    case BSP_UART_2: return 1;
    case BSP_UART_3: return 2;
    default:         return -1;
    }
}

static uint32_t uart_bus_clk_hz(void)
{
    /* MSPM0G3507 上 UART0/1/2 位于 PD0，80 MHz 主频下挂载于 40 MHz ULPCLK。 */
    return (CPUCLK_FREQ >= 64000000u) ? (CPUCLK_FREQ / 2u) : CPUCLK_FREQ;
}

static void uart_arm_rx_dma(struct bsp_uart_dev *dev)
{
    const mspm0_uart_hw_t *hw = dev->hw;
    DL_UART_Main_disableDMAReceiveEvent(hw->regs, DL_UART_DMA_INTERRUPT_RX);
    DL_DMA_disableChannel(DMA, hw->rx_dma_ch);
    DL_UART_Main_clearInterruptStatus(hw->regs, MSPM0_UART_RX_IRQ_MASK);

    DL_DMA_setSrcAddr(DMA, hw->rx_dma_ch, (uint32_t)&hw->regs->RXDATA);
    DL_DMA_setDestAddr(DMA, hw->rx_dma_ch, (uint32_t)dev->rx_buf);
    DL_DMA_setTransferSize(DMA, hw->rx_dma_ch, dev->rx_buf_size);
    DL_DMA_enableChannel(DMA, hw->rx_dma_ch);
    DL_UART_Main_enableDMAReceiveEvent(hw->regs, DL_UART_DMA_INTERRUPT_RX);
}

static void uart_collect_rx(struct bsp_uart_dev *dev)
{
    const mspm0_uart_hw_t *hw = dev->hw;
    DL_UART_Main_disableDMAReceiveEvent(hw->regs, DL_UART_DMA_INTERRUPT_RX);
    DL_DMA_disableChannel(DMA, hw->rx_dma_ch);

    const uint16_t remaining = DL_DMA_getTransferSize(DMA, hw->rx_dma_ch);
    uint16_t recv_len = (remaining <= dev->rx_buf_size)
                            ? (uint16_t)(dev->rx_buf_size - remaining)
                            : 0u;

    /* 排空 RX FIFO 尾部残余字节并拼接到同一缓冲，保证回调一次收到完整空闲帧。 */
    while (!DL_UART_Main_isRXFIFOEmpty(hw->regs))
    {
        const uint8_t byte = (uint8_t)DL_UART_Main_receiveData(hw->regs);
        if (recv_len < dev->rx_buf_size)
            dev->rx_buf[recv_len++] = byte;
    }

    if (recv_len > 0u && dev->rx_cb != NULL)
        dev->rx_cb(dev->rx_buf, recv_len, dev->ctx);

    uart_arm_rx_dma(dev);
}

static void uart_finish_async_tx(struct bsp_uart_dev *dev)
{
    DL_UART_Main_disableInterrupt(dev->hw->regs, MSPM0_UART_TX_IRQ_MASK);
    DL_DMA_disableChannel(DMA, dev->hw->tx_dma_ch);
    dev->tx_ptr = NULL;
    dev->tx_len = 0u;
    dev->tx_idx = 0u;
    dev->tx_data_loaded = false;
    dev->tx_eot_seen = false;
    dev->tx_busy = false;
}

static bsp_status_t uart_apply_runtime_cfg(UART_Regs *regs, const bsp_uart_cfg_t *cfg)
{
    const bool need_reinit = (cfg->baudrate != 0u) || (cfg->data_bits != 0u) ||
                             (cfg->parity != BSP_UART_PARITY_KEEP) ||
                             (cfg->stop_bits != BSP_UART_STOPBITS_KEEP);
    if (!need_reinit)
        return BSP_OK;

    DL_UART_WORD_LENGTH word_len = DL_UART_WORD_LENGTH_8_BITS;
    if (cfg->data_bits != 0u)
    {
        switch (cfg->data_bits)
        {
        case 5u: word_len = DL_UART_WORD_LENGTH_5_BITS; break;
        case 6u: word_len = DL_UART_WORD_LENGTH_6_BITS; break;
        case 7u: word_len = DL_UART_WORD_LENGTH_7_BITS; break;
        case 8u: word_len = DL_UART_WORD_LENGTH_8_BITS; break;
        default: return BSP_ERR_INVALID_ARG;
        }
    }

    DL_UART_PARITY parity = DL_UART_PARITY_NONE;
    if (cfg->parity != BSP_UART_PARITY_KEEP)
    {
        switch (cfg->parity)
        {
        case BSP_UART_PARITY_NONE: parity = DL_UART_PARITY_NONE; break;
        case BSP_UART_PARITY_EVEN: parity = DL_UART_PARITY_EVEN; break;
        case BSP_UART_PARITY_ODD:  parity = DL_UART_PARITY_ODD;  break;
        default: return BSP_ERR_INVALID_ARG;
        }
    }

    DL_UART_STOP_BITS stop_bits = DL_UART_STOP_BITS_ONE;
    if (cfg->stop_bits != BSP_UART_STOPBITS_KEEP)
    {
        switch (cfg->stop_bits)
        {
        case BSP_UART_STOPBITS_1: stop_bits = DL_UART_STOP_BITS_ONE; break;
        case BSP_UART_STOPBITS_2: stop_bits = DL_UART_STOP_BITS_TWO; break;
        default: return BSP_ERR_INVALID_ARG;
        }
    }

    DL_UART_Main_changeConfig(regs);
    if (cfg->data_bits != 0u)
        DL_UART_Main_setWordLength(regs, word_len);
    if (cfg->parity != BSP_UART_PARITY_KEEP)
        DL_UART_Main_setParityMode(regs, parity);
    if (cfg->stop_bits != BSP_UART_STOPBITS_KEEP)
        DL_UART_Main_setStopBits(regs, stop_bits);
    if (cfg->baudrate != 0u)
        DL_UART_Main_configBaudRate(regs, uart_bus_clk_hz(), cfg->baudrate);
    DL_UART_Main_enable(regs);
    return BSP_OK;
}

bsp_uart_dev_t *bsp_uart_open(const bsp_uart_cfg_t *cfg)
{
    if (cfg == NULL)
        return NULL;

    const int idx = uart_port_to_idx(cfg->port);
    if (idx < 0)
        return NULL;

    struct bsp_uart_dev *dev = &s_uart_pool[idx];
    if (dev->in_use)
        return NULL;

    uint8_t *rx_buf = NULL;
    uint16_t rx_buf_size = 0u;
    if (cfg->rx_cb != NULL)
    {
        if (cfg->rx_buf != NULL)
        {
            if (cfg->rx_buf_size == 0u)
                return NULL;
            rx_buf = cfg->rx_buf;
            rx_buf_size = cfg->rx_buf_size;
        }
        if (cfg->rx_buf == NULL)
        {
            rx_buf = s_default_rx_buf[idx];
            rx_buf_size = (cfg->rx_buf_size == 0u || cfg->rx_buf_size > MSPM0_UART_DEFAULT_RX_LEN)
                              ? MSPM0_UART_DEFAULT_RX_LEN
                              : cfg->rx_buf_size;
        }
    }

    const mspm0_uart_hw_t *hw = &s_uart_hw[idx];
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (uart_apply_runtime_cfg(hw->regs, cfg) != BSP_OK)
    {
        __set_PRIMASK(primask);
        return NULL;
    }

    memset(dev, 0, sizeof(*dev));
    dev->port = cfg->port;
    dev->hw = hw;
    dev->rx_buf = rx_buf;
    dev->rx_buf_size = rx_buf_size;
    dev->rx_cb = cfg->rx_cb;
    dev->ctx = cfg->ctx;
    dev->rx_enabled = (cfg->rx_cb != NULL);
    dev->in_use = true;

    DL_UART_Main_disableInterrupt(hw->regs, MSPM0_UART_TX_IRQ_MASK);
    DL_UART_Main_clearInterruptStatus(hw->regs, MSPM0_UART_TX_IRQ_MASK);
    DL_DMA_disableChannel(DMA, hw->tx_dma_ch);

    if (dev->rx_enabled)
        uart_arm_rx_dma(dev);

    NVIC_ClearPendingIRQ(hw->irqn);
    NVIC_SetPriority(hw->irqn, 2u);
    NVIC_EnableIRQ(hw->irqn);
    __set_PRIMASK(primask);
    return dev;
}

bsp_status_t bsp_uart_restart_rx(bsp_uart_dev_t *dev)
{
    if (dev == NULL || !dev->in_use || !dev->rx_enabled)
        return BSP_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uart_arm_rx_dma(dev);
    __set_PRIMASK(primask);
    return BSP_OK;
}

static bsp_status_t uart_send_blocking(struct bsp_uart_dev *dev, const uint8_t *data, uint16_t len)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (dev->tx_busy)
    {
        __set_PRIMASK(primask);
        return BSP_ERR_BUSY;
    }
    dev->tx_busy = true;
    DL_UART_Main_disableInterrupt(dev->hw->regs, MSPM0_UART_TX_IRQ_MASK);
    __set_PRIMASK(primask);

    const uint64_t start_us = bsp_dwt_now_us();
    for (uint16_t i = 0u; i < len; ++i)
    {
        while (DL_UART_Main_isTXFIFOFull(dev->hw->regs))
        {
            if ((uint64_t)(bsp_dwt_now_us() - start_us) >= MSPM0_UART_BLOCK_US)
            {
                dev->tx_busy = false;
                return BSP_ERR_TIMEOUT;
            }
        }
        DL_UART_Main_transmitData(dev->hw->regs, data[i]);
    }

    while (DL_UART_Main_isBusy(dev->hw->regs))
    {
        if ((uint64_t)(bsp_dwt_now_us() - start_us) >= MSPM0_UART_BLOCK_US)
        {
            dev->tx_busy = false;
            return BSP_ERR_TIMEOUT;
        }
    }

    dev->tx_busy = false;
    return BSP_OK;
}

static bsp_status_t uart_send_async(struct bsp_uart_dev *dev, const uint8_t *data, uint16_t len,
                                    bool use_dma)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (dev->tx_busy)
    {
        __set_PRIMASK(primask);
        return BSP_ERR_BUSY;
    }

    const mspm0_uart_hw_t *hw = dev->hw;
    DL_UART_Main_disableInterrupt(hw->regs, MSPM0_UART_TX_IRQ_MASK);
    DL_UART_Main_clearInterruptStatus(hw->regs, MSPM0_UART_TX_IRQ_MASK);

    dev->tx_busy = true;
    dev->tx_ptr = data;
    dev->tx_len = len;
    dev->tx_idx = 0u;
    dev->tx_data_loaded = false;
    dev->tx_eot_seen = false;

    if (use_dma)
    {
        DL_DMA_disableChannel(DMA, hw->tx_dma_ch);
        DL_DMA_setSrcAddr(DMA, hw->tx_dma_ch, (uint32_t)data);
        DL_DMA_setDestAddr(DMA, hw->tx_dma_ch, (uint32_t)&hw->regs->TXDATA);
        DL_DMA_setTransferSize(DMA, hw->tx_dma_ch, len);
        DL_UART_Main_enableInterrupt(hw->regs,
                                     DL_UART_MAIN_INTERRUPT_DMA_DONE_TX |
                                         DL_UART_MAIN_INTERRUPT_EOT_DONE);
        DL_DMA_enableChannel(DMA, hw->tx_dma_ch);
    }
    if (!use_dma)
    {
        DL_UART_Main_enableInterrupt(hw->regs,
                                     DL_UART_MAIN_INTERRUPT_TX |
                                         DL_UART_MAIN_INTERRUPT_EOT_DONE);
    }

    __set_PRIMASK(primask);
    return BSP_OK;
}

bsp_status_t bsp_uart_send(bsp_uart_dev_t *dev, const uint8_t *data, uint16_t len,
                           bsp_uart_tx_mode_t mode)
{
    if (dev == NULL || !dev->in_use || data == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;

    switch (mode)
    {
    case BSP_UART_TX_BLOCKING: return uart_send_blocking(dev, data, len);
    case BSP_UART_TX_IT:       return uart_send_async(dev, data, len, false);
    case BSP_UART_TX_DMA:      return uart_send_async(dev, data, len, true);
    default:                   return BSP_ERR_INVALID_ARG;
    }
}

bool bsp_uart_is_tx_ready(const bsp_uart_dev_t *dev)
{
    return dev != NULL && dev->in_use && !dev->tx_busy;
}

void jf_mspm0_uart_isr(bsp_uart_port_t port)
{
    const int idx = uart_port_to_idx(port);
    if (idx < 0)
        return;

    struct bsp_uart_dev *dev = &s_uart_pool[idx];
    const mspm0_uart_hw_t *hw = &s_uart_hw[idx];
    if (!dev->in_use)
    {
        DL_UART_Main_disableInterrupt(hw->regs, MSPM0_UART_RX_IRQ_MASK | MSPM0_UART_TX_IRQ_MASK);
        DL_UART_Main_clearInterruptStatus(hw->regs, MSPM0_UART_RX_IRQ_MASK | MSPM0_UART_TX_IRQ_MASK);
        return;
    }

    for (;;)
    {
        const DL_UART_IIDX pending = DL_UART_Main_getPendingInterrupt(hw->regs);
        if (pending == DL_UART_IIDX_NO_INTERRUPT)
            return;

        switch (pending)
        {
        case DL_UART_IIDX_DMA_DONE_RX:
        case DL_UART_IIDX_RX_TIMEOUT_ERROR:
        case DL_UART_IIDX_RX:
        case DL_UART_IIDX_OVERRUN_ERROR:
        case DL_UART_IIDX_BREAK_ERROR:
        case DL_UART_IIDX_PARITY_ERROR:
        case DL_UART_IIDX_FRAMING_ERROR:
        case DL_UART_IIDX_NOISE_ERROR:
            if (dev->rx_enabled)
                uart_collect_rx(dev);
            break;

        case DL_UART_IIDX_DMA_DONE_TX:
            DL_DMA_disableChannel(DMA, hw->tx_dma_ch);
            if (!dev->tx_busy)
            {
                DL_UART_Main_disableInterrupt(hw->regs, DL_UART_MAIN_INTERRUPT_DMA_DONE_TX);
                break;
            }
            dev->tx_data_loaded = true;
            if (dev->tx_eot_seen && !DL_UART_Main_isBusy(hw->regs))
                uart_finish_async_tx(dev);
            break;

        case DL_UART_IIDX_TX:
            if (!dev->tx_busy || dev->tx_ptr == NULL)
            {
                DL_UART_Main_disableInterrupt(hw->regs, DL_UART_MAIN_INTERRUPT_TX);
                break;
            }
            while (dev->tx_idx < dev->tx_len && !DL_UART_Main_isTXFIFOFull(hw->regs))
                DL_UART_Main_transmitData(hw->regs, dev->tx_ptr[dev->tx_idx++]);
            if (dev->tx_idx >= dev->tx_len)
            {
                DL_UART_Main_disableInterrupt(hw->regs, DL_UART_MAIN_INTERRUPT_TX);
                dev->tx_data_loaded = true;
                if (dev->tx_eot_seen && !DL_UART_Main_isBusy(hw->regs))
                    uart_finish_async_tx(dev);
            }
            break;

        case DL_UART_IIDX_EOT_DONE:
            if (!dev->tx_busy)
            {
                DL_UART_Main_disableInterrupt(hw->regs, DL_UART_MAIN_INTERRUPT_EOT_DONE);
                break;
            }
            dev->tx_eot_seen = true;
            if (dev->tx_data_loaded)
                uart_finish_async_tx(dev);
            break;

        default:
            return;
        }
    }
}
