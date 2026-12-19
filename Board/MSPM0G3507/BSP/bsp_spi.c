/**
 * @file bsp_spi.c
 * @brief MSPM0G3507 SPI0/SPI1 主机驱动（按需初始化引脚与外设，支持阻塞与中断收发及软件片选）。
 */

#include "bsp_spi.h"
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include "bsp_dwt.h"
#include "mspm0_board_internal.h"

#define MSPM0_SPI_POOL_SIZE       6u
#define MSPM0_SPI_DEFAULT_TO_MS   10u
#define MSPM0_SPI_SCR_DIV         7u  /* 80 MHz / ((1 + 7) * 2) = 5 MHz SCLK */
#define MSPM0_SPI_DUMMY_BYTE      0xFFu
#define MSPM0_SPI_IT_MASK                                       \
    (DL_SPI_INTERRUPT_TX | DL_SPI_INTERRUPT_RX |                \
     DL_SPI_INTERRUPT_IDLE | DL_SPI_INTERRUPT_RX_OVERFLOW)

typedef struct
{
    SPI_Regs *regs;
    IRQn_Type irqn;
    uint32_t sclk_cm;
    uint32_t sclk_pf;
    uint32_t pico_cm;
    uint32_t pico_pf;
    uint32_t poci_cm;
    uint32_t poci_pf;
    bool initialized;
} spi_bus_hw_t;

struct bsp_spi_dev
{
    bsp_spi_bus_t bus;
    spi_bus_hw_t *hw;
    bsp_gpio_pin_t cs_pin;
    bool cs_active_low;
    bsp_spi_xfer_mode_t mode;
    uint32_t timeout_us;
    bsp_spi_done_cb_t done_cb;
    void *ctx;
};

typedef struct
{
    struct bsp_spi_dev *dev;
    const uint8_t *tx;
    uint8_t *rx;
    uint16_t len;
    uint16_t tx_idx;
    uint16_t rx_idx;
} spi_async_state_t;

/* 选用与 board.json 零冲突的未占用引脚：SPI0=PA6/PA5/PA4，SPI1=PB9/PB8/PB7。 */
static spi_bus_hw_t s_spi_hw[2] = {
    {
        .regs = SPI0,
        .irqn = SPI0_INT_IRQn,
        .sclk_cm = IOMUX_PINCM11,
        .sclk_pf = IOMUX_PINCM11_PF_SPI0_SCLK,
        .pico_cm = IOMUX_PINCM10,
        .pico_pf = IOMUX_PINCM10_PF_SPI0_PICO,
        .poci_cm = IOMUX_PINCM9,
        .poci_pf = IOMUX_PINCM9_PF_SPI0_POCI,
    },
    {
        .regs = SPI1,
        .irqn = SPI1_INT_IRQn,
        .sclk_cm = IOMUX_PINCM26,
        .sclk_pf = IOMUX_PINCM26_PF_SPI1_SCLK,
        .pico_cm = IOMUX_PINCM25,
        .pico_pf = IOMUX_PINCM25_PF_SPI1_PICO,
        .poci_cm = IOMUX_PINCM24,
        .poci_pf = IOMUX_PINCM24_PF_SPI1_POCI,
    },
};

static struct bsp_spi_dev s_spi_pool[MSPM0_SPI_POOL_SIZE];
static uint8_t s_spi_count;
static spi_async_state_t s_async[2];

static int spi_bus_to_idx(bsp_spi_bus_t bus)
{
    switch (bus)
    {
    case BSP_SPI_1: return 0;
    case BSP_SPI_2: return 1;
    default:        return -1;
    }
}

static void spi_cs_select(const struct bsp_spi_dev *dev, bool active)
{
    if (dev->cs_pin == BSP_GPIO_PIN_NONE)
        return;
    const bool level = dev->cs_active_low ? !active : active;
    (void)bsp_gpio_write(dev->cs_pin, level);
}

static void spi_drain_rx(SPI_Regs *regs)
{
    while (!DL_SPI_isRXFIFOEmpty(regs))
        (void)DL_SPI_receiveData8(regs);
}

static void spi_ensure_bus_init(spi_bus_hw_t *hw)
{
    if (hw->initialized)
        return;

    DL_SPI_reset(hw->regs);
    DL_SPI_enablePower(hw->regs);
    delay_cycles(POWER_STARTUP_DELAY);

    DL_GPIO_initPeripheralOutputFunction(hw->sclk_cm, hw->sclk_pf);
    DL_GPIO_initPeripheralOutputFunction(hw->pico_cm, hw->pico_pf);
    DL_GPIO_initPeripheralInputFunction(hw->poci_cm, hw->poci_pf);

    const DL_SPI_ClockConfig clk_cfg = {
        .clockSel = DL_SPI_CLOCK_BUSCLK,
        .divideRatio = DL_SPI_CLOCK_DIVIDE_RATIO_1,
    };
    /* 3 线摩托罗拉模式 0（CPOL=0, CPHA=0），片选交由 bsp_gpio 软件统一管理。 */
    const DL_SPI_Config spi_cfg = {
        .mode = DL_SPI_MODE_CONTROLLER,
        .frameFormat = DL_SPI_FRAME_FORMAT_MOTO3_POL0_PHA0,
        .parity = DL_SPI_PARITY_NONE,
        .dataSize = DL_SPI_DATA_SIZE_8,
        .bitOrder = DL_SPI_BIT_ORDER_MSB_FIRST,
        .chipSelectPin = DL_SPI_CHIP_SELECT_NONE,
    };

    DL_SPI_setClockConfig(hw->regs, &clk_cfg);
    DL_SPI_init(hw->regs, &spi_cfg);
    DL_SPI_setBitRateSerialClockDivider(hw->regs, MSPM0_SPI_SCR_DIV);
    DL_SPI_setFIFOThreshold(hw->regs, DL_SPI_RX_FIFO_LEVEL_ONE_FRAME,
                            DL_SPI_TX_FIFO_LEVEL_ONE_FRAME);
    DL_SPI_disableInterrupt(hw->regs, 0xFFFFFFFFu);
    DL_SPI_clearInterruptStatus(hw->regs, 0xFFFFFFFFu);
    DL_SPI_enable(hw->regs);

    NVIC_ClearPendingIRQ(hw->irqn);
    NVIC_SetPriority(hw->irqn, 2u);
    NVIC_EnableIRQ(hw->irqn);
    hw->initialized = true;
}

static bsp_status_t spi_xfer_blocking(struct bsp_spi_dev *dev, const uint8_t *tx, uint8_t *rx,
                                      uint16_t len)
{
    SPI_Regs *regs = dev->hw->regs;
    const uint64_t start_us = bsp_dwt_now_us();

    spi_drain_rx(regs);
    spi_cs_select(dev, true);

    uint16_t tx_idx = 0u;
    uint16_t rx_idx = 0u;
    while (rx_idx < len)
    {
        if (tx_idx < len && !DL_SPI_isTXFIFOFull(regs))
        {
            const uint8_t out_b = (tx != NULL) ? tx[tx_idx] : MSPM0_SPI_DUMMY_BYTE;
            DL_SPI_transmitData8(regs, out_b);
            tx_idx++;
        }

        if (!DL_SPI_isRXFIFOEmpty(regs))
        {
            const uint8_t in_b = DL_SPI_receiveData8(regs);
            if (rx != NULL)
                rx[rx_idx] = in_b;
            rx_idx++;
            continue;
        }

        if ((uint64_t)(bsp_dwt_now_us() - start_us) >= (uint64_t)dev->timeout_us)
        {
            spi_cs_select(dev, false);
            return BSP_ERR_TIMEOUT;
        }
    }

    while (DL_SPI_isBusy(regs))
    {
        if ((uint64_t)(bsp_dwt_now_us() - start_us) >= (uint64_t)dev->timeout_us)
        {
            spi_cs_select(dev, false);
            return BSP_ERR_TIMEOUT;
        }
    }

    spi_cs_select(dev, false);
    return BSP_OK;
}

static bsp_status_t spi_xfer_it(struct bsp_spi_dev *dev, int idx, const uint8_t *tx, uint8_t *rx,
                                uint16_t len)
{
    spi_async_state_t *st = &s_async[idx];
    SPI_Regs *regs = dev->hw->regs;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (st->dev != NULL)
    {
        __set_PRIMASK(primask);
        return BSP_ERR_BUSY;
    }

    st->dev = dev;
    st->tx = tx;
    st->rx = rx;
    st->len = len;
    st->tx_idx = 0u;
    st->rx_idx = 0u;

    spi_drain_rx(regs);
    DL_SPI_clearInterruptStatus(regs, MSPM0_SPI_IT_MASK);
    spi_cs_select(dev, true);

    while (st->tx_idx < st->len && !DL_SPI_isTXFIFOFull(regs))
    {
        const uint8_t out_b = (st->tx != NULL) ? st->tx[st->tx_idx] : MSPM0_SPI_DUMMY_BYTE;
        DL_SPI_transmitData8(regs, out_b);
        st->tx_idx++;
    }

    const uint32_t irq_en = (st->tx_idx < st->len)
                                ? (DL_SPI_INTERRUPT_TX | DL_SPI_INTERRUPT_RX |
                                   DL_SPI_INTERRUPT_RX_OVERFLOW)
                                : (DL_SPI_INTERRUPT_RX | DL_SPI_INTERRUPT_IDLE |
                                   DL_SPI_INTERRUPT_RX_OVERFLOW);
    DL_SPI_enableInterrupt(regs, irq_en);
    __set_PRIMASK(primask);
    return BSP_OK;
}

static bsp_status_t spi_xfer_dispatch(struct bsp_spi_dev *dev, const uint8_t *tx, uint8_t *rx,
                                      uint16_t len)
{
    const int idx = spi_bus_to_idx(dev->bus);
    if (idx < 0)
        return BSP_ERR_INVALID_ARG;
    if (s_async[idx].dev != NULL)
        return BSP_ERR_BUSY;

    if (dev->mode == BSP_SPI_MODE_BLOCKING)
        return spi_xfer_blocking(dev, tx, rx, len);
    if (dev->mode == BSP_SPI_MODE_IT)
        return spi_xfer_it(dev, idx, tx, rx, len);

    /* MSPM0G3507 的 7 路 DMA 中 6 路已分配给三路 UART 收发，SPI 暂不启用双通道 DMA。 */
    return BSP_ERR_UNSUPPORTED;
}

bsp_spi_dev_t *bsp_spi_open(const bsp_spi_cfg_t *cfg)
{
    if (cfg == NULL || s_spi_count >= MSPM0_SPI_POOL_SIZE)
        return NULL;

    const int idx = spi_bus_to_idx(cfg->bus);
    if (idx < 0)
        return NULL;

    spi_bus_hw_t *hw = &s_spi_hw[idx];
    spi_ensure_bus_init(hw);

    struct bsp_spi_dev *dev = &s_spi_pool[s_spi_count++];
    memset(dev, 0, sizeof(*dev));
    dev->bus = cfg->bus;
    dev->hw = hw;
    dev->cs_pin = cfg->cs_pin;
    dev->cs_active_low = cfg->cs_active_low;
    dev->mode = cfg->mode;
    const uint32_t timeout_ms = (cfg->timeout_ms == 0u) ? MSPM0_SPI_DEFAULT_TO_MS : cfg->timeout_ms;
    dev->timeout_us = timeout_ms * 1000u;
    dev->done_cb = cfg->done_cb;
    dev->ctx = cfg->ctx;

    spi_cs_select(dev, false);
    return dev;
}

bsp_status_t bsp_spi_set_mode(bsp_spi_dev_t *dev, bsp_spi_xfer_mode_t mode)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;
    if (mode == BSP_SPI_MODE_DMA)
        return BSP_ERR_UNSUPPORTED;

    dev->mode = mode;
    return BSP_OK;
}

bsp_status_t bsp_spi_transmit(bsp_spi_dev_t *dev, const uint8_t *tx, uint16_t len)
{
    if (dev == NULL || tx == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;
    return spi_xfer_dispatch(dev, tx, NULL, len);
}

bsp_status_t bsp_spi_receive(bsp_spi_dev_t *dev, uint8_t *rx, uint16_t len)
{
    if (dev == NULL || rx == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;
    return spi_xfer_dispatch(dev, NULL, rx, len);
}

bsp_status_t bsp_spi_transceive(bsp_spi_dev_t *dev, const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    if (dev == NULL || tx == NULL || rx == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;
    return spi_xfer_dispatch(dev, tx, rx, len);
}

static void spi_finish_async(spi_async_state_t *st, SPI_Regs *regs, bool notify)
{
    DL_SPI_disableInterrupt(regs, MSPM0_SPI_IT_MASK);
    DL_SPI_clearInterruptStatus(regs, MSPM0_SPI_IT_MASK);

    struct bsp_spi_dev *dev = st->dev;
    st->dev = NULL;
    if (dev == NULL)
        return;

    spi_cs_select(dev, false);
    if (notify && dev->done_cb != NULL)
        dev->done_cb(dev->ctx);
}

void jf_mspm0_spi_isr(bsp_spi_bus_t bus)
{
    const int idx = spi_bus_to_idx(bus);
    if (idx < 0)
        return;

    SPI_Regs *regs = s_spi_hw[idx].regs;
    spi_async_state_t *st = &s_async[idx];
    if (st->dev == NULL)
    {
        DL_SPI_disableInterrupt(regs, MSPM0_SPI_IT_MASK);
        DL_SPI_clearInterruptStatus(regs, MSPM0_SPI_IT_MASK);
        return;
    }

    for (;;)
    {
        const DL_SPI_IIDX pending = DL_SPI_getPendingInterrupt(regs);
        if ((uint32_t)pending == SPI_CPU_INT_IIDX_STAT_NO_INTR)
            return;

        if (pending == DL_SPI_IIDX_RX_OVERFLOW)
        {
            spi_drain_rx(regs);
            spi_finish_async(st, regs, false);
            return;
        }

        while (st->rx_idx < st->len && !DL_SPI_isRXFIFOEmpty(regs))
        {
            const uint8_t in_b = DL_SPI_receiveData8(regs);
            if (st->rx != NULL)
                st->rx[st->rx_idx] = in_b;
            st->rx_idx++;
        }

        while (st->tx_idx < st->len && !DL_SPI_isTXFIFOFull(regs))
        {
            const uint8_t out_b = (st->tx != NULL) ? st->tx[st->tx_idx] : MSPM0_SPI_DUMMY_BYTE;
            DL_SPI_transmitData8(regs, out_b);
            st->tx_idx++;
        }

        if (st->tx_idx >= st->len)
        {
            DL_SPI_disableInterrupt(regs, DL_SPI_INTERRUPT_TX);
            DL_SPI_enableInterrupt(regs, DL_SPI_INTERRUPT_IDLE);
        }

        if (st->rx_idx >= st->len && !DL_SPI_isBusy(regs))
        {
            spi_finish_async(st, regs, true);
            return;
        }
    }
}
