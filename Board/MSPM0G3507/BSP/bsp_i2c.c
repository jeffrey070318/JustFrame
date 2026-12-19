/**
 * @file bsp_i2c.c
 * @brief MSPM0G3507 I2C0/I2C1 主机驱动实现（7 位地址直传、微秒超时与故障自动复位总线）。
 */

#include "bsp_i2c.h"
#include <stddef.h>
#include <string.h>
#include "bsp_dwt.h"
#include "ti_msp_dl_config.h"

#define MSPM0_I2C_POOL_SIZE       8u
#define MSPM0_I2C_DEFAULT_TO_MS   10u
#define MSPM0_I2C_MAX_XFER_LEN    0x0FFFu
#define MSPM0_I2C_START_DELAY_CYC 32u
#define MSPM0_I2C_ERR_MASK                                  \
    (DL_I2C_CONTROLLER_STATUS_ERROR |                       \
     DL_I2C_CONTROLLER_STATUS_ARBITRATION_LOST)

struct bsp_i2c_dev
{
    I2C_Regs *regs;
    uint8_t dev_addr_7bit;
    bsp_i2c_xfer_mode_t mode;
    uint32_t timeout_us;
};

static struct bsp_i2c_dev s_i2c_pool[MSPM0_I2C_POOL_SIZE];
static uint8_t s_i2c_count;

static I2C_Regs *i2c_resolve_regs(bsp_i2c_bus_t bus)
{
    switch (bus)
    {
    case BSP_I2C_1: return OLED_I2C_INST;
    case BSP_I2C_2: return MPU_I2C_INST;
    default:        return NULL;
    }
}

static void i2c_recover_bus(I2C_Regs *regs)
{
    DL_I2C_disableInterrupt(regs, 0xFFFFFFFFu);
    DL_I2C_clearInterruptStatus(regs, 0xFFFFFFFFu);
    DL_I2C_disableControllerReadOnTXEmpty(regs);
    DL_I2C_resetControllerTransfer(regs);
    DL_I2C_flushControllerTXFIFO(regs);
    DL_I2C_flushControllerRXFIFO(regs);
    DL_I2C_enableController(regs);
}

static bsp_status_t i2c_wait_status(I2C_Regs *regs, uint64_t start_us, uint32_t timeout_us,
                                    bool wait_idle)
{
    for (;;)
    {
        const uint32_t st = DL_I2C_getControllerStatus(regs);
        if ((st & MSPM0_I2C_ERR_MASK) != 0u)
            return BSP_ERR_IO;
        if (wait_idle && (st & DL_I2C_CONTROLLER_STATUS_IDLE) != 0u)
            return BSP_OK;
        if (!wait_idle && (st & DL_I2C_CONTROLLER_STATUS_BUSY) == 0u)
            return BSP_OK;
        if ((uint64_t)(bsp_dwt_now_us() - start_us) >= (uint64_t)timeout_us)
            return BSP_ERR_TIMEOUT;
    }
}

/* 将可选寄存器地址前缀与正文合为单次 TX 事务，避免栈上拼接大缓冲。 */
static bsp_status_t i2c_tx_segments(struct bsp_i2c_dev *dev, const uint8_t *prefix,
                                    uint8_t prefix_len, const uint8_t *data, uint16_t len,
                                    bool stop_en)
{
    const uint32_t total = (uint32_t)prefix_len + (uint32_t)len;
    if (total == 0u || total > MSPM0_I2C_MAX_XFER_LEN)
        return BSP_ERR_INVALID_ARG;

    I2C_Regs *regs = dev->regs;
    const uint64_t start_us = bsp_dwt_now_us();
    bsp_status_t st = i2c_wait_status(regs, start_us, dev->timeout_us, true);
    if (st != BSP_OK)
    {
        i2c_recover_bus(regs);
        return st;
    }

    DL_I2C_flushControllerTXFIFO(regs);

    uint32_t sent = 0u;
    while (sent < total && !DL_I2C_isControllerTXFIFOFull(regs))
    {
        const uint8_t byte = (sent < prefix_len) ? prefix[sent] : data[sent - prefix_len];
        DL_I2C_transmitControllerData(regs, byte);
        sent++;
    }

    DL_I2C_startControllerTransferAdvanced(
        regs, dev->dev_addr_7bit, DL_I2C_CONTROLLER_DIRECTION_TX, (uint16_t)total,
        DL_I2C_CONTROLLER_START_ENABLE,
        stop_en ? DL_I2C_CONTROLLER_STOP_ENABLE : DL_I2C_CONTROLLER_STOP_DISABLE,
        DL_I2C_CONTROLLER_ACK_DISABLE);
    delay_cycles(MSPM0_I2C_START_DELAY_CYC);

    while (sent < total)
    {
        while (DL_I2C_isControllerTXFIFOFull(regs))
        {
            const uint32_t ctrl = DL_I2C_getControllerStatus(regs);
            if ((ctrl & MSPM0_I2C_ERR_MASK) != 0u)
            {
                i2c_recover_bus(regs);
                return BSP_ERR_IO;
            }
            if ((uint64_t)(bsp_dwt_now_us() - start_us) >= (uint64_t)dev->timeout_us)
            {
                i2c_recover_bus(regs);
                return BSP_ERR_TIMEOUT;
            }
        }
        const uint8_t byte = (sent < prefix_len) ? prefix[sent] : data[sent - prefix_len];
        DL_I2C_transmitControllerData(regs, byte);
        sent++;
    }

    st = i2c_wait_status(regs, start_us, dev->timeout_us, false);
    if (st != BSP_OK)
        i2c_recover_bus(regs);
    return st;
}

static bsp_status_t i2c_rx_buffer(struct bsp_i2c_dev *dev, uint8_t *rx, uint16_t len,
                                  bool wait_idle)
{
    if (rx == NULL || len == 0u || len > MSPM0_I2C_MAX_XFER_LEN)
        return BSP_ERR_INVALID_ARG;

    I2C_Regs *regs = dev->regs;
    const uint64_t start_us = bsp_dwt_now_us();
    if (wait_idle)
    {
        const bsp_status_t idle_st = i2c_wait_status(regs, start_us, dev->timeout_us, true);
        if (idle_st != BSP_OK)
        {
            i2c_recover_bus(regs);
            return idle_st;
        }
    }

    DL_I2C_flushControllerRXFIFO(regs);
    DL_I2C_startControllerTransferAdvanced(
        regs, dev->dev_addr_7bit, DL_I2C_CONTROLLER_DIRECTION_RX, len,
        DL_I2C_CONTROLLER_START_ENABLE, DL_I2C_CONTROLLER_STOP_ENABLE,
        DL_I2C_CONTROLLER_ACK_DISABLE);
    delay_cycles(MSPM0_I2C_START_DELAY_CYC);

    for (uint16_t i = 0u; i < len; ++i)
    {
        while (DL_I2C_isControllerRXFIFOEmpty(regs))
        {
            const uint32_t ctrl = DL_I2C_getControllerStatus(regs);
            if ((ctrl & MSPM0_I2C_ERR_MASK) != 0u)
            {
                i2c_recover_bus(regs);
                return BSP_ERR_IO;
            }
            if ((uint64_t)(bsp_dwt_now_us() - start_us) >= (uint64_t)dev->timeout_us)
            {
                i2c_recover_bus(regs);
                return BSP_ERR_TIMEOUT;
            }
        }
        rx[i] = DL_I2C_receiveControllerData(regs);
    }

    const bsp_status_t done_st = i2c_wait_status(regs, start_us, dev->timeout_us, false);
    if (done_st != BSP_OK)
        i2c_recover_bus(regs);
    return done_st;
}

bsp_i2c_dev_t *bsp_i2c_open(const bsp_i2c_cfg_t *cfg)
{
    if (cfg == NULL || cfg->dev_addr_7bit > 0x7Fu || s_i2c_count >= MSPM0_I2C_POOL_SIZE)
        return NULL;

    I2C_Regs *regs = i2c_resolve_regs(cfg->bus);
    if (regs == NULL)
        return NULL;

    struct bsp_i2c_dev *dev = &s_i2c_pool[s_i2c_count++];
    memset(dev, 0, sizeof(*dev));
    dev->regs = regs;
    dev->dev_addr_7bit = cfg->dev_addr_7bit;
    dev->mode = cfg->mode;
    const uint32_t timeout_ms = (cfg->timeout_ms == 0u) ? MSPM0_I2C_DEFAULT_TO_MS : cfg->timeout_ms;
    dev->timeout_us = timeout_ms * 1000u;
    return dev;
}

bsp_status_t bsp_i2c_transmit(bsp_i2c_dev_t *dev, const uint8_t *tx, uint16_t len)
{
    if (dev == NULL || tx == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;
    if (dev->mode != BSP_I2C_MODE_BLOCKING)
        return BSP_ERR_UNSUPPORTED;

    return i2c_tx_segments(dev, NULL, 0u, tx, len, true);
}

bsp_status_t bsp_i2c_receive(bsp_i2c_dev_t *dev, uint8_t *rx, uint16_t len)
{
    if (dev == NULL || rx == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;
    if (dev->mode != BSP_I2C_MODE_BLOCKING)
        return BSP_ERR_UNSUPPORTED;

    return i2c_rx_buffer(dev, rx, len, true);
}

bsp_status_t bsp_i2c_mem_write(bsp_i2c_dev_t *dev, uint16_t mem_addr, bool mem_addr_16bit,
                               const uint8_t *data, uint16_t len)
{
    if (dev == NULL || data == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;

    uint8_t addr_buf[2];
    const uint8_t addr_len = mem_addr_16bit ? 2u : 1u;
    if (mem_addr_16bit)
    {
        addr_buf[0] = (uint8_t)(mem_addr >> 8);
        addr_buf[1] = (uint8_t)mem_addr;
    }
    if (!mem_addr_16bit)
        addr_buf[0] = (uint8_t)mem_addr;

    return i2c_tx_segments(dev, addr_buf, addr_len, data, len, true);
}

bsp_status_t bsp_i2c_mem_read(bsp_i2c_dev_t *dev, uint16_t mem_addr, bool mem_addr_16bit,
                              uint8_t *data, uint16_t len)
{
    if (dev == NULL || data == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;

    uint8_t addr_buf[2];
    const uint8_t addr_len = mem_addr_16bit ? 2u : 1u;
    if (mem_addr_16bit)
    {
        addr_buf[0] = (uint8_t)(mem_addr >> 8);
        addr_buf[1] = (uint8_t)mem_addr;
    }
    if (!mem_addr_16bit)
        addr_buf[0] = (uint8_t)mem_addr;

    /* 优先 Repeated-START 读寄存器，若从机不兼容则回退为带 STOP 的两段式读写。 */
    bsp_status_t st = i2c_tx_segments(dev, addr_buf, addr_len, NULL, 0u, false);
    if (st == BSP_OK)
    {
        st = i2c_rx_buffer(dev, data, len, false);
        if (st == BSP_OK)
            return BSP_OK;
    }

    st = i2c_tx_segments(dev, addr_buf, addr_len, NULL, 0u, true);
    if (st != BSP_OK)
        return st;
    return i2c_rx_buffer(dev, data, len, true);
}
