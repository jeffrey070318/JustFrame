/**
 * @file ist8310.c
 * @brief IST8310 三轴磁力计 I2C 驱动实现。
 */

#include "ist8310.h"
#include "bsp_dwt.h"
#include <stddef.h>
#include <string.h>

#define IST8310_REG_WAI   0x00u
#define IST8310_REG_DATA  0x03u
#define IST8310_REG_CNTL1 0x0Au
#define IST8310_REG_CNTL2 0x0Bu
#define IST8310_REG_AVG   0x41u
#define IST8310_REG_PDCNT 0x42u

void ist8310_parse_raw(const uint8_t raw6[6], float mag_ut_out[3])
{
    if (raw6 == NULL || mag_ut_out == NULL)
        return;
    const int16_t mx = (int16_t)((uint16_t)raw6[0] | ((uint16_t)raw6[1] << 8));
    const int16_t my = (int16_t)((uint16_t)raw6[2] | ((uint16_t)raw6[3] << 8));
    const int16_t mz = (int16_t)((uint16_t)raw6[4] | ((uint16_t)raw6[5] << 8));
    mag_ut_out[0] = (float)mx * 0.3f;
    mag_ut_out[1] = (float)my * 0.3f;
    mag_ut_out[2] = (float)mz * 0.3f;
}

bsp_status_t ist8310_init(ist8310_t *dev, const ist8310_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;

    if (cfg->rst_pin != BSP_GPIO_PIN_NONE)
    {
        (void)bsp_gpio_write(cfg->rst_pin, false);
        bsp_dwt_delay_us(20000u);
        (void)bsp_gpio_write(cfg->rst_pin, true);
        bsp_dwt_delay_us(20000u);
    }

    const bsp_i2c_cfg_t icfg = {
        .bus = cfg->bus,
        .dev_addr_7bit = (cfg->dev_addr_7bit != 0u) ? cfg->dev_addr_7bit : IST8310_I2C_ADDR,
        .mode = BSP_I2C_MODE_BLOCKING,
        .timeout_ms = (cfg->timeout_ms > 0u) ? cfg->timeout_ms : 20u,
    };
    dev->i2c = bsp_i2c_open(&icfg);
    if (dev->i2c == NULL)
        return BSP_ERR_IO;

    uint8_t who = 0u;
    if (bsp_i2c_mem_read(dev->i2c, IST8310_REG_WAI, false, &who, 1u) != BSP_OK)
        return BSP_ERR_IO;
    dev->state.chip_id = who;
    if (who != IST8310_WHO_AM_I)
        return BSP_ERR_NOT_READY;

    /* 连续 200 Hz 模式 + 4 次硬件平均 + 标准脉宽。 */
    const uint8_t cntl2 = 0x08u;
    const uint8_t avg = 0x09u;
    const uint8_t pdcnt = 0xC0u;
    const uint8_t cntl1 = 0x0Bu;
    (void)bsp_i2c_mem_write(dev->i2c, IST8310_REG_CNTL2, false, &cntl2, 1u);
    (void)bsp_i2c_mem_write(dev->i2c, IST8310_REG_AVG, false, &avg, 1u);
    (void)bsp_i2c_mem_write(dev->i2c, IST8310_REG_PDCNT, false, &pdcnt, 1u);
    (void)bsp_i2c_mem_write(dev->i2c, IST8310_REG_CNTL1, false, &cntl1, 1u);

    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t ist8310_read(ist8310_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    uint8_t raw[6];
    const bsp_status_t st = bsp_i2c_mem_read(dev->i2c, IST8310_REG_DATA, false, raw, sizeof(raw));
    if (st != BSP_OK)
    {
        dev->state.valid = false;
        return st;
    }

    ist8310_parse_raw(raw, dev->state.mag_ut);
    dev->state.valid = true;
    return BSP_OK;
}
