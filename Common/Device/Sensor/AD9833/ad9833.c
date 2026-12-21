/**
 * @file ad9833.c
 * @brief AD9833 SPI DDS 波形发生器驱动实现。
 */

#include "ad9833.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define AD9833_DEFAULT_MCLK_HZ 25000000.0
#define AD9833_CTRL_B28        0x2000u
#define AD9833_CTRL_RESET      0x0100u
#define AD9833_CTRL_OPBITEN    0x0020u
#define AD9833_CTRL_DIV2       0x0008u
#define AD9833_CTRL_MODE       0x0002u

uint32_t ad9833_calc_freq_word(double freq_hz, double mclk_hz)
{
    if (freq_hz <= 0.0 || mclk_hz <= 0.0)
        return 0u;
    const double word = (freq_hz * 268435456.0) / mclk_hz;
    if (word >= 268435455.0)
        return 0x0FFFFFFFu;
    return (uint32_t)(word + 0.5);
}

uint16_t ad9833_calc_phase_word(float phase_deg)
{
    if (!isfinite(phase_deg))
        return 0u;
    float deg = fmodf(phase_deg, 360.0f);
    if (deg < 0.0f)
        deg += 360.0f;
    return (uint16_t)(((deg / 360.0f) * 4096.0f) + 0.5f) & 0x0FFFu;
}

static bsp_status_t ad9833_write_reg(ad9833_t *dev, uint16_t word)
{
    const uint8_t tx[2] = {(uint8_t)(word >> 8), (uint8_t)(word & 0xFFu)};
    return bsp_spi_transmit(dev->spi, tx, 2u);
}

bsp_status_t ad9833_init(ad9833_t *dev, const ad9833_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    if (dev->cfg.mclk_hz <= 0.0)
        dev->cfg.mclk_hz = AD9833_DEFAULT_MCLK_HZ;

    const bsp_spi_cfg_t scfg = {
        .bus = cfg->spi_bus,
        .cs_pin = cfg->fsync_pin,
        .cs_active_low = true,
        .mode = BSP_SPI_MODE_BLOCKING,
        .timeout_ms = 10u,
    };
    dev->spi = bsp_spi_open(&scfg);
    if (dev->spi == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return ad9833_write_reg(dev, AD9833_CTRL_RESET);
}

bsp_status_t ad9833_set_output(ad9833_t *dev, ad9833_wave_t wave, double freq_hz, float phase_deg)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    const uint32_t fword = ad9833_calc_freq_word(freq_hz, dev->cfg.mclk_hz);
    const uint16_t freq_lsb = (uint16_t)(0x4000u | (fword & 0x3FFFu));
    const uint16_t freq_msb = (uint16_t)(0x4000u | ((fword >> 14) & 0x3FFFu));
    const uint16_t phase_reg = (uint16_t)(0xC000u | ad9833_calc_phase_word(phase_deg));

    uint16_t mode_reg = AD9833_CTRL_B28;
    if (wave == AD9833_WAVE_TRIANGLE)
        mode_reg |= AD9833_CTRL_MODE;
    else if (wave == AD9833_WAVE_SQUARE)
        mode_reg |= (AD9833_CTRL_OPBITEN | AD9833_CTRL_DIV2);

    bsp_status_t st = ad9833_write_reg(dev, AD9833_CTRL_B28 | AD9833_CTRL_RESET);
    if (st != BSP_OK)
        return st;
    st = ad9833_write_reg(dev, freq_lsb);
    if (st != BSP_OK)
        return st;
    st = ad9833_write_reg(dev, freq_msb);
    if (st != BSP_OK)
        return st;
    st = ad9833_write_reg(dev, phase_reg);
    if (st != BSP_OK)
        return st;
    return ad9833_write_reg(dev, mode_reg);
}
