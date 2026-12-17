/**
 * @file grayscale.c
 * @brief 模拟灰度传感器采样、迟滞判定与黑白校准实现。
 */

#include "grayscale.h"
#include <stddef.h>
#include <string.h>

static uint16_t grayscale_normalize(const grayscale_t *dev, uint16_t raw)
{
    if (dev->white_ref == dev->black_ref)
        return dev->is_black ? GRAYSCALE_LEVEL_SCALE : 0u;

    if (dev->black_high)
    {
        if (raw <= dev->white_ref)
            return 0u;
        if (raw >= dev->black_ref)
            return GRAYSCALE_LEVEL_SCALE;
        return (uint16_t)(((uint32_t)(raw - dev->white_ref) * GRAYSCALE_LEVEL_SCALE) /
                          (uint32_t)(dev->black_ref - dev->white_ref));
    }

    if (raw >= dev->white_ref)
        return 0u;
    if (raw <= dev->black_ref)
        return GRAYSCALE_LEVEL_SCALE;
    return (uint16_t)(((uint32_t)(dev->white_ref - raw) * GRAYSCALE_LEVEL_SCALE) /
                      (uint32_t)(dev->white_ref - dev->black_ref));
}

bsp_status_t grayscale_init(grayscale_t *dev, const grayscale_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->threshold > GRAYSCALE_ADC_MAX ||
        cfg->hysteresis > cfg->threshold ||
        cfg->hysteresis > (uint16_t)(GRAYSCALE_ADC_MAX - cfg->threshold))
        return BSP_ERR_INVALID_ARG;

    bsp_adc_dev_t *adc = bsp_adc_open(&cfg->adc);
    if (adc == NULL)
        return BSP_ERR_IO;

    memset(dev, 0, sizeof(*dev));
    dev->adc = adc;
    dev->threshold = cfg->threshold;
    dev->hysteresis = cfg->hysteresis;
    dev->black_high = cfg->black_high;
    dev->initialized = true;
    return BSP_OK;
}

bool grayscale_read_raw(grayscale_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return false;

    dev->valid = (bsp_adc_read(dev->adc, &dev->raw) == BSP_OK);
    return dev->valid;
}

bool grayscale_read(grayscale_t *dev)
{
    if (!grayscale_read_raw(dev))
        return false;

    const uint16_t low = (uint16_t)(dev->threshold - dev->hysteresis);
    const uint16_t high = (uint16_t)(dev->threshold + dev->hysteresis);
    if (dev->raw >= high)
        dev->is_black = dev->black_high;
    else if (dev->raw <= low)
        dev->is_black = !dev->black_high;

    dev->blackness = grayscale_normalize(dev, dev->raw);
    return true;
}

bool grayscale_calibrate(grayscale_t *dev, uint16_t white_raw, uint16_t black_raw)
{
    if (dev == NULL || !dev->initialized ||
        white_raw > GRAYSCALE_ADC_MAX || black_raw > GRAYSCALE_ADC_MAX)
        return false;

    const uint16_t span = (white_raw > black_raw)
                              ? (uint16_t)(white_raw - black_raw)
                              : (uint16_t)(black_raw - white_raw);
    if (span < GRAYSCALE_MIN_SPAN)
        return false;

    dev->white_ref = white_raw;
    dev->black_ref = black_raw;
    dev->threshold = (uint16_t)(((uint32_t)white_raw + (uint32_t)black_raw) / 2u);
    dev->black_high = (black_raw > white_raw);

    /* 限制迟滞不超过黑白跨度的 1/8，避免掩盖实测黑白差值。 */
    if (dev->hysteresis > (uint16_t)(span / 8u))
        dev->hysteresis = (uint16_t)(span / 8u);

    dev->is_black = false;
    dev->blackness = 0u;
    return true;
}
