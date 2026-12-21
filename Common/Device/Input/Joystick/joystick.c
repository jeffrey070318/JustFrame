/**
 * @file joystick.c
 * @brief 模拟 ADC 摇杆平滑滤波与死区归一化实现。
 */

#include "joystick.h"
#include "math_utils.h"
#include <stddef.h>
#include <string.h>

bool joystick_axis_init(joystick_axis_t *ax, const joystick_axis_cfg_t *cfg)
{
    if (ax == NULL || cfg == NULL || cfg->raw_max <= cfg->raw_min ||
        cfg->raw_center < cfg->raw_min || cfg->raw_center > cfg->raw_max)
        return false;

    memset(ax, 0, sizeof(*ax));
    ax->cfg = *cfg;
    if (cfg->adc.unit != 0u)
    {
        ax->adc = bsp_adc_open(&cfg->adc);
        if (ax->adc == NULL)
            return false;
    }
    ax->initialized = true;
    return true;
}

float joystick_axis_update(joystick_axis_t *ax, uint16_t raw_adc)
{
    if (ax == NULL || !ax->initialized)
        return 0.0f;

    ax->hist[ax->hist_idx] = raw_adc;
    ax->hist_idx = (uint8_t)((ax->hist_idx + 1u) & 0x03u);
    if (ax->hist_count < 4u)
        ax->hist_count += 1u;

    uint32_t sum = 0u;
    for (uint8_t i = 0u; i < ax->hist_count; ++i)
        sum += ax->hist[i];
    const float avg = (float)sum / (float)ax->hist_count;

    const float delta = avg - (float)ax->cfg.raw_center;
    const float db = (float)ax->cfg.deadband;
    float norm = 0.0f;

    if (delta > db)
    {
        const float span = (float)(ax->cfg.raw_max - ax->cfg.raw_center) - db;
        norm = (span > 1.0f) ? ((delta - db) / span) : 1.0f;
    }
    else if (delta < -db)
    {
        const float span = (float)(ax->cfg.raw_center - ax->cfg.raw_min) - db;
        norm = (span > 1.0f) ? ((delta + db) / span) : -1.0f;
    }

    norm = math_clamp(norm, -1.0f, 1.0f);
    if (ax->cfg.invert)
        norm = -norm;
    ax->norm_val = norm;
    return norm;
}

bool joystick_axis_read_update(joystick_axis_t *ax, float *norm_out)
{
    uint16_t raw = 0u;
    if (ax == NULL || !ax->initialized || ax->adc == NULL || bsp_adc_read(ax->adc, &raw) != BSP_OK)
        return false;
    const float v = joystick_axis_update(ax, raw);
    if (norm_out != NULL)
        *norm_out = v;
    return true;
}
