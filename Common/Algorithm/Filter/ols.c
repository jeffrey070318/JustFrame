/**
 * @file ols.c
 * @brief 滑动窗口普通最小二乘在线平滑与微分器实现。
 */

#include "ols.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool ols_init(ols_t *ols, uint8_t order)
{
    if (ols == NULL || order < 2u || order > OLS_MAX_ORDER)
        return false;

    memset(ols, 0, sizeof(*ols));
    ols->order = order;
    ols->initialized = true;
    return true;
}

void ols_reset(ols_t *ols)
{
    if (ols == NULL)
        return;
    ols->count = 0u;
    ols->t = 0.0f;
    ols->k = 0.0f;
    ols->b = 0.0f;
    ols->smooth = 0.0f;
}

bool ols_update(ols_t *ols, float dt_s, float sample)
{
    if (ols == NULL || !ols->initialized || !isfinite(dt_s) || dt_s <= 0.0f || !isfinite(sample))
        return false;

    ols->t += dt_s;
    if (ols->count < ols->order)
    {
        ols->x[ols->count] = ols->t;
        ols->y[ols->count] = sample;
        ols->count += 1u;
    }
    else
    {
        memmove(&ols->x[0], &ols->x[1], (size_t)(ols->order - 1u) * sizeof(float));
        memmove(&ols->y[0], &ols->y[1], (size_t)(ols->order - 1u) * sizeof(float));
        ols->x[ols->order - 1u] = ols->t;
        ols->y[ols->order - 1u] = sample;
    }

    if (ols->count < 2u)
    {
        ols->k = 0.0f;
        ols->b = sample;
        ols->smooth = sample;
        return true;
    }

    /* 以窗首时刻平移做数值居中，防止长时运行后 t^2 浮点精度损失。 */
    const float t0 = ols->x[0];
    float sx = 0.0f;
    float sy = 0.0f;
    float sxx = 0.0f;
    float sxy = 0.0f;
    for (uint8_t i = 0u; i < ols->count; ++i)
    {
        const float xi = ols->x[i] - t0;
        const float yi = ols->y[i];
        sx += xi;
        sy += yi;
        sxx += xi * xi;
        sxy += xi * yi;
    }

    const float n = (float)ols->count;
    const float denom = n * sxx - sx * sx;
    if (fabsf(denom) < 1e-12f)
    {
        ols->k = 0.0f;
        ols->smooth = sy / n;
        return true;
    }

    ols->k = (n * sxy - sx * sy) / denom;
    const float b_local = (sy - ols->k * sx) / n;
    ols->b = b_local - ols->k * t0;
    ols->smooth = ols->k * (ols->x[ols->count - 1u] - t0) + b_local;
    return true;
}

float ols_derivative(const ols_t *ols)
{
    return (ols != NULL && ols->initialized) ? ols->k : 0.0f;
}

float ols_smooth(const ols_t *ols)
{
    return (ols != NULL && ols->initialized) ? ols->smooth : 0.0f;
}
