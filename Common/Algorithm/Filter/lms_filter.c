/**
 * @file lms_filter.c
 * @brief LMS / NLMS 自适应滤波器实现。
 */

#include "lms_filter.h"
#include <math.h>
#include <stddef.h>

#define LMS_DEFAULT_EPS 1e-6f

bool lms_filter_init(lms_filter_t *f, float *weights_buf, float *state_buf,
                     uint16_t num_taps, const lms_filter_cfg_t *cfg)
{
    if (f == NULL || weights_buf == NULL || state_buf == NULL || num_taps == 0u || cfg == NULL)
        return false;
    if (!isfinite(cfg->mu) || cfg->mu <= 0.0f)
        return false;
    if (!isfinite(cfg->leak) || cfg->leak < 0.0f || cfg->leak >= 0.1f)
        return false;

    f->weights = weights_buf;
    f->state = state_buf;
    f->num_taps = num_taps;
    f->cursor = 0u;
    f->mu = cfg->mu;
    f->eps = (isfinite(cfg->eps) && cfg->eps > 0.0f) ? cfg->eps : LMS_DEFAULT_EPS;
    f->leak = cfg->leak;
    f->normalized = cfg->normalized;
    f->initialized = true;
    lms_filter_reset(f);
    return true;
}

void lms_filter_reset(lms_filter_t *f)
{
    if (f == NULL || !f->initialized)
        return;

    for (uint16_t i = 0u; i < f->num_taps; ++i)
    {
        f->weights[i] = 0.0f;
        f->state[i] = 0.0f;
    }
    f->cursor = 0u;
}

float lms_filter_update(lms_filter_t *f, float x, float desired, float *y_out)
{
    if (f == NULL || !f->initialized || !isfinite(x) || !isfinite(desired))
    {
        if (y_out != NULL)
            *y_out = 0.0f;
        return 0.0f;
    }

    f->state[f->cursor] = x;

    float y = 0.0f;
    float energy = 0.0f;
    uint16_t idx = f->cursor;
    for (uint16_t k = 0u; k < f->num_taps; ++k)
    {
        const float xk = f->state[idx];
        y += f->weights[k] * xk;
        energy += xk * xk;
        idx = (idx == 0u) ? (uint16_t)(f->num_taps - 1u) : (uint16_t)(idx - 1u);
    }

    const float err = desired - y;
    const float step = f->normalized ? (f->mu * err / (energy + f->eps)) : (f->mu * err);
    const float decay = 1.0f - f->mu * f->leak;

    idx = f->cursor;
    for (uint16_t k = 0u; k < f->num_taps; ++k)
    {
        f->weights[k] = decay * f->weights[k] + step * f->state[idx];
        idx = (idx == 0u) ? (uint16_t)(f->num_taps - 1u) : (uint16_t)(idx - 1u);
    }

    f->cursor = (uint16_t)((f->cursor + 1u) % f->num_taps);
    if (y_out != NULL)
        *y_out = y;
    return err;
}
