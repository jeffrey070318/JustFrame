/**
 * @file median_filter.c
 * @brief 奇数窗口滑动中值滤波器实现。
 */

#include "median_filter.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool median_filter_init(median_filter_t *mf, uint8_t window)
{
    if (mf == NULL || window < 3u || window > MEDIAN_FILTER_MAX_WINDOW || (window % 2u) == 0u)
        return false;

    memset(mf, 0, sizeof(*mf));
    mf->window = window;
    mf->initialized = true;
    return true;
}

void median_filter_reset(median_filter_t *mf)
{
    if (mf == NULL)
        return;
    mf->count = 0u;
    mf->cursor = 0u;
}

float median_filter_update(median_filter_t *mf, float sample)
{
    if (mf == NULL || !mf->initialized || !isfinite(sample))
        return 0.0f;

    mf->buf[mf->cursor] = sample;
    mf->cursor = (uint8_t)((mf->cursor + 1u) % mf->window);
    if (mf->count < mf->window)
        mf->count += 1u;

    float sorted[MEDIAN_FILTER_MAX_WINDOW];
    memcpy(sorted, mf->buf, (size_t)mf->count * sizeof(float));

    for (uint8_t i = 1u; i < mf->count; ++i)
    {
        const float key = sorted[i];
        uint8_t j = i;
        while (j > 0u && sorted[j - 1u] > key)
        {
            sorted[j] = sorted[j - 1u];
            j -= 1u;
        }
        sorted[j] = key;
    }

    return sorted[mf->count / 2u];
}
