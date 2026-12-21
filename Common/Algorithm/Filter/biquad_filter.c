/**
 * @file biquad_filter.c
 * @brief 二阶 IIR 双二阶滤波器实现（巴特沃斯低通/高通与陷波）。
 */

#include "biquad_filter.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static bool biquad_check_freq(float sample_hz, float freq_hz)
{
    return isfinite(sample_hz) && isfinite(freq_hz) &&
           sample_hz > 0.0f && freq_hz > 0.0f && freq_hz < (0.499f * sample_hz);
}

bool biquad_init_lpf(biquad_filter_t *f, float sample_hz, float cutoff_hz)
{
    if (f == NULL || !biquad_check_freq(sample_hz, cutoff_hz))
        return false;

    const float w0 = MATH_TWO_PI * cutoff_hz / sample_hz;
    const float cw = cosf(w0);
    const float sw = sinf(w0);
    const float alpha = sw / 1.41421356237f; /* 巴特沃斯 Q = sqrt(2)/2 */
    const float a0 = 1.0f + alpha;

    memset(f, 0, sizeof(*f));
    f->b0 = ((1.0f - cw) * 0.5f) / a0;
    f->b1 = (1.0f - cw) / a0;
    f->b2 = f->b0;
    f->a1 = (-2.0f * cw) / a0;
    f->a2 = (1.0f - alpha) / a0;
    f->initialized = true;
    return true;
}

bool biquad_init_hpf(biquad_filter_t *f, float sample_hz, float cutoff_hz)
{
    if (f == NULL || !biquad_check_freq(sample_hz, cutoff_hz))
        return false;

    const float w0 = MATH_TWO_PI * cutoff_hz / sample_hz;
    const float cw = cosf(w0);
    const float sw = sinf(w0);
    const float alpha = sw / 1.41421356237f;
    const float a0 = 1.0f + alpha;

    memset(f, 0, sizeof(*f));
    f->b0 = ((1.0f + cw) * 0.5f) / a0;
    f->b1 = -(1.0f + cw) / a0;
    f->b2 = f->b0;
    f->a1 = (-2.0f * cw) / a0;
    f->a2 = (1.0f - alpha) / a0;
    f->initialized = true;
    return true;
}

bool biquad_init_notch(biquad_filter_t *f, float sample_hz, float center_hz, float bandwidth_hz)
{
    if (f == NULL || !biquad_check_freq(sample_hz, center_hz) ||
        !isfinite(bandwidth_hz) || bandwidth_hz <= 0.0f)
        return false;

    const float w0 = MATH_TWO_PI * center_hz / sample_hz;
    const float cw = cosf(w0);
    const float sw = sinf(w0);
    const float q = center_hz / bandwidth_hz;
    const float alpha = sw / (2.0f * q);
    const float a0 = 1.0f + alpha;

    memset(f, 0, sizeof(*f));
    f->b0 = 1.0f / a0;
    f->b1 = (-2.0f * cw) / a0;
    f->b2 = 1.0f / a0;
    f->a1 = (-2.0f * cw) / a0;
    f->a2 = (1.0f - alpha) / a0;
    f->initialized = true;
    return true;
}

bool biquad_init_bpf(biquad_filter_t *f, float sample_hz, float center_hz, float bandwidth_hz)
{
    if (f == NULL || !biquad_check_freq(sample_hz, center_hz) ||
        !isfinite(bandwidth_hz) || bandwidth_hz <= 0.0f)
        return false;

    const float w0 = MATH_TWO_PI * center_hz / sample_hz;
    const float cw = cosf(w0);
    const float sw = sinf(w0);
    const float q = center_hz / bandwidth_hz;
    const float alpha = sw / (2.0f * q);
    const float a0 = 1.0f + alpha;

    memset(f, 0, sizeof(*f));
    f->b0 = alpha / a0;
    f->b1 = 0.0f;
    f->b2 = -alpha / a0;
    f->a1 = (-2.0f * cw) / a0;
    f->a2 = (1.0f - alpha) / a0;
    f->initialized = true;
    return true;
}

bool biquad_init_coeffs(biquad_filter_t *f, float b0, float b1, float b2, float a1, float a2)
{
    if (f == NULL || !isfinite(b0) || !isfinite(b1) || !isfinite(b2) ||
        !isfinite(a1) || !isfinite(a2))
        return false;

    memset(f, 0, sizeof(*f));
    f->b0 = b0;
    f->b1 = b1;
    f->b2 = b2;
    f->a1 = a1;
    f->a2 = a2;
    f->initialized = true;
    return true;
}

void biquad_reset(biquad_filter_t *f, float init_val)
{
    if (f == NULL || !f->initialized)
        return;
    const float v = isfinite(init_val) ? init_val : 0.0f;
    /* 使直流稳态输出直接收敛到 init_val，抑制上电阶跃瞬态。 */
    const float denom = 1.0f + f->a1 + f->a2;
    if (fabsf(denom) < 1e-12f)
    {
        f->z1 = 0.0f;
        f->z2 = 0.0f;
        return;
    }
    const float dc_gain = (f->b0 + f->b1 + f->b2) / denom;
    const float y = v * dc_gain;
    f->z1 = v * (f->b1 + f->b2) - y * (f->a1 + f->a2);
    f->z2 = v * f->b2 - y * f->a2;
}

float biquad_update(biquad_filter_t *f, float x)
{
    if (f == NULL || !f->initialized || !isfinite(x))
        return 0.0f;

    const float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;
    return y;
}
