/**
 * @file dsp_fft.c
 * @brief 迭代基-2 复数 FFT/IFFT、实数 RFFT 与单边谱换算实现。
 */

#include "dsp_fft.h"
#include <math.h>
#include "math_utils.h"

bool dsp_fft_is_pow2(size_t n)
{
    return (n >= 2u) && ((n & (n - 1u)) == 0u);
}

bool dsp_fft_cfft(float *re, float *im, size_t n, bool inverse)
{
    if (re == NULL || im == NULL || !dsp_fft_is_pow2(n))
        return false;

    /* 位反转置换 */
    size_t j = 0u;
    for (size_t i = 1u; i < n; ++i)
    {
        size_t bit = n >> 1u;
        while ((j & bit) != 0u)
        {
            j ^= bit;
            bit >>= 1u;
        }
        j ^= bit;

        if (i < j)
        {
            const float tr = re[i];
            re[i] = re[j];
            re[j] = tr;

            const float ti = im[i];
            im[i] = im[j];
            im[j] = ti;
        }
    }

    const float sign = inverse ? 1.0f : -1.0f;
    for (size_t len = 2u; len <= n; len <<= 1u)
    {
        const size_t half = len >> 1u;
        const float angle = sign * MATH_TWO_PI / (float)len;
        const float w_step_r = cosf(angle);
        const float w_step_i = sinf(angle);

        for (size_t base = 0u; base < n; base += len)
        {
            float wr = 1.0f;
            float wi = 0.0f;
            for (size_t k = 0u; k < half; ++k)
            {
                const size_t idx_even = base + k;
                const size_t idx_odd = idx_even + half;

                const float tr = wr * re[idx_odd] - wi * im[idx_odd];
                const float ti = wr * im[idx_odd] + wi * re[idx_odd];

                const float er = re[idx_even];
                const float ei = im[idx_even];
                re[idx_even] = er + tr;
                im[idx_even] = ei + ti;
                re[idx_odd] = er - tr;
                im[idx_odd] = ei - ti;

                const float next_wr = wr * w_step_r - wi * w_step_i;
                wi = wr * w_step_i + wi * w_step_r;
                wr = next_wr;
            }
        }
    }

    if (inverse)
    {
        const float inv_n = 1.0f / (float)n;
        for (size_t i = 0u; i < n; ++i)
        {
            re[i] *= inv_n;
            im[i] *= inv_n;
        }
    }
    return true;
}

bool dsp_fft_rfft(const float *input, float *re_out, float *im_out, size_t n)
{
    if (input == NULL || re_out == NULL || im_out == NULL || !dsp_fft_is_pow2(n))
        return false;

    for (size_t i = 0u; i < n; ++i)
    {
        re_out[i] = isfinite(input[i]) ? input[i] : 0.0f;
        im_out[i] = 0.0f;
    }
    return dsp_fft_cfft(re_out, im_out, n, false);
}

bool dsp_fft_magnitude(const float *re, const float *im, float *mag_out, size_t n, float window_cg)
{
    if (re == NULL || im == NULL || mag_out == NULL || !dsp_fft_is_pow2(n))
        return false;

    const float cg = (isfinite(window_cg) && window_cg > 1e-9f) ? window_cg : 1.0f;
    const float scale_edge = 1.0f / ((float)n * cg);
    const float scale_mid = 2.0f * scale_edge;
    const size_t half = n >> 1u;

    mag_out[0] = sqrtf(re[0] * re[0] + im[0] * im[0]) * scale_edge;
    for (size_t k = 1u; k < half; ++k)
        mag_out[k] = sqrtf(re[k] * re[k] + im[k] * im[k]) * scale_mid;
    mag_out[half] = sqrtf(re[half] * re[half] + im[half] * im[half]) * scale_edge;
    return true;
}

bool dsp_fft_power(const float *re, const float *im, float *pwr_out, size_t n)
{
    if (re == NULL || im == NULL || pwr_out == NULL || !dsp_fft_is_pow2(n))
        return false;

    const size_t half = n >> 1u;
    for (size_t k = 0u; k <= half; ++k)
        pwr_out[k] = re[k] * re[k] + im[k] * im[k];
    return true;
}

float dsp_fft_bin_phase(const float *re, const float *im, size_t bin)
{
    if (re == NULL || im == NULL)
        return 0.0f;
    return atan2f(im[bin], re[bin]);
}
