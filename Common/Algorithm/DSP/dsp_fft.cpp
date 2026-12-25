/**
 * @file dsp_fft.cpp
 * @brief 迭代基-2 复数 FFT/IFFT、实数 RFFT 与单边谱换算实现。
 */

#include "dsp_fft.hpp"

#include <cmath>

#include "math_utils.hpp"

namespace jf
{

bool DspFftCfft(float* re, float* im, std::size_t n, bool inverse) noexcept
{
    if (re == nullptr || im == nullptr || !DspFftIsPow2(n))
        return false;

    /* 位反转置换 */
    std::size_t j = 0u;
    for (std::size_t i = 1u; i < n; ++i)
    {
        std::size_t bit = n >> 1u;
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
    for (std::size_t len = 2u; len <= n; len <<= 1u)
    {
        const std::size_t half = len >> 1u;
        const float angle = sign * kTwoPi / static_cast<float>(len);
        const float w_step_r = std::cos(angle);
        const float w_step_i = std::sin(angle);

        for (std::size_t base = 0u; base < n; base += len)
        {
            float wr = 1.0f;
            float wi = 0.0f;
            for (std::size_t k = 0u; k < half; ++k)
            {
                const std::size_t idx_even = base + k;
                const std::size_t idx_odd = idx_even + half;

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
        const float inv_n = 1.0f / static_cast<float>(n);
        for (std::size_t i = 0u; i < n; ++i)
        {
            re[i] *= inv_n;
            im[i] *= inv_n;
        }
    }
    return true;
}

bool DspFftRfft(const float* input, float* re_out, float* im_out, std::size_t n) noexcept
{
    if (input == nullptr || re_out == nullptr || im_out == nullptr || !DspFftIsPow2(n))
        return false;

    for (std::size_t i = 0u; i < n; ++i)
    {
        re_out[i] = std::isfinite(input[i]) ? input[i] : 0.0f;
        im_out[i] = 0.0f;
    }
    return DspFftCfft(re_out, im_out, n, false);
}

bool DspFftMagnitude(const float* re, const float* im, float* mag_out, std::size_t n,
                     float window_cg) noexcept
{
    if (re == nullptr || im == nullptr || mag_out == nullptr || !DspFftIsPow2(n))
        return false;

    const float cg = (std::isfinite(window_cg) && window_cg > 1e-9f) ? window_cg : 1.0f;
    const float scale_edge = 1.0f / (static_cast<float>(n) * cg);
    const float scale_mid = 2.0f * scale_edge;
    const std::size_t half = n >> 1u;

    mag_out[0] = std::sqrt(re[0] * re[0] + im[0] * im[0]) * scale_edge;
    for (std::size_t k = 1u; k < half; ++k)
        mag_out[k] = std::sqrt(re[k] * re[k] + im[k] * im[k]) * scale_mid;
    mag_out[half] = std::sqrt(re[half] * re[half] + im[half] * im[half]) * scale_edge;
    return true;
}

bool DspFftPower(const float* re, const float* im, float* pwr_out, std::size_t n) noexcept
{
    if (re == nullptr || im == nullptr || pwr_out == nullptr || !DspFftIsPow2(n))
        return false;

    const std::size_t half = n >> 1u;
    for (std::size_t k = 0u; k <= half; ++k)
        pwr_out[k] = re[k] * re[k] + im[k] * im[k];
    return true;
}

float DspFftBinPhase(const float* re, const float* im, std::size_t bin) noexcept
{
    if (re == nullptr || im == nullptr)
        return 0.0f;
    return std::atan2(im[bin], re[bin]);
}

} /* namespace jf */
