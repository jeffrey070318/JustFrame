/**
 * @file fir_filter.cpp
 * @brief 环形缓冲 FIR 卷积与窗函数法（LPF/HPF/BPF/BSF）系数生成实现。
 */

#include "fir_filter.hpp"

#include <cmath>

#include "math_utils.hpp"

namespace jf
{
namespace
{

bool CheckFreq(float sample_hz, float freq_hz) noexcept
{
    return std::isfinite(sample_hz) && std::isfinite(freq_hz) && sample_hz > 0.0f &&
           freq_hz > 0.0f && freq_hz < (0.499f * sample_hz);
}

float WindowVal(FirWindow win, uint16_t n, uint16_t num_taps) noexcept
{
    const float denom = static_cast<float>(num_taps - 1u);
    const float r = static_cast<float>(n) / denom;
    switch (win)
    {
    case FirWindow::kRect:
        return 1.0f;
    case FirWindow::kHann:
        return 0.5f - 0.5f * std::cos(kTwoPi * r);
    case FirWindow::kHamming:
        return 0.54f - 0.46f * std::cos(kTwoPi * r);
    case FirWindow::kBlackman:
        return 0.42f - 0.5f * std::cos(kTwoPi * r) + 0.08f * std::cos(2.0f * kTwoPi * r);
    }
    return 1.0f;
}

/* 理想低通脉冲响应 2*fc*sinc(2*fc*x)，x 为相对对称中心的采样偏移。 */
float IdealLpf(float fc_norm, float x) noexcept
{
    if (std::fabs(x) < 1e-6f)
        return 2.0f * fc_norm;
    return std::sin(kTwoPi * fc_norm * x) / (kPi * x);
}

} /* namespace */

bool FirFilter::Init(const float* coeffs, float* state_buf, uint16_t num_taps) noexcept
{
    if (coeffs == nullptr || state_buf == nullptr || num_taps == 0u)
        return false;

    coeffs_ = coeffs;
    state_ = state_buf;
    num_taps_ = num_taps;
    cursor_ = 0u;
    initialized_ = true;
    Reset(0.0f);
    return true;
}

void FirFilter::Reset(float init_val) noexcept
{
    if (!initialized_)
        return;

    const float v = std::isfinite(init_val) ? init_val : 0.0f;
    for (uint16_t i = 0u; i < num_taps_; ++i)
        state_[i] = v;
    cursor_ = 0u;
}

float FirFilter::Update(float x) noexcept
{
    if (!initialized_ || !std::isfinite(x))
        return 0.0f;

    state_[cursor_] = x;

    float acc = 0.0f;
    uint16_t idx = cursor_;
    for (uint16_t k = 0u; k < num_taps_; ++k)
    {
        acc += coeffs_[k] * state_[idx];
        idx = (idx == 0u) ? static_cast<uint16_t>(num_taps_ - 1u) : static_cast<uint16_t>(idx - 1u);
    }

    cursor_ = static_cast<uint16_t>((cursor_ + 1u) % num_taps_);
    return acc;
}

void FirFilter::ProcessBlock(const float* in, float* out, std::size_t len) noexcept
{
    if (!initialized_ || in == nullptr || out == nullptr)
        return;

    for (std::size_t i = 0u; i < len; ++i)
        out[i] = Update(in[i]);
}

bool FirFilter::DesignLpf(float* coeffs_out, uint16_t num_taps, float sample_hz, float cutoff_hz,
                          FirWindow win) noexcept
{
    if (coeffs_out == nullptr || num_taps < 3u || !CheckFreq(sample_hz, cutoff_hz))
        return false;

    const float fc = cutoff_hz / sample_hz;
    const float mid = 0.5f * static_cast<float>(num_taps - 1u);
    float sum = 0.0f;
    for (uint16_t n = 0u; n < num_taps; ++n)
    {
        coeffs_out[n] = IdealLpf(fc, static_cast<float>(n) - mid) * WindowVal(win, n, num_taps);
        sum += coeffs_out[n];
    }

    if (std::fabs(sum) < 1e-12f)
        return false;
    const float inv_sum = 1.0f / sum;
    for (uint16_t n = 0u; n < num_taps; ++n)
        coeffs_out[n] *= inv_sum;
    return true;
}

bool FirFilter::DesignHpf(float* coeffs_out, uint16_t num_taps, float sample_hz, float cutoff_hz,
                          FirWindow win) noexcept
{
    if ((num_taps & 1u) == 0u || !DesignLpf(coeffs_out, num_taps, sample_hz, cutoff_hz, win))
        return false;

    /* 奇数阶 I 型线性相位低通做谱反转得到严格线性相位高通：h_hp[n] = delta[n - M] - h_lp[n]。 */
    for (uint16_t n = 0u; n < num_taps; ++n)
        coeffs_out[n] = -coeffs_out[n];
    coeffs_out[num_taps / 2u] += 1.0f;
    return true;
}

bool FirFilter::DesignBpf(float* coeffs_out, uint16_t num_taps, float sample_hz, float low_hz,
                          float high_hz, FirWindow win) noexcept
{
    if (coeffs_out == nullptr || num_taps < 3u || !CheckFreq(sample_hz, low_hz) ||
        !CheckFreq(sample_hz, high_hz) || low_hz >= high_hz)
        return false;

    const float fl = low_hz / sample_hz;
    const float fh = high_hz / sample_hz;
    const float mid = 0.5f * static_cast<float>(num_taps - 1u);
    const float w_center = kPi * (fl + fh);

    float re = 0.0f;
    float im = 0.0f;
    for (uint16_t n = 0u; n < num_taps; ++n)
    {
        const float x = static_cast<float>(n) - mid;
        const float h = (IdealLpf(fh, x) - IdealLpf(fl, x)) * WindowVal(win, n, num_taps);
        coeffs_out[n] = h;
        const float angle = w_center * x;
        re += h * std::cos(angle);
        im -= h * std::sin(angle);
    }

    const float gain = std::sqrt(re * re + im * im);
    if (gain < 1e-12f)
        return false;
    const float inv_gain = 1.0f / gain;
    for (uint16_t n = 0u; n < num_taps; ++n)
        coeffs_out[n] *= inv_gain;
    return true;
}

bool FirFilter::DesignBsf(float* coeffs_out, uint16_t num_taps, float sample_hz, float low_hz,
                          float high_hz, FirWindow win) noexcept
{
    if ((num_taps & 1u) == 0u ||
        !DesignBpf(coeffs_out, num_taps, sample_hz, low_hz, high_hz, win))
        return false;

    float dc_sum = 0.0f;
    for (uint16_t n = 0u; n < num_taps; ++n)
    {
        coeffs_out[n] = -coeffs_out[n];
        dc_sum += coeffs_out[n];
    }
    coeffs_out[num_taps / 2u] += 1.0f;
    dc_sum += 1.0f;

    if (std::fabs(dc_sum) < 1e-12f)
        return false;
    const float inv_dc = 1.0f / dc_sum;
    for (uint16_t n = 0u; n < num_taps; ++n)
        coeffs_out[n] *= inv_dc;
    return true;
}

} /* namespace jf */
