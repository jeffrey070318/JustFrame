/**
 * @file biquad_filter.cpp
 * @brief 二阶 IIR 双二阶滤波器实现（巴特沃斯低通/高通、陷波与带通）。
 */

#include "biquad_filter.hpp"

#include <cmath>

#include "math_utils.hpp"

namespace jf
{
namespace
{

bool BiquadCheckFreq(float sample_hz, float freq_hz) noexcept
{
    return std::isfinite(sample_hz) && std::isfinite(freq_hz) && sample_hz > 0.0f &&
           freq_hz > 0.0f && freq_hz < (0.499f * sample_hz);
}

} /* namespace */

bool BiquadFilter::InitLpf(float sample_hz, float cutoff_hz) noexcept
{
    if (!BiquadCheckFreq(sample_hz, cutoff_hz))
        return false;

    const float w0 = kTwoPi * cutoff_hz / sample_hz;
    const float cw = std::cos(w0);
    const float sw = std::sin(w0);
    const float alpha = sw / 1.41421356237f; /* 巴特沃斯 Q = sqrt(2)/2 */
    const float a0 = 1.0f + alpha;

    b0_ = ((1.0f - cw) * 0.5f) / a0;
    b1_ = (1.0f - cw) / a0;
    b2_ = b0_;
    a1_ = (-2.0f * cw) / a0;
    a2_ = (1.0f - alpha) / a0;
    z1_ = 0.0f;
    z2_ = 0.0f;
    initialized_ = true;
    return true;
}

bool BiquadFilter::InitHpf(float sample_hz, float cutoff_hz) noexcept
{
    if (!BiquadCheckFreq(sample_hz, cutoff_hz))
        return false;

    const float w0 = kTwoPi * cutoff_hz / sample_hz;
    const float cw = std::cos(w0);
    const float sw = std::sin(w0);
    const float alpha = sw / 1.41421356237f;
    const float a0 = 1.0f + alpha;

    b0_ = ((1.0f + cw) * 0.5f) / a0;
    b1_ = -(1.0f + cw) / a0;
    b2_ = b0_;
    a1_ = (-2.0f * cw) / a0;
    a2_ = (1.0f - alpha) / a0;
    z1_ = 0.0f;
    z2_ = 0.0f;
    initialized_ = true;
    return true;
}

bool BiquadFilter::InitNotch(float sample_hz, float center_hz, float bandwidth_hz) noexcept
{
    if (!BiquadCheckFreq(sample_hz, center_hz) || !std::isfinite(bandwidth_hz) ||
        bandwidth_hz <= 0.0f)
        return false;

    const float w0 = kTwoPi * center_hz / sample_hz;
    const float cw = std::cos(w0);
    const float sw = std::sin(w0);
    const float q = center_hz / bandwidth_hz;
    const float alpha = sw / (2.0f * q);
    const float a0 = 1.0f + alpha;

    b0_ = 1.0f / a0;
    b1_ = (-2.0f * cw) / a0;
    b2_ = 1.0f / a0;
    a1_ = (-2.0f * cw) / a0;
    a2_ = (1.0f - alpha) / a0;
    z1_ = 0.0f;
    z2_ = 0.0f;
    initialized_ = true;
    return true;
}

bool BiquadFilter::InitBpf(float sample_hz, float center_hz, float bandwidth_hz) noexcept
{
    if (!BiquadCheckFreq(sample_hz, center_hz) || !std::isfinite(bandwidth_hz) ||
        bandwidth_hz <= 0.0f)
        return false;

    const float w0 = kTwoPi * center_hz / sample_hz;
    const float cw = std::cos(w0);
    const float sw = std::sin(w0);
    const float q = center_hz / bandwidth_hz;
    const float alpha = sw / (2.0f * q);
    const float a0 = 1.0f + alpha;

    b0_ = alpha / a0;
    b1_ = 0.0f;
    b2_ = -alpha / a0;
    a1_ = (-2.0f * cw) / a0;
    a2_ = (1.0f - alpha) / a0;
    z1_ = 0.0f;
    z2_ = 0.0f;
    initialized_ = true;
    return true;
}

bool BiquadFilter::InitCoeffs(float b0, float b1, float b2, float a1, float a2) noexcept
{
    if (!std::isfinite(b0) || !std::isfinite(b1) || !std::isfinite(b2) || !std::isfinite(a1) ||
        !std::isfinite(a2))
        return false;

    b0_ = b0;
    b1_ = b1;
    b2_ = b2;
    a1_ = a1;
    a2_ = a2;
    z1_ = 0.0f;
    z2_ = 0.0f;
    initialized_ = true;
    return true;
}

void BiquadFilter::Reset(float init_val) noexcept
{
    if (!initialized_)
        return;

    const float v = std::isfinite(init_val) ? init_val : 0.0f;
    /* 使直流稳态输出直接收敛到 init_val，抑制上电阶跃瞬态。 */
    const float denom = 1.0f + a1_ + a2_;
    if (std::fabs(denom) < 1e-12f)
    {
        z1_ = 0.0f;
        z2_ = 0.0f;
        return;
    }
    const float dc_gain = (b0_ + b1_ + b2_) / denom;
    const float y = v * dc_gain;
    z1_ = v * (b1_ + b2_) - y * (a1_ + a2_);
    z2_ = v * b2_ - y * a2_;
}

float BiquadFilter::Update(float x) noexcept
{
    if (!initialized_ || !std::isfinite(x))
        return 0.0f;

    const float y = b0_ * x + z1_;
    z1_ = b1_ * x - a1_ * y + z2_;
    z2_ = b2_ * x - a2_ * y;
    return y;
}

} /* namespace jf */
