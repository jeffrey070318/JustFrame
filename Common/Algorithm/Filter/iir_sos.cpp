/**
 * @file iir_sos.cpp
 * @brief 多节二阶节级联（SOS）IIR 滤波器与双线性变换巴特沃斯在线设计实现。
 */

#include "iir_sos.hpp"

#include <cmath>

#include "math_utils.hpp"

namespace jf
{
namespace
{

bool CheckButter(uint8_t order, float sample_hz, float cutoff_hz) noexcept
{
    if (order < 2u || (order & 1u) != 0u || (order / 2u) > kIirSosMaxStages)
        return false;
    return std::isfinite(sample_hz) && std::isfinite(cutoff_hz) && sample_hz > 0.0f &&
           cutoff_hz > 0.0f && cutoff_hz < (0.499f * sample_hz);
}

} /* namespace */

bool IirSos::Init(const IirSosSection* sections, uint8_t num_stages, float gain) noexcept
{
    if (sections == nullptr || num_stages == 0u || num_stages > kIirSosMaxStages ||
        !std::isfinite(gain))
        return false;

    std::array<BiquadFilter, kIirSosMaxStages> next_stages{};
    for (uint8_t i = 0u; i < num_stages; ++i)
    {
        const float a0 = sections[i].a0;
        if (!std::isfinite(a0) || std::fabs(a0) < 1e-12f)
            return false;
        const float inv_a0 = 1.0f / a0;
        if (!next_stages[i].InitCoeffs(sections[i].b0 * inv_a0, sections[i].b1 * inv_a0,
                                       sections[i].b2 * inv_a0, sections[i].a1 * inv_a0,
                                       sections[i].a2 * inv_a0))
            return false;
    }

    stages_ = next_stages;
    num_stages_ = num_stages;
    gain_ = gain;
    initialized_ = true;
    return true;
}

bool IirSos::DesignButter(uint8_t order, float sample_hz, float cutoff_hz, bool highpass) noexcept
{
    if (!CheckButter(order, sample_hz, cutoff_hz))
        return false;

    const uint8_t num_stages = static_cast<uint8_t>(order / 2u);
    /* 双线性变换频率预畸变，确保数字截止频率精确落在 cutoff_hz。 */
    const float k = std::tan(kPi * cutoff_hz / sample_hz);
    const float k2 = k * k;

    std::array<IirSosSection, kIirSosMaxStages> secs{};
    for (uint8_t i = 0u; i < num_stages; ++i)
    {
        const float theta = kPi * static_cast<float>(2u * i + 1u) / static_cast<float>(2u * order);
        const float damp = 2.0f * std::cos(theta);
        secs[i].a0 = 1.0f + damp * k + k2;
        secs[i].a1 = 2.0f * (k2 - 1.0f);
        secs[i].a2 = 1.0f - damp * k + k2;
        if (highpass)
        {
            secs[i].b0 = 1.0f;
            secs[i].b1 = -2.0f;
            secs[i].b2 = 1.0f;
            continue;
        }
        secs[i].b0 = k2;
        secs[i].b1 = 2.0f * k2;
        secs[i].b2 = k2;
    }

    return Init(secs.data(), num_stages, 1.0f);
}

bool IirSos::InitButterLpf(uint8_t order, float sample_hz, float cutoff_hz) noexcept
{
    return DesignButter(order, sample_hz, cutoff_hz, false);
}

bool IirSos::InitButterHpf(uint8_t order, float sample_hz, float cutoff_hz) noexcept
{
    return DesignButter(order, sample_hz, cutoff_hz, true);
}

void IirSos::Reset(float init_val) noexcept
{
    if (!initialized_)
        return;

    float stage_in = std::isfinite(init_val) ? init_val : 0.0f;
    for (uint8_t i = 0u; i < num_stages_; ++i)
    {
        BiquadFilter& s = stages_[i];
        s.Reset(stage_in);
        const float denom = 1.0f + s.A1() + s.A2();
        stage_in = (std::fabs(denom) < 1e-12f)
                       ? 0.0f
                       : (stage_in * (s.B0() + s.B1() + s.B2()) / denom);
    }
}

float IirSos::Update(float x) noexcept
{
    if (!initialized_ || !std::isfinite(x))
        return 0.0f;

    float v = x;
    for (uint8_t i = 0u; i < num_stages_; ++i)
        v = stages_[i].Update(v);
    return v * gain_;
}

void IirSos::ProcessBlock(const float* in, float* out, std::size_t len) noexcept
{
    if (!initialized_ || in == nullptr || out == nullptr)
        return;

    for (std::size_t i = 0u; i < len; ++i)
        out[i] = Update(in[i]);
}

} /* namespace jf */
