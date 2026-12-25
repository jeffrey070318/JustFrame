/**
 * @file dsp_window.cpp
 * @brief 频谱分析周期窗函数生成、在线加窗与窗增益统计实现。
 */

#include "dsp_window.hpp"

#include <cmath>

#include "math_utils.hpp"

namespace jf
{
namespace
{

/* ISO 18431-2 五项平顶窗系数（主瓣平坦度 < 0.01 dB，峰值归一化为 1）。 */
inline constexpr float kFlattopA0 = 0.21557895f;
inline constexpr float kFlattopA1 = 0.41663158f;
inline constexpr float kFlattopA2 = 0.277263158f;
inline constexpr float kFlattopA3 = 0.083578947f;
inline constexpr float kFlattopA4 = 0.006947368f;

} /* namespace */

float DspWindowSample(DspWindowType type, std::size_t n, std::size_t len) noexcept
{
    if (len == 0u || n >= len)
        return 0.0f;

    const float phi = kTwoPi * static_cast<float>(n) / static_cast<float>(len);
    switch (type)
    {
    case DspWindowType::kRect:
        return 1.0f;
    case DspWindowType::kHann:
        return 0.5f - 0.5f * std::cos(phi);
    case DspWindowType::kHamming:
        return 0.54f - 0.46f * std::cos(phi);
    case DspWindowType::kBlackman:
        return 0.42f - 0.5f * std::cos(phi) + 0.08f * std::cos(2.0f * phi);
    case DspWindowType::kFlattop:
        return kFlattopA0 - kFlattopA1 * std::cos(phi) + kFlattopA2 * std::cos(2.0f * phi) -
               kFlattopA3 * std::cos(3.0f * phi) + kFlattopA4 * std::cos(4.0f * phi);
    }
    return 1.0f;
}

DspWindowStats DspWindowGetStats(DspWindowType type) noexcept
{
    float cg = 1.0f;
    float s2 = 1.0f;
    switch (type)
    {
    case DspWindowType::kRect:
        cg = 1.0f;
        s2 = 1.0f;
        break;
    case DspWindowType::kHann:
        cg = 0.5f;
        s2 = 0.375f;
        break;
    case DspWindowType::kHamming:
        cg = 0.54f;
        s2 = 0.54f * 0.54f + 0.5f * 0.46f * 0.46f;
        break;
    case DspWindowType::kBlackman:
        cg = 0.42f;
        s2 = 0.42f * 0.42f + 0.5f * (0.5f * 0.5f + 0.08f * 0.08f);
        break;
    case DspWindowType::kFlattop:
        cg = kFlattopA0;
        s2 = kFlattopA0 * kFlattopA0 +
             0.5f * (kFlattopA1 * kFlattopA1 + kFlattopA2 * kFlattopA2 +
                     kFlattopA3 * kFlattopA3 + kFlattopA4 * kFlattopA4);
        break;
    }

    DspWindowStats stats{};
    stats.coherent_gain = cg;
    stats.rms_gain = std::sqrt(s2);
    stats.enbw_bins = s2 / (cg * cg);
    return stats;
}

bool DspWindowGenerate(DspWindowType type, float* win_out, std::size_t len,
                       DspWindowStats* stats_out) noexcept
{
    if (win_out == nullptr || len == 0u)
        return false;

    float sum = 0.0f;
    float sum_sq = 0.0f;
    for (std::size_t i = 0u; i < len; ++i)
    {
        const float w = DspWindowSample(type, i, len);
        win_out[i] = w;
        sum += w;
        sum_sq += w * w;
    }

    if (stats_out != nullptr)
    {
        const float inv_n = 1.0f / static_cast<float>(len);
        const float cg = sum * inv_n;
        const float s2 = sum_sq * inv_n;
        stats_out->coherent_gain = cg;
        stats_out->rms_gain = std::sqrt(s2);
        stats_out->enbw_bins = (std::fabs(cg) > 1e-12f) ? (s2 / (cg * cg)) : 1.0f;
    }
    return true;
}

float DspWindowApply(DspWindowType type, const float* in, float* out, std::size_t len) noexcept
{
    if (in == nullptr || out == nullptr || len == 0u)
        return 0.0f;

    float sum = 0.0f;
    for (std::size_t i = 0u; i < len; ++i)
    {
        const float w = DspWindowSample(type, i, len);
        out[i] = in[i] * w;
        sum += w;
    }
    return sum / static_cast<float>(len);
}

bool DspWindowApplyBuf(const float* win, const float* in, float* out, std::size_t len) noexcept
{
    if (win == nullptr || in == nullptr || out == nullptr || len == 0u)
        return false;

    for (std::size_t i = 0u; i < len; ++i)
        out[i] = in[i] * win[i];
    return true;
}

} /* namespace jf */
