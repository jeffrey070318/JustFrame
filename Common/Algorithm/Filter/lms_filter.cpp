/**
 * @file lms_filter.cpp
 * @brief LMS / NLMS 自适应滤波器实现。
 */

#include "lms_filter.hpp"

#include <cmath>

namespace jf
{
namespace
{

inline constexpr float kLmsDefaultEps = 1e-6f;

} /* namespace */

bool LmsFilter::Init(float* weights_buf, float* state_buf, uint16_t num_taps,
                     const LmsFilterConfig& cfg) noexcept
{
    if (weights_buf == nullptr || state_buf == nullptr || num_taps == 0u)
        return false;
    if (!std::isfinite(cfg.mu) || cfg.mu <= 0.0f)
        return false;
    if (!std::isfinite(cfg.leak) || cfg.leak < 0.0f || cfg.leak >= 0.1f)
        return false;

    weights_ = weights_buf;
    state_ = state_buf;
    num_taps_ = num_taps;
    cursor_ = 0u;
    mu_ = cfg.mu;
    eps_ = (std::isfinite(cfg.eps) && cfg.eps > 0.0f) ? cfg.eps : kLmsDefaultEps;
    leak_ = cfg.leak;
    normalized_ = cfg.normalized;
    initialized_ = true;
    Reset();
    return true;
}

void LmsFilter::Reset() noexcept
{
    if (!initialized_)
        return;

    for (uint16_t i = 0u; i < num_taps_; ++i)
    {
        weights_[i] = 0.0f;
        state_[i] = 0.0f;
    }
    cursor_ = 0u;
}

float LmsFilter::Update(float x, float desired, float* y_out) noexcept
{
    if (!initialized_ || !std::isfinite(x) || !std::isfinite(desired))
    {
        if (y_out != nullptr)
            *y_out = 0.0f;
        return 0.0f;
    }

    state_[cursor_] = x;

    float y = 0.0f;
    float energy = 0.0f;
    uint16_t idx = cursor_;
    for (uint16_t k = 0u; k < num_taps_; ++k)
    {
        const float xk = state_[idx];
        y += weights_[k] * xk;
        energy += xk * xk;
        idx = (idx == 0u) ? static_cast<uint16_t>(num_taps_ - 1u) : static_cast<uint16_t>(idx - 1u);
    }

    const float err = desired - y;
    const float step = normalized_ ? (mu_ * err / (energy + eps_)) : (mu_ * err);
    const float decay = 1.0f - mu_ * leak_;

    idx = cursor_;
    for (uint16_t k = 0u; k < num_taps_; ++k)
    {
        weights_[k] = decay * weights_[k] + step * state_[idx];
        idx = (idx == 0u) ? static_cast<uint16_t>(num_taps_ - 1u) : static_cast<uint16_t>(idx - 1u);
    }

    cursor_ = static_cast<uint16_t>((cursor_ + 1u) % num_taps_);
    if (y_out != nullptr)
        *y_out = y;
    return err;
}

} /* namespace jf */
