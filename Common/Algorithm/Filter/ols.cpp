/**
 * @file ols.cpp
 * @brief 滑动窗口普通最小二乘在线平滑与微分器实现。
 */

#include "ols.hpp"

#include <cmath>

namespace jf
{

bool Ols::Init(uint8_t order) noexcept
{
    if (order < 2u || order > kOlsMaxOrder)
        return false;

    x_.fill(0.0f);
    y_.fill(0.0f);
    order_ = order;
    count_ = 0u;
    t_ = 0.0f;
    k_ = 0.0f;
    b_ = 0.0f;
    smooth_ = 0.0f;
    initialized_ = true;
    return true;
}

void Ols::Reset() noexcept
{
    count_ = 0u;
    t_ = 0.0f;
    k_ = 0.0f;
    b_ = 0.0f;
    smooth_ = 0.0f;
}

bool Ols::Update(float dt_s, float sample) noexcept
{
    if (!initialized_ || !std::isfinite(dt_s) || dt_s <= 0.0f || !std::isfinite(sample))
        return false;

    t_ += dt_s;
    if (count_ < order_)
    {
        x_[count_] = t_;
        y_[count_] = sample;
        ++count_;
    }
    else
    {
        for (uint8_t i = 0u; i + 1u < order_; ++i)
        {
            x_[i] = x_[i + 1u];
            y_[i] = y_[i + 1u];
        }
        x_[order_ - 1u] = t_;
        y_[order_ - 1u] = sample;
    }

    if (count_ < 2u)
    {
        k_ = 0.0f;
        b_ = sample;
        smooth_ = sample;
        return true;
    }

    /* 以窗首时刻平移做数值居中，防止长时运行后 t^2 浮点精度损失。 */
    const float t0 = x_[0];
    float sx = 0.0f;
    float sy = 0.0f;
    float sxx = 0.0f;
    float sxy = 0.0f;
    for (uint8_t i = 0u; i < count_; ++i)
    {
        const float xi = x_[i] - t0;
        const float yi = y_[i];
        sx += xi;
        sy += yi;
        sxx += xi * xi;
        sxy += xi * yi;
    }

    const float n = static_cast<float>(count_);
    const float denom = n * sxx - sx * sx;
    if (std::fabs(denom) < 1e-12f)
    {
        k_ = 0.0f;
        smooth_ = sy / n;
        return true;
    }

    k_ = (n * sxy - sx * sy) / denom;
    const float b_local = (sy - k_ * sx) / n;
    b_ = b_local - k_ * t0;
    smooth_ = k_ * (x_[count_ - 1u] - t0) + b_local;
    return true;
}

} /* namespace jf */
