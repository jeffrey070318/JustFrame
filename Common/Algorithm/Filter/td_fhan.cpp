/**
 * @file td_fhan.cpp
 * @brief 韩京清非线性最速跟踪微分器（fhan）实现。
 */

#include "td_fhan.hpp"

#include <cmath>

#include "math_utils.hpp"

namespace jf
{

bool TdFhan::Init(float r, float h0, float init_val) noexcept
{
    if (!std::isfinite(r) || r <= 0.0f || !std::isfinite(h0) || h0 <= 0.0f)
        return false;

    r_ = r;
    h0_ = h0;
    x1_ = std::isfinite(init_val) ? init_val : 0.0f;
    x2_ = 0.0f;
    initialized_ = true;
    return true;
}

void TdFhan::Reset(float init_val) noexcept
{
    x1_ = std::isfinite(init_val) ? init_val : 0.0f;
    x2_ = 0.0f;
}

float TdFhan::Update(float target, float dt_s) noexcept
{
    if (!initialized_ || !std::isfinite(target) || !std::isfinite(dt_s) || dt_s <= 0.0f)
        return x1_;

    const float h = h0_;
    const float r = r_;
    const float d = r * h * h;
    const float a0 = h * x2_;
    const float y = (x1_ - target) + a0;
    const float a1 = std::sqrt(d * (d + 8.0f * std::fabs(y)));
    const float a2 = a0 + Sign(y) * (a1 - d) * 0.5f;
    const float sy = 0.5f * (Sign(y + d) - Sign(y - d));
    const float a = (a0 + y - a2) * sy + a2;
    const float sa = 0.5f * (Sign(a + d) - Sign(a - d));
    const float fh = -r * (a / d - Sign(a)) * sa - r * Sign(a);

    x1_ += dt_s * x2_;
    x2_ += dt_s * fh;
    return x1_;
}

} /* namespace jf */
