/**
 * @file median_filter.cpp
 * @brief 奇数窗口滑动中值滤波器实现。
 */

#include "median_filter.hpp"

#include <cmath>

namespace jf
{

bool MedianFilter::Init(uint8_t window) noexcept
{
    if (window < 3u || window > kMedianFilterMaxWindow || (window % 2u) == 0u)
        return false;

    buf_.fill(0.0f);
    window_ = window;
    count_ = 0u;
    cursor_ = 0u;
    initialized_ = true;
    return true;
}

void MedianFilter::Reset() noexcept
{
    count_ = 0u;
    cursor_ = 0u;
}

float MedianFilter::Update(float sample) noexcept
{
    if (!initialized_ || !std::isfinite(sample))
        return 0.0f;

    buf_[cursor_] = sample;
    cursor_ = static_cast<uint8_t>((cursor_ + 1u) % window_);
    if (count_ < window_)
        ++count_;

    std::array<float, kMedianFilterMaxWindow> sorted{};
    for (uint8_t i = 0u; i < count_; ++i)
        sorted[i] = buf_[i];

    for (uint8_t i = 1u; i < count_; ++i)
    {
        const float key = sorted[i];
        uint8_t j = i;
        while (j > 0u && sorted[j - 1u] > key)
        {
            sorted[j] = sorted[j - 1u];
            --j;
        }
        sorted[j] = key;
    }

    return sorted[count_ / 2u];
}

} /* namespace jf */
