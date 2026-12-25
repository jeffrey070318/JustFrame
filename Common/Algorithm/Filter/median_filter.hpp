/**
 * @file median_filter.hpp
 * @brief 奇数窗口滑动中值滤波器（支持窗长 3 .. 15，抑制脉冲野值）。
 */

#pragma once

#include <array>
#include <cstdint>

namespace jf
{

inline constexpr uint8_t kMedianFilterMaxWindow = 15u;

class MedianFilter
{
public:
    /* window 须为 [3, 15] 范围内的奇数。 */
    bool Init(uint8_t window) noexcept;
    void Reset() noexcept;
    float Update(float sample) noexcept;

    uint8_t Window() const noexcept { return window_; }
    uint8_t Count() const noexcept { return count_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    std::array<float, kMedianFilterMaxWindow> buf_{};
    uint8_t window_ = 0u;
    uint8_t count_ = 0u;
    uint8_t cursor_ = 0u;
    bool initialized_ = false;
};

} /* namespace jf */
