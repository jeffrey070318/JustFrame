/**
 * @file zero_check.hpp
 * @brief 周期性编码器与航向角多圈过零展开器（零硬件依赖，支持任意正周期）。
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace jf {

class MultiTurnUnwrap {
public:
    MultiTurnUnwrap() noexcept = default;
    explicit MultiTurnUnwrap(float period) noexcept { (void)Init(period); }

    bool Init(float period) noexcept {
        if (!std::isfinite(period) || period <= 0.0f) {
            return false;
        }
        period_ = period;
        half_period_ = 0.5f * period;
        last_raw_ = 0.0f;
        rounds_ = 0;
        continuous_ = 0.0f;
        initialized_ = false;
        return true;
    }

    void Reset(float raw_val) noexcept {
        if (!std::isfinite(raw_val)) {
            return;
        }
        last_raw_ = raw_val;
        rounds_ = 0;
        continuous_ = raw_val;
        initialized_ = true;
    }

    /* 输入单圈原始值，自动检测跨零跳变并输出连续多圈值。 */
    float Update(float raw_val) noexcept {
        if (!std::isfinite(raw_val) || period_ <= 0.0f) {
            return continuous_;
        }
        if (!initialized_) {
            Reset(raw_val);
            return continuous_;
        }
        const float diff = raw_val - last_raw_;
        if (diff < -half_period_) {
            rounds_ += 1;
        } else if (diff > half_period_) {
            rounds_ -= 1;
        }
        last_raw_ = raw_val;
        continuous_ = raw_val + static_cast<float>(rounds_) * period_;
        return continuous_;
    }

    int32_t Rounds() const noexcept { return rounds_; }
    float Value() const noexcept { return continuous_; }
    float Period() const noexcept { return period_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    float period_{0.0f};      /* 单圈量程（如 8192.0f、360.0f、2*pi） */
    float half_period_{0.0f};
    float last_raw_{0.0f};
    int32_t rounds_{0};
    float continuous_{0.0f};
    bool initialized_{false};
};

} // namespace jf
