/**
 * @file led.cpp
 * @brief 通用单色 GPIO LED 常亮与计数短闪实现。
 */

#include "led.hpp"

namespace jf {

namespace {

inline constexpr uint32_t kLedCycleMs = 1000u;
inline constexpr uint32_t kLedSlotMs = 120u;
inline constexpr uint32_t kLedOnMs = 60u;

} // namespace

void Led::Write(bool on) const noexcept {
    const bool high = on ? cfg_.active_high : !cfg_.active_high;
    (void)bsp_gpio_write(cfg_.pin, high);
}

bsp_status_t Led::Init(const LedConfig &cfg) noexcept {
    if (cfg.pin == BSP_GPIO_PIN_NONE) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    mode_ = LedMode::Off;
    cycle_start_ms_ = 0u;
    blink_count_ = 0u;
    initialized_ = true;
    Write(false);
    return BSP_OK;
}

void Led::Off() noexcept {
    if (!initialized_) {
        return;
    }
    mode_ = LedMode::Off;
    Write(false);
}

void Led::On() noexcept {
    if (!initialized_) {
        return;
    }
    mode_ = LedMode::On;
    Write(true);
}

bool Led::Blink(uint8_t count, uint32_t now_ms) noexcept {
    if (!initialized_ || count > kLedMaxBlinkCount) {
        return false;
    }

    if (count == 0u) {
        On();
        return true;
    }

    if (mode_ != LedMode::Blink || blink_count_ != count) {
        mode_ = LedMode::Blink;
        blink_count_ = count;
        cycle_start_ms_ = now_ms;
    }
    return true;
}

void Led::Update(uint32_t now_ms) noexcept {
    if (!initialized_) {
        return;
    }

    if (mode_ == LedMode::Off) {
        Write(false);
        return;
    }
    if (mode_ == LedMode::On) {
        Write(true);
        return;
    }

    const uint32_t elapsed = static_cast<uint32_t>(now_ms - cycle_start_ms_);
    const uint32_t phase = elapsed % kLedCycleMs;
    cycle_start_ms_ += elapsed - phase;

    /* 每组短闪 blink_count_ 次，组末留出熄灭停顿便于肉眼计数。 */
    const bool on = (phase < static_cast<uint32_t>(blink_count_) * kLedSlotMs) &&
                    ((phase % kLedSlotMs) < kLedOnMs);
    Write(on);
}

} // namespace jf
