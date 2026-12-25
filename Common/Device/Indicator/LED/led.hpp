/**
 * @file led.hpp
 * @brief 通用单色 GPIO LED 驱动，支持常灭、常亮与每秒 1~7 次计数短闪模式。
 */

#pragma once

#include <cstdint>
#include "bsp_gpio.h"
#include "bsp_status.h"

namespace jf {

inline constexpr uint8_t kLedMaxBlinkCount = 7u;

enum class LedMode : uint8_t {
    Off = 0u,
    On = 1u,
    Blink = 2u
};

struct LedConfig {
    bsp_gpio_pin_t pin{BSP_GPIO_PIN_NONE};
    bool active_high{true};
};

class Led {
public:
    Led() noexcept = default;

    bsp_status_t Init(const LedConfig &cfg) noexcept;
    void Off() noexcept;
    void On() noexcept;

    /* 设置计数短闪模式：count=0 为常亮，1..7 为每 1 s 周期内短闪次数；重复同值不重置相位。 */
    bool Blink(uint8_t count, uint32_t now_ms) noexcept;

    /* 周期刷新输出电平；调用方应在同一任务中调用。 */
    void Update(uint32_t now_ms) noexcept;

    LedMode Mode() const noexcept { return mode_; }

private:
    void Write(bool on) const noexcept;

    LedConfig cfg_{};
    LedMode mode_{LedMode::Off};
    uint32_t cycle_start_ms_{0u};
    uint8_t blink_count_{0u};
    bool initialized_{false};
};

} // namespace jf
