/**
 * @file key.hpp
 * @brief 通用 GPIO 按键消抖与松开触发点击检测驱动（多实例，零 HAL 依赖）。
 */

#pragma once

#include <cstdint>
#include "bsp_gpio.h"
#include "bsp_status.h"

namespace jf {

enum class KeyEvent : uint8_t {
    None = 0u,
    Click = 1u
};

struct KeyConfig {
    bsp_gpio_pin_t pin{BSP_GPIO_PIN_NONE};
    bool active_high{false};
    uint16_t debounce_ms{20u};
};

class Key {
public:
    Key() noexcept = default;

    /* 输入与上下拉由板级初始化配置；debounce_ms 必须大于 0。 */
    bsp_status_t Init(const KeyConfig &cfg) noexcept;

    /* 消抖后松开返回一次 KeyEvent::Click，持续长按不重复触发。 */
    KeyEvent Scan(uint32_t now_ms) noexcept;

    /* 返回消抖后的当前物理按压状态。 */
    bool IsPressed() const noexcept { return initialized_ && pressed_; }

private:
    bool ReadRawPressed() const noexcept;

    KeyConfig cfg_{};
    uint32_t changed_ms_{0u};
    bool candidate_{false};
    bool pressed_{false};
    bool armed_{false};
    bool initialized_{false};
};

} // namespace jf
