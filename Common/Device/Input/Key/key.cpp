/**
 * @file key.cpp
 * @brief 通用 GPIO 按键消抖与点击检测实现。
 */

#include "key.hpp"

namespace jf {

bool Key::ReadRawPressed() const noexcept {
    return bsp_gpio_read(cfg_.pin) == cfg_.active_high;
}

bsp_status_t Key::Init(const KeyConfig &cfg) noexcept {
    if (cfg.pin == BSP_GPIO_PIN_NONE || cfg.debounce_ms == 0u) {
        return BSP_ERR_INVALID_ARG;
    }

    *this = Key{};
    cfg_ = cfg;
    pressed_ = ReadRawPressed();
    candidate_ = pressed_;
    initialized_ = true;
    return BSP_OK;
}

KeyEvent Key::Scan(uint32_t now_ms) noexcept {
    if (!initialized_) {
        return KeyEvent::None;
    }

    const bool raw_pressed = ReadRawPressed();
    if (raw_pressed != candidate_) {
        candidate_ = raw_pressed;
        changed_ms_ = now_ms;
    }

    if (candidate_ == pressed_ ||
        static_cast<uint32_t>(now_ms - changed_ms_) < static_cast<uint32_t>(cfg_.debounce_ms)) {
        return KeyEvent::None;
    }

    pressed_ = candidate_;
    if (pressed_) {
        armed_ = true;
        return KeyEvent::None;
    }

    if (armed_) {
        armed_ = false;
        return KeyEvent::Click;
    }
    return KeyEvent::None;
}

} // namespace jf
