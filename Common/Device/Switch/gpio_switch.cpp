/**
 * @file gpio_switch.cpp
 * @brief 通用开关量执行器与带消抖限位/光电传感器实现。
 */

#include "gpio_switch.hpp"

namespace jf {

bsp_status_t GpioActuator::Init(bsp_gpio_pin_t pin, bool active_high, bool init_on) noexcept {
    if (pin == BSP_GPIO_PIN_NONE) {
        return BSP_ERR_INVALID_ARG;
    }
    pin_ = pin;
    active_high_ = active_high;
    initialized_ = true;
    return Set(init_on);
}

bsp_status_t GpioActuator::Set(bool on) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    state_ = on;
    const bool level = on ? active_high_ : !active_high_;
    return bsp_gpio_write(pin_, level);
}

bsp_status_t GpioActuator::Toggle() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    return Set(!state_);
}

bsp_status_t GpioSensor::Init(bsp_gpio_pin_t pin, bool active_high, uint16_t debounce_ms) noexcept {
    if (pin == BSP_GPIO_PIN_NONE) {
        return BSP_ERR_INVALID_ARG;
    }
    pin_ = pin;
    active_high_ = active_high;
    debounce_ms_ = debounce_ms;
    const bool cur = (bsp_gpio_read(pin) == active_high);
    raw_candidate_ = cur;
    triggered_ = cur;
    changed_ms_ = 0u;
    initialized_ = true;
    return BSP_OK;
}

bool GpioSensor::Poll(uint32_t now_ms) noexcept {
    if (!initialized_) {
        return false;
    }

    const bool raw = (bsp_gpio_read(pin_) == active_high_);
    if (raw != raw_candidate_) {
        raw_candidate_ = raw;
        changed_ms_ = now_ms;
        return triggered_;
    }

    if (triggered_ != raw && static_cast<uint32_t>(now_ms - changed_ms_) >= debounce_ms_) {
        triggered_ = raw;
    }
    return triggered_;
}

} // namespace jf
