/**
 * @file gpio_switch.hpp
 * @brief 通用开关量执行器（电磁铁/激光/气泵）与带消抖开关量传感器（光电/微动限位）驱动。
 */

#pragma once

#include <cstdint>
#include "bsp_gpio.h"
#include "bsp_status.h"

namespace jf {

class GpioActuator {
public:
    GpioActuator() noexcept = default;

    bsp_status_t Init(bsp_gpio_pin_t pin, bool active_high, bool init_on) noexcept;
    bsp_status_t Set(bool on) noexcept;
    bsp_status_t Toggle() noexcept;
    bool State() const noexcept { return state_; }

private:
    bsp_gpio_pin_t pin_{BSP_GPIO_PIN_NONE};
    bool active_high_{true};
    bool state_{false};
    bool initialized_{false};
};

class GpioSensor {
public:
    GpioSensor() noexcept = default;

    bsp_status_t Init(bsp_gpio_pin_t pin, bool active_high, uint16_t debounce_ms) noexcept;

    /* 采样当前引脚并按 debounce_ms（单位 ms）消抖，返回最新稳定触发状态。 */
    bool Poll(uint32_t now_ms) noexcept;
    bool IsTriggered() const noexcept { return triggered_; }

private:
    bsp_gpio_pin_t pin_{BSP_GPIO_PIN_NONE};
    bool active_high_{true};
    uint16_t debounce_ms_{0u};
    bool raw_candidate_{false};
    bool triggered_{false};
    uint32_t changed_ms_{0u};
    bool initialized_{false};
};

} // namespace jf
