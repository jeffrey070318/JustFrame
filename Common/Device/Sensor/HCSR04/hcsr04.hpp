/**
 * @file hcsr04.hpp
 * @brief HC-SR04 非阻塞超声波测距驱动（DWT 10 us Trig + EXTI 双边沿微秒飞行时间测量）。
 */

#pragma once

#include <cstdint>
#include "bsp_gpio.h"
#include "bsp_status.h"

namespace jf {

inline constexpr uint32_t kHcsr04TimeoutUs = 30000u;
inline constexpr float kHcsr04DefaultMinDistM = 0.02f;
inline constexpr float kHcsr04DefaultMaxDistM = 4.00f;

struct Hcsr04Config {
    bsp_gpio_pin_t trig_pin{BSP_GPIO_PIN_NONE};
    bsp_gpio_pin_t echo_pin{BSP_GPIO_PIN_NONE};
    float min_dist_m{kHcsr04DefaultMinDistM}; /* 最小有效测距 [m]，<=0 时默认 0.02 m */
    float max_dist_m{kHcsr04DefaultMaxDistM}; /* 最大有效测距 [m]，<=min 时默认 4.00 m */
};

class Hcsr04 {
public:
    Hcsr04() noexcept = default;
    Hcsr04(const Hcsr04 &) = delete;
    Hcsr04 &operator=(const Hcsr04 &) = delete;

    bsp_status_t Init(const Hcsr04Config &cfg) noexcept;

    /* 发送 12 us Trig 触发脉冲（若上次测量未结束且未超时则直接返回 BSP_ERR_BUSY）。 */
    bsp_status_t Trigger() noexcept;

    bool GetDistance(float &dist_m_out) const noexcept;
    bool Valid() const noexcept { return valid_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    static void EchoExtiThunk(bsp_gpio_pin_t pin, void *ctx) noexcept;
    void OnEchoEdge(bsp_gpio_pin_t pin) noexcept;

    Hcsr04Config cfg_{};
    volatile uint64_t rise_us_{0u};
    volatile bool measuring_{false};
    volatile bool waiting_fall_{false};
    volatile float dist_m_{0.0f};
    volatile bool valid_{false};
    bool initialized_{false};
};

} // namespace jf
