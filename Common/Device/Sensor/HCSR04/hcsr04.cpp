/**
 * @file hcsr04.cpp
 * @brief HC-SR04 非阻塞超声波测距驱动实现。
 */

#include "hcsr04.hpp"
#include "bsp_dwt.h"

namespace jf {

void Hcsr04::EchoExtiThunk(bsp_gpio_pin_t pin, void *ctx) noexcept {
    if (ctx == nullptr) {
        return;
    }
    static_cast<Hcsr04 *>(ctx)->OnEchoEdge(pin);
}

void Hcsr04::OnEchoEdge(bsp_gpio_pin_t pin) noexcept {
    if (!initialized_) {
        return;
    }

    const uint64_t now_us = bsp_dwt_now_us();
    if (bsp_gpio_read(pin)) {
        rise_us_ = now_us;
        waiting_fall_ = true;
        return;
    }

    if (!waiting_fall_) {
        return;
    }

    waiting_fall_ = false;
    measuring_ = false;
    const uint64_t tof_us = (now_us >= rise_us_) ? (now_us - rise_us_) : 0u;
    /* 声速 343 m/s 往返：dist = tof_us * 1e-6 * 343 / 2 = tof_us * 0.0001715 m。 */
    const float d = static_cast<float>(tof_us) * 0.0001715f;
    if (d >= cfg_.min_dist_m && d <= cfg_.max_dist_m) {
        dist_m_ = d;
        valid_ = true;
        return;
    }
    valid_ = false;
}

bsp_status_t Hcsr04::Init(const Hcsr04Config &cfg) noexcept {
    if (cfg.trig_pin == BSP_GPIO_PIN_NONE || cfg.echo_pin == BSP_GPIO_PIN_NONE) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    rise_us_ = 0u;
    measuring_ = false;
    waiting_fall_ = false;
    dist_m_ = 0.0f;
    valid_ = false;
    initialized_ = false;

    if (cfg_.min_dist_m <= 0.0f) {
        cfg_.min_dist_m = kHcsr04DefaultMinDistM;
    }
    if (cfg_.max_dist_m <= cfg_.min_dist_m) {
        cfg_.max_dist_m = kHcsr04DefaultMaxDistM;
    }

    (void)bsp_gpio_write(cfg_.trig_pin, false);
    const bsp_status_t st = bsp_gpio_register_exti(cfg_.echo_pin, &Hcsr04::EchoExtiThunk, this);
    if (st != BSP_OK) {
        return st;
    }

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t Hcsr04::Trigger() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    const uint64_t now_us = bsp_dwt_now_us();
    if (measuring_ && (now_us - rise_us_) < kHcsr04TimeoutUs) {
        return BSP_ERR_BUSY;
    }

    measuring_ = true;
    waiting_fall_ = false;
    rise_us_ = now_us;

    (void)bsp_gpio_write(cfg_.trig_pin, true);
    bsp_dwt_delay_us(12u);
    (void)bsp_gpio_write(cfg_.trig_pin, false);
    return BSP_OK;
}

bool Hcsr04::GetDistance(float &dist_m_out) const noexcept {
    if (!initialized_ || !valid_) {
        return false;
    }
    dist_m_out = dist_m_;
    return true;
}

} // namespace jf
