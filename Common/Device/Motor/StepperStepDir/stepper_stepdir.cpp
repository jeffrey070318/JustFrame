/**
 * @file stepper_stepdir.cpp
 * @brief 通用 STEP/DIR/EN 步进电机梯形加减速跟踪驱动实现。
 */

#include "stepper_stepdir.hpp"
#include <cmath>
#include "bsp_dwt.h"
#include "math_utils.hpp"

namespace jf {

bsp_status_t StepperStepDir::Init(const StepperStepDirConfig &cfg) noexcept {
    if (cfg.step_pin == BSP_GPIO_PIN_NONE || cfg.dir_pin == BSP_GPIO_PIN_NONE ||
        cfg.max_speed_sps <= 0.0f || cfg.accel_sps2 <= 0.0f) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    if (cfg_.pos_gain_per_s <= 0.0f) {
        cfg_.pos_gain_per_s = 20.0f;
    }
    if (cfg_.pulse_high_us == 0u) {
        cfg_.pulse_high_us = 2u;
    }

    current_steps_ = 0;
    target_steps_ = 0;
    current_sps_ = 0.0f;
    step_accum_ = 0.0f;
    enabled_ = false;
    initialized_ = false;

    (void)bsp_gpio_write(cfg_.step_pin, false);
    SetEnable(false);
    initialized_ = true;
    return BSP_OK;
}

void StepperStepDir::SetEnable(bool enable) noexcept {
    enabled_ = enable;
    if (!enable) {
        current_sps_ = 0.0f;
        step_accum_ = 0.0f;
    }
    if (cfg_.en_pin != BSP_GPIO_PIN_NONE) {
        const bool level = enable ? !cfg_.en_active_low : cfg_.en_active_low;
        (void)bsp_gpio_write(cfg_.en_pin, level);
    }
}

void StepperStepDir::Zero() noexcept {
    current_steps_ = 0;
    target_steps_ = 0;
    current_sps_ = 0.0f;
    step_accum_ = 0.0f;
}

int32_t StepperStepDir::Tick(float dt_s) noexcept {
    if (!initialized_ || !enabled_ || !std::isfinite(dt_s) || dt_s <= 0.0f) {
        return 0;
    }

    const int32_t err_steps = target_steps_ - current_steps_;
    if (err_steps == 0) {
        current_sps_ = 0.0f;
        step_accum_ = 0.0f;
        return 0;
    }

    const auto err = static_cast<float>(err_steps);
    const float abs_err = std::fabs(err);
    const float brake_v = std::sqrt(2.0f * cfg_.accel_sps2 * abs_err);
    const float p_v = cfg_.pos_gain_per_s * abs_err;
    const float v_des = Sign(err) * std::fmin(cfg_.max_speed_sps, std::fmin(brake_v, p_v));

    const float dv = AbsClamp(v_des - current_sps_, cfg_.accel_sps2 * dt_s);
    current_sps_ = AbsClamp(current_sps_ + dv, cfg_.max_speed_sps);

    step_accum_ += current_sps_ * dt_s;
    auto emit = static_cast<int32_t>(step_accum_);
    if (emit == 0 && std::fabs(step_accum_) < 1.0f && abs_err <= 1.0f) {
        emit = err_steps;
        step_accum_ = 0.0f;
    } else {
        step_accum_ -= static_cast<float>(emit);
    }

    if (emit == 0) {
        return 0;
    }

    /* 限幅防止单拍超调越过目标。 */
    if (err_steps > 0 && emit > err_steps) {
        emit = err_steps;
    } else if (err_steps < 0 && emit < err_steps) {
        emit = err_steps;
    }

    const bool forward = (emit > 0);
    const bool dir_level = cfg_.dir_invert ? !forward : forward;
    (void)bsp_gpio_write(cfg_.dir_pin, dir_level);

    const auto pulses = static_cast<uint32_t>(forward ? emit : -emit);
    for (uint32_t i = 0u; i < pulses; ++i) {
        (void)bsp_gpio_write(cfg_.step_pin, true);
        bsp_dwt_delay_us(cfg_.pulse_high_us);
        (void)bsp_gpio_write(cfg_.step_pin, false);
        if ((i + 1u) < pulses) {
            bsp_dwt_delay_us(cfg_.pulse_high_us);
        }
    }

    current_steps_ += emit;
    return emit;
}

} // namespace jf
