/**
 * @file stepper_stepdir.hpp
 * @brief 通用 STEP/DIR/EN 步进电机脉冲跟踪驱动（适配 A4988/TMC2209/TB6600，内置梯形加减速）。
 */

#pragma once

#include <cstdint>
#include "bsp_gpio.h"
#include "bsp_status.h"

namespace jf {

struct StepperStepDirConfig {
    bsp_gpio_pin_t step_pin{BSP_GPIO_PIN_NONE};
    bsp_gpio_pin_t dir_pin{BSP_GPIO_PIN_NONE};
    bsp_gpio_pin_t en_pin{BSP_GPIO_PIN_NONE}; /* BSP_GPIO_PIN_NONE 表示常使能 */
    bool dir_invert{false};
    bool en_active_low{false};
    float max_speed_sps{0.0f};   /* 最大步进频率 [step/s]，须 > 0 */
    float accel_sps2{0.0f};      /* 最大加速度 [step/s^2]，须 > 0 */
    float pos_gain_per_s{0.0f};  /* 位置跟踪比例增益 [1/s]，0 默认 20.0 */
    uint16_t pulse_high_us{0u};  /* STEP 脉冲高电平脉宽 [us]，0 默认 2 us */
};

class StepperStepDir {
public:
    StepperStepDir() noexcept = default;
    StepperStepDir(const StepperStepDir &) = delete;
    StepperStepDir &operator=(const StepperStepDir &) = delete;

    bsp_status_t Init(const StepperStepDirConfig &cfg) noexcept;
    void SetEnable(bool enable) noexcept;
    void SetTarget(int32_t target_steps) noexcept { target_steps_ = target_steps; }
    void MoveRel(int32_t delta_steps) noexcept { target_steps_ += delta_steps; }
    void Zero() noexcept;

    /* 固定周期调用（典型 1 ms），按梯形加减速规划并输出 STEP 脉冲，返回本次发出步数。 */
    int32_t Tick(float dt_s) noexcept;

    bool IsIdle() const noexcept { return !initialized_ || (current_steps_ == target_steps_); }
    int32_t CurrentSteps() const noexcept { return current_steps_; }
    int32_t TargetSteps() const noexcept { return target_steps_; }
    bool Enabled() const noexcept { return enabled_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    StepperStepDirConfig cfg_{};
    int32_t current_steps_{0};
    int32_t target_steps_{0};
    float current_sps_{0.0f};
    float step_accum_{0.0f};
    bool enabled_{false};
    bool initialized_{false};
};

} // namespace jf
