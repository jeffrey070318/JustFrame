/**
 * @file dc_motor.hpp
 * @brief 带 AB 相正交编码器的 6P 直流电机纯驱动（支持 DRV8701E / TB6612 / 双路 PWM H 桥）。
 *
 * 负责 H 桥安全换向输出、AB 相四倍频硬件/EXTI 编码器计数、速度/角度解算与非阻塞堵转告警，
 * 不含外层 PID 闭环。
 */

#pragma once

#include <cstdint>
#include "bsp_encoder.h"
#include "bsp_gpio.h"
#include "bsp_pwm.h"
#include "bsp_status.h"
#include "motor_interface.hpp"

namespace jf {

/* H 桥控制形态：PwmDir 对应 DRV8701E；PwmIn12 对应 TB6612/L298N；PwmDual 对应双路 PWM。 */
enum class DcMotorBridge : uint8_t {
    PwmDir = 0u,
    PwmIn12,
    PwmDual
};

/* 停机方式：Coast 自由滑行；Brake 短接刹车（PwmIn12 / PwmDual 支持）。 */
enum class DcMotorStopMode : uint8_t {
    Coast = 0u,
    Brake
};

/* pwm_period_s <= 0 保留板级默认周期；enc_timer_id > 0 走硬件正交编码器，否则按 enc_a/b 走 EXTI；
 * counts_per_rev 为输出轴每圈四倍频脉冲数（0 时 rad 输出保持 0）；max_duty 范围 (0, 1]，0 默认 1.0。 */
struct DcMotorConfig {
    DcMotorBridge bridge{DcMotorBridge::PwmDir};
    DcMotorStopMode stop_mode{DcMotorStopMode::Coast};
    uint8_t pwm_timer_id{0u};
    uint8_t pwm_channel{0u};
    uint8_t pwm2_timer_id{0u};
    uint8_t pwm2_channel{0u};
    float pwm_period_s{0.0f};
    bsp_gpio_pin_t dir_pin1{BSP_GPIO_PIN_NONE};
    bsp_gpio_pin_t dir_pin2{BSP_GPIO_PIN_NONE};
    uint8_t enc_timer_id{0u};
    bsp_gpio_pin_t enc_a_pin{BSP_GPIO_PIN_NONE};
    bsp_gpio_pin_t enc_b_pin{BSP_GPIO_PIN_NONE};
    uint32_t counts_per_rev{0u};
    float max_duty{1.0f};
    bool motor_reverse{false};
    bool encoder_reverse{false};
};

struct DcMotorState {
    int32_t total_counts{0};
    int16_t delta_counts{0};
    float speed_counts_s{0.0f};
    float speed_rad_s{0.0f};
    float angle_rad{0.0f};
    float duty_applied{0.0f};
    uint32_t invalid_transitions{0u};
    bool enabled{false};
    bool stalled{false};
};

class DcMotor final : public IMotor {
public:
    DcMotor() noexcept = default;
    DcMotor(const DcMotor &) = delete;
    DcMotor &operator=(const DcMotor &) = delete;

    /* 纯逻辑四倍频格雷码状态转移解码：prev_state/curr_state 低 2 位为 (A << 1) | B，返回 +1/-1/0。 */
    static constexpr int8_t DecodeAb(uint8_t prev_state, uint8_t curr_state) noexcept {
        constexpr int8_t kTable[16] = {
             0, -1,  1,  0,
             1,  0,  0, -1,
            -1,  0,  0,  1,
             0,  1, -1,  0,
        };
        const auto idx =
            static_cast<uint8_t>(((prev_state & 0x03u) << 2u) | (curr_state & 0x03u));
        return kTable[idx];
    }

    bsp_status_t Init(const DcMotorConfig &cfg) noexcept;

    bsp_status_t Enable() noexcept override;
    bsp_status_t Disable() noexcept override;
    bsp_status_t Control(const MotorCmd &cmd) noexcept override;
    MotorFeedback GetFeedback() const noexcept override;
    bool IsOnline() const noexcept override { return initialized_; }

    void SetEnable(bool enable) noexcept;
    void Stop() noexcept;
    bsp_status_t SetDuty(float duty) noexcept;
    void ResetEncoder() noexcept;
    bsp_status_t Update(float dt_s) noexcept;
    DcMotorState GetState() const noexcept;

private:
    static void EncExtiThunk(bsp_gpio_pin_t pin, void *ctx) noexcept;
    uint8_t ReadAb() const noexcept;
    void ApplyStopHw() noexcept;
    void ApplyOutputHw(float duty) noexcept;

    DcMotorConfig cfg_{};
    bsp_pwm_dev_t *pwm_{nullptr};
    bsp_pwm_dev_t *pwm2_{nullptr};
    bsp_encoder_dev_t *hw_enc_{nullptr};
    volatile int32_t enc_total_{0};
    volatile uint32_t enc_invalid_{0u};
    volatile uint8_t enc_state_{0u};
    int32_t last_sample_counts_{0};
    DcMotorState state_{};
    float stall_timer_s_{0.0f};
    bool has_encoder_{false};
    bool dir_initialized_{false};
    bool last_forward_{false};
    bool initialized_{false};
};

} // namespace jf
