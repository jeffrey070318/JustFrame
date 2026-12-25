/**
 * @file dc_motor.cpp
 * @brief 带 AB 相正交编码器的 6P 直流电机驱动实现（H 桥安全换向与四倍频中断解码）。
 */

#include "dc_motor.hpp"
#include <cmath>
#include <limits>
#include "math_utils.hpp"

namespace jf {

namespace {

inline constexpr float kStallDutyMin = 0.55f;
inline constexpr float kStallSpeedMax = 15.0f;
inline constexpr float kStallTimeS = 0.60f;

#if defined(__arm__) && !defined(JF_HOST_TEST)
inline uint32_t IrqLock() noexcept {
    uint32_t primask = 0u;
    __asm volatile("mrs %0, primask" : "=r"(primask));
    __asm volatile("cpsid i" ::: "memory");
    return primask;
}

inline void IrqUnlock(uint32_t primask) noexcept {
    __asm volatile("msr primask, %0" : : "r"(primask) : "memory");
}
#else
inline uint32_t IrqLock() noexcept { return 0u; }
inline void IrqUnlock(uint32_t) noexcept {}
#endif

} // namespace

uint8_t DcMotor::ReadAb() const noexcept {
    const uint8_t a = bsp_gpio_read(cfg_.enc_a_pin) ? 1u : 0u;
    const uint8_t b = bsp_gpio_read(cfg_.enc_b_pin) ? 1u : 0u;
    return static_cast<uint8_t>((a << 1u) | b);
}

void DcMotor::EncExtiThunk(bsp_gpio_pin_t, void *ctx) noexcept {
    auto *self = static_cast<DcMotor *>(ctx);
    if (self == nullptr || !self->initialized_ || !self->has_encoder_) {
        return;
    }

    const uint8_t curr = self->ReadAb();
    const uint8_t prev = self->enc_state_;
    int8_t step = DecodeAb(prev, curr);
    if (step == 0 && curr != prev) {
        self->enc_invalid_ = self->enc_invalid_ + 1u;
    }
    self->enc_state_ = curr;

    if (self->cfg_.encoder_reverse) {
        step = static_cast<int8_t>(-step);
    }
    const int32_t total = self->enc_total_;
    if (step > 0 && total < std::numeric_limits<int32_t>::max()) {
        self->enc_total_ = total + 1;
    }
    if (step < 0 && total > std::numeric_limits<int32_t>::min()) {
        self->enc_total_ = total - 1;
    }
}

void DcMotor::ApplyStopHw() noexcept {
    (void)bsp_pwm_set_duty(pwm_, 0.0f);
    if (cfg_.bridge == DcMotorBridge::PwmDual && pwm2_ != nullptr) {
        const float level = (cfg_.stop_mode == DcMotorStopMode::Brake) ? 1.0f : 0.0f;
        (void)bsp_pwm_set_duty(pwm_, level);
        (void)bsp_pwm_set_duty(pwm2_, level);
    }
    if (cfg_.bridge == DcMotorBridge::PwmIn12) {
        const bool brake = (cfg_.stop_mode == DcMotorStopMode::Brake);
        (void)bsp_gpio_write(cfg_.dir_pin1, brake);
        (void)bsp_gpio_write(cfg_.dir_pin2, brake);
    }
    state_.duty_applied = 0.0f;
}

void DcMotor::ApplyOutputHw(float duty) noexcept {
    if (!std::isfinite(duty) || duty == 0.0f) {
        ApplyStopHw();
        return;
    }

    duty = AbsClamp(duty, cfg_.max_duty);
    const bool forward = (duty > 0.0f) != cfg_.motor_reverse;

    if (cfg_.bridge == DcMotorBridge::PwmDual) {
        (void)bsp_pwm_start(pwm_);
        (void)bsp_pwm_start(pwm2_);
        if (forward) {
            (void)bsp_pwm_set_duty(pwm2_, 0.0f);
            (void)bsp_pwm_set_duty(pwm_, std::fabs(duty));
        } else {
            (void)bsp_pwm_set_duty(pwm_, 0.0f);
            (void)bsp_pwm_set_duty(pwm2_, std::fabs(duty));
        }
        last_forward_ = forward;
        dir_initialized_ = true;
        state_.duty_applied = duty;
        return;
    }

    if (!dir_initialized_ || forward != last_forward_) {
        /* 换向瞬间先清零占空比再切换方向引脚，防止 H 桥直通或反向冲击。 */
        (void)bsp_pwm_set_duty(pwm_, 0.0f);
        if (cfg_.bridge == DcMotorBridge::PwmDir) {
            (void)bsp_gpio_write(cfg_.dir_pin1, forward);
        }
        if (cfg_.bridge == DcMotorBridge::PwmIn12) {
            (void)bsp_gpio_write(cfg_.dir_pin1, forward);
            (void)bsp_gpio_write(cfg_.dir_pin2, !forward);
        }
        last_forward_ = forward;
        dir_initialized_ = true;
    }

    (void)bsp_pwm_start(pwm_);
    (void)bsp_pwm_set_duty(pwm_, std::fabs(duty));
    state_.duty_applied = duty;
}

bsp_status_t DcMotor::Init(const DcMotorConfig &cfg) noexcept {
    if (cfg.bridge != DcMotorBridge::PwmDual && cfg.dir_pin1 == BSP_GPIO_PIN_NONE) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg.bridge == DcMotorBridge::PwmIn12 && cfg.dir_pin2 == BSP_GPIO_PIN_NONE) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg.bridge == DcMotorBridge::PwmDual &&
        (cfg.pwm2_channel < 1u || cfg.pwm2_channel > 4u)) {
        return BSP_ERR_INVALID_ARG;
    }

    const bool use_hw_enc = (cfg.enc_timer_id > 0u);
    const bool has_a = (cfg.enc_a_pin != BSP_GPIO_PIN_NONE);
    const bool has_b = (cfg.enc_b_pin != BSP_GPIO_PIN_NONE);
    if (has_a != has_b || (has_a && cfg.enc_a_pin == cfg.enc_b_pin) || (use_hw_enc && has_a)) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    if (!std::isfinite(cfg_.max_duty) || cfg_.max_duty <= 0.0f || cfg_.max_duty > 1.0f) {
        cfg_.max_duty = 1.0f;
    }
    pwm_ = nullptr;
    pwm2_ = nullptr;
    hw_enc_ = nullptr;
    enc_total_ = 0;
    enc_invalid_ = 0u;
    enc_state_ = 0u;
    last_sample_counts_ = 0;
    state_ = DcMotorState{};
    stall_timer_s_ = 0.0f;
    has_encoder_ = use_hw_enc || has_a;
    dir_initialized_ = false;
    last_forward_ = false;
    initialized_ = false;

    bsp_pwm_cfg_t pcfg{};
    pcfg.timer_id = cfg_.pwm_timer_id;
    pcfg.channel = cfg_.pwm_channel;
    pcfg.period_s = cfg_.pwm_period_s;
    pcfg.duty_ratio = 0.0f;
    pwm_ = bsp_pwm_open(&pcfg);
    if (pwm_ == nullptr) {
        return BSP_ERR_IO;
    }

    if (cfg_.bridge == DcMotorBridge::PwmDual) {
        bsp_pwm_cfg_t p2cfg{};
        p2cfg.timer_id = cfg_.pwm2_timer_id;
        p2cfg.channel = cfg_.pwm2_channel;
        p2cfg.period_s = cfg_.pwm_period_s;
        p2cfg.duty_ratio = 0.0f;
        pwm2_ = bsp_pwm_open(&p2cfg);
        if (pwm2_ == nullptr) {
            return BSP_ERR_IO;
        }
    }

    initialized_ = true;
    ApplyStopHw();

    if (!has_encoder_) {
        return BSP_OK;
    }

    if (use_hw_enc) {
        bsp_encoder_cfg_t ecfg{};
        ecfg.timer_id = cfg_.enc_timer_id;
        ecfg.invert = cfg_.encoder_reverse;
        hw_enc_ = bsp_encoder_open(&ecfg);
        if (hw_enc_ == nullptr) {
            initialized_ = false;
            return BSP_ERR_IO;
        }
        return BSP_OK;
    }

    const uint32_t key = IrqLock();
    enc_state_ = ReadAb();
    enc_total_ = 0;
    enc_invalid_ = 0u;
    last_sample_counts_ = 0;
    IrqUnlock(key);

    if (bsp_gpio_register_exti(cfg_.enc_a_pin, EncExtiThunk, this) != BSP_OK ||
        bsp_gpio_register_exti(cfg_.enc_b_pin, EncExtiThunk, this) != BSP_OK) {
        initialized_ = false;
        return BSP_ERR_IO;
    }
    return BSP_OK;
}

void DcMotor::SetEnable(bool enable) noexcept {
    if (!initialized_) {
        return;
    }

    if (!enable) {
        state_.enabled = false;
        stall_timer_s_ = 0.0f;
        state_.stalled = false;
        ApplyStopHw();
        return;
    }

    if (has_encoder_) {
        if (hw_enc_ != nullptr) {
            int32_t discard = 0;
            (void)bsp_encoder_read_delta(hw_enc_, &discard);
        } else {
            const uint32_t key = IrqLock();
            last_sample_counts_ = enc_total_;
            IrqUnlock(key);
        }
    }
    stall_timer_s_ = 0.0f;
    state_.stalled = false;
    state_.enabled = true;
    ApplyStopHw();
}

void DcMotor::Stop() noexcept { SetEnable(false); }

bsp_status_t DcMotor::Enable() noexcept {
    SetEnable(true);
    return BSP_OK;
}

bsp_status_t DcMotor::Disable() noexcept {
    Stop();
    return BSP_OK;
}

bsp_status_t DcMotor::SetDuty(float duty) noexcept {
    if (!initialized_ || !std::isfinite(duty)) {
        return BSP_ERR_INVALID_ARG;
    }
    if (!state_.enabled) {
        ApplyStopHw();
        return BSP_OK;
    }
    ApplyOutputHw(duty);
    return BSP_OK;
}

bsp_status_t DcMotor::Control(const MotorCmd &cmd) noexcept {
    if (cmd.mode == MotorCmd::Mode::RELAX) {
        return SetDuty(0.0f);
    }
    /* CURRENT 字段按归一化占空比 [-1, 1] 下发。 */
    if (cmd.mode == MotorCmd::Mode::CURRENT) {
        return SetDuty(cmd.current_a);
    }
    return BSP_ERR_UNSUPPORTED;
}

void DcMotor::ResetEncoder() noexcept {
    if (!initialized_ || !has_encoder_) {
        return;
    }

    if (hw_enc_ != nullptr) {
        (void)bsp_encoder_reset(hw_enc_);
        enc_total_ = 0;
    } else {
        const uint32_t key = IrqLock();
        enc_total_ = 0;
        enc_invalid_ = 0u;
        enc_state_ = ReadAb();
        last_sample_counts_ = 0;
        IrqUnlock(key);
    }

    state_.total_counts = 0;
    state_.delta_counts = 0;
    state_.speed_counts_s = 0.0f;
    state_.speed_rad_s = 0.0f;
    state_.angle_rad = 0.0f;
    state_.invalid_transitions = 0u;
}

bsp_status_t DcMotor::Update(float dt_s) noexcept {
    if (!initialized_ || !std::isfinite(dt_s) || dt_s <= 0.0f) {
        return BSP_ERR_INVALID_ARG;
    }

    if (has_encoder_) {
        int32_t total = 0;
        uint32_t invalid = 0u;
        int64_t diff = 0;

        if (hw_enc_ != nullptr) {
            int32_t hw_delta = 0;
            if (bsp_encoder_read_delta(hw_enc_, &hw_delta) != BSP_OK) {
                return BSP_ERR_IO;
            }
            diff = hw_delta;
            const int64_t next_total = static_cast<int64_t>(enc_total_) + diff;
            if (next_total > std::numeric_limits<int32_t>::max()) {
                total = std::numeric_limits<int32_t>::max();
            } else if (next_total < std::numeric_limits<int32_t>::min()) {
                total = std::numeric_limits<int32_t>::min();
            } else {
                total = static_cast<int32_t>(next_total);
            }
            enc_total_ = total;
        } else {
            const uint32_t key = IrqLock();
            total = enc_total_;
            invalid = enc_invalid_;
            IrqUnlock(key);

            diff = static_cast<int64_t>(total) - static_cast<int64_t>(last_sample_counts_);
            last_sample_counts_ = total;
        }

        int16_t delta = static_cast<int16_t>(diff);
        if (diff > std::numeric_limits<int16_t>::max()) {
            delta = std::numeric_limits<int16_t>::max();
        }
        if (diff < std::numeric_limits<int16_t>::min()) {
            delta = std::numeric_limits<int16_t>::min();
        }

        state_.total_counts = total;
        state_.delta_counts = delta;
        state_.invalid_transitions = invalid;
        state_.speed_counts_s = static_cast<float>(delta) / dt_s;

        if (cfg_.counts_per_rev > 0u) {
            const float rad_per_count = kTwoPi / static_cast<float>(cfg_.counts_per_rev);
            state_.speed_rad_s = state_.speed_counts_s * rad_per_count;
            state_.angle_rad = static_cast<float>(total) * rad_per_count;
        }
    }

    if (!state_.enabled || !has_encoder_) {
        stall_timer_s_ = 0.0f;
        state_.stalled = false;
        return BSP_OK;
    }

    /* 轻量堵转检测：高占空比且编码器近似静止超过阈值仅置位标志，不强制锁死输出。 */
    if (std::fabs(state_.duty_applied) >= kStallDutyMin &&
        std::fabs(state_.speed_counts_s) <= kStallSpeedMax) {
        stall_timer_s_ += dt_s;
        if (stall_timer_s_ >= kStallTimeS) {
            state_.stalled = true;
        }
        return BSP_OK;
    }

    stall_timer_s_ = 0.0f;
    state_.stalled = false;
    return BSP_OK;
}

DcMotorState DcMotor::GetState() const noexcept {
    const uint32_t key = IrqLock();
    const DcMotorState out = state_;
    IrqUnlock(key);
    return out;
}

MotorFeedback DcMotor::GetFeedback() const noexcept {
    const DcMotorState st = GetState();
    MotorFeedback fb{};
    fb.abs_angle = CycleAngle(st.angle_rad);
    fb.total_angle_rad = st.angle_rad;
    fb.vel_rad_s = st.speed_rad_s;
    fb.valid = initialized_;
    fb.online = initialized_;
    return fb;
}

} // namespace jf
