/**
 * @file stepper_28byj48.cpp
 * @brief 28BYJ-48 四相步进电机半步/双相全步定时换相实现。
 */

#include "stepper_28byj48.hpp"

namespace jf {

namespace {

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
inline void IrqUnlock(uint32_t primask) noexcept { (void)primask; }
#endif

/* 奇数相位 1/3/5/7 对应双相全步 {0x3, 0x6, 0xC, 0x9}，步进 2 即为四拍高力矩模式。 */
inline constexpr uint8_t kHalfStepSeq[8] = {1u, 3u, 2u, 6u, 4u, 12u, 8u, 9u};

} // namespace

void Stepper28Byj48::WriteCoils(uint8_t mask) const noexcept {
    for (uint8_t i = 0u; i < 4u; ++i) {
        (void)bsp_gpio_write(cfg_.coil_pins[i], (mask & static_cast<uint8_t>(1u << i)) != 0u);
    }
}

void Stepper28Byj48::RampStep() noexcept {
    const int16_t cur = speed_;
    const int16_t target = target_speed_;
    if (accel_per_ms_ == 0u || cur == target) {
        return;
    }

    const int32_t diff = static_cast<int32_t>(target) - static_cast<int32_t>(cur);
    const int32_t step = static_cast<int32_t>(accel_per_ms_);
    int16_t next = target;
    if (diff > step) {
        next = static_cast<int16_t>(cur + step);
    } else if (diff < -step) {
        next = static_cast<int16_t>(cur - step);
    }
    speed_ = next;

    if ((next > 0 && cur < 0) || (next < 0 && cur > 0)) {
        accumulator_ = 0u;
    }
    if (next == 0) {
        accumulator_ = 0u;
        WriteCoils(0u);
    }
}

bsp_status_t Stepper28Byj48::Init(const Stepper28Byj48Config &cfg) noexcept {
    for (uint8_t i = 0u; i < 4u; ++i) {
        if (cfg.coil_pins[i] == BSP_GPIO_PIN_NONE) {
            return BSP_ERR_INVALID_ARG;
        }
        for (uint8_t j = 0u; j < i; ++j) {
            if (cfg.coil_pins[i] == cfg.coil_pins[j]) {
                return BSP_ERR_INVALID_ARG;
            }
        }
    }

    cfg_ = cfg;
    if (cfg_.tick_hz == 0u) {
        cfg_.tick_hz = kStepper28Byj48DefaultTickHz;
    }
    if (cfg_.tick_hz < 1000u) {
        initialized_ = false;
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.max_step_hz == 0u) {
        cfg_.max_step_hz = kStepper28Byj48MaxStepHz;
    }
    if (cfg_.cmd_timeout_ms == 0u) {
        cfg_.cmd_timeout_ms = kStepper28Byj48DefaultTimeoutMs;
    }

    ticks_per_ms_ = static_cast<uint16_t>(cfg_.tick_hz / 1000u);
    timeout_ticks_ = static_cast<uint32_t>(cfg_.cmd_timeout_ms) * static_cast<uint32_t>(ticks_per_ms_);
    accel_per_ms_ = (cfg_.accel_hz_per_s > 0u)
                        ? static_cast<uint16_t>((static_cast<uint32_t>(cfg_.accel_hz_per_s) + 999u) /
                                                1000u)
                        : 0u;
    target_speed_ = 0;
    speed_ = 0;
    accumulator_ = 0u;
    command_age_ = 0u;
    step_count_ = 0;
    accel_div_ = 0u;
    phase_ = 7u;
    initialized_ = true;
    WriteCoils(0u);
    return BSP_OK;
}

void Stepper28Byj48::SetSpeed(int16_t step_hz) noexcept {
    if (!initialized_) {
        return;
    }

    const auto max_hz = static_cast<int16_t>(cfg_.max_step_hz);
    if (step_hz > max_hz) {
        step_hz = max_hz;
    }
    if (step_hz < -max_hz) {
        step_hz = static_cast<int16_t>(-max_hz);
    }

    const uint32_t key = IrqLock();
    target_speed_ = step_hz;
    command_age_ = 0u;
    if (accel_per_ms_ == 0u) {
        const int16_t cur = speed_;
        if ((step_hz > 0 && cur < 0) || (step_hz < 0 && cur > 0)) {
            accumulator_ = 0u;
        }
        speed_ = step_hz;
        if (step_hz == 0) {
            accumulator_ = 0u;
            WriteCoils(0u);
        }
    }
    IrqUnlock(key);
}

void Stepper28Byj48::Stop() noexcept {
    if (!initialized_) {
        return;
    }

    const uint32_t key = IrqLock();
    target_speed_ = 0;
    speed_ = 0;
    accumulator_ = 0u;
    command_age_ = 0u;
    accel_div_ = 0u;
    WriteCoils(0u);
    IrqUnlock(key);
}

int32_t Stepper28Byj48::GetSteps() const noexcept {
    if (!initialized_) {
        return 0;
    }

    const uint32_t key = IrqLock();
    const int32_t steps = step_count_;
    IrqUnlock(key);
    return steps;
}

void Stepper28Byj48::Tick() noexcept {
    if (!initialized_) {
        return;
    }

    if (speed_ == 0 && target_speed_ == 0) {
        return;
    }

    command_age_ += 1u;
    if (command_age_ >= timeout_ticks_) {
        target_speed_ = 0;
        speed_ = 0;
        accumulator_ = 0u;
        accel_div_ = 0u;
        WriteCoils(0u);
        return;
    }

    accel_div_ += 1u;
    if (accel_div_ >= ticks_per_ms_) {
        accel_div_ = 0u;
        RampStep();
    }

    const int16_t cur = speed_;
    if (cur == 0) {
        return;
    }

    const uint32_t threshold = cfg_.full_step ? (2u * cfg_.tick_hz) : cfg_.tick_hz;
    const uint8_t step_delta = cfg_.full_step ? 2u : 1u;
    const auto drive_speed = cfg_.reverse ? static_cast<int16_t>(-cur) : cur;
    const auto abs_speed = static_cast<uint32_t>(cur < 0 ? -cur : cur);

    accumulator_ += abs_speed;
    if (accumulator_ >= threshold) {
        accumulator_ -= threshold;
        const uint8_t dir_step = (drive_speed > 0) ? step_delta : static_cast<uint8_t>(8u - step_delta);
        phase_ = static_cast<uint8_t>((phase_ + dir_step) & 7u);
        const int32_t delta = (cur > 0) ? static_cast<int32_t>(step_delta)
                                        : -static_cast<int32_t>(step_delta);
        step_count_ = step_count_ + delta;
        WriteCoils(kHalfStepSeq[phase_]);
    }
}

} // namespace jf
