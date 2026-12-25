/**
 * @file motor_test.cpp
 * @brief 通用单电机台架安全自检状态机实现。
 */

#include "motor_test.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

void MotorTest::Trip(uint32_t err_bit) noexcept {
    fault_mask_ |= err_bit;
    state_ = MotorTestState::Fault;
    vel_ref_rad_s_ = 0.0f;
    integral_ = 0.0f;
    output_ = 0.0f;
}

bool MotorTest::Init(const MotorTestConfig &cfg) noexcept {
    if (cfg.max_output <= 0.0f) {
        return false;
    }

    cfg_ = cfg;
    if (cfg_.max_temp_c <= 0.0f) {
        cfg_.max_temp_c = 70.0f;
    }
    if (cfg_.stall_out_ratio <= 0.0f || cfg_.stall_out_ratio > 1.0f) {
        cfg_.stall_out_ratio = 0.8f;
    }
    state_ = MotorTestState::Idle;
    fault_mask_ = kMotorTestErrNone;
    vel_ref_rad_s_ = 0.0f;
    integral_ = 0.0f;
    output_ = 0.0f;
    stall_ms_ = 0u;
    initialized_ = true;
    return true;
}

void MotorTest::Start() noexcept {
    if (!initialized_ || state_ == MotorTestState::Fault) {
        return;
    }
    vel_ref_rad_s_ = 0.0f;
    integral_ = 0.0f;
    stall_ms_ = 0u;
    state_ = MotorTestState::Running;
}

void MotorTest::Stop() noexcept {
    if (!initialized_) {
        return;
    }
    if (state_ == MotorTestState::Running) {
        state_ = MotorTestState::Idle;
    }
    vel_ref_rad_s_ = 0.0f;
    integral_ = 0.0f;
    output_ = 0.0f;
    stall_ms_ = 0u;
}

void MotorTest::ClearFault() noexcept {
    if (!initialized_) {
        return;
    }
    fault_mask_ = kMotorTestErrNone;
    state_ = MotorTestState::Idle;
    vel_ref_rad_s_ = 0.0f;
    integral_ = 0.0f;
    output_ = 0.0f;
    stall_ms_ = 0u;
}

float MotorTest::Step(const MotorTestFeedback &fb, float dt_s, uint32_t now_ms) noexcept {
    if (!initialized_) {
        return 0.0f;
    }

    if (state_ != MotorTestState::Running) {
        output_ = 0.0f;
        return 0.0f;
    }

    if (!std::isfinite(dt_s) || dt_s <= 0.0f ||
        (cfg_.max_dt_s > 0.0f && dt_s > cfg_.max_dt_s)) {
        Trip(kMotorTestErrDtOverrun);
        return 0.0f;
    }

    if (!fb.tx_ok) {
        Trip(kMotorTestErrTxFail);
        return 0.0f;
    }

    if (!fb.online || (cfg_.offline_ms > 0u && (now_ms - fb.last_rx_ms) > cfg_.offline_ms)) {
        Trip(kMotorTestErrOffline);
        return 0.0f;
    }

    if (fb.temp_c >= cfg_.max_temp_c) {
        Trip(kMotorTestErrOvertemp);
        return 0.0f;
    }

    /* 斜坡逼近目标速度并执行带条件抗饱和的 PI 速度环。 */
    if (cfg_.ramp_acc_rad_s2 > 0.0f) {
        const float step = cfg_.ramp_acc_rad_s2 * dt_s;
        const float diff = cfg_.target_vel_rad_s - vel_ref_rad_s_;
        if (diff > step) {
            vel_ref_rad_s_ += step;
        } else if (diff < -step) {
            vel_ref_rad_s_ -= step;
        } else {
            vel_ref_rad_s_ = cfg_.target_vel_rad_s;
        }
    } else {
        vel_ref_rad_s_ = cfg_.target_vel_rad_s;
    }

    const float err = vel_ref_rad_s_ - fb.vel_rad_s;
    const float raw_unsat = cfg_.kp * err + integral_;
    const bool pushing_sat = (raw_unsat > cfg_.max_output && err > 0.0f) ||
                             (raw_unsat < -cfg_.max_output && err < 0.0f);
    if (!pushing_sat) {
        integral_ = AbsClamp(integral_ + cfg_.ki * err * dt_s, cfg_.max_output);
    }

    output_ = AbsClamp(cfg_.kp * err + integral_, cfg_.max_output);

    /* 堵转判定：高输出低转速持续达到 stall_time_ms。 */
    if (cfg_.stall_time_ms > 0u) {
        const bool stalled = (std::fabs(output_) >= cfg_.stall_out_ratio * cfg_.max_output) &&
                             (std::fabs(fb.vel_rad_s) <= cfg_.stall_vel_rad_s);
        if (stalled) {
            stall_ms_ += static_cast<uint32_t>(dt_s * 1000.0f + 0.5f);
            if (stall_ms_ >= cfg_.stall_time_ms) {
                Trip(kMotorTestErrStall);
                return 0.0f;
            }
        } else {
            stall_ms_ = 0u;
        }
    }

    return output_;
}

} // namespace jf
