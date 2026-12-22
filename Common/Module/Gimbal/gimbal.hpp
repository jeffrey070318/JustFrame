/**
 * @file gimbal.hpp
 * @brief C++17 双轴云台编排类（支持可选绑定 IMotor* Yaw/Pitch 电机，实现直接控制输出与统一卸力）。
 */

#pragma once

#include "gimbal_control.h"
#include "motor.hpp"

namespace jf {

class Gimbal {
public:
    Gimbal() noexcept = default;

    bool Init(const gimbal_ctrl_cfg_t &cfg) noexcept { return gimbal_ctrl_init(&ctrl_, &cfg); }
    void Reset(float yaw_rad = 0.0f, float pitch_rad = 0.0f) noexcept {
        gimbal_ctrl_reset(&ctrl_, yaw_rad, pitch_rad);
    }

    void BindMotors(IMotor *yaw_motor, IMotor *pitch_motor,
                    MotorCmd::Mode out_mode = MotorCmd::Mode::TORQUE) noexcept {
        yaw_motor_ = yaw_motor;
        pitch_motor_ = pitch_motor;
        out_mode_ = out_mode;
    }

    bool Step(const gimbal_ctrl_in_t &in, float dt_s, gimbal_ctrl_out_t &out) noexcept {
        return gimbal_ctrl_step(&ctrl_, &in, dt_s, &out);
    }

    /* 执行计算并按绑定输出模式自动下发至 Yaw/Pitch 电机（RELAX 自动卸力）。 */
    bool StepAndApply(const gimbal_ctrl_in_t &in, float dt_s, gimbal_ctrl_out_t &out) noexcept {
        if (!gimbal_ctrl_step(&ctrl_, &in, dt_s, &out)) {
            return false;
        }
        if (out.active_mode == GIMBAL_MODE_RELAX) {
            if (yaw_motor_ != nullptr) {
                (void)yaw_motor_->Relax();
            }
            if (pitch_motor_ != nullptr) {
                (void)pitch_motor_->Relax();
            }
            return true;
        }
        const MotorCmd yaw_cmd = (out_mode_ == MotorCmd::Mode::CURRENT)
                                     ? MotorCmd::Current(out.yaw_out)
                                     : MotorCmd::Torque(out.yaw_out);
        const MotorCmd pitch_cmd = (out_mode_ == MotorCmd::Mode::CURRENT)
                                       ? MotorCmd::Current(out.pitch_out)
                                       : MotorCmd::Torque(out.pitch_out);
        if (yaw_motor_ != nullptr) {
            (void)yaw_motor_->Control(yaw_cmd);
        }
        if (pitch_motor_ != nullptr) {
            (void)pitch_motor_->Control(pitch_cmd);
        }
        return true;
    }

    const gimbal_ctrl_t &Raw() const noexcept { return ctrl_; }

private:
    gimbal_ctrl_t ctrl_{};
    IMotor *yaw_motor_{nullptr};
    IMotor *pitch_motor_{nullptr};
    MotorCmd::Mode out_mode_{MotorCmd::Mode::TORQUE};
};

} // namespace jf
