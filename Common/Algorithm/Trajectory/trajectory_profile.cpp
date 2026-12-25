/**
 * @file trajectory_profile.cpp
 * @brief 梯形轨迹限制器与五次多项式轨迹规划实现。
 */

#include "trajectory_profile.hpp"

#include <cmath>

#include "math_utils.hpp"

namespace jf
{

bool TrapLimiter::Init(float max_vel, float max_acc, float init_pos) noexcept
{
    if (!std::isfinite(max_vel) || max_vel <= 0.0f || !std::isfinite(max_acc) ||
        max_acc <= 0.0f || !std::isfinite(init_pos))
        return false;

    max_vel_ = max_vel;
    max_acc_ = max_acc;
    pos_ = init_pos;
    vel_ = 0.0f;
    initialized_ = true;
    return true;
}

void TrapLimiter::Reset(float pos, float vel) noexcept
{
    pos_ = std::isfinite(pos) ? pos : 0.0f;
    vel_ = std::isfinite(vel) ? vel : 0.0f;
}

float TrapLimiter::Step(float target_pos, float dt_s) noexcept
{
    if (!initialized_ || !std::isfinite(target_pos) || !std::isfinite(dt_s) || dt_s <= 0.0f)
        return pos_;

    const float err = target_pos - pos_;
    /* 依据剩余制动距离 v^2 = 2*a*|err| 确定当前期望速度上限。 */
    const float brake_v = std::sqrt(2.0f * max_acc_ * std::fabs(err));
    const float v_des = Sign(err) * std::fmin(max_vel_, brake_v);
    const float dv = AbsClamp(v_des - vel_, max_acc_ * dt_s);
    vel_ = AbsClamp(vel_ + dv, max_vel_);
    const float next_pos = pos_ + vel_ * dt_s;

    /* 一步内即可抵达且接近零速时精确落位，防止微小振荡。 */
    if ((err * (target_pos - next_pos) <= 0.0f) && std::fabs(vel_) <= max_acc_ * dt_s * 1.5f)
    {
        pos_ = target_pos;
        vel_ = 0.0f;
        return pos_;
    }

    pos_ = next_pos;
    return pos_;
}

bool QuinticTrajectory::Plan(float p0, float v0, float a0, float p1, float v1, float a1,
                             float duration_s) noexcept
{
    if (!std::isfinite(duration_s) || duration_s <= 1e-5f)
        return false;

    const float t = duration_s;
    const float t2 = t * t;
    const float t3 = t2 * t;
    const float t4 = t3 * t;
    const float t5 = t4 * t;

    const float dp = p1 - p0;
    coeff_[0] = p0;
    coeff_[1] = v0;
    coeff_[2] = 0.5f * a0;
    coeff_[3] = (20.0f * dp - (8.0f * v1 + 12.0f * v0) * t - (3.0f * a0 - a1) * t2) / (2.0f * t3);
    coeff_[4] =
        (-30.0f * dp + (14.0f * v1 + 16.0f * v0) * t + (3.0f * a0 - 2.0f * a1) * t2) / (2.0f * t4);
    coeff_[5] = (12.0f * dp - 6.0f * (v1 + v0) * t + (a1 - a0) * t2) / (2.0f * t5);
    duration_s_ = duration_s;
    valid_ = true;
    return true;
}

void QuinticTrajectory::Eval(float t_s, float* pos_out, float* vel_out,
                             float* acc_out) const noexcept
{
    if (!valid_)
        return;

    const float t = Clamp(t_s, 0.0f, duration_s_);
    const float t2 = t * t;
    const float t3 = t2 * t;
    const float t4 = t3 * t;
    const float t5 = t4 * t;

    if (pos_out != nullptr)
        *pos_out = coeff_[0] + coeff_[1] * t + coeff_[2] * t2 + coeff_[3] * t3 + coeff_[4] * t4 +
                   coeff_[5] * t5;
    if (vel_out != nullptr)
        *vel_out = coeff_[1] + 2.0f * coeff_[2] * t + 3.0f * coeff_[3] * t2 +
                   4.0f * coeff_[4] * t3 + 5.0f * coeff_[5] * t4;
    if (acc_out != nullptr)
        *acc_out = 2.0f * coeff_[2] + 6.0f * coeff_[3] * t + 12.0f * coeff_[4] * t2 +
                   20.0f * coeff_[5] * t3;
}

TrajectoryState QuinticTrajectory::Eval(float t_s) const noexcept
{
    TrajectoryState state{};
    Eval(t_s, &state.pos, &state.vel, &state.acc);
    return state;
}

} /* namespace jf */
