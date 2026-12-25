/**
 * @file trajectory_profile.hpp
 * @brief 梯形速度-加速度限制器与五次多项式（Minimum-Jerk）平滑轨迹规划器。
 */

#pragma once

#include <array>

namespace jf
{

/* 速度与加速度双约束在线梯形位置跟踪器。 */
class TrapLimiter
{
public:
    bool Init(float max_vel, float max_acc, float init_pos = 0.0f) noexcept;
    void Reset(float pos = 0.0f, float vel = 0.0f) noexcept;
    float Step(float target_pos, float dt_s) noexcept;

    float Pos() const noexcept { return pos_; }
    float Vel() const noexcept { return vel_; }
    float MaxVel() const noexcept { return max_vel_; }
    float MaxAcc() const noexcept { return max_acc_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    float max_vel_ = 0.0f;
    float max_acc_ = 0.0f;
    float pos_ = 0.0f;
    float vel_ = 0.0f;
    bool initialized_ = false;
};

struct TrajectoryState
{
    float pos = 0.0f;
    float vel = 0.0f;
    float acc = 0.0f;
};

/* 五次多项式（位置/速度/加速度端点边界平滑）轨迹生成器。 */
class QuinticTrajectory
{
public:
    bool Plan(float p0, float v0, float a0, float p1, float v1, float a1,
              float duration_s) noexcept;

    void Eval(float t_s, float* pos_out, float* vel_out = nullptr,
              float* acc_out = nullptr) const noexcept;
    TrajectoryState Eval(float t_s) const noexcept;

    float Duration() const noexcept { return duration_s_; }
    bool Valid() const noexcept { return valid_; }
    const std::array<float, 6>& Coeffs() const noexcept { return coeff_; }

private:
    std::array<float, 6> coeff_{}; /* p(t) = c0 + c1*t + ... + c5*t^5 */
    float duration_s_ = 0.0f;
    bool valid_ = false;
};

using TrajectoryProfile = QuinticTrajectory;

} /* namespace jf */
