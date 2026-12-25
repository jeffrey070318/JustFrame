/**
 * @file observe_physical.cpp
 * @brief IMU 杆臂补偿、欧拉角导数、防打滑速度融合 KF 与迟滞触地检测实现。
 */

#include "observe_physical.hpp"

#include <cmath>

#include "math_utils.hpp"

namespace jf
{

void ObserveLeverAccel(const float a_imu[3], const float omega[3], const float alpha[3],
                       const float lever_r_m[3], float a_ref_out[3]) noexcept
{
    if (a_imu == nullptr || omega == nullptr || alpha == nullptr || lever_r_m == nullptr ||
        a_ref_out == nullptr)
        return;

    float tang[3];
    float wxr[3];
    float cent[3];
    Vec3Cross(alpha, lever_r_m, tang);
    Vec3Cross(omega, lever_r_m, wxr);
    Vec3Cross(omega, wxr, cent);

    for (uint8_t i = 0u; i < 3u; ++i)
        a_ref_out[i] = a_imu[i] - tang[i] - cent[i];
}

std::array<float, 3> ObserveLeverAccel(const std::array<float, 3>& a_imu,
                                       const std::array<float, 3>& omega,
                                       const std::array<float, 3>& alpha,
                                       const std::array<float, 3>& lever_r_m) noexcept
{
    std::array<float, 3> out{};
    ObserveLeverAccel(a_imu.data(), omega.data(), alpha.data(), lever_r_m.data(), out.data());
    return out;
}

bool ObserveEulerRates(float roll_rad, float pitch_rad, const float omega_body[3],
                       float euler_rates_out[3]) noexcept
{
    if (omega_body == nullptr || euler_rates_out == nullptr)
        return false;

    const float cp = std::cos(pitch_rad);
    if (std::fabs(cp) < 1e-4f)
        return false;

    const float sr = std::sin(roll_rad);
    const float cr = std::cos(roll_rad);
    const float tp = std::tan(pitch_rad);

    euler_rates_out[0] = omega_body[0] + sr * tp * omega_body[1] + cr * tp * omega_body[2];
    euler_rates_out[1] = cr * omega_body[1] - sr * omega_body[2];
    euler_rates_out[2] = (sr / cp) * omega_body[1] + (cr / cp) * omega_body[2];
    return true;
}

bool ObserveEulerRates(float roll_rad, float pitch_rad, const std::array<float, 3>& omega_body,
                       std::array<float, 3>& euler_rates_out) noexcept
{
    return ObserveEulerRates(roll_rad, pitch_rad, omega_body.data(), euler_rates_out.data());
}

bool ObserveVel::Init(const ObserveVelConfig& cfg) noexcept
{
    if (!std::isfinite(cfg.r_wheel) || cfg.r_wheel <= 0.0f)
        return false;

    cfg_ = cfg;
    vel_m_s_ = 0.0f;
    accel_bias_m_s2_ = 0.0f;
    p_ = {{{1.0f, 0.0f}, {0.0f, 0.5f}}};
    slip_mask_ = 0u;
    initialized_ = true;
    return true;
}

void ObserveVel::Reset(float init_vel_m_s) noexcept
{
    if (!initialized_)
        return;

    vel_m_s_ = std::isfinite(init_vel_m_s) ? init_vel_m_s : 0.0f;
    accel_bias_m_s2_ = 0.0f;
    p_ = {{{1.0f, 0.0f}, {0.0f, 0.5f}}};
    slip_mask_ = 0u;
}

bool ObserveVel::ScalarUpdate(float z_vel) noexcept
{
    const float innov = z_vel - vel_m_s_;
    const float s = p_[0][0] + cfg_.r_wheel;
    if (s <= 1e-12f)
        return false;

    if (cfg_.slip_sigma_th > 0.0f && std::fabs(innov) > cfg_.slip_sigma_th * std::sqrt(s))
        return false;

    const float k0 = p_[0][0] / s;
    const float k1 = p_[1][0] / s;

    vel_m_s_ += k0 * innov;
    accel_bias_m_s2_ += k1 * innov;

    const float p00 = (1.0f - k0) * p_[0][0];
    const float p01 = (1.0f - k0) * p_[0][1];
    const float p10 = p_[1][0] - k1 * p_[0][0];
    const float p11 = p_[1][1] - k1 * p_[0][1];

    p_[0][0] = p00;
    p_[0][1] = 0.5f * (p01 + p10);
    p_[1][0] = p_[0][1];
    p_[1][1] = std::fmax(p11, 1e-9f);
    return true;
}

float ObserveVel::Update(float accel_x_m_s2, float wheel_v_l_m_s, float wheel_v_r_m_s,
                         float dt_s) noexcept
{
    if (!initialized_ || !std::isfinite(dt_s) || dt_s <= 0.0f)
        return vel_m_s_;

    /* 状态预测：v_k = v_{k-1} + (a - b_a)*dt, b_k = b_{k-1}，F = [[1, -dt], [0, 1]]。 */
    vel_m_s_ += (accel_x_m_s2 - accel_bias_m_s2_) * dt_s;

    const float p00 = p_[0][0];
    const float p01 = p_[0][1];
    const float p11 = p_[1][1];

    p_[0][0] = p00 - 2.0f * dt_s * p01 + dt_s * dt_s * p11 + cfg_.q_vel * dt_s;
    p_[0][1] = p01 - dt_s * p11;
    p_[1][0] = p_[0][1];
    p_[1][1] = p11 + cfg_.q_bias * dt_s;

    slip_mask_ = 0u;
    if (std::isfinite(wheel_v_l_m_s) && !ScalarUpdate(wheel_v_l_m_s))
        slip_mask_ |= static_cast<uint8_t>(1u << 0u);
    if (std::isfinite(wheel_v_r_m_s) && !ScalarUpdate(wheel_v_r_m_s))
        slip_mask_ |= static_cast<uint8_t>(1u << 1u);

    return vel_m_s_;
}

bool ObserveContact::Init(const ObserveContactConfig& cfg, bool init_contact) noexcept
{
    if (!std::isfinite(cfg.contact_on_n) || !std::isfinite(cfg.contact_off_n) ||
        cfg.contact_off_n > cfg.contact_on_n)
        return false;

    cfg_ = cfg;
    in_contact_ = init_contact;
    on_ms_ = 0u;
    off_ms_ = 0u;
    initialized_ = true;
    return true;
}

bool ObserveContact::Update(float fn_n, uint32_t dt_ms) noexcept
{
    if (!initialized_ || !std::isfinite(fn_n))
        return false;

    if (in_contact_)
    {
        if (fn_n > cfg_.contact_off_n)
        {
            off_ms_ = 0u;
            return true;
        }
        off_ms_ += dt_ms;
        if (off_ms_ >= cfg_.off_hold_ms)
        {
            in_contact_ = false;
            off_ms_ = 0u;
            on_ms_ = 0u;
        }
        return in_contact_;
    }

    if (fn_n < cfg_.contact_on_n)
    {
        on_ms_ = 0u;
        return false;
    }
    on_ms_ += dt_ms;
    if (on_ms_ >= cfg_.on_hold_ms)
    {
        in_contact_ = true;
        on_ms_ = 0u;
        off_ms_ = 0u;
    }
    return in_contact_;
}

} /* namespace jf */
