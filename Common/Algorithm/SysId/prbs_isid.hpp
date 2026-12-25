/**
 * @file prbs_isid.hpp
 * @brief 7 级 m 序列 PRBS 激励器与单轴积分型系统辨识器（辨识惯量 J、粘性阻尼 B、库仑摩擦与稳态偏置）。
 *
 * 模型：tau(t) = J * d(omega)/dt + B * omega + tau_c * tanh(omega / v_s) + tau_0，
 * 对任意区间积分可完全消除角速度数值微分噪声：
 * int(tau) = J*(omega_k - omega_{k-1}) + B*int(omega) + tau_c*int(tanh) + tau_0*dt。
 */

#pragma once

#include <array>
#include <cstdint>

namespace jf
{

class PrbsGen
{
public:
    bool Init(float amplitude, uint16_t hold_ticks, uint8_t seed = 0x5Au) noexcept;
    float Step() noexcept;

    float CurrentOut() const noexcept { return current_out_; }
    float Amplitude() const noexcept { return amplitude_; }
    uint16_t HoldTicks() const noexcept { return hold_ticks_; }

private:
    uint8_t lfsr_ = 0u;        /* 7 位 LFSR（多项式 x^7 + x^6 + 1） */
    uint16_t hold_ticks_ = 0u; /* 每个 PRBS 码片保持拍数 */
    uint16_t tick_cnt_ = 0u;
    float amplitude_ = 0.0f;
    float current_out_ = 0.0f;
};

struct IsidResult
{
    float j_kg_m2 = 0.0f;
    float b_nm_s_rad = 0.0f;
    float tau_c_nm = 0.0f;
    float tau_0_nm = 0.0f;
    float vaf_percent = 0.0f; /* 拟合方差解释率 VAF [%]，越接近 100% 越可信 */
    uint32_t sample_count = 0u;
    bool valid = false;
};

class IsidEstimator
{
public:
    /* coulomb_vel_eps 为 tanh 平滑速度刻度 [rad/s]（<= 1e-4 时默认 0.1）。 */
    void Init(float coulomb_vel_eps = 0.1f) noexcept;
    bool AddSample(float tau_nm, float omega_rad_s, float dt_s) noexcept;
    bool Solve(IsidResult& out) const noexcept;

    uint32_t SampleCount() const noexcept { return count_; }

private:
    float coulomb_vel_eps_ = 0.1f;
    std::array<std::array<double, 4>, 4> ata_{}; /* 正规方程累加矩阵 A^T * A */
    std::array<double, 4> atb_{};                /* 正规方程右端项 A^T * b */
    double sum_y_ = 0.0;
    double sum_y2_ = 0.0;
    float prev_omega_ = 0.0f;
    float prev_tau_ = 0.0f;
    float prev_sign_ = 0.0f;
    bool has_prev_ = false;
    uint32_t count_ = 0u;
};

} /* namespace jf */
