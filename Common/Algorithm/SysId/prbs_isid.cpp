/**
 * @file prbs_isid.cpp
 * @brief 7 级 PRBS 激励器与单轴积分型最小二乘参数辨识实现。
 */

#include "prbs_isid.hpp"

#include <cmath>

namespace jf
{
namespace
{

bool Solve4x4(const std::array<std::array<double, 4>, 4>& a_in,
              const std::array<double, 4>& b_in, std::array<double, 4>& x_out) noexcept
{
    std::array<std::array<double, 5>, 4> m{};
    for (uint8_t r = 0u; r < 4u; ++r)
    {
        for (uint8_t c = 0u; c < 4u; ++c)
            m[r][c] = a_in[r][c];
        m[r][4] = b_in[r];
    }

    for (uint8_t col = 0u; col < 4u; ++col)
    {
        uint8_t pivot = col;
        double max_abs = std::fabs(m[col][col]);
        for (uint8_t r = static_cast<uint8_t>(col + 1u); r < 4u; ++r)
        {
            if (std::fabs(m[r][col]) > max_abs)
            {
                max_abs = std::fabs(m[r][col]);
                pivot = r;
            }
        }
        if (max_abs < 1e-14)
            return false;

        if (pivot != col)
        {
            for (uint8_t c = col; c < 5u; ++c)
            {
                const double tmp = m[col][c];
                m[col][c] = m[pivot][c];
                m[pivot][c] = tmp;
            }
        }

        const double div = m[col][col];
        for (uint8_t c = col; c < 5u; ++c)
            m[col][c] /= div;

        for (uint8_t r = 0u; r < 4u; ++r)
        {
            if (r == col)
                continue;
            const double factor = m[r][col];
            for (uint8_t c = col; c < 5u; ++c)
                m[r][c] -= factor * m[col][c];
        }
    }

    for (uint8_t r = 0u; r < 4u; ++r)
        x_out[r] = m[r][4];
    return true;
}

} /* namespace */

bool PrbsGen::Init(float amplitude, uint16_t hold_ticks, uint8_t seed) noexcept
{
    if (!std::isfinite(amplitude) || amplitude <= 0.0f || hold_ticks == 0u)
        return false;

    lfsr_ = static_cast<uint8_t>(seed & 0x7Fu);
    if (lfsr_ == 0u)
        lfsr_ = 0x5Au;
    hold_ticks_ = hold_ticks;
    tick_cnt_ = 0u;
    amplitude_ = amplitude;
    current_out_ = (lfsr_ & 1u) ? amplitude : -amplitude;
    return true;
}

float PrbsGen::Step() noexcept
{
    if (hold_ticks_ == 0u)
        return 0.0f;

    ++tick_cnt_;
    if (tick_cnt_ >= hold_ticks_)
    {
        tick_cnt_ = 0u;
        const uint8_t bit = static_cast<uint8_t>(((lfsr_ >> 6u) ^ (lfsr_ >> 5u)) & 1u);
        lfsr_ = static_cast<uint8_t>(((lfsr_ << 1u) | bit) & 0x7Fu);
        if (lfsr_ == 0u)
            lfsr_ = 1u;
        current_out_ = (lfsr_ & 1u) ? amplitude_ : -amplitude_;
    }
    return current_out_;
}

void IsidEstimator::Init(float coulomb_vel_eps) noexcept
{
    for (auto& row : ata_)
        row.fill(0.0);
    atb_.fill(0.0);
    sum_y_ = 0.0;
    sum_y2_ = 0.0;
    prev_omega_ = 0.0f;
    prev_tau_ = 0.0f;
    prev_sign_ = 0.0f;
    has_prev_ = false;
    count_ = 0u;
    coulomb_vel_eps_ =
        (std::isfinite(coulomb_vel_eps) && coulomb_vel_eps > 1e-4f) ? coulomb_vel_eps : 0.1f;
}

bool IsidEstimator::AddSample(float tau_nm, float omega_rad_s, float dt_s) noexcept
{
    if (!std::isfinite(tau_nm) || !std::isfinite(omega_rad_s) || !std::isfinite(dt_s) ||
        dt_s <= 0.0f)
        return false;

    const float s_cur = std::tanh(omega_rad_s / coulomb_vel_eps_);
    if (!has_prev_)
    {
        prev_omega_ = omega_rad_s;
        prev_tau_ = tau_nm;
        prev_sign_ = s_cur;
        has_prev_ = true;
        return true;
    }

    /* 梯形积分消除角速度微分噪声。 */
    const std::array<double, 4> phi = {
        static_cast<double>(omega_rad_s - prev_omega_),
        0.5 * static_cast<double>(omega_rad_s + prev_omega_) * static_cast<double>(dt_s),
        0.5 * static_cast<double>(s_cur + prev_sign_) * static_cast<double>(dt_s),
        static_cast<double>(dt_s),
    };
    const double y = 0.5 * static_cast<double>(tau_nm + prev_tau_) * static_cast<double>(dt_s);

    for (uint8_t r = 0u; r < 4u; ++r)
    {
        atb_[r] += phi[r] * y;
        for (uint8_t c = 0u; c < 4u; ++c)
            ata_[r][c] += phi[r] * phi[c];
    }
    sum_y_ += y;
    sum_y2_ += y * y;
    ++count_;

    prev_omega_ = omega_rad_s;
    prev_tau_ = tau_nm;
    prev_sign_ = s_cur;
    return true;
}

bool IsidEstimator::Solve(IsidResult& out) const noexcept
{
    if (count_ < 16u)
        return false;

    out = IsidResult{};
    std::array<double, 4> theta{};
    if (!Solve4x4(ata_, atb_, theta))
        return false;

    /* 计算残差平方和 RSS = y^T y - theta^T A^T y 与样本方差以输出 VAF 质量指标。 */
    double fitted = 0.0;
    for (uint8_t i = 0u; i < 4u; ++i)
        fitted += theta[i] * atb_[i];

    const double rss = std::fmax(0.0, sum_y2_ - fitted);
    const double mean_y = sum_y_ / static_cast<double>(count_);
    const double tss = std::fmax(1e-12, sum_y2_ - static_cast<double>(count_) * mean_y * mean_y);
    const double vaf = (1.0 - rss / tss) * 100.0;

    out.j_kg_m2 = static_cast<float>(theta[0]);
    out.b_nm_s_rad = static_cast<float>(theta[1]);
    out.tau_c_nm = static_cast<float>(theta[2]);
    out.tau_0_nm = static_cast<float>(theta[3]);
    out.vaf_percent = static_cast<float>(std::fmax(0.0, std::fmin(100.0, vaf)));
    out.sample_count = count_;
    out.valid = std::isfinite(out.j_kg_m2) && std::isfinite(out.b_nm_s_rad);
    return out.valid;
}

} /* namespace jf */
