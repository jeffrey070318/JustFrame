/**
 * @file rls.cpp
 * @brief 带五重保护门的在线递推最小二乘（RLS）实现。
 */

#include "rls.hpp"

#include <cmath>

namespace jf
{

bool RlsCore::Init(const RlsConfig& cfg, const float* theta_init) noexcept
{
    if (cfg.dim == 0u || cfg.dim > kRlsMaxDim || !std::isfinite(cfg.lambda) ||
        cfg.lambda <= 0.0f || cfg.lambda > 1.0f || !std::isfinite(cfg.init_p_diag) ||
        cfg.init_p_diag <= 0.0f)
        return false;

    cfg_ = cfg;
    initialized_ = true;
    Reset(theta_init);
    return true;
}

void RlsCore::Reset(const float* theta_init) noexcept
{
    if (!initialized_)
        return;

    theta_.fill(0.0f);
    for (auto& row : p_)
        row.fill(0.0f);

    for (uint8_t i = 0u; i < cfg_.dim; ++i)
    {
        if (theta_init != nullptr && std::isfinite(theta_init[i]))
            theta_[i] = theta_init[i];
        p_[i][i] = cfg_.init_p_diag;
    }
    last_innov_ = 0.0f;
    accept_count_ = 0u;
    reject_count_ = 0u;
}

float RlsCore::Predict(const float* phi) const noexcept
{
    if (!initialized_ || phi == nullptr)
        return 0.0f;

    float y = 0.0f;
    for (uint8_t i = 0u; i < cfg_.dim; ++i)
        y += theta_[i] * phi[i];
    return y;
}

bool RlsCore::Update(const float* phi, float y) noexcept
{
    if (!initialized_ || phi == nullptr || !std::isfinite(y))
        return false;

    const uint8_t n = cfg_.dim;
    float phi_norm2 = 0.0f;
    for (uint8_t i = 0u; i < n; ++i)
    {
        if (!std::isfinite(phi[i]))
        {
            ++reject_count_;
            return false;
        }
        phi_norm2 += phi[i] * phi[i];
    }

    if (cfg_.min_phi_norm2 > 0.0f && phi_norm2 < cfg_.min_phi_norm2)
    {
        ++reject_count_;
        return false;
    }

    const float innov = y - Predict(phi);
    last_innov_ = innov;

    if (cfg_.max_abs_innov > 0.0f && std::fabs(innov) > cfg_.max_abs_innov)
    {
        ++reject_count_;
        return false;
    }

    /* 计算 P*phi 与增益向量 K = (P*phi) / (lambda + phi^T * P * phi)。 */
    Vec p_phi{};
    float denom = cfg_.lambda;
    for (uint8_t i = 0u; i < n; ++i)
    {
        float s = 0.0f;
        for (uint8_t j = 0u; j < n; ++j)
            s += p_[i][j] * phi[j];
        p_phi[i] = s;
        denom += phi[i] * s;
    }

    if (!std::isfinite(denom) || denom <= 1e-12f)
    {
        ++reject_count_;
        return false;
    }

    Vec k{};
    Vec next_theta{};
    for (uint8_t i = 0u; i < n; ++i)
    {
        k[i] = p_phi[i] / denom;
        next_theta[i] = theta_[i] + k[i] * innov;
        if (!std::isfinite(next_theta[i]))
        {
            ++reject_count_;
            return false;
        }
        if (cfg_.use_bounds &&
            (next_theta[i] < cfg_.theta_min[i] || next_theta[i] > cfg_.theta_max[i]))
        {
            ++reject_count_;
            return false;
        }
    }

    /* 试算下一拍协方差并检查迹上限，越界时保持原参数与协方差不变。 */
    Mat next_p{};
    const float inv_lam = 1.0f / cfg_.lambda;
    float trace = 0.0f;
    for (uint8_t i = 0u; i < n; ++i)
    {
        for (uint8_t j = 0u; j < n; ++j)
        {
            next_p[i][j] = (p_[i][j] - k[i] * p_phi[j]) * inv_lam;
            if (!std::isfinite(next_p[i][j]))
            {
                ++reject_count_;
                return false;
            }
        }
        trace += next_p[i][i];
    }

    if (cfg_.max_p_trace > 0.0f && trace > cfg_.max_p_trace)
    {
        ++reject_count_;
        return false;
    }

    for (uint8_t i = 0u; i < n; ++i)
    {
        theta_[i] = next_theta[i];
        for (uint8_t j = i; j < n; ++j)
        {
            const float sym = 0.5f * (next_p[i][j] + next_p[j][i]);
            p_[i][j] = sym;
            p_[j][i] = sym;
        }
    }

    ++accept_count_;
    return true;
}

} /* namespace jf */
