/**
 * @file rls.hpp
 * @brief 带五重保护门的在线递推最小二乘辨识器（RLS，最多 6 维，零动态内存分配）。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace jf
{

inline constexpr uint8_t kRlsMaxDim = 6u;

struct RlsConfig
{
    uint8_t dim = 1u;               /* 参数维度 [1 .. kRlsMaxDim] */
    float lambda = 0.995f;          /* 遗忘因子 (0, 1]，典型 0.99 .. 0.9999 */
    float init_p_diag = 100.0f;     /* 初始协方差对角值（须 > 0） */
    float min_phi_norm2 = 0.0f;     /* 激励门控：||phi||^2 低于该值冻结更新（0 关闭） */
    float max_abs_innov = 0.0f;     /* 新息门控：|y - phi^T*theta| 超限拒绝更新（0 关闭） */
    float max_p_trace = 0.0f;       /* 协方差迹上限保护（0 关闭） */
    bool use_bounds = false;        /* true 时检查参数边界 [theta_min, theta_max]，越界拒绝更新 */
    std::array<float, kRlsMaxDim> theta_min{};
    std::array<float, kRlsMaxDim> theta_max{};
};

/* 动态维度 RLS 核心（运行时维度由 cfg.dim 指定，上限 kRlsMaxDim）。 */
class RlsCore
{
public:
    using Vec = std::array<float, kRlsMaxDim>;
    using Mat = std::array<std::array<float, kRlsMaxDim>, kRlsMaxDim>;

    bool Init(const RlsConfig& cfg, const float* theta_init = nullptr) noexcept;
    void Reset(const float* theta_init = nullptr) noexcept;

    /* 输入回归向量 phi[dim] 与观测标量 y；通过五重门控并更新参数返回 true，拒绝冻结返回 false。 */
    bool Update(const float* phi, float y) noexcept;
    float Predict(const float* phi) const noexcept;

    uint8_t Dim() const noexcept { return cfg_.dim; }
    bool Initialized() const noexcept { return initialized_; }
    const RlsConfig& Config() const noexcept { return cfg_; }
    const Vec& Theta() const noexcept { return theta_; }
    float Theta(uint8_t idx) const noexcept { return (idx < cfg_.dim) ? theta_[idx] : 0.0f; }
    const Mat& Covariance() const noexcept { return p_; }
    float LastInnov() const noexcept { return last_innov_; }
    uint32_t AcceptCount() const noexcept { return accept_count_; }
    uint32_t RejectCount() const noexcept { return reject_count_; }

private:
    RlsConfig cfg_{};
    Vec theta_{};
    Mat p_{};
    float last_innov_ = 0.0f;
    uint32_t accept_count_ = 0u;
    uint32_t reject_count_ = 0u;
    bool initialized_ = false;
};

/* 编译期定维 RLS 封装（提供 std::array 强类型接口，零额外开销）。 */
template <std::size_t Dim>
class Rls
{
    static_assert(Dim >= 1u && Dim <= kRlsMaxDim, "Rls 维度必须在 [1, kRlsMaxDim] 范围内");

public:
    using Array = std::array<float, Dim>;

    bool Init(const RlsConfig& cfg) noexcept
    {
        RlsConfig fixed = cfg;
        fixed.dim = static_cast<uint8_t>(Dim);
        return core_.Init(fixed, nullptr);
    }

    bool Init(const RlsConfig& cfg, const Array& theta_init) noexcept
    {
        RlsConfig fixed = cfg;
        fixed.dim = static_cast<uint8_t>(Dim);
        return core_.Init(fixed, theta_init.data());
    }

    void Reset() noexcept { core_.Reset(nullptr); }
    void Reset(const Array& theta_init) noexcept { core_.Reset(theta_init.data()); }

    bool Update(const Array& phi, float y) noexcept { return core_.Update(phi.data(), y); }
    float Predict(const Array& phi) const noexcept { return core_.Predict(phi.data()); }

    Array Theta() const noexcept
    {
        Array out{};
        const auto& src = core_.Theta();
        for (std::size_t i = 0u; i < Dim; ++i)
            out[i] = src[i];
        return out;
    }

    float Theta(std::size_t idx) const noexcept
    {
        return core_.Theta(static_cast<uint8_t>(idx));
    }

    float LastInnov() const noexcept { return core_.LastInnov(); }
    uint32_t AcceptCount() const noexcept { return core_.AcceptCount(); }
    uint32_t RejectCount() const noexcept { return core_.RejectCount(); }
    bool Initialized() const noexcept { return core_.Initialized(); }
    const RlsCore& Core() const noexcept { return core_; }

private:
    RlsCore core_{};
};

} /* namespace jf */
