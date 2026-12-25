/**
 * @file lqr.hpp
 * @brief 通用多输入状态反馈 LQR 与 1D/2D 非均匀网格增益调度查表（最多 10 状态 x 4 输入，零堆分配）。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace jf {

inline constexpr uint8_t kLqrMaxStates = 10u;
inline constexpr uint8_t kLqrMaxInputs = 4u;

class LqrCore {
public:
    LqrCore() noexcept = default;

    bool Init(uint8_t nx, uint8_t nu, const float *k_row_major = nullptr) noexcept;
    void SetLimits(const float *u_min, const float *u_max) noexcept;

    /* 计算状态反馈 u = u_ff - K * (x - x_ref)，可选输出饱和位掩码 sat_mask_out。 */
    bool Compute(const float *x, const float *x_ref, const float *u_ff, float *u_out,
                 uint32_t *sat_mask_out = nullptr) const noexcept;

    /* 1D 线性分段插值增益表：points[count] 须严格递增，gains[count * stride] 按工作点行主序存储。 */
    static bool Interp1D(const float *points, uint8_t count, const float *gains, uint8_t stride,
                         float query, float *out_gain) noexcept;

    /* 1D 多项式拟合增益求值：g[i] = c[0] + c[1]*p + ... + c[degree]*p^degree。 */
    static bool EvalPoly(const float *coeffs, uint8_t degree, uint8_t stride, float query,
                         float *out_gain) noexcept;

    /* 2D 非均匀网格双线性插值增益表：grid_x/grid_y 严格递增，table 按 [iy * nx_grid + ix] * stride 存储。 */
    static bool Interp2D(const float *grid_x, uint8_t nx_grid, const float *grid_y,
                         uint8_t ny_grid, const float *table, uint8_t stride, float qx, float qy,
                         float *out_gain) noexcept;

    uint8_t Nx() const noexcept { return nx_; }
    uint8_t Nu() const noexcept { return nu_; }
    bool HasLimits() const noexcept { return use_limits_; }

private:
    uint8_t nx_{0u};
    uint8_t nu_{0u};
    float k_[kLqrMaxInputs][kLqrMaxStates]{};
    float u_min_[kLqrMaxInputs]{};
    float u_max_[kLqrMaxInputs]{};
    bool use_limits_{false};
};

template <std::size_t Nx, std::size_t Nu>
class Lqr {
    static_assert(Nx >= 1u && Nx <= kLqrMaxStates, "Lqr Nx 越界");
    static_assert(Nu >= 1u && Nu <= kLqrMaxInputs, "Lqr Nu 越界");

public:
    using StateVec = std::array<float, Nx>;
    using InputVec = std::array<float, Nu>;
    using GainMat = std::array<float, Nu * Nx>;

    Lqr() noexcept = default;
    explicit Lqr(const GainMat &k_row_major) noexcept { (void)Init(k_row_major); }

    bool Init(const GainMat &k_row_major) noexcept {
        return core_.Init(static_cast<uint8_t>(Nx), static_cast<uint8_t>(Nu), k_row_major.data());
    }

    void SetLimits(const InputVec &u_min, const InputVec &u_max) noexcept {
        core_.SetLimits(u_min.data(), u_max.data());
    }

    bool Compute(const StateVec &x, InputVec &u_out,
                 uint32_t *sat_mask = nullptr) const noexcept {
        return core_.Compute(x.data(), nullptr, nullptr, u_out.data(), sat_mask);
    }

    bool Compute(const StateVec &x, const StateVec &x_ref, const InputVec &u_ff, InputVec &u_out,
                 uint32_t *sat_mask = nullptr) const noexcept {
        return core_.Compute(x.data(), x_ref.data(), u_ff.data(), u_out.data(), sat_mask);
    }

    template <std::size_t Points>
    static bool Interp1D(const std::array<float, Points> &pts,
                         const std::array<float, Points * Nu * Nx> &table, float query,
                         GainMat &out_gain) noexcept {
        static_assert(Points >= 1u && Points <= 255u, "Lqr Interp1D 点数越界");
        return LqrCore::Interp1D(pts.data(), static_cast<uint8_t>(Points), table.data(),
                                 static_cast<uint8_t>(Nu * Nx), query, out_gain.data());
    }

    template <std::size_t Degree>
    static bool EvalPoly(const std::array<float, Nu * Nx * (Degree + 1u)> &coeffs, float query,
                         GainMat &out_gain) noexcept {
        static_assert(Degree <= 254u, "Lqr EvalPoly 阶数越界");
        return LqrCore::EvalPoly(coeffs.data(), static_cast<uint8_t>(Degree),
                                 static_cast<uint8_t>(Nu * Nx), query, out_gain.data());
    }

    template <std::size_t NxGrid, std::size_t NyGrid>
    static bool Interp2D(const std::array<float, NxGrid> &grid_x,
                         const std::array<float, NyGrid> &grid_y,
                         const std::array<float, NxGrid * NyGrid * Nu * Nx> &table, float qx,
                         float qy, GainMat &out_gain) noexcept {
        static_assert(NxGrid >= 1u && NxGrid <= 255u, "Lqr Interp2D NxGrid 越界");
        static_assert(NyGrid >= 1u && NyGrid <= 255u, "Lqr Interp2D NyGrid 越界");
        return LqrCore::Interp2D(grid_x.data(), static_cast<uint8_t>(NxGrid), grid_y.data(),
                                 static_cast<uint8_t>(NyGrid), table.data(),
                                 static_cast<uint8_t>(Nu * Nx), qx, qy, out_gain.data());
    }

    const LqrCore &Core() const noexcept { return core_; }

private:
    LqrCore core_{};
};

} // namespace jf
