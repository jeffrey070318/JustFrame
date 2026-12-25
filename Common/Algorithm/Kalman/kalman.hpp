/**
 * @file kalman.hpp
 * @brief 静态分配通用离散线性卡尔曼滤波器（支持 1~6 维状态与量测，零动态内存分配）。
 *
 * 状态方程：x(k|k-1) = F * x(k-1) + B * u(k-1)
 * 量测方程：z(k)     = H * x(k)
 */

#pragma once

#include <array>
#include <cstdint>

namespace jf
{

inline constexpr uint8_t kKalmanMaxDim = 6u;

class KalmanFilter
{
public:
    using Vec = std::array<float, kKalmanMaxDim>;
    using Mat = std::array<std::array<float, kKalmanMaxDim>, kKalmanMaxDim>;

    /* 初始化维度（1 <= nx <= 6，1 <= nz <= 6，0 <= nu <= 6），默认将 F/H/P 初始化为单位阵。 */
    bool Init(uint8_t nx, uint8_t nz, uint8_t nu = 0u) noexcept;

    /* 预测步：nu == 0 时 u 可传 nullptr。 */
    bool Predict(const float* u = nullptr) noexcept;

    /* 量测更新步：创新协方差奇异或出现非有限值时返回 false 且不污染原状态。 */
    bool Correct(const float* z) noexcept;

    uint8_t Nx() const noexcept { return nx_; }
    uint8_t Nz() const noexcept { return nz_; }
    uint8_t Nu() const noexcept { return nu_; }
    bool Initialized() const noexcept { return initialized_; }

    Vec& X() noexcept { return x_; }
    const Vec& X() const noexcept { return x_; }
    Mat& P() noexcept { return p_; }
    const Mat& P() const noexcept { return p_; }
    Mat& F() noexcept { return f_; }
    const Mat& F() const noexcept { return f_; }
    Mat& B() noexcept { return b_; }
    const Mat& B() const noexcept { return b_; }
    Mat& H() noexcept { return h_; }
    const Mat& H() const noexcept { return h_; }
    Mat& Q() noexcept { return q_; }
    const Mat& Q() const noexcept { return q_; }
    Mat& R() noexcept { return r_; }
    const Mat& R() const noexcept { return r_; }

private:
    uint8_t nx_ = 0u;
    uint8_t nz_ = 0u;
    uint8_t nu_ = 0u;
    Vec x_{};
    Mat p_{};
    Mat f_{};
    Mat b_{};
    Mat h_{};
    Mat q_{};
    Mat r_{};
    bool initialized_ = false;
};

} /* namespace jf */
