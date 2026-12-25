/**
 * @file mimo_leso.hpp
 * @brief 多输入多输出离散线性扩张状态观测器（MIMO-LESO，最多 8 状态 / 4 输入 / 4 观测）。
 *
 * 迭代方程：z_{k+1} = z_k + dt * (A * z_k + B * u_k + L * (y_k - C * z_k))。
 */

#pragma once

#include <cstdint>

namespace jf {

inline constexpr uint8_t kMimoLesoMaxNz = 8u;
inline constexpr uint8_t kMimoLesoMaxNu = 4u;
inline constexpr uint8_t kMimoLesoMaxNy = 4u;

class MimoLeso {
public:
    MimoLeso() noexcept = default;

    bool Init(uint8_t nz, uint8_t nu, uint8_t ny, const float *a_rm, const float *b_rm,
              const float *c_rm, const float *l_rm) noexcept;
    void Reset(const float *z_init = nullptr) noexcept;
    bool Step(const float *u, const float *y, float dt_s) noexcept;

    uint8_t Nz() const noexcept { return nz_; }
    uint8_t Nu() const noexcept { return nu_; }
    uint8_t Ny() const noexcept { return ny_; }
    const float *State() const noexcept { return z_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    uint8_t nz_{0u};
    uint8_t nu_{0u};
    uint8_t ny_{0u};
    float a_[kMimoLesoMaxNz][kMimoLesoMaxNz]{};
    float b_[kMimoLesoMaxNz][kMimoLesoMaxNu]{};
    float c_[kMimoLesoMaxNy][kMimoLesoMaxNz]{};
    float l_[kMimoLesoMaxNz][kMimoLesoMaxNy]{};
    float z_[kMimoLesoMaxNz]{};
    bool initialized_{false};
};

} // namespace jf
