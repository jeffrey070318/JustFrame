/**
 * @file madgwick.hpp
 * @brief Madgwick 6 轴梯度下降四元数姿态融合算法（单参数 beta，零硬件依赖）。
 */

#pragma once

#include <array>

namespace jf {

class Madgwick {
public:
    Madgwick() noexcept = default;
    explicit Madgwick(float beta) noexcept { (void)Init(beta); }

    bool Init(float beta) noexcept;
    void Reset() noexcept;

    /* 坐标系：右手系；gyro_rad_s 单位 rad/s，accel_m_s2 单位 m/s^2，dt_s 单位 s。 */
    bool UpdateImu(const float gyro_rad_s[3], const float accel_m_s2[3], float dt_s) noexcept;
    bool UpdateImu(const std::array<float, 3> &gyro_rad_s,
                   const std::array<float, 3> &accel_m_s2, float dt_s) noexcept {
        return UpdateImu(gyro_rad_s.data(), accel_m_s2.data(), dt_s);
    }

    const std::array<float, 4> &Quat() const noexcept { return q_; }
    const std::array<float, 3> &EulerRad() const noexcept { return euler_rad_; }
    float Beta() const noexcept { return beta_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    float beta_{0.1f};
    std::array<float, 4> q_{1.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, 3> euler_rad_{};
    bool initialized_{false};
};

} // namespace jf
