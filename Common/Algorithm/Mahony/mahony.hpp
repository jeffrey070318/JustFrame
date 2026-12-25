/**
 * @file mahony.hpp
 * @brief 六轴 Mahony 互补姿态解算算法（零硬件与外部矩阵库依赖）。
 *
 * 坐标系：右手系，四元数顺序 {w, x, y, z}，输出 ZYX 欧拉角 {roll, pitch, yaw} [rad]。
 */

#pragma once

#include <array>

namespace jf {

class Mahony {
public:
    Mahony() noexcept = default;
    Mahony(float kp, float ki) noexcept { Init(kp, ki); }

    void Init(float kp, float ki) noexcept;
    void Reset() noexcept;

    /* 输入角速度 gyro_rad_s [rad/s]、加速度 accel_m_s2 [m/s^2] 与采样周期 dt_s [s]。 */
    bool Update(const float gyro_rad_s[3], const float accel_m_s2[3], float dt_s) noexcept;
    bool Update(const std::array<float, 3> &gyro_rad_s, const std::array<float, 3> &accel_m_s2,
                float dt_s) noexcept {
        return Update(gyro_rad_s.data(), accel_m_s2.data(), dt_s);
    }

    const std::array<float, 4> &Quat() const noexcept { return q_; }
    const std::array<float, 3> &EulerRad() const noexcept { return euler_rad_; }
    float Kp() const noexcept { return kp_; }
    float Ki() const noexcept { return ki_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    void ComputeEuler() noexcept;

    float kp_{0.5f};
    float ki_{0.0f};
    std::array<float, 4> q_{1.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, 3> err_int_{};
    std::array<float, 3> euler_rad_{};
    bool initialized_{false};
};

} // namespace jf
