/**
 * @file qekf.hpp
 * @brief 6 状态四元数扩展卡尔曼滤波（四元数与三轴陀螺零偏），带卡方检验抗线加速度干扰与多圈 Yaw 展开。
 */

#pragma once

#include <array>
#include <cstdint>

namespace jf {

struct QekfConfig {
    float q_quat{10.0f};            /* 四元数过程噪声强度 */
    float q_bias{0.001f};           /* 陀螺零偏过程噪声强度 */
    float r_accel{100000.0f};       /* 加速度计量测噪声方差 */
    float lambda{0.9996f};          /* 零偏协方差渐消因子 (0, 1] */
    float chi_square_th{0.5f};      /* 卡方检验阈值 */
    float acc_lpf_tau_s{0.005f};    /* 加速度低通时间常数 [s]（<= 0 关闭） */
    float bias_limit_rad_s{0.1f};   /* 陀螺零偏幅值限幅 [rad/s] */
};

class Qekf {
public:
    Qekf() noexcept = default;
    explicit Qekf(const QekfConfig &cfg) noexcept { (void)Init(cfg); }

    bool Init(const QekfConfig &cfg = QekfConfig{}) noexcept;
    void Reset() noexcept;

    /* 单步更新：gyro 单位 rad/s，accel 单位 m/s^2，dt_s 单位 s。 */
    bool Update(const float gyro_rad_s[3], const float accel_m_s2[3], float dt_s) noexcept;
    bool Update(const std::array<float, 3> &gyro_rad_s, const std::array<float, 3> &accel_m_s2,
                float dt_s) noexcept {
        return Update(gyro_rad_s.data(), accel_m_s2.data(), dt_s);
    }

    const QekfConfig &Config() const noexcept { return cfg_; }
    const std::array<float, 4> &Quat() const noexcept { return q_; }
    const std::array<float, 3> &GyroBias() const noexcept { return gyro_bias_; }
    const std::array<float, 3> &EulerRad() const noexcept { return euler_rad_; }
    float YawTotalRad() const noexcept { return yaw_total_rad_; }
    int32_t YawRounds() const noexcept { return yaw_rounds_; }
    float ChiSquare() const noexcept { return chi_square_; }
    bool Converged() const noexcept { return converged_; }
    bool AccelAccepted() const noexcept { return accel_accepted_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    void ExtractEuler() noexcept;

    QekfConfig cfg_{};
    std::array<float, 4> q_{1.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, 3> gyro_bias_{};
    float p_[6][6]{};
    std::array<float, 3> acc_lpf_{};
    std::array<float, 3> euler_rad_{};
    float yaw_total_rad_{0.0f};
    float last_yaw_rad_{0.0f};
    int32_t yaw_rounds_{0};
    float chi_square_{0.0f};
    bool converged_{false};
    bool accel_accepted_{false};
    bool acc_lpf_init_{false};
    bool initialized_{false};
};

} // namespace jf
