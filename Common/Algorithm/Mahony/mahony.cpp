/**
 * @file mahony.cpp
 * @brief 六轴 Mahony 互补滤波实现。
 */

#include "mahony.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

void Mahony::ComputeEuler() noexcept {
    const float w = q_[0];
    const float x = q_[1];
    const float y = q_[2];
    const float z = q_[3];

    euler_rad_[0] = std::atan2(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    euler_rad_[1] = std::asin(Clamp(2.0f * (w * y - z * x), -1.0f, 1.0f));
    euler_rad_[2] = std::atan2(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
}

void Mahony::Init(float kp, float ki) noexcept {
    kp_ = (std::isfinite(kp) && kp >= 0.0f) ? kp : 0.5f;
    ki_ = (std::isfinite(ki) && ki >= 0.0f) ? ki : 0.0f;
    q_ = {1.0f, 0.0f, 0.0f, 0.0f};
    err_int_ = {};
    euler_rad_ = {};
    initialized_ = true;
}

void Mahony::Reset() noexcept {
    Init(kp_, ki_);
}

bool Mahony::Update(const float gyro_rad_s[3], const float accel_m_s2[3], float dt_s) noexcept {
    if (!initialized_ || gyro_rad_s == nullptr || accel_m_s2 == nullptr || !std::isfinite(dt_s) ||
        dt_s <= 0.0f) {
        return false;
    }

    float gx = gyro_rad_s[0];
    float gy = gyro_rad_s[1];
    float gz = gyro_rad_s[2];
    float ax = accel_m_s2[0];
    float ay = accel_m_s2[1];
    float az = accel_m_s2[2];
    if (!std::isfinite(gx + gy + gz + ax + ay + az)) {
        return false;
    }

    const float acc_norm_sq = ax * ax + ay * ay + az * az;
    if (acc_norm_sq > 1e-6f) {
        const float inv_acc = 1.0f / std::sqrt(acc_norm_sq);
        ax *= inv_acc;
        ay *= inv_acc;
        az *= inv_acc;

        /* 机体系下估计重力方向（世界系 +Z 经四元数共轭投影到机体系）。 */
        const float vx = 2.0f * (q_[1] * q_[3] - q_[0] * q_[2]);
        const float vy = 2.0f * (q_[0] * q_[1] + q_[2] * q_[3]);
        const float vz = q_[0] * q_[0] - q_[1] * q_[1] - q_[2] * q_[2] + q_[3] * q_[3];

        const float ex = ay * vz - az * vy;
        const float ey = az * vx - ax * vz;
        const float ez = ax * vy - ay * vx;

        if (ki_ > 0.0f) {
            err_int_[0] += ki_ * ex * dt_s;
            err_int_[1] += ki_ * ey * dt_s;
            err_int_[2] += ki_ * ez * dt_s;
            gx += err_int_[0];
            gy += err_int_[1];
            gz += err_int_[2];
        }

        gx += kp_ * ex;
        gy += kp_ * ey;
        gz += kp_ * ez;
    }

    const float half_dt = 0.5f * dt_s;
    const float q0 = q_[0];
    const float q1 = q_[1];
    const float q2 = q_[2];
    const float q3 = q_[3];

    q_[0] += (-q1 * gx - q2 * gy - q3 * gz) * half_dt;
    q_[1] += (q0 * gx + q2 * gz - q3 * gy) * half_dt;
    q_[2] += (q0 * gy - q1 * gz + q3 * gx) * half_dt;
    q_[3] += (q0 * gz + q1 * gy - q2 * gx) * half_dt;

    const float q_norm_sq = q_[0] * q_[0] + q_[1] * q_[1] + q_[2] * q_[2] + q_[3] * q_[3];
    if (!std::isfinite(q_norm_sq) || q_norm_sq < 1e-12f) {
        Reset();
        return false;
    }

    const float inv_q = 1.0f / std::sqrt(q_norm_sq);
    q_[0] *= inv_q;
    q_[1] *= inv_q;
    q_[2] *= inv_q;
    q_[3] *= inv_q;

    ComputeEuler();
    return true;
}

} // namespace jf
