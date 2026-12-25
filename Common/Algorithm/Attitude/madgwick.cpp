/**
 * @file madgwick.cpp
 * @brief Madgwick 6 轴梯度下降 AHRS 实现。
 */

#include "madgwick.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

bool Madgwick::Init(float beta) noexcept {
    if (!std::isfinite(beta) || beta < 0.0f) {
        return false;
    }
    beta_ = beta;
    Reset();
    initialized_ = true;
    return true;
}

void Madgwick::Reset() noexcept {
    q_ = {1.0f, 0.0f, 0.0f, 0.0f};
    euler_rad_ = {};
}

bool Madgwick::UpdateImu(const float gyro_rad_s[3], const float accel_m_s2[3],
                         float dt_s) noexcept {
    if (!initialized_ || gyro_rad_s == nullptr || accel_m_s2 == nullptr || !std::isfinite(dt_s) ||
        dt_s <= 0.0f) {
        return false;
    }

    float q0 = q_[0];
    float q1 = q_[1];
    float q2 = q_[2];
    float q3 = q_[3];

    const float gx = gyro_rad_s[0];
    const float gy = gyro_rad_s[1];
    const float gz = gyro_rad_s[2];

    float qdot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qdot1 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
    float qdot2 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
    float qdot3 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

    float a[3];
    if (Vec3Normalize(accel_m_s2, a)) {
        const float q0_2 = 2.0f * q0;
        const float q1_2 = 2.0f * q1;
        const float q2_2 = 2.0f * q2;
        const float q3_2 = 2.0f * q3;
        const float q0_4 = 4.0f * q0;
        const float q1_4 = 4.0f * q1;
        const float q2_4 = 4.0f * q2;
        const float q1_8 = 8.0f * q1;
        const float q2_8 = 8.0f * q2;
        const float q0q0 = q0 * q0;
        const float q1q1 = q1 * q1;
        const float q2q2 = q2 * q2;
        const float q3q3 = q3 * q3;

        const float s0 = q0_4 * q2q2 + q2_2 * a[0] + q0_4 * q1q1 - q1_2 * a[1];
        const float s1 = q1_4 * q3q3 - q3_2 * a[0] + 4.0f * q0q0 * q1 - q0_2 * a[1] - q1_4 +
                         q1_8 * q1q1 + q1_8 * q2q2 + q1_4 * a[2];
        const float s2 = 4.0f * q0q0 * q2 + q0_2 * a[0] + q2_4 * q3q3 - q3_2 * a[1] - q2_4 +
                         q2_8 * q1q1 + q2_8 * q2q2 + q2_4 * a[2];
        const float s3 = 4.0f * q1q1 * q3 - q1_2 * a[0] + 4.0f * q2q2 * q3 - q2_2 * a[1];

        const float sn = std::sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        if (sn > 1e-9f) {
            const float inv = 1.0f / sn;
            qdot0 -= beta_ * s0 * inv;
            qdot1 -= beta_ * s1 * inv;
            qdot2 -= beta_ * s2 * inv;
            qdot3 -= beta_ * s3 * inv;
        }
    }

    q0 += qdot0 * dt_s;
    q1 += qdot1 * dt_s;
    q2 += qdot2 * dt_s;
    q3 += qdot3 * dt_s;

    const float qn = std::sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (!std::isfinite(qn) || qn < 1e-9f) {
        return false;
    }

    const float inv_qn = 1.0f / qn;
    q_[0] = q0 * inv_qn;
    q_[1] = q1 * inv_qn;
    q_[2] = q2 * inv_qn;
    q_[3] = q3 * inv_qn;

    euler_rad_[0] = std::atan2(2.0f * (q_[0] * q_[1] + q_[2] * q_[3]),
                               1.0f - 2.0f * (q_[1] * q_[1] + q_[2] * q_[2]));
    euler_rad_[1] = std::asin(Clamp(2.0f * (q_[0] * q_[2] - q_[3] * q_[1]), -1.0f, 1.0f));
    euler_rad_[2] = std::atan2(2.0f * (q_[0] * q_[3] + q_[1] * q_[2]),
                               1.0f - 2.0f * (q_[2] * q_[2] + q_[3] * q_[3]));
    return true;
}

} // namespace jf
