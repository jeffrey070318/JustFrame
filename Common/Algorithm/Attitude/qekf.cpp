/**
 * @file qekf.cpp
 * @brief 6 状态四元数 EKF（四元数与陀螺零偏）零外部矩阵库实现。
 */

#include "qekf.hpp"
#include "math_utils.hpp"
#include <cmath>
#include <cstring>

namespace jf {
namespace {

bool Invert3x3(const float a[3][3], float inv[3][3]) noexcept {
    const float c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1];
    const float c01 = -(a[1][0] * a[2][2] - a[1][2] * a[2][0]);
    const float c02 = a[1][0] * a[2][1] - a[1][1] * a[2][0];
    const float det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;
    if (!std::isfinite(det) || std::fabs(det) < 1e-12f) {
        return false;
    }

    const float inv_det = 1.0f / det;
    inv[0][0] = c00 * inv_det;
    inv[1][0] = c01 * inv_det;
    inv[2][0] = c02 * inv_det;

    inv[0][1] = -(a[0][1] * a[2][2] - a[0][2] * a[2][1]) * inv_det;
    inv[1][1] = (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * inv_det;
    inv[2][1] = -(a[0][0] * a[2][1] - a[0][1] * a[2][0]) * inv_det;

    inv[0][2] = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * inv_det;
    inv[1][2] = -(a[0][0] * a[1][2] - a[0][2] * a[1][0]) * inv_det;
    inv[2][2] = (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * inv_det;
    return true;
}

} // namespace

void Qekf::ExtractEuler() noexcept {
    const float w = q_[0];
    const float x = q_[1];
    const float y = q_[2];
    const float z = q_[3];

    euler_rad_[0] = std::atan2(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    euler_rad_[1] = std::asin(Clamp(2.0f * (w * y - z * x), -1.0f, 1.0f));
    const float yaw = std::atan2(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));

    const float dyaw = yaw - last_yaw_rad_;
    if (dyaw < -kPi) {
        yaw_rounds_ += 1;
    }
    if (dyaw > kPi) {
        yaw_rounds_ -= 1;
    }
    last_yaw_rad_ = yaw;
    euler_rad_[2] = yaw;
    yaw_total_rad_ = yaw + static_cast<float>(yaw_rounds_) * kTwoPi;
}

void Qekf::Reset() noexcept {
    q_ = {1.0f, 0.0f, 0.0f, 0.0f};
    gyro_bias_ = {};
    std::memset(p_, 0, sizeof(p_));
    for (uint8_t i = 0u; i < 6u; ++i) {
        p_[i][i] = (i < 4u) ? 10000.0f : 100.0f;
    }
    acc_lpf_ = {};
    euler_rad_ = {};
    yaw_total_rad_ = 0.0f;
    last_yaw_rad_ = 0.0f;
    yaw_rounds_ = 0;
    chi_square_ = 0.0f;
    converged_ = false;
    accel_accepted_ = false;
    acc_lpf_init_ = false;
    initialized_ = true;
}

bool Qekf::Init(const QekfConfig &cfg) noexcept {
    cfg_ = cfg;
    if (!std::isfinite(cfg_.lambda) || cfg_.lambda <= 0.0f || cfg_.lambda > 1.0f) {
        cfg_.lambda = 0.9996f;
    }
    if (!std::isfinite(cfg_.r_accel) || cfg_.r_accel <= 0.0f) {
        cfg_.r_accel = 100000.0f;
    }
    if (!std::isfinite(cfg_.bias_limit_rad_s) || cfg_.bias_limit_rad_s <= 0.0f) {
        cfg_.bias_limit_rad_s = 0.1f;
    }

    Reset();
    return true;
}

bool Qekf::Update(const float gyro_rad_s[3], const float accel_m_s2[3], float dt_s) noexcept {
    if (!initialized_ || gyro_rad_s == nullptr || accel_m_s2 == nullptr || !std::isfinite(dt_s) ||
        dt_s <= 0.0f) {
        return false;
    }

    const float half_dt = 0.5f * dt_s;
    const float gx = gyro_rad_s[0] - gyro_bias_[0];
    const float gy = gyro_rad_s[1] - gyro_bias_[1];
    const float gz = gyro_rad_s[2] - gyro_bias_[2];

    const float q0 = q_[0];
    const float q1 = q_[1];
    const float q2 = q_[2];
    const float q3 = q_[3];

    /* 构造 6x6 状态转移矩阵 F（四元数运动学与零偏随机游走）。 */
    float f_mat[6][6]{};
    for (uint8_t i = 0u; i < 6u; ++i) {
        f_mat[i][i] = 1.0f;
    }

    f_mat[0][1] = -gx * half_dt;
    f_mat[0][2] = -gy * half_dt;
    f_mat[0][3] = -gz * half_dt;
    f_mat[1][0] = gx * half_dt;
    f_mat[1][2] = gz * half_dt;
    f_mat[1][3] = -gy * half_dt;
    f_mat[2][0] = gy * half_dt;
    f_mat[2][1] = -gz * half_dt;
    f_mat[2][3] = gx * half_dt;
    f_mat[3][0] = gz * half_dt;
    f_mat[3][1] = gy * half_dt;
    f_mat[3][2] = -gx * half_dt;

    /* 四元数对陀螺零偏偏导 -0.5*dt*Omega(q)。 */
    f_mat[0][4] = q1 * half_dt;
    f_mat[0][5] = q2 * half_dt;
    f_mat[1][4] = -q0 * half_dt;
    f_mat[1][5] = q3 * half_dt;
    f_mat[2][4] = -q3 * half_dt;
    f_mat[2][5] = -q0 * half_dt;
    f_mat[3][4] = q2 * half_dt;
    f_mat[3][5] = -q1 * half_dt;

    /* 预测四元数并归一化。 */
    float qp[4] = {
        q0 + half_dt * (-q1 * gx - q2 * gy - q3 * gz),
        q1 + half_dt * (q0 * gx + q2 * gz - q3 * gy),
        q2 + half_dt * (q0 * gy - q1 * gz + q3 * gx),
        q3 + half_dt * (q0 * gz + q1 * gy - q2 * gx),
    };
    const float qn = std::sqrt(qp[0] * qp[0] + qp[1] * qp[1] + qp[2] * qp[2] + qp[3] * qp[3]);
    if (!std::isfinite(qn) || qn < 1e-9f) {
        return false;
    }
    const float inv_qn = 1.0f / qn;
    for (uint8_t i = 0u; i < 4u; ++i) {
        qp[i] *= inv_qn;
    }

    /* 协方差预测 P- = F * P * F^T + Q。 */
    float fp[6][6];
    float pm[6][6];
    for (uint8_t i = 0u; i < 6u; ++i) {
        for (uint8_t j = 0u; j < 6u; ++j) {
            float sum = 0.0f;
            for (uint8_t k = 0u; k < 6u; ++k) {
                sum += f_mat[i][k] * p_[k][j];
            }
            fp[i][j] = sum;
        }
    }
    for (uint8_t i = 0u; i < 6u; ++i) {
        for (uint8_t j = 0u; j < 6u; ++j) {
            float sum = 0.0f;
            for (uint8_t k = 0u; k < 6u; ++k) {
                sum += fp[i][k] * f_mat[j][k];
            }
            pm[i][j] = sum;
        }
    }

    for (uint8_t i = 0u; i < 4u; ++i) {
        pm[i][i] += cfg_.q_quat * dt_s;
    }
    pm[4][4] = pm[4][4] / cfg_.lambda + cfg_.q_bias * dt_s;
    pm[5][5] = pm[5][5] / cfg_.lambda + cfg_.q_bias * dt_s;

    /* 加速度低通滤波。 */
    const float lpf_alpha =
        (!acc_lpf_init_ || cfg_.acc_lpf_tau_s <= 0.0f) ? 1.0f : (dt_s / (cfg_.acc_lpf_tau_s + dt_s));
    for (uint8_t i = 0u; i < 3u; ++i) {
        acc_lpf_[i] = acc_lpf_init_ ? (acc_lpf_[i] + lpf_alpha * (accel_m_s2[i] - acc_lpf_[i]))
                                    : accel_m_s2[i];
    }
    acc_lpf_init_ = true;

    std::memcpy(p_, pm, sizeof(pm));
    accel_accepted_ = false;

    float z[3];
    if (Vec3Normalize(acc_lpf_.data(), z)) {
        /* 预测重力方向 h(q) 与量测雅可比 H(3x6)。 */
        const float h[3] = {
            2.0f * (qp[1] * qp[3] - qp[0] * qp[2]),
            2.0f * (qp[0] * qp[1] + qp[2] * qp[3]),
            qp[0] * qp[0] - qp[1] * qp[1] - qp[2] * qp[2] + qp[3] * qp[3],
        };
        const float innov[3] = {z[0] - h[0], z[1] - h[1], z[2] - h[2]};

        float h_mat[3][6]{};
        h_mat[0][0] = -2.0f * qp[2];
        h_mat[0][1] = 2.0f * qp[3];
        h_mat[0][2] = -2.0f * qp[0];
        h_mat[0][3] = 2.0f * qp[1];
        h_mat[1][0] = 2.0f * qp[1];
        h_mat[1][1] = 2.0f * qp[0];
        h_mat[1][2] = 2.0f * qp[3];
        h_mat[1][3] = 2.0f * qp[2];
        h_mat[2][0] = 2.0f * qp[0];
        h_mat[2][1] = -2.0f * qp[1];
        h_mat[2][2] = -2.0f * qp[2];
        h_mat[2][3] = 2.0f * qp[3];

        /* 新息协方差 S = H * P- * H^T + R。 */
        float ph_t[6][3];
        for (uint8_t i = 0u; i < 6u; ++i) {
            for (uint8_t j = 0u; j < 3u; ++j) {
                float sum = 0.0f;
                for (uint8_t k = 0u; k < 4u; ++k) {
                    sum += pm[i][k] * h_mat[j][k];
                }
                ph_t[i][j] = sum;
            }
        }

        float s_mat[3][3];
        for (uint8_t i = 0u; i < 3u; ++i) {
            for (uint8_t j = 0u; j < 3u; ++j) {
                float sum = 0.0f;
                for (uint8_t k = 0u; k < 4u; ++k) {
                    sum += h_mat[i][k] * ph_t[k][j];
                }
                s_mat[i][j] = sum + ((i == j) ? cfg_.r_accel : 0.0f);
            }
        }

        float s_inv[3][3];
        if (Invert3x3(s_mat, s_inv)) {
            /* 卡方检验：判定是否存在剧烈运动加速度。 */
            float chi = 0.0f;
            for (uint8_t i = 0u; i < 3u; ++i) {
                for (uint8_t j = 0u; j < 3u; ++j) {
                    chi += innov[i] * s_inv[i][j] * innov[j];
                }
            }
            chi_square_ = chi;

            const bool pass = (!converged_) || (chi < cfg_.chi_square_th);
            if (chi < 0.1f * cfg_.chi_square_th) {
                converged_ = true;
            }

            if (pass) {
                float k_mat[6][3];
                for (uint8_t i = 0u; i < 6u; ++i) {
                    for (uint8_t j = 0u; j < 3u; ++j) {
                        float sum = 0.0f;
                        for (uint8_t k = 0u; k < 3u; ++k) {
                            sum += ph_t[i][k] * s_inv[k][j];
                        }
                        k_mat[i][j] = sum;
                    }
                }

                float dx[6]{};
                for (uint8_t i = 0u; i < 6u; ++i) {
                    dx[i] = k_mat[i][0] * innov[0] + k_mat[i][1] * innov[1] +
                            k_mat[i][2] * innov[2];
                }

                /* 仅用加速度计修正横滚/俯仰与 XY 零偏，不污染 Z 轴零偏。 */
                for (uint8_t i = 0u; i < 4u; ++i) {
                    qp[i] += dx[i];
                }
                gyro_bias_[0] = AbsClamp(gyro_bias_[0] + dx[4], cfg_.bias_limit_rad_s);
                gyro_bias_[1] = AbsClamp(gyro_bias_[1] + dx[5], cfg_.bias_limit_rad_s);

                /* 更新协方差 P = (I - K*H) * P-。 */
                float kh[6][6];
                for (uint8_t i = 0u; i < 6u; ++i) {
                    for (uint8_t j = 0u; j < 6u; ++j) {
                        float sum = 0.0f;
                        for (uint8_t k = 0u; k < 3u; ++k) {
                            sum += k_mat[i][k] * h_mat[k][j];
                        }
                        kh[i][j] = ((i == j) ? 1.0f : 0.0f) - sum;
                    }
                }

                for (uint8_t i = 0u; i < 6u; ++i) {
                    for (uint8_t j = 0u; j < 6u; ++j) {
                        float sum = 0.0f;
                        for (uint8_t k = 0u; k < 6u; ++k) {
                            sum += kh[i][k] * pm[k][j];
                        }
                        p_[i][j] = sum;
                    }
                }

                accel_accepted_ = true;
            }
        }
    }

    const float qn2 = std::sqrt(qp[0] * qp[0] + qp[1] * qp[1] + qp[2] * qp[2] + qp[3] * qp[3]);
    if (!std::isfinite(qn2) || qn2 < 1e-9f) {
        return false;
    }
    const float inv_qn2 = 1.0f / qn2;
    for (uint8_t i = 0u; i < 4u; ++i) {
        q_[i] = qp[i] * inv_qn2;
    }

    ExtractEuler();
    return true;
}

} // namespace jf
