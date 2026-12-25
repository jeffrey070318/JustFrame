/**
 * @file omni3.cpp
 * @brief 三轮 120° 全向轮底盘雅可比预计算、正逆运动学与广义力分配实现。
 */

#include "omni3.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

namespace {

inline constexpr float kDetRelMin = 1e-6f;

bool InvertMat3(const std::array<std::array<float, 3>, 3> &m,
                std::array<std::array<float, 3>, 3> &inv) noexcept {
    const float c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    const float c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    const float c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    const float c10 = m[0][2] * m[2][1] - m[0][1] * m[2][2];
    const float c11 = m[0][0] * m[2][2] - m[0][2] * m[2][0];
    const float c12 = m[0][1] * m[2][0] - m[0][0] * m[2][1];
    const float c20 = m[0][1] * m[1][2] - m[0][2] * m[1][1];
    const float c21 = m[0][2] * m[1][0] - m[0][0] * m[1][2];
    const float c22 = m[0][0] * m[1][1] - m[0][1] * m[1][0];

    const float det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    float scale = 1.0f;
    for (uint8_t i = 0u; i < 3u; ++i) {
        scale *= std::sqrt(m[i][0] * m[i][0] + m[i][1] * m[i][1] + m[i][2] * m[i][2]);
    }

    if (!std::isfinite(det) || !std::isfinite(scale) || !(scale > 0.0f) ||
        !(std::fabs(det) > kDetRelMin * scale)) {
        return false;
    }

    const float inv_det = 1.0f / det;
    inv[0][0] = c00 * inv_det;
    inv[0][1] = c10 * inv_det;
    inv[0][2] = c20 * inv_det;
    inv[1][0] = c01 * inv_det;
    inv[1][1] = c11 * inv_det;
    inv[1][2] = c21 * inv_det;
    inv[2][0] = c02 * inv_det;
    inv[2][1] = c12 * inv_det;
    inv[2][2] = c22 * inv_det;
    return true;
}

} // namespace

bool Omni3Kin::Init(const Config &cfg) noexcept {
    valid_ = false;
    cfg_ = {};
    j_ = {};
    j_inv_ = {};

    if (!std::isfinite(cfg.wheel_radius_m) || !(cfg.wheel_radius_m > 0.0f) ||
        !std::isfinite(cfg.chassis_radius_m) || !(cfg.chassis_radius_m > 0.0f) ||
        !std::isfinite(cfg.wheel0_azimuth_rad) ||
        !std::isfinite(cfg.center_offset_x_m) || !std::isfinite(cfg.center_offset_y_m) ||
        !std::isfinite(cfg.max_wheel_rad_s) || cfg.max_wheel_rad_s < 0.0f) {
        return false;
    }

    const float inv_r = 1.0f / cfg.wheel_radius_m;
    const float step = kTwoPi / 3.0f;
    for (uint8_t i = 0u; i < 3u; ++i) {
        const float phi = cfg.wheel0_azimuth_rad + static_cast<float>(i) * step;
        const float c = std::cos(phi);
        const float s = std::sin(phi);
        const float px = cfg.chassis_radius_m * c - cfg.center_offset_x_m;
        const float py = cfg.chassis_radius_m * s - cfg.center_offset_y_m;
        const float tx = -s;
        const float ty = c;
        j_[i][0] = tx * inv_r;
        j_[i][1] = ty * inv_r;
        j_[i][2] = (px * ty - py * tx) * inv_r;
    }

    if (!InvertMat3(j_, j_inv_)) {
        j_ = {};
        j_inv_ = {};
        return false;
    }

    cfg_ = cfg;
    valid_ = true;
    return true;
}

bool Omni3Kin::Inverse(float vx_m_s, float vy_m_s, float wz_rad_s,
                       std::array<float, 3> &wheel_rad_s, float *scale_out) const noexcept {
    if (scale_out != nullptr) {
        *scale_out = 1.0f;
    }
    if (!valid_ || !std::isfinite(vx_m_s) || !std::isfinite(vy_m_s) || !std::isfinite(wz_rad_s)) {
        return false;
    }

    float peak = 0.0f;
    for (uint8_t i = 0u; i < 3u; ++i) {
        const float w = j_[i][0] * vx_m_s + j_[i][1] * vy_m_s + j_[i][2] * wz_rad_s;
        if (!std::isfinite(w)) {
            return false;
        }
        wheel_rad_s[i] = w;
        const float mag = std::fabs(w);
        if (mag > peak) {
            peak = mag;
        }
    }

    float scale = 1.0f;
    if (cfg_.max_wheel_rad_s > 0.0f && peak > cfg_.max_wheel_rad_s) {
        scale = cfg_.max_wheel_rad_s / peak;
        for (uint8_t i = 0u; i < 3u; ++i) {
            wheel_rad_s[i] *= scale;
        }
    }

    if (scale_out != nullptr) {
        *scale_out = scale;
    }
    return true;
}

bool Omni3Kin::Inverse(float vx_m_s, float vy_m_s, float wz_rad_s, const float *,
                       std::array<float, 4> &wheel_out, std::array<float, 4> &,
                       float &scale_out) const noexcept {
    std::array<float, 3> w{};
    if (!Inverse(vx_m_s, vy_m_s, wz_rad_s, w, &scale_out)) {
        return false;
    }
    wheel_out[0] = w[0];
    wheel_out[1] = w[1];
    wheel_out[2] = w[2];
    wheel_out[3] = 0.0f;
    return true;
}

bool Omni3Kin::Forward(const std::array<float, 3> &wheel_rad_s, float &vx_m_s, float &vy_m_s,
                       float &wz_rad_s) const noexcept {
    if (!valid_) {
        return false;
    }

    float out[3] = {0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0u; i < 3u; ++i) {
        const float w = wheel_rad_s[i];
        if (!std::isfinite(w)) {
            return false;
        }
        out[0] += j_inv_[0][i] * w;
        out[1] += j_inv_[1][i] * w;
        out[2] += j_inv_[2][i] * w;
    }

    if (!std::isfinite(out[0]) || !std::isfinite(out[1]) || !std::isfinite(out[2])) {
        return false;
    }

    vx_m_s = out[0];
    vy_m_s = out[1];
    wz_rad_s = out[2];
    return true;
}

bool Omni3Kin::Forward(const std::array<float, 4> &wheel_rad_s, const float *, float &vx_m_s,
                       float &vy_m_s, float &wz_rad_s) const noexcept {
    const std::array<float, 3> w{wheel_rad_s[0], wheel_rad_s[1], wheel_rad_s[2]};
    return Forward(w, vx_m_s, vy_m_s, wz_rad_s);
}

bool Omni3Kin::ForceToTorque(float fx_n, float fy_n, float mz_nm,
                             std::array<float, 3> &wheel_torque_nm) const noexcept {
    if (!valid_ || !std::isfinite(fx_n) || !std::isfinite(fy_n) || !std::isfinite(mz_nm)) {
        return false;
    }

    for (uint8_t i = 0u; i < 3u; ++i) {
        const float tau = j_inv_[0][i] * fx_n + j_inv_[1][i] * fy_n + j_inv_[2][i] * mz_nm;
        if (!std::isfinite(tau)) {
            return false;
        }
        wheel_torque_nm[i] = tau;
    }
    return true;
}

bool Omni3Kin::ForceToTorque(float fx_n, float fy_n, float mz_nm,
                             std::array<float, 4> &wheel_torque_nm) const noexcept {
    std::array<float, 3> tau{};
    if (!ForceToTorque(fx_n, fy_n, mz_nm, tau)) {
        return false;
    }
    wheel_torque_nm[0] = tau[0];
    wheel_torque_nm[1] = tau[1];
    wheel_torque_nm[2] = tau[2];
    wheel_torque_nm[3] = 0.0f;
    return true;
}

bool Omni3Kin::TorqueToForce(const std::array<float, 3> &wheel_torque_nm, float &fx_n, float &fy_n,
                             float &mz_nm) const noexcept {
    if (!valid_) {
        return false;
    }

    float out[3] = {0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0u; i < 3u; ++i) {
        const float tau = wheel_torque_nm[i];
        if (!std::isfinite(tau)) {
            return false;
        }
        out[0] += j_[i][0] * tau;
        out[1] += j_[i][1] * tau;
        out[2] += j_[i][2] * tau;
    }

    if (!std::isfinite(out[0]) || !std::isfinite(out[1]) || !std::isfinite(out[2])) {
        return false;
    }

    fx_n = out[0];
    fy_n = out[1];
    mz_nm = out[2];
    return true;
}

} // namespace jf
