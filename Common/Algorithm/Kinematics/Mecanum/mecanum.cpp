/**
 * @file mecanum.cpp
 * @brief 四轮麦克纳姆轮底盘雅可比预计算、正逆运动学与广义力分配实现。
 */

#include "mecanum.hpp"
#include <cmath>

namespace jf {

namespace {

inline constexpr float kDetRelMin = 1e-6f;

bool InvertSym3(const float g[3][3], float inv[3][3]) noexcept {
    const float c00 = g[1][1] * g[2][2] - g[1][2] * g[2][1];
    const float c01 = g[1][2] * g[2][0] - g[1][0] * g[2][2];
    const float c02 = g[1][0] * g[2][1] - g[1][1] * g[2][0];
    const float c11 = g[0][0] * g[2][2] - g[0][2] * g[2][0];
    const float c12 = g[0][1] * g[2][0] - g[0][0] * g[2][1];
    const float c22 = g[0][0] * g[1][1] - g[0][1] * g[1][0];

    const float det = g[0][0] * c00 + g[0][1] * c01 + g[0][2] * c02;
    const float diag_prod = g[0][0] * g[1][1] * g[2][2];
    if (!std::isfinite(det) || !std::isfinite(diag_prod) ||
        !(g[0][0] > 0.0f && g[1][1] > 0.0f && g[2][2] > 0.0f) ||
        !(det > kDetRelMin * diag_prod)) {
        return false;
    }

    const float inv_det = 1.0f / det;
    inv[0][0] = c00 * inv_det;
    inv[0][1] = c01 * inv_det;
    inv[0][2] = c02 * inv_det;
    inv[1][0] = inv[0][1];
    inv[1][1] = c11 * inv_det;
    inv[1][2] = c12 * inv_det;
    inv[2][0] = inv[0][2];
    inv[2][1] = inv[1][2];
    inv[2][2] = c22 * inv_det;
    return true;
}

} // namespace

bool MecanumKin::Init(const Config &cfg) noexcept {
    valid_ = false;
    cfg_ = {};
    j_ = {};
    j_pinv_ = {};

    if (!std::isfinite(cfg.wheel_radius_m) || !(cfg.wheel_radius_m > 0.0f) ||
        !std::isfinite(cfg.half_wheelbase_m) || !(cfg.half_wheelbase_m > 0.0f) ||
        !std::isfinite(cfg.half_track_m) || !(cfg.half_track_m > 0.0f) ||
        !std::isfinite(cfg.center_offset_x_m) || !std::isfinite(cfg.center_offset_y_m) ||
        !std::isfinite(cfg.max_wheel_rad_s) || cfg.max_wheel_rad_s < 0.0f) {
        return false;
    }

    /* 轮序 LF / RF / LB / RB；s[i] 为各轮滚子对应的 Y 轴牵引符号。 */
    const float inv_r = 1.0f / cfg.wheel_radius_m;
    const float lx = cfg.half_wheelbase_m;
    const float ly = cfg.half_track_m;
    const float x[4] = {lx, lx, -lx, -lx};
    const float y[4] = {ly, -ly, ly, -ly};
    const float s[4] = {-1.0f, 1.0f, 1.0f, -1.0f};

    for (uint8_t i = 0u; i < 4u; ++i) {
        const float px = x[i] - cfg.center_offset_x_m;
        const float py = y[i] - cfg.center_offset_y_m;
        j_[i][0] = inv_r;
        j_[i][1] = s[i] * inv_r;
        j_[i][2] = (s[i] * px - py) * inv_r;
    }

    float g[3][3] = {};
    for (uint8_t i = 0u; i < 4u; ++i) {
        for (uint8_t a = 0u; a < 3u; ++a) {
            for (uint8_t b = 0u; b < 3u; ++b) {
                g[a][b] += j_[i][a] * j_[i][b];
            }
        }
    }

    float g_inv[3][3] = {};
    if (!InvertSym3(g, g_inv)) {
        j_ = {};
        return false;
    }

    for (uint8_t a = 0u; a < 3u; ++a) {
        for (uint8_t i = 0u; i < 4u; ++i) {
            const float val = g_inv[a][0] * j_[i][0] +
                              g_inv[a][1] * j_[i][1] +
                              g_inv[a][2] * j_[i][2];
            if (!std::isfinite(val)) {
                j_ = {};
                j_pinv_ = {};
                return false;
            }
            j_pinv_[a][i] = val;
        }
    }

    cfg_ = cfg;
    valid_ = true;
    return true;
}

bool MecanumKin::Inverse(float vx_m_s, float vy_m_s, float wz_rad_s,
                         std::array<float, 4> &wheel_rad_s, float *scale_out) const noexcept {
    if (scale_out != nullptr) {
        *scale_out = 1.0f;
    }
    if (!valid_ || !std::isfinite(vx_m_s) || !std::isfinite(vy_m_s) || !std::isfinite(wz_rad_s)) {
        return false;
    }

    float peak = 0.0f;
    for (uint8_t i = 0u; i < 4u; ++i) {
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
        for (uint8_t i = 0u; i < 4u; ++i) {
            wheel_rad_s[i] *= scale;
        }
    }

    if (scale_out != nullptr) {
        *scale_out = scale;
    }
    return true;
}

bool MecanumKin::Inverse(float vx_m_s, float vy_m_s, float wz_rad_s, const float *,
                         std::array<float, 4> &wheel_out, std::array<float, 4> &,
                         float &scale_out) const noexcept {
    return Inverse(vx_m_s, vy_m_s, wz_rad_s, wheel_out, &scale_out);
}

bool MecanumKin::Forward(const std::array<float, 4> &wheel_rad_s, float &vx_m_s, float &vy_m_s,
                         float &wz_rad_s) const noexcept {
    if (!valid_) {
        return false;
    }

    float out[3] = {0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0u; i < 4u; ++i) {
        const float w = wheel_rad_s[i];
        if (!std::isfinite(w)) {
            return false;
        }
        out[0] += j_pinv_[0][i] * w;
        out[1] += j_pinv_[1][i] * w;
        out[2] += j_pinv_[2][i] * w;
    }

    if (!std::isfinite(out[0]) || !std::isfinite(out[1]) || !std::isfinite(out[2])) {
        return false;
    }

    vx_m_s = out[0];
    vy_m_s = out[1];
    wz_rad_s = out[2];
    return true;
}

bool MecanumKin::Forward(const std::array<float, 4> &wheel_rad_s, const float *, float &vx_m_s,
                         float &vy_m_s, float &wz_rad_s) const noexcept {
    return Forward(wheel_rad_s, vx_m_s, vy_m_s, wz_rad_s);
}

bool MecanumKin::ForceToTorque(float fx_n, float fy_n, float mz_nm,
                               std::array<float, 4> &wheel_torque_nm) const noexcept {
    if (!valid_ || !std::isfinite(fx_n) || !std::isfinite(fy_n) || !std::isfinite(mz_nm)) {
        return false;
    }

    for (uint8_t i = 0u; i < 4u; ++i) {
        const float tau = j_pinv_[0][i] * fx_n + j_pinv_[1][i] * fy_n + j_pinv_[2][i] * mz_nm;
        if (!std::isfinite(tau)) {
            return false;
        }
        wheel_torque_nm[i] = tau;
    }
    return true;
}

bool MecanumKin::TorqueToForce(const std::array<float, 4> &wheel_torque_nm, float &fx_n, float &fy_n,
                               float &mz_nm) const noexcept {
    if (!valid_) {
        return false;
    }

    float out[3] = {0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0u; i < 4u; ++i) {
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
