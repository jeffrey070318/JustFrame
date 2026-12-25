/**
 * @file swerve.cpp
 * @brief 四舵轮正逆运动学实现（支持就近劣弧 + 驱动反转优化）。
 */

#include "swerve.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

namespace {
inline constexpr float kDefaultStopSpeedEps = 1e-3f;
inline constexpr float kDenWzEps = 1e-9f;
} // namespace

bool SwerveKin::Init(const Config &cfg) noexcept {
    valid_ = false;
    cfg_ = {};
    wheel_pos_ = {};

    if (!std::isfinite(cfg.wheel_radius_m) || !(cfg.wheel_radius_m > 0.0f) ||
        !std::isfinite(cfg.half_wheelbase_m) || !(cfg.half_wheelbase_m > 0.0f) ||
        !std::isfinite(cfg.half_track_m) || !(cfg.half_track_m > 0.0f) ||
        !std::isfinite(cfg.center_offset_x_m) || !std::isfinite(cfg.center_offset_y_m) ||
        !std::isfinite(cfg.max_wheel_rad_s) || cfg.max_wheel_rad_s < 0.0f ||
        !std::isfinite(cfg.stop_speed_eps)) {
        return false;
    }

    cfg_ = cfg;
    if (cfg_.stop_speed_eps <= 0.0f) {
        cfg_.stop_speed_eps = kDefaultStopSpeedEps;
    }

    const float lx = cfg.half_wheelbase_m;
    const float ly = cfg.half_track_m;
    const float ox = cfg.center_offset_x_m;
    const float oy = cfg.center_offset_y_m;

    /* LF(+Lx, +Ly), RF(+Lx, -Ly), LB(-Lx, +Ly), RB(-Lx, -Ly)。 */
    wheel_pos_[static_cast<uint8_t>(Wheel::LF)] = {lx - ox, ly - oy};
    wheel_pos_[static_cast<uint8_t>(Wheel::RF)] = {lx - ox, -ly - oy};
    wheel_pos_[static_cast<uint8_t>(Wheel::LB)] = {-lx - ox, ly - oy};
    wheel_pos_[static_cast<uint8_t>(Wheel::RB)] = {-lx - ox, -ly - oy};

    valid_ = true;
    return true;
}

bool SwerveKin::Inverse(float vx_m_s, float vy_m_s, float wz_rad_s, const float *cur_steer_rad,
                        std::array<float, 4> &wheel_out, std::array<float, 4> &steer_out,
                        float &scale_out) const noexcept {
    scale_out = 1.0f;
    if (!valid_ || !std::isfinite(vx_m_s) || !std::isfinite(vy_m_s) || !std::isfinite(wz_rad_s)) {
        return false;
    }

    float max_omega = 0.0f;
    for (uint8_t i = 0u; i < 4u; ++i) {
        const float wx = vx_m_s - wz_rad_s * wheel_pos_[i][1];
        const float wy = vy_m_s + wz_rad_s * wheel_pos_[i][0];
        const float speed = std::hypot(wx, wy);

        if (speed < cfg_.stop_speed_eps) {
            steer_out[i] = (cur_steer_rad != nullptr) ? WrapRad(cur_steer_rad[i]) : 0.0f;
            wheel_out[i] = 0.0f;
            continue;
        }

        float target_ang = std::atan2(wy, wx);
        float omega = speed / cfg_.wheel_radius_m;

        /* 劣弧反转优化：若目标舵角与当前舵角偏差超过 90 度，则反向 180 度并翻转驱动转速。 */
        if (cur_steer_rad != nullptr) {
            const float diff = AngleDiffRad(target_ang, cur_steer_rad[i]);
            if (std::fabs(diff) > kHalfPi) {
                target_ang = WrapRad(target_ang + kPi);
                omega = -omega;
            }
        }

        steer_out[i] = target_ang;
        wheel_out[i] = omega;
        const float abs_omega = std::fabs(omega);
        if (abs_omega > max_omega) {
            max_omega = abs_omega;
        }
    }

    float scale = 1.0f;
    if (cfg_.max_wheel_rad_s > 0.0f && max_omega > cfg_.max_wheel_rad_s) {
        scale = cfg_.max_wheel_rad_s / max_omega;
        for (uint8_t i = 0u; i < 4u; ++i) {
            wheel_out[i] *= scale;
        }
    }

    scale_out = scale;
    return true;
}

bool SwerveKin::Inverse(float vx_m_s, float vy_m_s, float wz_rad_s, const float *cur_steer_rad,
                        std::array<float, 4> &wheel_out,
                        std::array<float, 4> &steer_out) const noexcept {
    float scale = 1.0f;
    return Inverse(vx_m_s, vy_m_s, wz_rad_s, cur_steer_rad, wheel_out, steer_out, scale);
}

bool SwerveKin::Forward(const std::array<float, 4> &wheel_rad_s, const float *steer_rad,
                        float &vx_out, float &vy_out, float &wz_out) const noexcept {
    if (!valid_ || steer_rad == nullptr) {
        return false;
    }

    float sum_vx = 0.0f;
    float sum_vy = 0.0f;
    float vwx[4];
    float vwy[4];
    for (uint8_t i = 0u; i < 4u; ++i) {
        if (!std::isfinite(wheel_rad_s[i]) || !std::isfinite(steer_rad[i])) {
            return false;
        }
        const float v = wheel_rad_s[i] * cfg_.wheel_radius_m;
        vwx[i] = v * std::cos(steer_rad[i]);
        vwy[i] = v * std::sin(steer_rad[i]);
        sum_vx += vwx[i];
        sum_vy += vwy[i];
    }

    const float vx = 0.25f * sum_vx;
    const float vy = 0.25f * sum_vy;
    float num_wz = 0.0f;
    float den_wz = 0.0f;
    for (uint8_t i = 0u; i < 4u; ++i) {
        const float rx = wheel_pos_[i][0];
        const float ry = wheel_pos_[i][1];
        num_wz += -ry * (vwx[i] - vx) + rx * (vwy[i] - vy);
        den_wz += rx * rx + ry * ry;
    }

    vx_out = vx;
    vy_out = vy;
    wz_out = (den_wz > kDenWzEps) ? (num_wz / den_wz) : 0.0f;
    return true;
}

bool SwerveKin::Forward(const std::array<float, 4> &wheel_rad_s,
                        const std::array<float, 4> &steer_rad, float &vx_out, float &vy_out,
                        float &wz_out) const noexcept {
    return Forward(wheel_rad_s, steer_rad.data(), vx_out, vy_out, wz_out);
}

} // namespace jf
