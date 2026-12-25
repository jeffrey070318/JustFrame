/**
 * @file crank_slider.cpp
 * @brief 曲柄-连杆-滑块机构正逆运动学实现。
 */

#include "crank_slider.hpp"
#include <cmath>

namespace jf {

namespace {
inline constexpr float kDefaultMinAbsDyDtheta = 1e-4f;
inline constexpr float kRadSqMin = 1e-12f;
} // namespace

bool CrankSlider::Init(const Config &cfg) noexcept {
    valid_ = false;
    cfg_ = {};

    if (!std::isfinite(cfg.crank_len_m) || !(cfg.crank_len_m > 0.0f) ||
        !std::isfinite(cfg.rod_len_m) || !std::isfinite(cfg.offset_m) ||
        !(cfg.rod_len_m > cfg.crank_len_m + std::fabs(cfg.offset_m)) ||
        !std::isfinite(cfg.min_abs_dy_dtheta)) {
        return false;
    }

    cfg_ = cfg;
    if (cfg_.min_abs_dy_dtheta <= 0.0f) {
        cfg_.min_abs_dy_dtheta = kDefaultMinAbsDyDtheta;
    }
    valid_ = true;
    return true;
}

bool CrankSlider::Forward(float theta_rad, float *y_m_out, float *dy_dtheta_out) const noexcept {
    if (!valid_ || !std::isfinite(theta_rad)) {
        return false;
    }

    const float l1 = cfg_.crank_len_m;
    const float l2 = cfg_.rod_len_m;
    const float c = std::cos(theta_rad);
    const float s = std::sin(theta_rad);
    const float x = l1 * c - cfg_.offset_m;
    const float rad2 = l2 * l2 - x * x;
    if (rad2 <= kRadSqMin) {
        return false;
    }

    const float root = std::sqrt(rad2);
    if (y_m_out != nullptr) {
        *y_m_out = l1 * s + root;
    }
    if (dy_dtheta_out != nullptr) {
        *dy_dtheta_out = l1 * c + (x * l1 * s) / root;
    }
    return true;
}

bool CrankSlider::DeltaInverse(float cur_theta_rad, float delta_y_m,
                               float &delta_theta_rad_out) const noexcept {
    if (!valid_ || !std::isfinite(delta_y_m)) {
        return false;
    }

    float dy_dt = 0.0f;
    if (!Forward(cur_theta_rad, nullptr, &dy_dt)) {
        return false;
    }
    if (std::fabs(dy_dt) < cfg_.min_abs_dy_dtheta) {
        return false;
    }

    delta_theta_rad_out = delta_y_m / dy_dt;
    return true;
}

} // namespace jf
