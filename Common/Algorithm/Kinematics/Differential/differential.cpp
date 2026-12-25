/**
 * @file differential.cpp
 * @brief 两轮差速底盘运动学与 2D 航位推算实现。
 */

#include "differential.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

bool DifferentialKin::Init(const Config &cfg) noexcept {
    valid_ = false;
    cfg_ = {};

    if (!std::isfinite(cfg.wheel_radius_m) || !(cfg.wheel_radius_m > 0.0f) ||
        !std::isfinite(cfg.track_width_m) || !(cfg.track_width_m > 0.0f) ||
        !std::isfinite(cfg.max_wheel_rad_s)) {
        return false;
    }

    cfg_ = cfg;
    valid_ = true;
    return true;
}

bool DifferentialKin::Inverse(float vx_m_s, float wz_rad_s, float &left_rad_s_out,
                              float &right_rad_s_out, float *scale_out) const noexcept {
    if (scale_out != nullptr) {
        *scale_out = 1.0f;
    }
    if (!valid_ || !std::isfinite(vx_m_s) || !std::isfinite(wz_rad_s)) {
        return false;
    }

    const float half_b = 0.5f * cfg_.track_width_m;
    float wl = (vx_m_s - wz_rad_s * half_b) / cfg_.wheel_radius_m;
    float wr = (vx_m_s + wz_rad_s * half_b) / cfg_.wheel_radius_m;

    float scale = 1.0f;
    const float max_w = std::fmax(std::fabs(wl), std::fabs(wr));
    if (cfg_.max_wheel_rad_s > 0.0f && max_w > cfg_.max_wheel_rad_s) {
        scale = cfg_.max_wheel_rad_s / max_w;
        wl *= scale;
        wr *= scale;
    }

    left_rad_s_out = wl;
    right_rad_s_out = wr;
    if (scale_out != nullptr) {
        *scale_out = scale;
    }
    return true;
}

bool DifferentialKin::Inverse(float vx_m_s, float, float wz_rad_s, const float *,
                              std::array<float, 4> &wheel_out, std::array<float, 4> &,
                              float &scale_out) const noexcept {
    wheel_out[2] = 0.0f;
    wheel_out[3] = 0.0f;
    return Inverse(vx_m_s, wz_rad_s, wheel_out[0], wheel_out[1], &scale_out);
}

bool DifferentialKin::Forward(float left_rad_s, float right_rad_s, float &vx_out,
                              float &wz_out) const noexcept {
    if (!valid_ || !std::isfinite(left_rad_s) || !std::isfinite(right_rad_s)) {
        return false;
    }

    const float vl = left_rad_s * cfg_.wheel_radius_m;
    const float vr = right_rad_s * cfg_.wheel_radius_m;
    vx_out = 0.5f * (vl + vr);
    wz_out = (vr - vl) / cfg_.track_width_m;
    return true;
}

bool DifferentialKin::Forward(const std::array<float, 4> &wheel_rad_s, const float *, float &vx_out,
                              float &vy_out, float &wz_out) const noexcept {
    vy_out = 0.0f;
    return Forward(wheel_rad_s[0], wheel_rad_s[1], vx_out, wz_out);
}

void Odometry2D::Reset(float x_m, float y_m, float yaw_rad) noexcept {
    pose_.x_m = std::isfinite(x_m) ? x_m : 0.0f;
    pose_.y_m = std::isfinite(y_m) ? y_m : 0.0f;
    pose_.yaw_rad = WrapRad(yaw_rad);
    pose_.vx_m_s = 0.0f;
    pose_.wz_rad_s = 0.0f;
}

bool Odometry2D::Update(const DifferentialKin &kin, float left_rad_s, float right_rad_s,
                        bool use_ext_yaw, float ext_yaw_rad, float dt_s) noexcept {
    if (!kin.IsValid() || !std::isfinite(dt_s) || dt_s <= 0.0f) {
        return false;
    }

    float vx = 0.0f;
    float wz = 0.0f;
    if (!kin.Forward(left_rad_s, right_rad_s, vx, wz)) {
        return false;
    }

    const float prev_yaw = pose_.yaw_rad;
    const float next_yaw = use_ext_yaw ? WrapRad(ext_yaw_rad) : WrapRad(prev_yaw + wz * dt_s);
    const float mid_yaw = WrapRad(prev_yaw + 0.5f * AngleDiffRad(next_yaw, prev_yaw));

    const float ds = vx * dt_s;
    pose_.x_m += ds * std::cos(mid_yaw);
    pose_.y_m += ds * std::sin(mid_yaw);
    pose_.yaw_rad = next_yaw;
    pose_.vx_m_s = vx;
    pose_.wz_rad_s = wz;
    return true;
}

void Odometry2D::ToGoal(float goal_x_m, float goal_y_m, float *dist_m_out,
                        float *heading_err_rad_out) const noexcept {
    const float dx = goal_x_m - pose_.x_m;
    const float dy = goal_y_m - pose_.y_m;
    if (dist_m_out != nullptr) {
        *dist_m_out = std::hypot(dx, dy);
    }
    if (heading_err_rad_out != nullptr) {
        *heading_err_rad_out = AngleDiffRad(std::atan2(dy, dx), pose_.yaw_rad);
    }
}

void Odometry2D::ToGoal(float goal_x_m, float goal_y_m, float &dist_m_out,
                        float &heading_err_rad_out) const noexcept {
    ToGoal(goal_x_m, goal_y_m, &dist_m_out, &heading_err_rad_out);
}

} // namespace jf
