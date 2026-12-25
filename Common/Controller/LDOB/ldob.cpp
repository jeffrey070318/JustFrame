/**
 * @file ldob.cpp
 * @brief 线性扰动观测器（LDOB）实现。
 */

#include "ldob.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

bool Ldob::Init(const LdobConfig &cfg) noexcept {
    if (!std::isfinite(cfg.nominal_j) || cfg.nominal_j <= 0.0f ||
        !std::isfinite(cfg.nominal_b) || !std::isfinite(cfg.q_cutoff_hz) ||
        cfg.q_cutoff_hz <= 0.0f || !std::isfinite(cfg.max_dist_nm)) {
        return false;
    }

    cfg_ = cfg;
    q_u_ = 0.0f;
    q_vel_ = 0.0f;
    dist_est_nm_ = 0.0f;
    has_prev_ = false;
    initialized_ = true;
    return true;
}

void Ldob::Reset(float init_vel) noexcept {
    if (!initialized_) {
        return;
    }

    q_u_ = 0.0f;
    q_vel_ = std::isfinite(init_vel) ? init_vel : 0.0f;
    dist_est_nm_ = 0.0f;
    has_prev_ = true;
}

float Ldob::Update(float u_applied_nm, float vel_rad_s, float dt_s) noexcept {
    if (!initialized_ || !std::isfinite(u_applied_nm) || !std::isfinite(vel_rad_s) ||
        !std::isfinite(dt_s) || dt_s <= 0.0f) {
        return 0.0f;
    }

    if (!has_prev_) {
        q_vel_ = vel_rad_s;
        q_u_ = u_applied_nm;
        has_prev_ = true;
        dist_est_nm_ = 0.0f;
        return 0.0f;
    }

    /* 利用恒等式 Q(s)*s*w = wc*(w - Q(s)*w)，避免对带噪角速度直接求数值微分。 */
    const float wc = kTwoPi * cfg_.q_cutoff_hz;
    const float alpha = (wc * dt_s) / (1.0f + wc * dt_s);

    q_vel_ += alpha * (vel_rad_s - q_vel_);
    q_u_ += alpha * (u_applied_nm - q_u_);

    const float q_acc = wc * (vel_rad_s - q_vel_);
    const float tau_nom = cfg_.nominal_j * q_acc + cfg_.nominal_b * q_vel_;
    float d_hat = q_u_ - tau_nom;

    if (cfg_.max_dist_nm > 0.0f) {
        d_hat = AbsClamp(d_hat, cfg_.max_dist_nm);
    }

    dist_est_nm_ = d_hat;
    return d_hat;
}

} // namespace jf
