/**
 * @file lqr_eso_axis.cpp
 * @brief 单轴转台/云台 LQR+LQI+3阶ESO+摩擦前馈控制器实现。
 */

#include "lqr_eso_axis.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

bool LqrEsoAxis::Init(const LqrEsoAxisConfig &cfg) noexcept {
    if (cfg.inertia_kg_m2 <= 0.0f || cfg.max_torque_nm <= 0.0f) {
        return false;
    }

    cfg_ = cfg;
    if (cfg_.coulomb_vel_eps <= 0.0f) {
        cfg_.coulomb_vel_eps = 0.05f;
    }
    z1_pos_ = 0.0f;
    z2_vel_ = 0.0f;
    z3_dist_acc_ = 0.0f;
    integral_nm_ = 0.0f;
    last_out_nm_ = 0.0f;
    initialized_ = true;
    return true;
}

void LqrEsoAxis::Reset(float pos_rad, float vel_rad_s) noexcept {
    if (!initialized_) {
        return;
    }
    z1_pos_ = std::isfinite(pos_rad) ? pos_rad : 0.0f;
    z2_vel_ = std::isfinite(vel_rad_s) ? vel_rad_s : 0.0f;
    z3_dist_acc_ = 0.0f;
    integral_nm_ = 0.0f;
    last_out_nm_ = 0.0f;
}

float LqrEsoAxis::Step(float pos_ref_rad, float vel_ref_rad_s, float acc_ref_rad_s2,
                       float pos_meas_rad, float vel_meas_rad_s, float rel_vel_rad_s,
                       float dt_s) noexcept {
    if (!initialized_ || !std::isfinite(dt_s) || dt_s <= 0.0f) {
        return 0.0f;
    }

    const float inv_j = 1.0f / cfg_.inertia_kg_m2;

    /* 3 阶线性 ESO：极点配置在 -omega_o（beta1=3*wo, beta2=3*wo^2, beta3=wo^3）。 */
    float dist_comp_nm = 0.0f;
    if (cfg_.eso_omega_o > 0.0f) {
        const float wo = cfg_.eso_omega_o;
        const float obs_err = cfg_.angle_wrap
                                  ? AngleDiffRad(pos_meas_rad, z1_pos_)
                                  : (pos_meas_rad - z1_pos_);
        const float b1 = 3.0f * wo;
        const float b2 = 3.0f * wo * wo;
        const float b3 = wo * wo * wo;

        const float dz1 = z2_vel_ + b1 * obs_err;
        const float dz2 = z3_dist_acc_ + inv_j * last_out_nm_ + b2 * obs_err;
        const float dz3 = b3 * obs_err;

        z1_pos_ = cfg_.angle_wrap ? WrapRad(z1_pos_ + dz1 * dt_s) : (z1_pos_ + dz1 * dt_s);
        z2_vel_ += dz2 * dt_s;
        z3_dist_acc_ += dz3 * dt_s;

        dist_comp_nm = -cfg_.inertia_kg_m2 * z3_dist_acc_;
        if (cfg_.eso_dist_limit_nm > 0.0f) {
            dist_comp_nm = AbsClamp(dist_comp_nm, cfg_.eso_dist_limit_nm);
        }
    }

    const float pos_err = cfg_.angle_wrap
                              ? AngleDiffRad(pos_ref_rad, pos_meas_rad)
                              : (pos_ref_rad - pos_meas_rad);
    const float vel_err = vel_ref_rad_s - vel_meas_rad_s;

    /* 前馈项：惯量加速度 + 粘性阻尼 + 平滑库仑摩擦。 */
    const float tau_ff = cfg_.inertia_kg_m2 * acc_ref_rad_s2 +
                         cfg_.viscous_b * rel_vel_rad_s +
                         cfg_.coulomb_nm * std::tanh(rel_vel_rad_s / cfg_.coulomb_vel_eps);

    const float tau_pd = cfg_.k_pos * pos_err + cfg_.k_vel * vel_err;
    const float unsat = tau_pd + integral_nm_ + tau_ff + dist_comp_nm;

    /* 条件抗饱和积分更新。 */
    const bool pushing_sat = (unsat > cfg_.max_torque_nm && pos_err > 0.0f) ||
                             (unsat < -cfg_.max_torque_nm && pos_err < 0.0f);
    if (!pushing_sat && cfg_.k_int > 0.0f) {
        integral_nm_ += cfg_.k_int * pos_err * dt_s;
        if (cfg_.int_limit_nm > 0.0f) {
            integral_nm_ = AbsClamp(integral_nm_, cfg_.int_limit_nm);
        }
    }

    float out = AbsClamp(tau_pd + integral_nm_ + tau_ff + dist_comp_nm, cfg_.max_torque_nm);

    if (cfg_.max_slew_nm_s > 0.0f) {
        const float max_step = cfg_.max_slew_nm_s * dt_s;
        out = last_out_nm_ + AbsClamp(out - last_out_nm_, max_step);
    }

    last_out_nm_ = out;
    return out;
}

} // namespace jf
