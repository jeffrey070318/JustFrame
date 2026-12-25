/**
 * @file yaw_lqr_eso.hpp
 * @brief 云台 Yaw 轴独立 LQR + LQI + 三阶线性 ESO 后端（含已知阻尼项 -b/J*z2、动静门控与力矩偏置闭环）。
 */

#pragma once

#include <cmath>
#include <cstdint>
#include "math_utils.hpp"

namespace bi {

struct YawLqrEsoConfig {
    float j_kg_m2{0.039f};
    float b_nms_rad{0.0f};
    float k_theta{0.0f};
    float k_omega{0.0f};
    float k_i{0.0f};
    float integral_limit_rad_s{0.0f};
    float integral_gate_rad{0.105f};
    float tau_coulomb_nm{0.0f};
    float coulomb_smooth_rad_s{0.20f};
    float eso_bandwidth_rad_s{40.0f};
    float eso_comp_gain{0.0f};
    float eso_comp_limit_nm{0.0f};
    float eso_omega_gate_rad_s{0.0f};
    float eso_alpha_gate_rad_s2{0.0f};
    float tau_bias_ki{0.0f};
    float tau_bias_limit_nm{0.0f};
    float tau_meas_lpf_alpha{0.2f};
    float theta_deadband_rad{0.0f};
    float torque_soft_limit_nm{0.0f};
    float torque_min_nm{-2.0f};
    float torque_max_nm{2.0f};
    float torque_slew_rate_nm_s{0.0f};
    bool eso_enable{true};
    bool eso_comp_enable{false};
    bool torque_slew_enable{false};
};

class YawLqrEso {
public:
    void Init(const YawLqrEsoConfig &cfg) noexcept {
        cfg_ = cfg;
        Reset();
    }

    void Reset(float theta_rad = 0.0f, float omega_rad_s = 0.0f) noexcept {
        z1_ = theta_rad;
        z2_ = omega_rad_s;
        z3_ = 0.0f;
        theta_int_ = 0.0f;
        tau_bias_ = 0.0f;
        tau_meas_filt_ = 0.0f;
        tau_last_ = 0.0f;
        inited_ = true;
    }

    float Update(float theta_ref, float omega_ref, float alpha_ref,
                 float theta_meas, float omega_meas, float chassis_omega,
                 float tau_meas_nm, float dt_s) noexcept {
        if (!inited_)
            Reset(theta_meas, omega_meas);
        const float dt = (dt_s > 1e-4f && dt_s < 0.02f) ? dt_s : 0.002f;
        const float j = (cfg_.j_kg_m2 > 1e-5f) ? cfg_.j_kg_m2 : 0.039f;
        const float b0 = 1.0f / j;

        /* 1. 三阶线性 ESO（含已知粘滞阻尼项 -b/J * z2）。 */
        if (cfg_.eso_enable && cfg_.eso_bandwidth_rad_s > 0.0f) {
            const float w0 = cfg_.eso_bandwidth_rad_s;
            const float beta1 = 3.0f * w0;
            const float beta2 = 3.0f * w0 * w0;
            const float beta3 = w0 * w0 * w0;
            const float e_obs = jf::WrapRad(z1_ - theta_meas);
            const float dz1 = z2_ - beta1 * e_obs;
            const float dz2 = z3_ - (cfg_.b_nms_rad * b0) * z2_ + b0 * tau_last_ - beta2 * e_obs;
            const float dz3 = -beta3 * e_obs;
            z1_ = jf::WrapRad(z1_ + dz1 * dt);
            z2_ += dz2 * dt;
            z3_ += dz3 * dt;
        }

        /* 2. 误差、死区与门控积分。 */
        float e_theta = jf::WrapRad(theta_ref - theta_meas);
        if (std::fabs(e_theta) < cfg_.theta_deadband_rad)
            e_theta = 0.0f;
        const float e_omega = omega_ref - omega_meas;

        if (cfg_.k_i > 0.0f && cfg_.integral_limit_rad_s > 0.0f &&
            std::fabs(e_theta) <= cfg_.integral_gate_rad) {
            theta_int_ = jf::Clamp(theta_int_ + e_theta * dt,
                                   -cfg_.integral_limit_rad_s, cfg_.integral_limit_rad_s);
        }

        /* 3. 前馈（惯量 + 粘滞 + 滑环相对转速库仑摩擦）。 */
        const float rel_omega = omega_ref - chassis_omega;
        const float smooth = (cfg_.coulomb_smooth_rad_s > 1e-3f) ? cfg_.coulomb_smooth_rad_s : 0.2f;
        const float tau_ff = j * alpha_ref + cfg_.b_nms_rad * omega_ref +
                             cfg_.tau_coulomb_nm * std::tanh(rel_omega / smooth);

        /* 4. LQR + LQI + ESO 扰动补偿（带速度/加速度门控）。 */
        float tau_eso = 0.0f;
        if (cfg_.eso_enable && cfg_.eso_comp_enable && cfg_.eso_comp_limit_nm > 0.0f) {
            const bool gate_ok =
                (cfg_.eso_omega_gate_rad_s <= 0.0f || std::fabs(omega_ref) <= cfg_.eso_omega_gate_rad_s) &&
                (cfg_.eso_alpha_gate_rad_s2 <= 0.0f || std::fabs(alpha_ref) <= cfg_.eso_alpha_gate_rad_s2);
            if (gate_ok) {
                tau_eso = jf::Clamp(-cfg_.eso_comp_gain * (z3_ * j),
                                    -cfg_.eso_comp_limit_nm, cfg_.eso_comp_limit_nm);
            }
        }

        /* 5. 力矩实测 LPF + 偏置闭环。 */
        const float alpha_f = jf::Clamp(cfg_.tau_meas_lpf_alpha, 0.0f, 1.0f);
        tau_meas_filt_ += alpha_f * (tau_meas_nm - tau_meas_filt_);
        if (cfg_.tau_bias_ki > 0.0f && cfg_.tau_bias_limit_nm > 0.0f) {
            tau_bias_ = jf::Clamp(tau_bias_ + cfg_.tau_bias_ki * (tau_last_ - tau_meas_filt_) * dt,
                                  -cfg_.tau_bias_limit_nm, cfg_.tau_bias_limit_nm);
        }

        float tau = tau_ff + cfg_.k_theta * e_theta + cfg_.k_omega * e_omega +
                    cfg_.k_i * theta_int_ + tau_eso + tau_bias_;

        /* 6. 软限幅 -> 非对称硬限幅 -> 斜率限幅。 */
        if (cfg_.torque_soft_limit_nm > 0.0f)
            tau = cfg_.torque_soft_limit_nm * std::tanh(tau / cfg_.torque_soft_limit_nm);
        tau = jf::Clamp(tau, cfg_.torque_min_nm, cfg_.torque_max_nm);
        if (cfg_.torque_slew_enable && cfg_.torque_slew_rate_nm_s > 0.0f) {
            const float max_step = cfg_.torque_slew_rate_nm_s * dt;
            tau = jf::Clamp(tau, tau_last_ - max_step, tau_last_ + max_step);
        }

        tau_last_ = tau;
        return tau;
    }

    float DisturbanceNm() const noexcept { return z3_ * cfg_.j_kg_m2; }

private:
    YawLqrEsoConfig cfg_{};
    float z1_{0.0f};
    float z2_{0.0f};
    float z3_{0.0f};
    float theta_int_{0.0f};
    float tau_bias_{0.0f};
    float tau_meas_filt_{0.0f};
    float tau_last_{0.0f};
    bool inited_{false};
};

} // namespace bi
