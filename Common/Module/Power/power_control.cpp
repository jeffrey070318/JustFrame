/**
 * @file power_control.cpp
 * @brief 自适应底盘功率闭环模块实现（电源预算规划 + 五重保护 RLS 辨识 + 多策略限功分配）。
 */

#include "power_control.hpp"
#include <cmath>
#include <cstring>

namespace jf {

bool PowerController::InitRls() noexcept {
    RlsConfig rcfg{};
    rcfg.dim = 2u;
    rcfg.lambda = (cfg_.rls_lambda > 0.0f && cfg_.rls_lambda <= 1.0f) ? cfg_.rls_lambda : 0.9995f;
    rcfg.init_p_diag = (cfg_.rls_init_p > 0.0f) ? cfg_.rls_init_p : 1e-3f;
    rcfg.min_phi_norm2 = (cfg_.rls_min_phi_norm2 > 0.0f) ? cfg_.rls_min_phi_norm2 : 1.0f;
    rcfg.max_abs_innov = (cfg_.rls_max_abs_innov_w > 0.0f) ? cfg_.rls_max_abs_innov_w : 80.0f;
    rcfg.max_p_trace = (cfg_.rls_max_p_trace > 0.0f) ? cfg_.rls_max_p_trace : 10.0f;

    rcfg.use_bounds = true;
    rcfg.theta_min[0] = (cfg_.ki_min > 0.0f) ? cfg_.ki_min : 1e-6f;
    rcfg.theta_max[0] = (cfg_.ki_max > rcfg.theta_min[0]) ? cfg_.ki_max : 5.0f;
    rcfg.theta_min[1] = (cfg_.kw_min > 0.0f) ? cfg_.kw_min : 1e-7f;
    rcfg.theta_max[1] = (cfg_.kw_max > rcfg.theta_min[1]) ? cfg_.kw_max : 0.1f;

    const std::array<float, 2u> init_theta{models_[0].k_i, models_[0].k_w};
    return rls_.Init(rcfg, init_theta);
}

bool PowerController::Init(const PowerCtrlConfig &cfg) noexcept {
    if (!PowerLimit::ModelValid(cfg.init_models, cfg.motor_count)) {
        return false;
    }

    *this = PowerController{};
    cfg_ = cfg;
    if (cfg_.rls_min_power_w <= 0.0f) {
        cfg_.rls_min_power_w = 5.0f;
    }

    std::memcpy(models_, cfg.init_models, sizeof(PowerMotorModel) * cfg.motor_count);

    if (!planner_.Init(cfg.planner)) {
        return false;
    }

    if (cfg.enable_rls) {
        if (!InitRls()) {
            return false;
        }
        rls_ready_ = true;
    }

    initialized_ = true;
    return true;
}

void PowerController::ResetRls() noexcept {
    if (!initialized_ || !rls_ready_) {
        return;
    }
    std::memcpy(models_, cfg_.init_models, sizeof(PowerMotorModel) * cfg_.motor_count);
    rls_.Reset({models_[0].k_i, models_[0].k_w});
}

bool PowerController::Step(const PowerCtrlInput &in, PowerCtrlOutput &out) noexcept {
    if (!initialized_) {
        return false;
    }

    out = PowerCtrlOutput{};
    const uint8_t n = cfg_.motor_count;

    /* 在线辨识铜损系数 k_i 与铁损风摩系数 k_w，经五重门控防低激励发散。 */
    if (rls_ready_ && in.measured_power_valid && std::isfinite(in.measured_power_w) &&
        in.measured_power_w >= cfg_.rls_min_power_w) {
        float mech_plus_p0 = 0.0f;
        float sum_i2 = 0.0f;
        float sum_w2 = 0.0f;
        bool valid_meas = true;

        for (uint8_t i = 0u; i < n; ++i) {
            const float cur = in.meas_current_a[i];
            const float spd = in.speed_rad_s[i];
            if (!std::isfinite(cur) || !std::isfinite(spd)) {
                valid_meas = false;
                break;
            }
            mech_plus_p0 += models_[i].k_t * cur * spd + models_[i].p0;
            sum_i2 += cur * cur;
            sum_w2 += spd * spd;
        }

        if (valid_meas) {
            const float y = in.measured_power_w - mech_plus_p0;
            if (rls_.Update({sum_i2, sum_w2}, y)) {
                out.rls_updated = true;
                const float ki = rls_.Theta(0u);
                const float kw = rls_.Theta(1u);
                for (uint8_t i = 0u; i < n; ++i) {
                    models_[i].k_i = ki;
                    models_[i].k_w = kw;
                }
            }
        }
    }

    if (!planner_.Step(in.planner, out.plan)) {
        return false;
    }

    const float budget_w = out.plan.budget_power_w;
    out.move_scale = 1.0f;

    if (cfg_.alloc_mode == PowerAllocMode::Priority) {
        float i_out[kPowerLimitMaxMotors]{};
        float move_scale = 0.0f;
        if (!PowerPlanner::AllocatePriority(models_, in.speed_rad_s, in.stab_current_a,
                                            in.move_current_a, n, budget_w, i_out, &move_scale)) {
            return false;
        }

        float total_req[kPowerLimitMaxMotors]{};
        for (uint8_t i = 0u; i < n; ++i) {
            total_req[i] = in.stab_current_a[i] + in.move_current_a[i];
        }

        float req_w = 0.0f;
        float out_w = 0.0f;
        (void)PowerLimit::Estimate(models_, total_req, in.speed_rad_s, n, req_w);
        (void)PowerLimit::Estimate(models_, i_out, in.speed_rad_s, n, out_w);

        out.move_scale = move_scale;
        out.limit.state = (move_scale < 0.9999f) ? PowerLimitState::Scaled : PowerLimitState::Ok;
        out.limit.scale = move_scale;
        out.limit.request_w = req_w;
        out.limit.output_w = out_w;
        std::memcpy(out.limit.scaled_current_a, i_out, sizeof(float) * n);
    }

    if (cfg_.alloc_mode == PowerAllocMode::Weighted) {
        const float *err = in.has_err_abs ? in.err_abs : nullptr;
        out.limit = PowerLimit::SolveWeighted(models_, in.req_current_a, in.speed_rad_s, err, n,
                                              budget_w, cfg_.weighted_conf_low,
                                              cfg_.weighted_conf_high);
        if (out.limit.state == PowerLimitState::Invalid) {
            return false;
        }
    }

    if (cfg_.alloc_mode == PowerAllocMode::Uniform) {
        out.limit = PowerLimit::Solve(models_, in.req_current_a, in.speed_rad_s, n, budget_w);
        if (out.limit.state == PowerLimitState::Invalid) {
            return false;
        }
    }

    out.est_ki = models_[0].k_i;
    out.est_kw = models_[0].k_w;
    if (rls_ready_) {
        out.rls_accept_count = rls_.AcceptCount();
        out.rls_reject_count = rls_.RejectCount();
    }
    return true;
}

} // namespace jf
