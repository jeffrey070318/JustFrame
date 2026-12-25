/**
 * @file power_planner.cpp
 * @brief 多源电源策略机与稳定项优先功率分配器实现。
 */

#include "power_planner.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

namespace {

float EvalTotalPower(const PowerMotorModel *models, const float *omega,
                     const float *i_stab, const float *i_move,
                     uint8_t count, float s_stab, float s_move) noexcept {
    float total = 0.0f;
    for (uint8_t k = 0u; k < count; ++k) {
        const float i_cmd = s_stab * i_stab[k] + s_move * i_move[k];
        const float w = omega[k];
        total += models[k].k_t * i_cmd * w +
                 models[k].k_i * i_cmd * i_cmd +
                 models[k].k_w * w * w +
                 models[k].p0;
    }
    return total;
}

} // namespace

bool PowerPlanner::Init(const PowerPlannerConfig &cfg) noexcept {
    if (cfg.fallback_power_w <= 0.0f) {
        return false;
    }

    cfg_ = cfg;
    if (cfg_.cap_recover_ratio < cfg_.cap_min_ratio) {
        cfg_.cap_recover_ratio = cfg_.cap_min_ratio;
    }
    if (cfg_.min_budget_w <= 0.0f) {
        cfg_.min_budget_w = 15.0f;
    }
    cap_boost_latched_ = false;
    initialized_ = true;
    return true;
}

bool PowerPlanner::Step(const PowerPlannerInput &in, PowerPlannerOutput &out) noexcept {
    if (!initialized_) {
        return false;
    }

    out = PowerPlannerOutput{};
    float base_w = (in.referee_online && in.referee_limit_w > 0.0f)
                       ? in.referee_limit_w
                       : cfg_.fallback_power_w;

    /* 缓冲能量闭环微调：缓冲低于目标时保守收紧，充裕时适度放开。 */
    if (in.referee_online && cfg_.buffer_kp_w_per_j > 0.0f) {
        const float buf_err = in.referee_buffer_j - cfg_.buffer_target_j;
        base_w += AbsClamp(cfg_.buffer_kp_w_per_j * buf_err, 0.3f * base_w);
    }

    /* 超电放能迟滞判定，避免临界电量反复抖动。 */
    if (!in.supercap_online || !in.boost_requested) {
        cap_boost_latched_ = false;
    } else if (cap_boost_latched_) {
        if (in.cap_energy_ratio <= cfg_.cap_min_ratio) {
            cap_boost_latched_ = false;
        }
    } else if (in.cap_energy_ratio >= cfg_.cap_recover_ratio) {
        cap_boost_latched_ = true;
    }

    const float extra_w = cap_boost_latched_ ? cfg_.supercap_boost_w : 0.0f;
    out.budget_power_w = std::fmax(cfg_.min_budget_w, base_w + extra_w);
    out.enable_dcdc = in.supercap_online && (in.cap_energy_ratio > 0.05f);
    out.boost_active = cap_boost_latched_;
    out.active_charge_ratio = (in.referee_online && in.referee_buffer_j < 20.0f) ? 60u : 100u;
    return true;
}

bool PowerPlanner::AllocatePriority(const PowerMotorModel *models,
                                    const float *omega_rad_s,
                                    const float *i_stab,
                                    const float *i_move,
                                    uint8_t count,
                                    float max_power_w,
                                    float *i_out,
                                    float *move_scale_out) noexcept {
    if (models == nullptr || omega_rad_s == nullptr || i_stab == nullptr || i_move == nullptr ||
        i_out == nullptr || count == 0u || count > kPowerLimitMaxMotors || max_power_w <= 0.0f) {
        return false;
    }

    /* 全额不超功时直接透传。 */
    if (EvalTotalPower(models, omega_rad_s, i_stab, i_move, count, 1.0f, 1.0f) <= max_power_w) {
        for (uint8_t k = 0u; k < count; ++k) {
            i_out[k] = i_stab[k] + i_move[k];
        }
        if (move_scale_out != nullptr) {
            *move_scale_out = 1.0f;
        }
        return true;
    }

    /* 仅保留稳定项仍可行时，二分搜索最大运动缩放系数 s_move in [0, 1]。 */
    if (EvalTotalPower(models, omega_rad_s, i_stab, i_move, count, 1.0f, 0.0f) <= max_power_w) {
        float lo = 0.0f;
        float hi = 1.0f;
        for (uint8_t it = 0u; it < 16u; ++it) {
            const float mid = 0.5f * (lo + hi);
            if (EvalTotalPower(models, omega_rad_s, i_stab, i_move, count, 1.0f, mid) <= max_power_w) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        for (uint8_t k = 0u; k < count; ++k) {
            i_out[k] = i_stab[k] + lo * i_move[k];
        }
        if (move_scale_out != nullptr) {
            *move_scale_out = lo;
        }
        return true;
    }

    /* 仅稳定项已超功：清零运动项，对稳定项二分收缩保底。 */
    float lo = 0.0f;
    float hi = 1.0f;
    for (uint8_t it = 0u; it < 16u; ++it) {
        const float mid = 0.5f * (lo + hi);
        if (EvalTotalPower(models, omega_rad_s, i_stab, i_move, count, mid, 0.0f) <= max_power_w) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    for (uint8_t k = 0u; k < count; ++k) {
        i_out[k] = lo * i_stab[k];
    }
    if (move_scale_out != nullptr) {
        *move_scale_out = 0.0f;
    }
    return true;
}

} // namespace jf
