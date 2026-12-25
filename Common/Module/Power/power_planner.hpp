/**
 * @file power_planner.hpp
 * @brief 底盘多源电源策略机与稳定项优先功率分配器（配合 power_limit）。
 */

#pragma once

#include <cstdint>
#include "power_limit.hpp"

namespace jf {

struct PowerPlannerConfig {
    float fallback_power_w{0.0f};  /* 裁判与超电均离线时的兜底功率上限 [W]（须 > 0） */
    float supercap_boost_w{0.0f};  /* 开启爆发时允许额外叠加的超电功率 [W] */
    float cap_min_ratio{0.0f};     /* 允许超电放电的最低剩余能量比例 [0..1] */
    float cap_recover_ratio{0.0f}; /* 迟滞恢复放电的能量比例（>= cap_min_ratio） */
    float buffer_target_j{30.0f};  /* 目标维持缓冲能量 [J] */
    float buffer_kp_w_per_j{0.0f}; /* 缓冲能量闭环修正系数 [W/J] */
    float min_budget_w{15.0f};     /* 下限保护预算 [W] */
};

struct PowerPlannerInput {
    bool referee_online{false};
    float referee_limit_w{0.0f};
    float referee_buffer_j{0.0f};
    bool supercap_online{false};
    float cap_energy_ratio{0.0f};
    bool boost_requested{false};
};

struct PowerPlannerOutput {
    float budget_power_w{0.0f};     /* 最终给到 PowerLimit 的底盘总功率预算 [W] */
    bool enable_dcdc{false};        /* 建议给超电的 DCDC 使能位 */
    bool boost_active{false};       /* 当前是否处于超电爆发放能状态 */
    uint8_t active_charge_ratio{0u}; /* 主动充电限流比 [0..100] */
};

class PowerPlanner {
public:
    PowerPlanner() noexcept = default;

    bool Init(const PowerPlannerConfig &cfg) noexcept;
    bool Step(const PowerPlannerInput &in, PowerPlannerOutput &out) noexcept;

    /* 稳定项优先分层功率分配：先满足平衡/转向稳定电流 i_stab[n]，剩余预算按二分缩放分配给运动电流 i_move[n]；
     * 若仅稳定项已超总功率，则整体缩放稳定项并清零运动项。 */
    static bool AllocatePriority(const PowerMotorModel *models,
                                 const float *omega_rad_s,
                                 const float *i_stab,
                                 const float *i_move,
                                 uint8_t count,
                                 float max_power_w,
                                 float *i_out,
                                 float *move_scale_out = nullptr) noexcept;

    bool Initialized() const noexcept { return initialized_; }

private:
    PowerPlannerConfig cfg_{};
    bool cap_boost_latched_{false};
    bool initialized_{false};
};

} // namespace jf
