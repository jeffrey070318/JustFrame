/**
 * @file power_planner.h
 * @brief 底盘多源电源策略机与稳定项优先功率分配器（配合 Common/Module/Power/power_limit）。
 */

#ifndef POWER_PLANNER_H
#define POWER_PLANNER_H

#include <stdbool.h>
#include <stdint.h>
#include "power_limit.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float fallback_power_w;      /* 裁判与超电均离线时的兜底功率上限 [W] */
    float supercap_boost_w;      /* 开启爆发时允许额外叠加的超电功率 [W] */
    float cap_min_ratio;         /* 允许超电放电的最低剩余能量比例 [0..1] */
    float cap_recover_ratio;     /* 迟滞恢复放电的能量比例（>= cap_min_ratio） */
    float buffer_target_j;       /* 目标维持缓冲能量 [J]（如 30.0） */
    float buffer_kp_w_per_j;     /* 缓冲能量闭环修正系数 [W/J] */
    float min_budget_w;          /* 下限保护预算 [W] */
} power_planner_cfg_t;

typedef struct
{
    bool referee_online;
    float referee_limit_w;
    float referee_buffer_j;
    bool supercap_online;
    float cap_energy_ratio;
    bool boost_requested;
} power_planner_in_t;

typedef struct
{
    float budget_power_w;        /* 最终给到 power_limit 的底盘总功率预算 [W] */
    bool enable_dcdc;            /* 建议给超电的 DCDC 使能位 */
    bool boost_active;           /* 当前是否处于超电爆发放能状态 */
    uint8_t active_charge_ratio; /* 主动充电限流比 [0..100] */
} power_planner_out_t;

typedef struct
{
    power_planner_cfg_t cfg;
    bool cap_boost_latched;
    bool initialized;
} power_planner_t;

bool power_planner_init(power_planner_t *pp, const power_planner_cfg_t *cfg);
bool power_planner_step(power_planner_t *pp, const power_planner_in_t *in, power_planner_out_t *out);

/* 稳定项优先分层功率分配：先满足平衡/转向稳定电流 i_stab[n]，剩余预算再按二分缩放分配给运动电流 i_move[n]；
 * 若仅稳定项已超总功率，则整体缩放稳定项并清零运动项。 */
bool power_allocate_priority(const power_motor_model_t *models,
                             const float *omega_rad_s,
                             const float *i_stab,
                             const float *i_move,
                             uint8_t count,
                             float max_power_w,
                             float *i_out,
                             float *move_scale_out);


#ifdef __cplusplus
}
#endif

#endif
