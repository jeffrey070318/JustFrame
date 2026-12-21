/**
 * @file power_planner.c
 * @brief 多源电源策略机与稳定项优先功率分配器实现。
 */

#include "power_planner.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool power_planner_init(power_planner_t *pp, const power_planner_cfg_t *cfg)
{
    if (pp == NULL || cfg == NULL || cfg->fallback_power_w <= 0.0f)
        return false;

    memset(pp, 0, sizeof(*pp));
    pp->cfg = *cfg;
    if (pp->cfg.cap_recover_ratio < pp->cfg.cap_min_ratio)
        pp->cfg.cap_recover_ratio = pp->cfg.cap_min_ratio;
    if (pp->cfg.min_budget_w <= 0.0f)
        pp->cfg.min_budget_w = 15.0f;
    pp->initialized = true;
    return true;
}

bool power_planner_step(power_planner_t *pp, const power_planner_in_t *in, power_planner_out_t *out)
{
    if (pp == NULL || !pp->initialized || in == NULL || out == NULL)
        return false;

    memset(out, 0, sizeof(*out));
    float base_w = in->referee_online && (in->referee_limit_w > 0.0f)
                       ? in->referee_limit_w
                       : pp->cfg.fallback_power_w;

    /* 缓冲能量闭环微调：缓冲低于目标时保守收紧，充裕时适度放开。 */
    if (in->referee_online && pp->cfg.buffer_kp_w_per_j > 0.0f)
    {
        const float buf_err = in->referee_buffer_j - pp->cfg.buffer_target_j;
        base_w += math_abs_clamp(pp->cfg.buffer_kp_w_per_j * buf_err, 0.3f * base_w);
    }

    /* 超电放能迟滞判定，避免临界电量反复抖动。 */
    if (!in->supercap_online || !in->boost_requested)
    {
        pp->cap_boost_latched = false;
    }
    else if (pp->cap_boost_latched)
    {
        if (in->cap_energy_ratio <= pp->cfg.cap_min_ratio)
            pp->cap_boost_latched = false;
    }
    else
    {
        if (in->cap_energy_ratio >= pp->cfg.cap_recover_ratio)
            pp->cap_boost_latched = true;
    }

    const float extra_w = pp->cap_boost_latched ? pp->cfg.supercap_boost_w : 0.0f;
    out->budget_power_w = fmaxf(pp->cfg.min_budget_w, base_w + extra_w);
    out->enable_dcdc = in->supercap_online && (in->cap_energy_ratio > 0.05f);
    out->boost_active = pp->cap_boost_latched;
    out->active_charge_ratio = (in->referee_online && in->referee_buffer_j < 20.0f) ? 60u : 100u;
    return true;
}

static float eval_total_power(const power_motor_model_t *models, const float *omega,
                              const float *i_stab, const float *i_move,
                              uint8_t count, float s_stab, float s_move)
{
    float total = 0.0f;
    for (uint8_t k = 0u; k < count; ++k)
    {
        const float i_cmd = s_stab * i_stab[k] + s_move * i_move[k];
        const float w = omega[k];
        const float p = models[k].k_t * i_cmd * w +
                        models[k].k_i * i_cmd * i_cmd +
                        models[k].k_w * w * w +
                        models[k].p0;
        total += p;
    }
    return total;
}

bool power_allocate_priority(const power_motor_model_t *models,
                             const float *omega_rad_s,
                             const float *i_stab,
                             const float *i_move,
                             uint8_t count,
                             float max_power_w,
                             float *i_out,
                             float *move_scale_out)
{
    if (models == NULL || omega_rad_s == NULL || i_stab == NULL || i_move == NULL ||
        i_out == NULL || count == 0u || count > POWER_LIMIT_MAX_MOTORS || max_power_w <= 0.0f)
        return false;

    /* 全额不超功时直接透传。 */
    if (eval_total_power(models, omega_rad_s, i_stab, i_move, count, 1.0f, 1.0f) <= max_power_w)
    {
        for (uint8_t k = 0u; k < count; ++k)
            i_out[k] = i_stab[k] + i_move[k];
        if (move_scale_out != NULL)
            *move_scale_out = 1.0f;
        return true;
    }

    /* 仅保留稳定项仍可行时，二分搜索最大运动缩放系数 s_move in [0, 1]。 */
    if (eval_total_power(models, omega_rad_s, i_stab, i_move, count, 1.0f, 0.0f) <= max_power_w)
    {
        float lo = 0.0f;
        float hi = 1.0f;
        for (uint8_t it = 0u; it < 16u; ++it)
        {
            const float mid = 0.5f * (lo + hi);
            if (eval_total_power(models, omega_rad_s, i_stab, i_move, count, 1.0f, mid) <= max_power_w)
                lo = mid;
            else
                hi = mid;
        }
        for (uint8_t k = 0u; k < count; ++k)
            i_out[k] = i_stab[k] + lo * i_move[k];
        if (move_scale_out != NULL)
            *move_scale_out = lo;
        return true;
    }

    /* 仅稳定项已超功：清零运动项，对稳定项二分收缩保底。 */
    float lo = 0.0f;
    float hi = 1.0f;
    for (uint8_t it = 0u; it < 16u; ++it)
    {
        const float mid = 0.5f * (lo + hi);
        if (eval_total_power(models, omega_rad_s, i_stab, i_move, count, mid, 0.0f) <= max_power_w)
            lo = mid;
        else
            hi = mid;
    }
    for (uint8_t k = 0u; k < count; ++k)
        i_out[k] = lo * i_stab[k];
    if (move_scale_out != NULL)
        *move_scale_out = 0.0f;
    return true;
}
